#!/usr/bin/env python3
"""Построение 3D-карты из облаков Go2, записанных в системе odom (ROS 2 Humble)."""

import argparse
from array import array
import math
import shutil
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import PointCloud2, PointField
from calibrated_bag import write_calibrated_bag, SPEC
from go2_frames import IMU, ODOM

INPUT = '/utlidar/cloud_deskewed'
POSE = '/utlidar/robot_pose'
OUTPUT = '/go2/map_cloud'
PC_TYPE = 'sensor_msgs/msg/PointCloud2'


def xyz_from_cloud(msg):
    if msg.header.frame_id != 'odom':
        raise ValueError(f'{INPUT}: ожидался odom, получен {msg.header.frame_id!r}')
    fields = {field.name: field for field in msg.fields}
    xyz = [fields[axis] for axis in ('x', 'y', 'z')]
    if any(f.datatype != PointField.FLOAT32 or f.count != 1 for f in xyz):
        raise ValueError('Ожидались скалярные XYZ типа FLOAT32.')
    dtype = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': [('>f4' if msg.is_bigendian else '<f4')] * 3,
        'offsets': [field.offset for field in xyz],
        'itemsize': msg.point_step,
    })
    cloud = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                       strides=(msg.row_step, msg.point_step))
    points = np.stack([cloud[axis].ravel() for axis in ('x', 'y', 'z')], axis=1)
    return points[np.isfinite(points).all(axis=1)]


class VoxelMap:
    """В каждой ячейке хранятся сумма координат и число исходных измерений."""

    def __init__(self, size):
        self.size = size
        self.keys = np.empty((0, 3), dtype=np.int64)
        self.sums = np.empty((0, 3), dtype=np.float64)
        self.counts = np.empty(0, dtype=np.int64)
        self.pending = []

    def update(self):
        points = np.concatenate(self.pending)
        self.pending.clear()
        new_keys = np.floor(points.astype(np.float64) / self.size).astype(np.int64)
        keys = np.concatenate([self.keys, new_keys])
        self.keys, inverse = np.unique(keys, axis=0, return_inverse=True)
        inverse = inverse.ravel()
        # Каждый старый воксель уже представляет несколько исходных измерений.
        weights = np.concatenate([self.counts, np.ones(len(points), dtype=np.int64)])
        self.counts = np.bincount(inverse, weights=weights).astype(np.int64)
        coords = np.concatenate([self.sums, points])
        self.sums = np.column_stack([np.bincount(inverse, weights=v) for v in coords.T])
        return np.ascontiguousarray(self.sums / self.counts[:, None], dtype='<f4')


def snapshot(writer, voxels, header, record_time):
    points = voxels.update()
    fields = [PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate(('x', 'y', 'z'))]
    data = array('B')
    data.frombytes(points.tobytes())
    msg = PointCloud2(header=header, height=1, width=len(points), fields=fields,
                      is_bigendian=False, point_step=12, row_step=12 * len(points),
                      data=data, is_dense=True)
    writer.write(OUTPUT, serialize_message(msg), record_time)
    return points


def save_pcd(path, points):
    header = '\n'.join(['VERSION .7', 'FIELDS x y z', 'SIZE 4 4 4', 'TYPE F F F',
                        'COUNT 1 1 1', f'WIDTH {len(points)}', 'HEIGHT 1',
                        'VIEWPOINT 0 0 0 1 0 0 0', f'POINTS {len(points)}', 'DATA binary', ''])
    with path.open('wb') as file:
        file.write(header.encode('ascii'))
        file.write(points.tobytes())


def build(bag, out, size, cal_path=SPEC):
    with (bag / 'metadata.yaml').open(encoding='utf-8') as file:
        storage = yaml.safe_load(file)['rosbag2_bagfile_information']['storage_identifier']
    opts = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage), opts)
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if types.get(INPUT) != PC_TYPE:
        raise ValueError(f'В записи требуется {INPUT} типа {PC_TYPE}.')
    topics = [INPUT]
    if types.get(POSE) == 'geometry_msgs/msg/PoseStamped':
        topics.append(POSE)
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    augment = cal_path is not None and IMU in types and ODOM in types
    if cal_path is not None and not augment:
        print('В записи нет пары IMU и одометрии; сохраняется исходный режим построения карты.')
    stage_bag = out / ('map_intermediate' if augment else 'map_bag')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(stage_bag), storage_id='sqlite3'), opts)
    writer.create_topic(rosbag2_py.TopicMetadata(name=OUTPUT, type=PC_TYPE, serialization_format='cdr'))
    if POSE in topics:
        writer.create_topic(rosbag2_py.TopicMetadata(name=POSE, type=types[POSE], serialization_format='cdr'))

    voxels = VoxelMap(size)
    last_snapshot = None
    last_header = None
    last_time = None
    nclouds = 0
    snapshots = 0
    while reader.has_next():
        topic, raw, record_time = reader.read_next()
        if topic == POSE:
            writer.write(topic, raw, record_time)
            continue
        msg = deserialize_message(raw, PointCloud2)
        points = xyz_from_cloud(msg)
        if not len(points):
            continue
        nclouds += 1
        last_header, last_time = msg.header, record_time
        voxels.pending.append(points)
        if last_snapshot is None or record_time - last_snapshot >= 5_000_000_000:
            result = snapshot(writer, voxels, last_header, last_time)
            last_snapshot = record_time
            snapshots += 1
    if not nclouds:
        raise ValueError('В записи нет облаков с конечными XYZ.')
    if voxels.pending:
        result = snapshot(writer, voxels, last_header, last_time)
        snapshots += 1
    del writer  # rosbag2_py в Humble финализирует metadata.yaml при закрытии объекта.
    if augment:
        write_calibrated_bag(bag, stage_bag, out / 'map_bag', cal_path)
        shutil.rmtree(stage_bag)
    save_pcd(out / 'map.pcd', result)
    print(f'{bag.name}: {nclouds} облаков, {snapshots} состояний карты, {len(result)} точек в PCD.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='каталог входного rosbag')
    parser.add_argument('output', type=Path, help='новый каталог для map.pcd и map_bag')
    parser.add_argument('--voxel', type=float, default=0.05, help='ребро вокселя в метрах (0.05)')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--calibration', type=Path, default=SPEC, help='YAML с калибровкой для этого робота')
    group.add_argument('--map-only', action='store_true', help='исходный режим, только карта и поза')
    args = parser.parse_args()
    if not math.isfinite(args.voxel) or args.voxel <= 0:
        parser.error('--voxel должен быть конечным положительным числом.')
    if args.output.exists():
        parser.error(f'Выберите новый каталог вывода: {args.output} уже существует.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix='.go2-map-', dir=args.output.parent) as temp:
        stage = Path(temp) / 'result'
        stage.mkdir()
        build(args.bag, stage, args.voxel, None if args.map_only else args.calibration)
        stage.rename(args.output)


if __name__ == '__main__':
    main()
