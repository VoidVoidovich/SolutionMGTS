"""Frames, bag I/O and IMU corrections shared by the Go2 tools (ROS 2 Humble)."""
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from geometry_msgs.msg import TransformStamped

IMU = '/utlidar/imu'
CAL_IMU = '/go2/imu_calibrated'
ODOM = '/utlidar/robot_odom'
RAW = '/utlidar/cloud'
BASE = '/utlidar/cloud_base'


def open_bag(path, topics):
    with (Path(path) / 'metadata.yaml').open() as stream:
        meta = yaml.safe_load(stream)['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=meta['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def xyz(v):
    return [v.x, v.y, v.z]


def xyzw(q):
    return [q.x, q.y, q.z, q.w]


def quat_from_matrix(m):
    # Orthogonal Procrustes returns an active rotation, from child into parent.
    x, y, z = m
    k = np.array([[x[0]-y[1]-z[2], x[1]+y[0], x[2]+z[0], z[1]-y[2]],
                  [x[1]+y[0], y[1]-x[0]-z[2], y[2]+z[1], x[2]-z[0]],
                  [x[2]+z[0], y[2]+z[1], z[2]-x[0]-y[1], y[0]-x[1]],
                  [z[1]-y[2], x[2]-z[0], y[0]-x[1], np.trace(m)]])
    q = np.linalg.eigh(k)[1][:, -1]
    return q if q[3] >= 0 else -q


def rotate(q, vector):
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    u = 2 * np.cross(q[..., :3], vector)
    return vector + q[..., 3:4] * u + np.cross(q[..., :3], u)


def transform(parent, child, p, q, stamp):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, p)
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not 0.99 < norm < 1.01 or not np.isfinite(p).all():
        raise ValueError(f'Некорректное преобразование {parent} -> {child}')
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, q / norm)
    return t


def odom_tf(msg):
    if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_link'):
        raise ValueError('Ожидалась одометрия odom -> base_link')
    return transform('odom', 'base_link', xyz(msg.pose.pose.position),
                     xyzw(msg.pose.pose.orientation), msg.header.stamp)


def static_edges(calibration, stamp):
    return [transform('base_link', frame, item['xyz_m'], item['quaternion_xyzw'], stamp)
            for frame, item in calibration['base_from_sensor'].items()]


def correct_imu(msg, calibration):
    if msg.header.frame_id != 'utlidar_imu':
        raise ValueError(f'Ожидался utlidar_imu; получен {msg.header.frame_id!r}')
    for field, bias_key in [('angular_velocity', 'gyro_rad_s'), ('linear_acceleration', 'accel_m_s2')]:
        vec = getattr(msg, field)
        vec.x, vec.y, vec.z = (float(a-b) for a, b in zip(xyz(vec), calibration['bias_in_imu'][bias_key]))
    # The original orientation has its own world reference. Keep it in the raw topic.
    msg.orientation.x = msg.orientation.y = msg.orientation.z = 0.0
    msg.orientation.w = 1.0
    msg.orientation_covariance = [-1.0] + [0.0] * 8
    return msg
