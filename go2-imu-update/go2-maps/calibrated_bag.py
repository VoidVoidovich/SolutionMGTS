"""Merge the map, calibrated IMU and TF on the sensor time axis, preserving CDR source data."""
import heapq
from itertools import groupby
from pathlib import Path

import numpy as np
import rosbag2_py as rb
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, PointCloud2
from tf2_msgs.msg import TFMessage

from go2_frames import (IMU, CAL_IMU, ODOM, correct_imu, open_bag, odom_tf, stamp_ns,
                        static_edges, transform, xyz, xyzw)

MAP, POSE = '/go2/map_cloud','/utlidar/robot_pose'
TYPES = {IMU:('sensor_msgs/msg/Imu',Imu), ODOM:('nav_msgs/msg/Odometry',Odometry),
         MAP:('sensor_msgs/msg/PointCloud2',PointCloud2), POSE:('geometry_msgs/msg/PoseStamped',PoseStamped)}
SPEC = Path(__file__).resolve().parent / 'calibration' / 'imu_calibration.yaml'


def stream(path,topic):
    reader = open_bag(path,[topic])
    last = None
    while reader.has_next():
        _, raw, _ = reader.read_next()
        msg = deserialize_message(raw,TYPES[topic][1])
        t = stamp_ns(msg.header.stamp)
        if last is not None and t < last:
            raise ValueError(f'Немонотонный header.stamp в {topic}')
        last = t
        yield t, topic, msg, raw


def trajectory(bag):
    t, p, q = [], [], []
    for ns, _, msg, _ in stream(bag,ODOM):
        tf = odom_tf(msg)
        t.append(ns); p.append(xyz(tf.transform.translation)); q.append(xyzw(tf.transform.rotation))
    t = np.asarray(t,dtype=np.int64)
    if len(t)<2 or (np.diff(t)<=0).any() or np.diff(t).max()>100_000_000:
        raise ValueError('Для интерполяции TF нужна непрерывная одометрия (разрыв более 100 мс запрещён).')
    return t,np.asarray(p),np.asarray(q)


def at_time(traj, ns, stamp):
    times,p,q = traj
    hi = int(times.searchsorted(ns))
    if hi == len(times) or ns < times[0]:
        return None
    if times[hi] == ns:
        return transform('odom','base_link',p[hi],q[hi],stamp)
    lo = hi-1
    u = (ns-times[lo])/float(times[hi]-times[lo])
    end = q[hi]
    dot = np.dot(q[lo],end)
    if dot < 0:
        end = -end
    angle = np.arccos(np.clip(abs(dot),0,1))
    if angle<1e-4:
        quat = (1-u)*q[lo]+u*end
    else:
        quat = (np.sin((1-u)*angle)*q[lo]+np.sin(u*angle)*end)/np.sin(angle)
    return transform('odom','base_link',(1-u)*p[lo]+u*p[hi],quat,stamp)


def tf_qos(static):
    maximum={'sec':9223372036,'nsec':854775807}
    profile={'history':1, 'depth':1 if static else 100, 'reliability':1,
             'durability':1 if static else 2, 'deadline':maximum.copy(), 'lifespan':maximum.copy(),
             'liveliness':1, 'liveliness_lease_duration':maximum.copy(), 'avoid_ros_namespace_conventions':False}
    return yaml.safe_dump([profile],sort_keys=False)


def write_calibrated_bag(source, maps, dest, calibration_path=SPEC):
    cal = yaml.safe_load(Path(calibration_path).read_text())
    traj = trajectory(source)
    writer = rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(dest),storage_id='sqlite3'), rb.ConverterOptions('',''))
    streams=[]
    for topic,(typename,_) in TYPES.items():
        path = maps if topic in (MAP,POSE) else source
        meta=yaml.safe_load((Path(path)/'metadata.yaml').read_text())['rosbag2_bagfile_information']
        names={entry['topic_metadata']['name']:entry['topic_metadata']['type'] for entry in meta['topics_with_message_count']}
        if topic==POSE and topic not in names: continue
        if names.get(topic)!=typename: raise ValueError(f'Не найден {topic} типа {typename}.')
        streams.append(stream(path,topic))
        writer.create_topic(rb.TopicMetadata(name=topic,type=typename,serialization_format='cdr'))
    writer.create_topic(rb.TopicMetadata(name=CAL_IMU,type=TYPES[IMU][0],serialization_format='cdr'))
    for topic in ['/tf_static','/tf']:
        writer.create_topic(rb.TopicMetadata(name=topic,type='tf2_msgs/msg/TFMessage',
                            serialization_format='cdr',offered_qos_profiles=tf_qos(topic=='/tf_static')))

    first=True
    skipped=0
    events=heapq.merge(*streams,key=lambda e:e[0])
    for ns, group in groupby(events,key=lambda e:e[0]):
        rows=list(group)
        stamp=rows[0][2].header.stamp
        if first:
            writer.write('/tf_static',serialize_message(TFMessage(transforms=static_edges(cal,stamp))),ns)
            first=False
        edge=at_time(traj,ns,stamp)
        if edge is not None:
            writer.write('/tf',serialize_message(TFMessage(transforms=[edge])),ns)
        for _,topic,msg,raw in rows:
            writer.write(topic,raw,ns)
            if topic == IMU:
                if edge is None:
                    skipped += 1
                    continue
                writer.write(CAL_IMU,serialize_message(correct_imu(msg,cal)),ns)
    del writer
    print(f'{source}: образцов IMU за пределами одометрии: {skipped} (сохранены только в исходном топике).')
