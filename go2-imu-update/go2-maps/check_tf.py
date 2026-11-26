#!/usr/bin/env python3
"""Audit an exported Go2 bag in playback order, using Humble tf2 at measurement timestamps."""
import argparse
from collections import Counter
from pathlib import Path

import numpy as np
import rosbag2_py as rb
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
from tf2_msgs.msg import TFMessage
from tf2_py import BufferCore
from calibrated_bag import MAP, POSE, SPEC
from go2_frames import BASE, RAW, CAL_IMU, IMU, ODOM, open_bag, rotate, stamp_ns, xyz, xyzw


def require(ok, message):
    if not ok:
        raise ValueError(message)


def check(bag, calibration=SPEC, source=None):
    cal=yaml.safe_load(Path(calibration).read_text())
    meta=yaml.safe_load((Path(bag)/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    qos={e['topic_metadata']['name']:e['topic_metadata']['offered_qos_profiles'] for e in meta['topics_with_message_count']}
    require('/clock' not in qos,'Два источника /clock при запуске с --clock')
    static_qos=yaml.safe_load(qos['/tf_static'])[0]
    require(static_qos['durability']==1 and static_qos['reliability']==1,'Неверный QoS /tf_static')
    reader=rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(bag),storage_id=meta['storage_identifier']),rb.ConverterOptions('',''))
    cache_ns=meta['duration']['nanoseconds']+1_000_000_000 if source else 10_000_000_000
    buffer=BufferCore(Duration(nanoseconds=cache_ns))
    counts=Counter(); edges=set(); previous=-1; imu=None; first_odom=None; last_odom=None
    max_pos=max_rot=0.0
    allowed={('base_link','utlidar_imu'),('base_link','utlidar_lidar')}
    types={IMU:Imu,CAL_IMU:Imu,ODOM:Odometry,POSE:PoseStamped,MAP:PointCloud2}
    while reader.has_next():
        topic,data,t=reader.read_next()
        require(t>=previous,'Время rosbag вернулось назад'); previous=t
        counts[topic]+=1
        if topic in ('/tf','/tf_static'):
            tf=deserialize_message(data,TFMessage)
            for edge in tf.transforms:
                pair=(edge.header.frame_id,edge.child_frame_id)
                require(stamp_ns(edge.header.stamp)==t,'Метка TF расходится со временем публикации')
                q=np.array(xyzw(edge.transform.rotation))
                require(abs(np.linalg.norm(q)-1)<1e-8 and np.isfinite(xyz(edge.transform.translation)).all(),'Некорректный TF')
                if topic=='/tf_static':
                    require(pair in allowed and pair not in edges,'Лишнее или повторное статическое ребро')
                    buffer.set_transform_static(edge,'bag')
                else:
                    require(pair==('odom','base_link'),'Неверное динамическое ребро')
                    buffer.set_transform(edge,'bag')
                edges.add(pair)
            continue
        msg=deserialize_message(data,types[topic])
        require(stamp_ns(msg.header.stamp)==t,f'Метка {topic} расходится со временем публикации')
        now=Time(nanoseconds=t)
        if topic==IMU:
            imu=msg
        elif topic==CAL_IMU:
            require(msg.header.frame_id=='utlidar_imu','Неверный кадр IMU')
            require(imu is not None and stamp_ns(imu.header.stamp)==t,'Нет парного исходного IMU')
            for field,key in [('angular_velocity','gyro_rad_s'),('linear_acceleration','accel_m_s2')]:
                expected=np.array(xyz(getattr(imu,field)))-cal['bias_in_imu'][key]
                require(np.allclose(xyz(getattr(msg,field)),expected,rtol=0,atol=1e-10),'Ошибка коррекции '+field)
            require(msg.orientation_covariance[0]==-1,'Некалиброванная ориентация объявлена валидной')
            for child in ('utlidar_imu','utlidar_lidar'):
                tf=buffer.lookup_transform_core('odom',child,now)
                back=buffer.lookup_transform_core(child,'odom',now)
                residual=np.asarray(xyz(tf.transform.translation))+rotate(xyzw(tf.transform.rotation),xyz(back.transform.translation))
                require(np.linalg.norm(residual)<1e-7,'Ошибка обратного TF')
            counts['checked_imu_timestamps']+=1
        elif topic==ODOM:
            require(msg.header.frame_id=='odom' and msg.child_frame_id=='base_link','Неверные кадры одометрии')
            first_odom=t if first_odom is None else first_odom; last_odom=t
            tf=buffer.lookup_transform_core('odom','base_link',now)
            dp=np.linalg.norm(np.array(xyz(tf.transform.translation))-xyz(msg.pose.pose.position))
            q=np.asarray(xyzw(msg.pose.pose.orientation));q/=np.linalg.norm(q)
            dr=2*np.arccos(np.clip(abs(q@xyzw(tf.transform.rotation)),0,1))
            max_pos=max(dp,max_pos);max_rot=max(dr,max_rot)
            require(dp<1e-8 and dr<1e-6,'Одометрия и /tf расходятся')
        else:
            require(msg.header.frame_id=='odom','Карта или поза вне odom')
            buffer.lookup_transform_core('odom',msg.header.frame_id,now)
    require(edges==allowed|{('odom','base_link')} and counts['/tf_static']==1,'Неполное дерево TF')
    require(counts['checked_imu_timestamps']>0 and counts[MAP]>0 and counts[ODOM]>0,'Нет данных для проверки')
    # Only samples outside odometric support may lack a corrected counterpart.
    from calibrated_bag import stream
    outside=sum(not first_odom<=ns<=last_odom for ns,_,_,_ in stream(bag,IMU))
    require(counts[IMU]-counts[CAL_IMU]==outside,'Внутри интервала одометрии потеряны измерения IMU')
    result = {'counts':dict(counts),'imu_outside_odom':outside,'tf2_query_failures':0,
            'max_odom_tf_position_difference_m':float(max_pos),
            'max_odom_tf_rotation_difference_rad':float(max_rot)}

    if source:
        clouds = open_bag(source,[RAW,BASE,'/utlidar/cloud_deskewed'])
        coverage = {}
        for_topic = {RAW:'utlidar_lidar', BASE:'base_link', '/utlidar/cloud_deskewed':'odom'}
        while clouds.has_next():
            topic,data,_ = clouds.read_next()
            msg = deserialize_message(data,PointCloud2)
            require(msg.header.frame_id==for_topic[topic],'Неожиданный кадр входного облака')
            ns=stamp_ns(msg.header.stamp)
            ok=buffer.can_transform_core('odom',msg.header.frame_id,Time(nanoseconds=ns))[0]
            entry=coverage.setdefault(topic,{'checked':0,'outside_odom':0,'unavailable_inside':0})
            entry['checked']+=1
            if not ok:
                entry['outside_odom' if not first_odom<=ns<=last_odom else 'unavailable_inside']+=1
        require(set(coverage)==set(for_topic),'Не найдены все три облака')
        require(all(a['unavailable_inside']==0 for a in coverage.values()),'TF недоступен для входных облаков внутри интервала')
        result['source_cloud_tf_to_odom']=coverage
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag',type=Path)
    parser.add_argument('--calibration',type=Path,default=SPEC)
    parser.add_argument('--source',type=Path,help='исходный MCAP для проверки всех облаков')
    args=parser.parse_args()
    print(yaml.safe_dump(check(args.bag,args.calibration,args.source),sort_keys=False))
