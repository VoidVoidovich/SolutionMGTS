#!/usr/bin/env python3
"""Publish TF and calibrated IMU alongside an original Go2 bag without recorded TF."""
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from go2_frames import IMU, ODOM, CAL_IMU, correct_imu, odom_tf, static_edges


class Go2Frames(Node):
    def __init__(self):
        super().__init__('go2_original_bag_frames')
        default=Path(__file__).resolve().parent / 'calibration' / 'imu_calibration.yaml'
        path=self.declare_parameter('calibration',str(default)).value
        self.cal=yaml.safe_load(Path(path).read_text())
        self.tf=TransformBroadcaster(self)
        self.fixed=StaticTransformBroadcaster(self)
        self.fixed.sendTransform(static_edges(self.cal,self.get_clock().now().to_msg()))
        self.out=self.create_publisher(Imu,CAL_IMU,qos_profile_sensor_data)
        self.create_subscription(Odometry,ODOM,self.on_odom,qos_profile_sensor_data)
        self.create_subscription(Imu,IMU,self.on_imu,qos_profile_sensor_data)

    def on_odom(self,msg):
        self.tf.sendTransform(odom_tf(msg))

    def on_imu(self,msg):
        self.out.publish(correct_imu(msg,self.cal))


def main():
    rclpy.init()
    node=Go2Frames()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
