#!/usr/bin/env python3
"""Adapt the unrotated p12 OpenVINS and raw Livox IMU for a bench test."""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

STANDARD_GRAVITY = 9.80665
CAM0_TO_IMU_NS = -138_920_206
NS_PER_SECOND = 1_000_000_000


class P12FusionBridge(Node):
    def __init__(self):
        super().__init__('p12_fusion_test_bridge')
        self.imu_pub = self.create_publisher(Imu, '/livox/imu_si', qos_profile_sensor_data)
        self.vio_pub = self.create_publisher(Odometry, '/uav_vio/openvins_odom_imu_time', 10)
        self.create_subscription(Imu, '/livox/imu', self.convert_imu, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/uav_vio/openvins_odom', self.align_vio_stamp, qos_profile_sensor_data)
        self.get_logger().info('Livox acceleration g -> m/s^2; OpenVINS pose stamp -138.920206 ms')

    def convert_imu(self, msg):
        acceleration = msg.linear_acceleration
        acceleration.x *= STANDARD_GRAVITY
        acceleration.y *= STANDARD_GRAVITY
        acceleration.z *= STANDARD_GRAVITY
        if msg.linear_acceleration_covariance[0] != -1.0:
            scale = STANDARD_GRAVITY ** 2
            msg.linear_acceleration_covariance = [
                value * scale for value in msg.linear_acceleration_covariance
            ]
        self.imu_pub.publish(msg)

    def align_vio_stamp(self, msg):
        stamp = msg.header.stamp
        raw_stamp = stamp.sec * NS_PER_SECOND + stamp.nanosec
        corrected = raw_stamp + CAM0_TO_IMU_NS
        if corrected > 0:
            stamp.sec, stamp.nanosec = divmod(corrected, NS_PER_SECOND)
            self.vio_pub.publish(msg)


def main():
    rclpy.init()
    node = P12FusionBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
