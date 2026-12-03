#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
G = 9.80665
class ImuMs2(Node):
    def __init__(self):
        super().__init__("livox_imu_ms2")
        self.pub = self.create_publisher(Imu, "/livox/imu_ms2", 10)
        self.sub = self.create_subscription(Imu, "/livox/imu", self.cb, qos_profile_sensor_data)
    def cb(self, m):
        o = Imu()
        o.header = m.header
        o.orientation = m.orientation
        o.orientation_covariance = m.orientation_covariance
        o.angular_velocity = m.angular_velocity
        o.angular_velocity_covariance = m.angular_velocity_covariance
        o.linear_acceleration.x = m.linear_acceleration.x * G
        o.linear_acceleration.y = m.linear_acceleration.y * G
        o.linear_acceleration.z = m.linear_acceleration.z * G
        o.linear_acceleration_covariance = m.linear_acceleration_covariance
        self.pub.publish(o)
rclpy.init(); rclpy.spin(ImuMs2()); rclpy.shutdown()
