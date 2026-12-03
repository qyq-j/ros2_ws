#!/usr/bin/env python3
"""Synthetic LIO/VIO dropout test for the LIO-primary fusion node."""
import collections
import json
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from std_msgs.msg import String

P0 = np.array([0.5, -0.2, 1.0])
RV = Rotation.from_euler('z', 30.0, degrees=True)
TV = np.array([10.0, 5.0, -3.0])


def fill(msg, stamp, p, q):
    msg.header.stamp = stamp
    msg.pose.pose.position.x = float(p[0])
    msg.pose.pose.position.y = float(p[1])
    msg.pose.pose.position.z = float(p[2])
    quat = q.as_quat()
    msg.pose.pose.orientation.x = float(quat[0])
    msg.pose.pose.orientation.y = float(quat[1])
    msg.pose.pose.orientation.z = float(quat[2])
    msg.pose.pose.orientation.w = float(quat[3])
    msg.pose.covariance = np.diag([1e-4] * 6).reshape(-1).tolist()


class Probe(Node):
    def __init__(self):
        super().__init__('fusion_dropout_probe')
        self.t0 = time.monotonic()
        self.lio_pub = self.create_publisher(Odometry, '/btc/odom', qos_profile_sensor_data)
        self.vio_pub = self.create_publisher(Odometry, '/uav_vio/openvins_odom', qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, '/sim/imu', qos_profile_sensor_data)
        self.create_subscription(Odometry, '/uav_vio/fused_odom', self.on_fused, 10)
        self.create_subscription(String, '/uav_vio/fusion_status', self.on_status, 10)
        self.outputs = collections.Counter()
        self.states = collections.defaultdict(collections.Counter)
        self.last = None
        self.create_timer(0.005, self.on_imu)
        self.create_timer(0.1, self.on_odom)
        self.create_timer(1.0, self.on_report)
        self.create_timer(18.0, self.on_stop)

    def phase(self):
        t = time.monotonic() - self.t0
        if t < 4:
            return 'both1'
        if t < 7:
            return 'lio_only'
        if t < 10:
            return 'both2'
        if t < 13:
            return 'vio_only'
        if t < 15:
            return 'neither'
        return 'lio_resume'

    def now_msg(self):
        return self.get_clock().now().to_msg()

    def on_imu(self):
        msg = Imu()
        msg.header.stamp = self.now_msg()
        msg.header.frame_id = 'mid360s::mid360s'
        msg.linear_acceleration.x = 0.0
        msg.linear_acceleration.y = 0.0
        msg.linear_acceleration.z = 9.81
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = 0.0
        self.imu_pub.publish(msg)

    def on_odom(self):
        t = time.monotonic() - self.t0
        lio_on = t < 10 or t >= 15
        vio_on = t < 4 or (7 <= t < 13)
        stamp = self.now_msg()
        if lio_on:
            msg = Odometry()
            msg.header.frame_id = 'camera_init'
            msg.child_frame_id = 'body'
            fill(msg, stamp, P0, Rotation.identity())
            self.lio_pub.publish(msg)
        if vio_on:
            msg = Odometry()
            msg.header.frame_id = 'mb02_openvins_odom'
            msg.child_frame_id = 'imu0'
            p = RV.inv().apply(P0 - TV)
            q = RV.inv() * Rotation.identity()
            fill(msg, stamp, p, q)
            self.vio_pub.publish(msg)

    def on_fused(self, msg):
        self.outputs[self.phase()] += 1

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self.last = data
        self.states[self.phase()][data['state']] += 1

    def on_report(self):
        print(f"t={time.monotonic()-self.t0:5.1f}s phase={self.phase():10s} "
              f"outputs={dict(self.outputs)} states={ {k: dict(v) for k, v in self.states.items()} } "
              f"last={self.last}")

    def on_stop(self):
        print('RESULT')
        for p in ['both1', 'lio_only', 'both2', 'vio_only', 'neither', 'lio_resume']:
            print(f'  {p:10s} outputs={self.outputs.get(p, 0):3d} states={dict(self.states.get(p, {}))}')
        raise SystemExit(0)


def main():
    rclpy.init()
    node = Probe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
