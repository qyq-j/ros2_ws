#!/usr/bin/env python3
"""启动时自动加载地图并调用 /relocalize，随后检查结果。

参数：
  map_pcd           必填，地图 pcd 路径
  init_x/init_y/init_z/init_yaw/init_pitch/init_roll   初始猜测（默认 0）
  use_current_pose  true 则用当前 /fastlio2/lio_odom 位姿当初始猜测
  odom_topic        默认 /fastlio2/lio_odom
  relocalize_service / check_service  服务名（launch 带命名空间时用 /localizer/*）
"""
import math
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

from interface.srv import Relocalize, IsValid


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RelocalizeClient(Node):
    def __init__(self):
        super().__init__('relocalize_client')
        p = self.declare_parameter

        self.pcd = p('map_pcd', '').value
        self.init = [
            float(p('init_x', 0.0).value),
            float(p('init_y', 0.0).value),
            float(p('init_z', 0.0).value),
            float(p('init_yaw', 0.0).value),
            float(p('init_pitch', 0.0).value),
            float(p('init_roll', 0.0).value),
        ]
        self.use_current = bool(p('use_current_pose', False).value)
        odom_topic = p('odom_topic', '/fastlio2/lio_odom').value
        srv = p('relocalize_service', '/relocalize').value
        chk = p('check_service', '/relocalize_check').value

        self.odom = None
        self.state = 0
        self.t_sent = 0.0
        self.timer = self.create_timer(0.5, self.tick)

        if odom_topic:
            self.create_subscription(Odometry, odom_topic, self.cb_odom, 10)
        self.cli = self.create_client(Relocalize, srv)
        self.chk = self.create_client(IsValid, chk)

        self.get_logger().info(
            f'relocalize_client: map={self.pcd or "<未设置>"} '
            f'use_current_pose={self.use_current} services=({srv}, {chk})')

    def cb_odom(self, msg):
        self.odom = msg

    def tick(self):
        if self.state == 0:
            if not self.pcd:
                self.get_logger().error('map_pcd 未设置，退出')
                self.timer.cancel()
                return
            if not self.cli.service_is_ready():
                return
            x, y, z, yaw, pitch, roll = self.init
            if self.use_current:
                if self.odom is None:
                    return
                q = self.odom.pose.pose.orientation
                pp = self.odom.pose.pose.position
                x, y, z = pp.x, pp.y, pp.z
                yaw = yaw_of(q)
                self.get_logger().info(
                    f'用当前位姿作初值: x={x:.2f} y={y:.2f} z={z:.2f} yaw={math.degrees(yaw):.1f} deg')
            else:
                self.get_logger().info(
                    f'用参数初值: x={x:.2f} y={y:.2f} z={z:.2f} yaw={math.degrees(yaw):.1f} deg')

            req = Relocalize.Request()
            req.pcd_path = self.pcd
            req.x, req.y, req.z = float(x), float(y), float(z)
            req.yaw, req.pitch, req.roll = float(yaw), float(pitch), float(roll)
            fut = self.cli.call_async(req)
            fut.add_done_callback(self.on_reloc)
            self.state = 1
            self.t_sent = time.time()

        elif self.state == 1:
            if time.time() - self.t_sent > 3.0 and self.chk.service_is_ready():
                req = IsValid.Request()
                req.code = 0
                fut = self.chk.call_async(req)
                fut.add_done_callback(self.on_check)
                self.state = 2

    def on_reloc(self, fut):
        try:
            res = fut.result()
            self.get_logger().info(f'relocalize: success={res.success}, message="{res.message}"')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'relocalize 调用失败: {exc}')

    def on_check(self, fut):
        try:
            res = fut.result()
            self.get_logger().info(f'relocalize_check: valid={res.valid}')
            if not res.valid:
                self.get_logger().warn(
                    '重定位未通过：初值可能偏差过大（实测平移需 <2 m、yaw <10°）')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'check 调用失败: {exc}')


def main():
    rclpy.init()
    node = RelocalizeClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()