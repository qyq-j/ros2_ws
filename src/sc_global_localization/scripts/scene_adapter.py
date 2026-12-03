#!/usr/bin/env python3
"""Bridge navigation-frame IMU poses and verified SC seeds to inspection_scene.

Only publishes SC inputs, localization resets and scene candidates. No PX4,
mission-ready, control-odometry or TF publisher is created.
"""
import json
import signal
import time
from bisect import bisect_left
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, Empty
from scipy.spatial.transform import Rotation
from scene_support import load_reference, mounting, pose_matrix, interpolate_pose, valid_context, same_binding, scene_candidate


def stamp_ns(message):
    return message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec


class SceneAdapter(Node):
    def __init__(self):
        super().__init__('sc_scene_adapter')
        _, _, self.manifest = load_reference(self.declare_parameter('scene_directory', '').value)
        self.mount = mounting(self.declare_parameter('base_to_slam_body', [.08, 0., .12, 0., .122173048, 0.]).value)
        self.cloud_topic = self.declare_parameter('cloud_topic', '/cloud_registered_body').value
        self.input_body_frame = self.declare_parameter('input_body_frame', 'body').value
        self.odom_topic = self.declare_parameter('ego_odom_topic', '/ego/odom').value
        self.resolved_cloud_topic = self.resolve_topic_name(self.cloud_topic)
        self.resolved_odom_topic = self.resolve_topic_name(self.odom_topic)
        self.scene_context = None
        self.context_receipt = 0.
        self.scene_owned_search = self.declare_parameter('scene_owned_search', False).value
        self.search_active = False
        self.last_status_publish = 0.
        self.odoms = deque(maxlen=200)
        self.pending = None
        self.last_cloud = 0
        self.floor_stamp = 0
        self.last_candidate = 0
        # Persist candidate rejection diagnostics independently of the continuous
        # pointcloud relay, which normally updates its own status every cycle.
        self.last_verified_result_stamp_ns = 0
        self.last_candidate_error = ''
        self.candidate_rejections = 0
        self.binding_resets = 0
        self.cloud_callbacks = 0
        self.odom_callbacks = 0
        self.last_raw_cloud_stamp_ns = 0
        self.last_raw_odom_stamp_ns = 0
        self.reason = 'WAIT_SCENE_CONTEXT'
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/sc/scene_adapter/status', latched)
        self.output_cloud = self.create_publisher(PointCloud2, '/sc/scene_body_cloud', 5)
        self.output_odom = self.create_publisher(Odometry, '/sc/scene_body_odom', 5)
        self.candidates = self.create_publisher(String, '/inspection_scene/global_candidate', latched)
        self.reset = self.create_publisher(Empty, '/localization/reset', 10)
        self.subs = [
            self.create_subscription(String, '/inspection_scene/localization_context', self.on_context, latched),
            self.create_subscription(String, '/sc/verified_result', self.on_result, latched),
            self.create_subscription(Odometry, self.odom_topic, self.on_odom, qos_profile_sensor_data),
            self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, qos_profile_sensor_data),
        ]
        self.timer = self.create_timer(.02, self.tick)

    def on_context(self, message):
        try:
            context = json.loads(message.data)
            if not valid_context(context, self.manifest):
                raise ValueError('SC_CONTEXT_MAP_OR_BACKEND_MISMATCH')
            changed = self.scene_context is None or not same_binding(self.scene_context, context)
            if self.scene_owned_search:
                changed = changed or not self.context_fresh() or self.search_active != context['eligible']
            if changed:
                self.odoms.clear()
                self.pending = None
                self.floor_stamp = self.get_clock().now().nanoseconds
                self.binding_resets += 1
                self.last_cloud = self.last_candidate = 0
                self.last_verified_result_stamp_ns = 0
                self.last_candidate_error = ''
                self.candidate_rejections = 0
                if not self.scene_owned_search:
                    self.reset.publish(Empty())
            self.scene_context = context
            self.search_active = context['eligible'] if self.scene_owned_search else True
            self.context_receipt = time.monotonic()
        except (ValueError, KeyError, TypeError) as error:
            self.scene_context = None
            self.search_active = False
            self.odoms.clear(); self.pending = None
            self.reason = str(error)

    def context_fresh(self):
        return self.scene_context is not None and time.monotonic() - self.context_receipt < 1.

    def on_odom(self, message):
        self.odom_callbacks += 1
        self.last_raw_odom_stamp_ns = stamp_ns(message)
        if message.header.frame_id != 'ego_map' or message.child_frame_id != 'base_link':
            self.reason = 'NAVIGATION_ODOMETRY_FRAME_MISMATCH'
            return
        if not self.context_fresh() or (self.scene_owned_search and not self.search_active) or stamp_ns(message) <= self.floor_stamp:
            return
        try:
            transform = pose_matrix(message.pose.pose)
            if self.odoms and stamp_ns(message) <= self.odoms[-1][0]:
                return
            self.odoms.append((stamp_ns(message), transform))
        except ValueError as error:
            self.reason = str(error)

    def on_cloud(self, message):
        self.cloud_callbacks += 1
        self.last_raw_cloud_stamp_ns = stamp_ns(message)
        if self.scene_owned_search and (not self.search_active or not self.context_fresh()):
            return
        if message.header.frame_id != self.input_body_frame:
            self.reason = 'EXPECTED_DESKEWED_IMU_BODY_CLOUD'
            return
        if stamp_ns(message) > max(self.last_cloud, self.floor_stamp):
            self.pending = message

    def on_result(self, message):
        try:
            if not self.context_fresh():
                raise ValueError('WAIT_FRESH_SCENE_CONTEXT')
            verified = json.loads(message.data)
            if isinstance(verified, dict):
                stamp = verified.get('source_stamp_ns', 0)
                if type(stamp) is int and stamp > 0:
                    self.last_verified_result_stamp_ns = stamp
            candidate = scene_candidate(verified, self.scene_context, self.manifest,
                                        self.get_clock().now().nanoseconds)
            if candidate['source_stamp_ns'] <= self.last_candidate or (self.scene_owned_search and candidate['source_stamp_ns'] <= self.floor_stamp):
                return
            self.candidates.publish(String(data=json.dumps(candidate, allow_nan=False)))
            self.last_candidate = candidate['source_stamp_ns']
            self.last_candidate_error = ''
            self.reason = 'SC_SEED_DELIVERED: scene ICP and global routes still required'
        except (ValueError, KeyError, TypeError) as error:
            self.last_candidate_error = str(error)
            self.candidate_rejections += 1
            self.reason = 'SC_CANDIDATE_REJECTED: ' + self.last_candidate_error
            self.get_logger().warn(self.reason)

    def relay(self):
        if not self.context_fresh():
            self.reason = 'WAIT_FRESH_SCENE_CONTEXT'
            return
        if self.scene_owned_search and not self.search_active:
            self.reason = 'SC_RELAY_PAUSED'; return
        if self.count_publishers(self.resolved_odom_topic) != 1 or self.count_publishers(self.resolved_cloud_topic) != 1:
            self.reason = 'SC_INPUT_SOURCE_CONFLICT_OR_MISSING'
            return
        message = self.pending
        if message is None:
            return
        stamp = stamp_ns(message)
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        if not -.05 <= age <= .25:
            self.pending = None
            self.reason = 'SC_BODY_CLOUD_STALE'
            return
        times = [entry[0] for entry in self.odoms]
        index = bisect_left(times, stamp)
        if index < len(times) and times[index] == stamp:
            base = self.odoms[index][1]
        elif 0 < index < len(times) and (times[index] - times[index - 1]) <= 50000000:
            fraction = (stamp - times[index - 1]) / (times[index] - times[index - 1])
            base = interpolate_pose(self.odoms[index - 1][1], self.odoms[index][1], fraction)
        else:
            self.reason = 'WAIT_NAVIGATION_POSE_BRACKET'
            return
        transform = base @ self.mount
        output = Odometry()
        output.header.stamp = message.header.stamp
        output.header.frame_id = 'ego_map'
        output.child_frame_id = 'body'
        p = output.pose.pose.position
        p.x, p.y, p.z = map(float, transform[:3, 3])
        q = output.pose.pose.orientation
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(transform[:3, :3]).as_quat())
        self.output_odom.publish(output)
        message.header.frame_id = 'body'
        self.output_cloud.publish(message)
        self.last_cloud = stamp
        self.pending = None
        if not (self.reason.startswith('SC_SEED_DELIVERED') or
                self.reason.startswith('SC_CANDIDATE_REJECTED')):
            self.reason = 'SC_INPUTS_READY'

    def tick(self):
        try:
            self.relay()
        except ValueError as error:
            self.reason = str(error)
        if self.scene_owned_search:
            if not self.context_fresh() and self.search_active:
                self.search_active=False; self.odoms.clear(); self.pending=None
            if time.monotonic()-self.last_status_publish < .2:
                return
            self.last_status_publish=time.monotonic()
        self.status.publish(String(data=json.dumps(dict(
            reason=self.reason, context_fresh=self.context_fresh(), map_id=self.manifest['map_id'],
            last_cloud_stamp_ns=self.last_cloud, last_candidate_stamp_ns=self.last_candidate,
            last_verified_result_stamp_ns=self.last_verified_result_stamp_ns,
            last_candidate_error=self.last_candidate_error,
            candidate_rejections=self.candidate_rejections,
            binding_resets=self.binding_resets,
            cloud_callbacks=self.cloud_callbacks, odom_callbacks=self.odom_callbacks,
            last_raw_cloud_stamp_ns=self.last_raw_cloud_stamp_ns,
            last_raw_odom_stamp_ns=self.last_raw_odom_stamp_ns,
            floor_stamp_ns=self.floor_stamp,
            pending_cloud_stamp_ns=stamp_ns(self.pending) if self.pending else 0,
            search_active=self.search_active, scene_owned_search=self.scene_owned_search,
            flight_output=False, tf_output=False))))


def main():
    rclpy.init()
    node = SceneAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
