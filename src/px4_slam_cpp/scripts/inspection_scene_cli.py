#!/usr/bin/env python3
"""Wait for scene services and map-save completion; never publishes flight commands."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('command', choices=['stop-recording', 'status', 'save-map', 'save-mission', 'undo', 'clear', 'reset', 'initial-pose'])
    parser.add_argument('pose', type=float, nargs='*', help='initial-pose only: x y z yaw_degrees in inspection_map')
    parser.add_argument('--timeout', type=float, default=60.)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('inspection_scene_cli')
    status = {}

    def receive(message):
        nonlocal status
        status = json.loads(message.data)

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(String, '/inspection_scene/status', receive, qos)
    deadline = time.monotonic() + args.timeout
    try:
        if args.command == 'stop-recording':
            client = node.create_client(Trigger, '/inspection_scene/stop_recording')
            if not client.wait_for_service(timeout_sec=args.timeout):
                raise RuntimeError('No active survey recorder')
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
            if not future.done() or not future.result().success:
                raise RuntimeError('Failed to stop recorder')
            manifest = Path(future.result().message)/'recording.json'
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if manifest.is_file() and json.loads(manifest.read_text()).get('complete'):
                    print('RECORDING_SAVED', manifest.parent)
                    return
            raise RuntimeError('Recorder did not finalize; inspect recording.json before rebuilding')
        while not status and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not status:
            raise RuntimeError('No scene status; start inspection_scene.launch.py first')
        if args.command == 'status':
            print(json.dumps(status, ensure_ascii=False, indent=2))
            return
        if args.command == 'initial-pose':
            if len(args.pose) != 4 or not all(math.isfinite(x) for x in args.pose):
                raise RuntimeError('Use initial-pose x y z yaw_degrees')
            if status.get('mode') != 'inspection' or status.get('armed'):
                raise RuntimeError('Initial pose requires DISARMED inspection mode')
            publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            message = PoseWithCovarianceStamped()
            message.header.frame_id = 'inspection_map'
            message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z = args.pose[:3]
            message.pose.pose.orientation.z = math.sin(math.radians(args.pose[3]) / 2)
            message.pose.pose.orientation.w = math.cos(math.radians(args.pose[3]) / 2)
            for _ in range(5):
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)
                rclpy.spin_once(node, timeout_sec=.1)
            print('Initial pose sent; wait for ready=true on scene status')
            return
        names = {'save-map': 'save_map', 'save-mission': 'save_mission', 'undo': 'undo_waypoint',
                 'clear': 'clear_waypoints', 'reset': 'reset_localization'}
        client = node.create_client(Trigger, '/inspection_scene/' + names[args.command])
        if not client.wait_for_service(timeout_sec=max(0., deadline-time.monotonic())):
            raise RuntimeError('Scene service unavailable')
        previous = status.get('map_id')
        future = client.call_async(Trigger.Request())
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise RuntimeError('Scene service timed out')
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        print(response.message or 'OK')
        if args.command == 'save-map' and status.get('mode') == 'mapping' and 'already fixed' not in response.message:
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if status.get('reason', '').startswith(('SAVE_FAILED', 'BACKEND_SAVE_TIMEOUT')):
                    raise RuntimeError(status['reason'])
                if status.get('map_saved') and not status.get('save_busy') and status.get('map_id') != previous:
                    print('Map saved:', status['map_id'])
                    break
            else:
                raise RuntimeError('Map save completion timed out; inspect /inspection_scene/status')
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, KeyboardInterrupt) as error:
        raise SystemExit(str(error))
