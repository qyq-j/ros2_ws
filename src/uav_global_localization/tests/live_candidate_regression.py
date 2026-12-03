#!/usr/bin/env python3
"""Isolated real-BTC transport fixture; reference-derived data is not an accuracy test."""
import argparse
import array
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster


def rotation_matrix(q):
    x, y, z, w = q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def quaternion_product(a, b):
    return np.r_[a[3]*b[:3]+b[3]*a[:3]+np.cross(a[:3], b[:3]), a[3]*b[3]-np.dot(a[:3], b[:3])]


def read_xyz(path):
    with path.open('rb') as stream:
        header = {}
        while True:
            line = stream.readline().decode().strip().split()
            if not line or line[0].startswith('#'):
                continue
            header[line[0]] = line[1:]
            if line[0] == 'DATA':
                break
        assert header['DATA'] == ['binary']
        assert header['FIELDS'] == ['x', 'y', 'z']
        return np.frombuffer(stream.read(), dtype='<f4').reshape(-1, 3).copy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, required=True)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=360.)
    parser.add_argument('--worker-cpus', help='Optional taskset list for the matcher only; keep the input loop responsive')
    parser.add_argument('--input-debug', action='store_true', help='Print matcher input counters during fixture diagnosis')
    args = parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID') == '223' and os.environ.get('ROS_LOCALHOST_ONLY') in ('0', '1')
    manifest = json.loads((args.map_dir/'manifest.json').read_text())
    frames = []
    for row in (args.map_dir/'poses.txt').read_text().splitlines()[:6]:
        fields = row.split();values = np.array(list(map(float, fields[1:])))
        pose = np.eye(4);pose[:3, 3] = values[:3]
        pose[:3, :3] = rotation_matrix(np.r_[values[4:], values[3]])
        frames.append((args.map_dir/'patches'/fields[0], pose))
    sensor_in_map = frames[0][1]
    points = []
    for filename, pose in frames:
        relative = np.linalg.inv(sensor_in_map)@pose
        xyz = read_xyz(filename)
        points.append(xyz@relative[:3, :3].T+relative[:3, 3])
    points = np.vstack(points)
    expected = np.eye(4);expected[:3, :3] = rotation_matrix(np.array([0., 0., np.sin(.2), np.cos(.2)]))
    expected[:3, 3] = [3., -2., .1]
    sensor_in_ego = np.linalg.inv(expected)@sensor_in_map
    directory = Path(tempfile.mkdtemp(prefix='ego_btc_live_'))
    with (directory/'btc.log').open('w') as log:
        binary = args.binary.resolve()
        config = Path(__file__).parents[1]/'config/btc_sim.yaml'
        command = [str(binary), '--ros-args', '-p', 'map_dir:='+str(args.map_dir.resolve()),
            '-p', 'btc_config:='+str(config.resolve()), '-p', 'query_frames:=1',
            '-p', 'query_max_range_m:=64.0']
        if args.worker_cpus:
            command = ['taskset', '-c', args.worker_cpus, *command]
        if args.input_debug:
            command += ['-p', 'debug:=true']
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        rclpy.init();node = Node('btc_transport_fixture')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        context_pub = node.create_publisher(String, '/inspection_scene/localization_context', latched)
        # This fixture sends an aggregate of six reference scans, substantially
        # larger than one physical scan. Keep only the newest sample in DDS.
        fresh_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        cloud_pub = node.create_publisher(PointCloud2, '/rplidar_ros/out', fresh_qos)
        received = [];provider_states = []
        subscription = node.create_subscription(String, '/inspection_scene/global_candidate', lambda m: received.append(json.loads(m.data)), 10)
        readiness = node.create_subscription(String, '/global_localization/status', lambda m: provider_states.append(m.data), latched)
        broadcaster = StaticTransformBroadcaster(node)
        transform = TransformStamped();transform.header.frame_id = 'ego_map';transform.child_frame_id = 'btc_fixture_sensor'
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, sensor_in_ego[:3, 3])
        first = list(map(float, (args.map_dir/'poses.txt').read_text().splitlines()[0].split()[1:]))
        q = quaternion_product(np.array([0., 0., -np.sin(.2), np.cos(.2)]), np.array([*first[4:], first[3]]))
        q /= np.linalg.norm(q)
        transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w = map(float, q)
        broadcaster.sendTransform(transform)
        context = {'schema': 1, 'session': 'transport_fixture', 'epoch': 42, 'eligible': True,
            'map_id': manifest['map_id'], 'map_digest': manifest['map_digest'], 'map_frame': 'inspection_map', 'local_frame': 'ego_map'}
        data = np.zeros((len(points), 4), dtype='<f4');data[:, :3] = points
        cloud = PointCloud2();cloud.header.frame_id = 'btc_fixture_sensor'
        cloud.height = 1;cloud.width = len(data);cloud.is_dense = True;cloud.point_step = 16;cloud.row_step = 16*len(data)
        cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1) for i, name in enumerate(['x', 'y', 'z', 'intensity'])]
        # Native byte array avoids Python's per-element validation of a large
        # bytes payload on every send, which can create artificial input gaps.
        cloud.data = array.array('B', data.tobytes())
        started = time.monotonic();next_send = 0.
        try:
            while not received and time.monotonic()-started < args.timeout:
                assert child.poll() is None, (directory/'btc.log').read_text()[-3000:]
                if time.monotonic() >= next_send:
                    message = String();message.data = json.dumps(context);context_pub.publish(message)
                    # Keep static acquisition geometry discoverable while the
                    # child constructs its database. Use the real sensor's
                    # aggregate cadence bounded instead of flooding DDS.
                    broadcaster.sendTransform(transform)
                    if provider_states:
                        cloud.header.stamp = node.get_clock().now().to_msg()
                        cloud_pub.publish(cloud)
                    next_send = time.monotonic()+.25
                rclpy.spin_once(node, timeout_sec=.02)
            assert received, 'No confirmed candidate; states: '+str(provider_states[-3:])+'; log: '+str(directory/'btc.log')
            candidate = received[-1];actual = np.array(candidate['scene_from_ego'])
            translation_error = np.linalg.norm(actual[:3, 3]-expected[:3, 3])
            # ICP's float products may be slightly non-orthonormal; project
            # before measuring angle so trace rounding cannot hide a small error.
            u, _, vt = np.linalg.svd(expected[:3, :3].T@actual[:3, :3])
            error_rotation = u@vt
            angle_error = np.arccos(np.clip((np.trace(error_rotation)-1)/2, -1., 1.))
            assert candidate['epoch'] == 42 and candidate['session'] == 'transport_fixture'
            assert candidate['map_id'] == manifest['map_id'] and candidate['map_digest'] == manifest['map_digest']
            assert candidate['confirmations'] >= 3 and candidate['overlap'] >= .65 and not candidate['ambiguous']
            assert translation_error < .2 and angle_error < .02, (translation_error, angle_error)
            result = {'translation_error_m': float(translation_error), 'angle_error_rad': float(angle_error),
                'elapsed_s': time.monotonic()-started, 'candidate': candidate, 'log': str(directory/'btc.log'),
                'scope': 'reference-derived transport fixture, not independent localization accuracy'}
            (directory/'result.json').write_text(json.dumps(result, indent=2)+'\n')
            print('PASS real BTC three-window candidate transport, acquisition TF and map/session/epoch binding', json.dumps({k: result[k] for k in ['translation_error_m', 'angle_error_rad', 'elapsed_s', 'log']}), flush=True)
        finally:
            try:
                if rclpy.ok():
                    context['eligible'] = False;message = String();message.data = json.dumps(context);context_pub.publish(message)
                    node.destroy_subscription(subscription);node.destroy_node();rclpy.shutdown()
            finally:
                if child.poll() is None:
                    child.send_signal(signal.SIGINT)
                    try:
                        child.wait(timeout=65)
                    except subprocess.TimeoutExpired:
                        child.terminate();child.wait(timeout=10)


if __name__ == '__main__':
    main()
