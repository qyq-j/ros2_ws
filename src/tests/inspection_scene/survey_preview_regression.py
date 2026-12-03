#!/usr/bin/env python3
"""Real record launch + FAST-LIO preview from synthetic sensors, no flight owner."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

if os.environ.get('ROS_DOMAIN_ID') != '182' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
    os.execve(sys.executable, [sys.executable, str(Path(__file__).resolve())],
              dict(os.environ, ROS_DOMAIN_ID='182', ROS_LOCALHOST_ONLY='0'))

import rclpy
import rosbag2_py
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path as PathMessage
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger

root = Path(__file__).resolve().parents[2]
folder = Path(tempfile.mkdtemp(prefix='survey_preview_regression_'))
scene = folder/'room'
env = dict(os.environ, EGO_SURVEY_FIXTURE_VEHICLE_MODEL='MB-01A')
fixture = Path(subprocess.check_output(
    [sys.executable, str(Path(__file__).with_name('survey_fixture.py'))], env=env, text=True).splitlines()[-1])
rclpy.init()
node = rclpy.create_node('survey_preview_observer')
seen = {}


def observe(topic):
    def receive(message):
        count = len(message.poses) if topic == '/path' else message.width*message.height
        if count:
            seen[topic] = {'frame': message.header.frame_id, 'elements': count}
    return receive


subscriptions = [node.create_subscription(kind, topic, observe(topic), qos_profile_sensor_data)
                 for topic, kind in [('/Laser_map', PointCloud2), ('/cloud_registered', PointCloud2),
                                     ('/path', PathMessage)]]
log = (folder/'launch.log').open('w')
launch = subprocess.Popen(['ros2', 'launch', 'px4_slam_cpp', 'inspection_scene.launch.py',
    'scene_root:='+str(folder), 'scene_name:=room', 'scene_mode:=record',
    'vehicle_model:=MB-01A', 'px4_namespace:=scene_test', 'rviz:=false', 'use_rgb_camera:=false'],
    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
player = None


def spin_until(predicate, timeout):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        if launch.poll() is not None:
            raise RuntimeError('Record launch stopped: '+str(folder/'launch.log'))
        rclpy.spin_once(node, timeout_sec=.1)
    raise RuntimeError('Preview timeout: '+str(folder/'launch.log')+'; observed '+str(seen))


try:
    stop = node.create_client(Trigger, '/inspection_scene/stop_recording')
    spin_until(lambda: stop.service_is_ready() and node.count_publishers('/Laser_map') == 1, 25)
    player = subprocess.Popen(['ros2', 'bag', 'play', str(fixture/'recordings/fixture/bag'),
        '--rate', '.5', '--clock', '100', '--delay', '3', '--disable-keyboard-controls',
        '--wait-for-all-acked', '3000'], env=env, stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    spin_until(lambda: player.poll() is not None, 40)
    assert player.returncode == 0, folder
    spin_until(lambda: all(t in seen for t in ('/Laser_map', '/cloud_registered', '/path')), 5)
    assert all(item['frame'] == 'camera_init' for item in seen.values()), seen
    for topic, _ in node.get_topic_names_and_types():
        assert '/fmu/in/' not in topic or node.count_publishers(topic) == 0, topic
    future = stop.call_async(Trigger.Request())
    spin_until(future.done, 10)
    assert future.result().success
    assert launch.wait(timeout=15) == 0, folder
finally:
    for process in (player, launch):
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
    log.close()
    node.destroy_node()
    rclpy.shutdown()

recording = Path(json.loads((scene/'latest_recording.json').read_text())['directory'])
manifest = json.loads((recording/'recording.json').read_text())
assert manifest['complete'] and manifest['topics']['/rplidar_ros/out']['count'] > 80, folder
assert manifest['topics']['/sim/imu']['count'] > 800, folder
assert not (scene/'scene.json').exists(), 'Preview must not finalize the offline map'
assert not list((scene/'preview').glob('*/live_map.pcd')), 'Preview must not save a final PCD'


def first_cloud(directory):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/rplidar_ros/out':
            message = deserialize_message(data, PointCloud2)
            return message.header.frame_id, message.point_step, hashlib.sha256(message.data).hexdigest()
    raise AssertionError('Raw cloud missing')


assert first_cloud(recording/'bag') == first_cloud(fixture/'recordings/fixture/bag')
print('PASS accumulated map, current registered scan and trajectory during raw recording:', seen)
print('PASS raw cloud payload retained, recorder finalized, preview did not create a scene or flight commands')
print('Evidence:', folder)
