#!/usr/bin/env python3
"""Cross-check the actual Gazebo assembly against the installed ROS calibration.

Run with --models /path/to/sitl_gazebo-classic/models; no simulator or flight nodes.
"""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--models', type=Path, required=True)
args = parser.parse_args()
root = Path(__file__).resolve().parents[2]
params = yaml.safe_load((root/'px4_slam_cpp/config/rgb_camera.yaml').read_text())['camera_extrinsics']['ros__parameters']
vehicle = args.models/'iris_mr20_2mmw'
generated = ET.parse(vehicle/'iris_mr20_2mmw.sdf').getroot().find('model')
template = ET.parse(vehicle/'iris_mr20_2mmw.sdf.jinja').getroot().find('model')
camera = ET.parse(args.models/'mono_rgb_camera/model.sdf').getroot().find('model')
assert camera.findtext('static') == 'false', 'Static child would anchor the flying vehicle'
assert float(camera.findtext('link/inertial/mass')) > 0
for assembly in (generated, template):
    include = next(i for i in assembly.findall('include') if i.findtext('uri') == 'model://mono_rgb_camera')
    assert include.findtext('name') == 'mono_rgb_camera'
    pose = [float(v) for v in include.findtext('pose').split()]
    assert pose == params['mount_xyz'] + params['mount_rpy']
    joint = assembly.find("joint[@name='mono_rgb_camera_joint']")
    assert joint.get('type') == 'fixed'
    assert joint.findtext('parent') == params['parent_frame']
    assert joint.findtext('child') == 'mono_rgb_camera::camera_link'
    lidar = next(i for i in assembly.findall('include') if i.findtext('uri') == 'model://mid360s')
    assert lidar.findtext('pose').split() == ['0.00','0','0.08','0','0','0']
sensor = camera.find("link[@name='camera_link']/sensor")
assert [float(v) for v in sensor.findtext('pose').split()][:3] == params['lens_xyz']
assert [float(v) for v in sensor.findtext('pose').split()][3:] == [0, 0, 0]
assert int(sensor.findtext('camera/image/width')) == params['expected_width']
assert int(sensor.findtext('camera/image/height')) == params['expected_height']
assert math.isclose(float(sensor.findtext('camera/horizontal_fov')), params['expected_horizontal_fov'])
plugin = sensor.find("plugin[@filename='libgazebo_ros_camera.so']")
assert plugin.findtext('frame_name') == params['optical_frame']
assert plugin.findtext('ros/namespace')+'/'+plugin.findtext('camera_name')+'/camera_info' == params['camera_info_topic']
assert params['optical_rpy'] == [-math.pi/2, 0, -math.pi/2]
print('PASS Gazebo source/generated assembly, dynamic payload, optical origin, intrinsics and ROS topic/frame agreement')
