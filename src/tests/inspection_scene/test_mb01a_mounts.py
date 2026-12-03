#!/usr/bin/env python3
"""Compare production launch parameters and camera/LiDAR transforms to MB-01A SDF."""
import argparse
import importlib.util
import math
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from px4_slam_cpp_launch import AXES, model_mount, recorded_mount

parser=argparse.ArgumentParser()
parser.add_argument('--models',type=Path,required=True)
args=parser.parse_args()
root=Path(__file__).resolve().parents[2]

def load(name):
    spec=importlib.util.spec_from_file_location(name,root/'px4_slam_cpp/launch'/name)
    m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m

def context(module,values):
    c=LaunchContext();c.launch_configurations.update(values)
    for action in module.generate_launch_description().entities:
        if isinstance(action,DeclareLaunchArgument) and action.name not in c.launch_configurations:
            c.launch_configurations[action.name]=perform_substitutions(c,action.default_value)
    return c

def forwarded(action,c):
    return {k:perform_substitutions(c,normalize_to_list_of_substitutions(v)) for k,v in action.launch_arguments}

def captures(module,values,runtime=False):
    saved=module.Node;nodes=[]
    def capture(*a,**kw):nodes.append(kw);return saved(*a,**kw)
    module.Node=capture;c=context(module,values)
    if runtime:module._start_fastlio(c)
    result={}
    for n in nodes:
        params=[]
        for value in evaluate_parameters(c,normalize_parameters(n.get('parameters',[]))):
            if isinstance(value,(str,Path)):
                document=yaml.safe_load(Path(value).read_text())
                value=document.get(n.get('name'),document.get('/**',{})).get('ros__parameters',{})
            params.append(value)
        result[n.get('name')]=params
    return c,result

vehicle=args.models/'MB-01A'
assembly=ET.parse(vehicle/'MB-01A.sdf').getroot().find('model')
template=ET.parse(vehicle/'MB-01A.sdf.jinja').getroot().find('model')
lidar=next(i for i in assembly.findall('include') if i.findtext('uri')=='model://mid360s')
mount=list(map(float,lidar.findtext('pose').split()))
assert mount==model_mount('MB-01A')['base_to_fastlio_body']
assert math.isclose(mount[4],math.radians(7),abs_tol=1e-9)
for uri in ('model://mid360s','model://mono_rgb_camera'):
    assert next(i for i in assembly.findall('include') if i.findtext('uri')==uri).findtext('pose')==next(i for i in template.findall('include') if i.findtext('uri')==uri).findtext('pose')
sensor=ET.parse(args.models/'mid360s/model.sdf').getroot().find('model/link')
for name in ('laser','imu_sensor'):
    assert list(map(float,sensor.find(f"sensor[@name='{name}']/pose").text.split()))==[0]*6
print('PASS actual MB-01A assembly/template and co-located LiDAR/IMU match the model profile')

outer=load('bringup_ego_fastlio_hybrid_corridor.launch.py');c=context(outer,{'vehicle_model':'MB-01A'})
include=next(a for a in outer.generate_launch_description().entities if isinstance(a,IncludeLaunchDescription))
base=load('bringup_ego_fastlio.launch.py');bc=context(base,forwarded(include,c))
includes=[a for a in base.generate_launch_description().entities if isinstance(a,IncludeLaunchDescription)]
for include in includes:
    values=forwarded(include,bc)
    if 'sensor_clock_imu_topic' in values:
        tc,tf=captures(load('CPP_dynamic_tf.launch.py'),values)
        parameters=tf['radar_tf_publisher'][0]
        assert list(parameters['lidar_xyz'])+list(parameters['lidar_rpy'])==mount
        camera=tf['camera_extrinsics'][0]
        cp=next(i for i in assembly.findall('include') if i.findtext('uri')=='model://mono_rgb_camera')
        assert camera['mount_xyz']+camera['mount_rpy']==list(map(float,cp.findtext('pose').split()))
        physical=ET.parse(args.models/'mono_rgb_camera/model.sdf').getroot().find('model/link/sensor')
        assert camera['lens_xyz']==list(map(float,physical.findtext('pose').split()))[:3]
    elif 'fastlio_start' in values:
        _,nodes=captures(load('fastlio_runtime.launch.py'),values,True)
        front=nodes['laser_mapping'][-1];back=nodes['fastlio_global_mapper'][0]
        assert list(front['mapping.reference_body_translation'])+list(front['mapping.reference_body_rpy'])==mount
        assert list(back['reference_body_translation'])==mount[:3]
    elif 'ego_planning_horizon' in values:
        _,nodes=captures(load('navigation_ego_fastlio.launch.py'),values)
        aligner=nodes['fastlio_frame_aligner'][0]
        assert [aligner['base_to_fastlio_body_'+a] for a in AXES]==mount
print('PASS production hybrid launch forwards the same physical mount to TF/frontend/backend/frame aligner/camera')

swarm=load('bringup_ego_swarm.launch.py');sc=context(swarm,{'vehicle_model':'MB-01A'})
include=next(a for a in swarm.generate_launch_description().entities if isinstance(a,IncludeLaunchDescription))
_,nodes=captures(load('CPP_dynamic_tf.launch.py'),forwarded(include,sc))
assert list(nodes['radar_tf_publisher'][0]['lidar_xyz'])==mount[:3]
assert list(nodes['radar_tf_publisher'][0]['lidar_rpy'])==mount[3:]
assert nodes['radar_tf_publisher'][0]['publish_radar_mounts'] is False
assert nodes['sensor_time_fixer'][0]['use_radar_sensors'] is False
assert nodes['camera_extrinsics'][0]['mount_xyz']==[.08,0.,.02]
old={'/**':{'ros__parameters':{'mapping':{'reference_body_translation':[0.,0.,.08]}}}}
assert recorded_mount({},old)==[0.,0.,.08,0.,0.,0.]
assert recorded_mount({'base_to_fastlio_body':mount},old)==mount
print('PASS EGO-Swarm TF selects MB-01A; archived old surveys retain their historical mounting')
