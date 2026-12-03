#!/usr/bin/env python3
"""Sensor-format migration contracts, including remaps and original archives."""
import argparse
import importlib.util
import struct
import sys
import unittest
from pathlib import Path

import numpy as np
import yaml
from sensor_msgs.msg import PointCloud2, PointField
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import perform_substitutions
from launch_ros.utilities import evaluate_parameters, normalize_parameters
from px4_slam_cpp_launch import sensor_profile, recorded_mount, LIVOX_TYPE, POINTCLOUD2_TYPE

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'px4_slam_cpp/scripts'))
sys.path.insert(0,str(ROOT/'uav_global_localization/tools'))
from inspection_survey import recording_calibration
from survey_views import points


class SensorMigration(unittest.TestCase):
    def test_runtime_stages_history_and_backend_without_rewriting_yaml(self):
        path=ROOT/'px4_slam_cpp/launch/fastlio_runtime.launch.py'
        spec=importlib.util.spec_from_file_location('startup_runtime',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        captured=[];original=module.Node
        def capture(*args,**kwargs):
            captured.append(kwargs);return original(*args,**kwargs)
        module.Node=capture
        description=module.generate_launch_description();context=LaunchContext()
        context.launch_configurations.update(vehicle_model='MB-01A',fastlio_start='true',
            fastlio_global_backend='true',fastlio_startup_stable_s='2.5',fastlio_startup_min_frames='30')
        for action in description.entities:
            if isinstance(action,DeclareLaunchArgument) and action.name not in context.launch_configurations:
                context.launch_configurations[action.name]=perform_substitutions(context,action.default_value)
        config=Path(context.launch_configurations['fastlio_params_file']);before=config.read_bytes()
        module._start_fastlio(context)
        frontend=next(node for node in captured if node['executable']=='fastlio_mapping')
        backend=next(node for node in captured if node['executable']=='fastlio_global_mapper')
        self.assertEqual(frontend['parameters'][-1]['mapping.startup_stable_s'],2.5)
        self.assertEqual(frontend['parameters'][-1]['mapping.startup_min_frames'],30)
        self.assertIs(backend['parameters'][0]['wait_for_mapping_startup'],True)
        self.assertEqual(before,config.read_bytes())

    def test_filtered_raw_topic_keeps_livox_wire_type_and_mount(self):
        args=argparse.Namespace(vehicle_model='MB-01A', params_file=None,
                                lidar_topic='/livox/lidar_rotor_filtered', imu_topic='/test/imu')
        params, kind, mount=recording_calibration(args)
        self.assertEqual(kind,LIVOX_TYPE)
        self.assertEqual(mount,[.08,0.,.12,0.,.122173048,0.])
        node=params['/**']['ros__parameters']
        self.assertEqual(node['common']['lid_topic'],args.lidar_topic)
        self.assertEqual(node['common']['imu_topic'],args.imu_topic)
        self.assertEqual(node['preprocess']['lidar_type'],1)

    def test_wire_type_comes_from_yaml_not_topic_spelling(self):
        source=Path(sensor_profile('iris_mr20_2mmw')['params_file'])
        before=source.read_bytes()
        args=argparse.Namespace(vehicle_model='MB-01A', params_file=source,
                                lidar_topic='/livox/lidar', imu_topic='/imu')
        params,kind,mount=recording_calibration(args)
        self.assertEqual(kind,POINTCLOUD2_TYPE)
        self.assertEqual(params['/**']['ros__parameters']['preprocess']['lidar_type'],5)
        self.assertEqual(before,source.read_bytes())
        self.assertEqual(mount[2],.12)

    def test_legacy_mount_and_model_defaults_remain_readable(self):
        legacy=sensor_profile('iris_mr20_2mmw')
        self.assertEqual(legacy['lidar_topic'],'/rplidar_ros/out')
        old=yaml.safe_load(Path(legacy['params_file']).read_text())
        self.assertEqual(recorded_mount({'base_to_fastlio_body':[0.,0.,.08,0.,0.,0.]},old),[0.,0.,.08,0.,0.,0.])

    def test_reference_export_accepts_original_livox_and_pointcloud2(self):
        message=CustomMsg();message.header.frame_id='mid360s';message.header.stamp.sec=100
        message.timebase=100000000000
        message.points=[CustomPoint(x=1.,y=float(i%5),z=0.,offset_time=i*1000,
                                    reflectivity=10,tag=0x10,line=i%4) for i in range(320)]
        message.point_num=len(message.points)
        message.points[3].x=float('nan');message.points[7].x=40.
        def raw_state():
            return (message.timebase,message.point_num,message.header.frame_id,
                    message.header.stamp.sec,message.header.stamp.nanosec,
                    [(p.offset_time,p.tag,p.line,struct.pack('<fff',p.x,p.y,p.z)) for p in message.points])
        before=raw_state()
        custom=points(message)
        self.assertEqual(len(custom),318)
        self.assertEqual(before,raw_state())
        raw=np.array([[p.x,p.y,p.z] for p in message.points],dtype='<f4')
        cloud=PointCloud2(height=1,width=320,point_step=12,row_step=3840,
            fields=[PointField(name=k,offset=i*4,datatype=7,count=1) for i,k in enumerate(('x','y','z'))],data=raw.tobytes())
        np.testing.assert_array_equal(points(cloud),custom)
        message.point_num-=1
        with self.assertRaises(ValueError):points(message)

    def test_actual_tf_launch_owns_one_remapped_converter_only_for_mb01a(self):
        for model in ('MB-01A','iris_mr20_2mmw'):
            path=ROOT/'px4_slam_cpp/launch/CPP_dynamic_tf.launch.py'
            spec=importlib.util.spec_from_file_location('migration_tf',path)
            module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
            captured=[];original=module.Node
            def capture(*a,**kw):
                captured.append(kw);return original(*a,**kw)
            module.Node=capture;description=module.generate_launch_description()
            context=LaunchContext();context.launch_configurations.update(
                vehicle_model=model,fastlio_lidar_topic='/filtered/raw',perception_lidar_topic='/perception/xyz')
            for action in description.entities:
                if isinstance(action,DeclareLaunchArgument) and action.name not in context.launch_configurations:
                    context.launch_configurations[action.name]=perform_substitutions(context,action.default_value)
            bridge=[n for n in captured if n['executable']=='mid360s_cloud_bridge']
            self.assertEqual(len(bridge),1)
            self.assertEqual(bridge[0]['condition'].evaluate(context),model=='MB-01A')
            values=evaluate_parameters(context,normalize_parameters(bridge[0]['parameters']))[0]
            self.assertEqual(values['input_topic'],'/filtered/raw')
            self.assertEqual(values['output_topic'],'/perception/xyz')
            fixer=next(n for n in captured if n['executable']=='sensor_time_fixer')
            self.assertEqual(fixer['condition'].evaluate(context),model!='MB-01A')


if __name__=='__main__':unittest.main()
