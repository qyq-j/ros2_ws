#!/usr/bin/env python3
"""Physical sensor acquisition never fabricates or waives PX4 references."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import sys
import tempfile
import unittest

import yaml
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg,CustomPoint

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'px4_slam_cpp/scripts'))
from inspection_survey import recording_calibration,validate_manifest,serialized_cloud_info
from survey_input_audit import inspect_bag
from livox_imu_si import to_si


class SensorOnly(unittest.TestCase):
    def fixture(self,directory,rollback=False):
        (directory/'bag').mkdir()
        args=argparse.Namespace(sensor_only=True,vehicle_model='MB-01A',params_file=ROOT/'px4_slam_cpp/config/fastlio_mid360s_hardware.yaml',
            lidar_topic='/livox/lidar',imu_topic='/livox/imu',reference_pose_assist=True)
        params,kind,mount=recording_calibration(args)
        (directory/'fastlio.yaml').write_text(yaml.safe_dump(params))
        manifest=dict(schema=1,complete=True,acquisition_mode='sensor_only',reference_pose_assist=False,
            lidar_topic=args.lidar_topic,imu_topic=args.imu_topic,lidar_type=kind,base_to_fastlio_body=mount,
            topics={args.lidar_topic:dict(type=kind,count=30,nonempty=30),args.imu_topic:dict(type='sensor_msgs/msg/Imu',count=30)})
        (directory/'recording.json').write_text(json.dumps(manifest))
        (directory/'bag/metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information':{'relative_file_paths':['bag_0.db3']}}))
        with sqlite3.connect(directory/'bag/bag_0.db3') as db:
            db.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT,serialization_format TEXT);'
                'CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);')
            db.execute('INSERT INTO topics VALUES(1,?,?,?)',(args.lidar_topic,kind,'cdr'))
            db.execute('INSERT INTO topics VALUES(2,?,?,?)',(args.imu_topic,'sensor_msgs/msg/Imu','cdr'))
            for i in range(30):
                ns=1000000000000+i*100000000
                for tid,message in ((1,CustomMsg()),(2,Imu())):
                    stamp=ns-500000000 if rollback and tid==2 and i==20 else ns
                    message.header.stamp.sec,message.header.stamp.nanosec=divmod(stamp,1000000000)
                    db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',(tid,ns,serialize_message(message)))
        return manifest

    def test_real_sensor_mode_needs_no_aircraft_telemetry_and_preserves_inputs(self):
        with tempfile.TemporaryDirectory() as folder:
            directory=Path(folder);manifest=self.fixture(directory)
            path=directory/'bag/bag_0.db3';before=hashlib.sha256(path.read_bytes()).digest()
            self.assertEqual(validate_manifest(directory),manifest)
            result=inspect_bag(directory,manifest)
            self.assertTrue(result['accepted']);self.assertEqual(result['reference_events'],[])
            self.assertEqual(before,hashlib.sha256(path.read_bytes()).digest())
            self.assertEqual(manifest['base_to_fastlio_body'],[0.]*6)

    def test_aircraft_bag_cannot_be_relabelled_sensor_only(self):
        with tempfile.TemporaryDirectory() as folder:
            directory=Path(folder);manifest=self.fixture(directory)
            with sqlite3.connect(directory/'bag/bag_0.db3') as db:
                db.execute("INSERT INTO topics VALUES(3,'/odom/reference_state','std_msgs/msg/UInt64MultiArray','cdr')")
            with self.assertRaisesRegex(RuntimeError,'aircraft reference telemetry'):
                inspect_bag(directory,manifest)

    def test_clock_breaks_are_still_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            directory=Path(folder);manifest=self.fixture(directory,rollback=True)
            self.assertFalse(inspect_bag(directory,manifest)['accepted'])

    def test_reference_assistance_cannot_be_enabled_in_sensor_mode(self):
        with tempfile.TemporaryDirectory() as folder:
            directory=Path(folder);manifest=self.fixture(directory)
            params=yaml.safe_load((directory/'fastlio.yaml').read_text())
            params['/**']['ros__parameters']['mapping']['reference_odometry_topic']='/ego/odom'
            (directory/'fastlio.yaml').write_text(yaml.safe_dump(params))
            with self.assertRaisesRegex(RuntimeError,'external reference'):
                inspect_bag(directory,manifest)

    def test_imu_si_preserves_raw_stamp_gyro_and_unknown_attitude(self):
        raw=Imu();raw.header.stamp.sec=123;raw.header.frame_id='livox_frame'
        raw.linear_acceleration.z=1.;raw.angular_velocity.x=.12
        raw.linear_acceleration_covariance[8]=.01
        converted=to_si(raw)
        self.assertAlmostEqual(converted.linear_acceleration.z,9.80665)
        self.assertEqual(converted.header.stamp,raw.header.stamp)
        self.assertEqual(converted.angular_velocity.x,.12)
        self.assertEqual(converted.orientation_covariance[0],-1.)
        self.assertAlmostEqual(converted.linear_acceleration_covariance[8],.01*9.80665**2)
        self.assertEqual(raw.linear_acceleration.z,1.)
        raw.angular_velocity.z=float('nan')
        with self.assertRaises(ValueError):to_si(raw)

    def test_serialized_cloud_capture_reads_actual_cdr_without_point_decode(self):
        for frame in ('a','mid360s_lidar','mid360s::mid360s'):
            for size in (0,1,320):
                message=CustomMsg();message.header.frame_id=frame;message.point_num=size
                message.points=[CustomPoint(x=1.) for _ in range(size)]
                data=serialize_message(message)
                self.assertEqual(serialized_cloud_info(data,'livox_ros_driver2/msg/CustomMsg'),(size,frame))
                message.point_num+=1
                with self.assertRaises(ValueError):
                    serialized_cloud_info(serialize_message(message),'livox_ros_driver2/msg/CustomMsg')

    def test_imu_gaps_cannot_pass_physical_sensor_audit(self):
        with tempfile.TemporaryDirectory() as folder:
            directory=Path(folder);manifest=self.fixture(directory)
            with sqlite3.connect(directory/'bag/bag_0.db3') as db:
                db.execute('DELETE FROM messages WHERE topic_id=2 AND timestamp BETWEEN ? AND ?',
                           (1001000000000,1001300000000))
            result=inspect_bag(directory,manifest)
            self.assertFalse(result['accepted'])
            self.assertTrue(any(issue.startswith('IMU_GAP') for issue in result['issues']))


if __name__=='__main__':unittest.main()
