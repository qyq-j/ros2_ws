#!/usr/bin/env python3
"""Read-only SQLite preflight regression with actual serialized ROS telemetry."""
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys
import tempfile
import unittest
import yaml

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root/'px4_slam_cpp/scripts'))
from survey_input_audit import inspect_bag, header_stamp, yaw
from survey_replay_calibration import prepare_replay, prepare_mount, correct_heading
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt64MultiArray, MultiArrayLayout, MultiArrayDimension
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped


class InputAudit(unittest.TestCase):
    def fixture(self, case='heading', split=False, local_origin=False, local_to_global=False):
        directory = Path(self.folder.name)/case
        (directory/'bag').mkdir(parents=True)
        types = {'/lidar': 'sensor_msgs/msg/PointCloud2', '/imu': 'sensor_msgs/msg/Imu',
                 '/ego/odom': 'nav_msgs/msg/Odometry', '/odom/reference_state': 'std_msgs/msg/UInt64MultiArray',
                 '/test/fmu/out/vehicle_local_position_v1': 'px4_msgs/msg/VehicleLocalPosition',
                 '/test/fmu/out/vehicle_status_v1': 'px4_msgs/msg/VehicleStatus'}
        names = list(types)
        files = ['bag_9.db3', 'bag_10.db3'] if split else ['bag_0.db3']
        connections = []
        for filename in files:
            c = sqlite3.connect(directory/'bag'/filename)
            c.executescript('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT,serialization_format TEXT);'
                            'CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);')
            for i, (name, kind) in enumerate(types.items(), 1):
                c.execute('INSERT INTO topics VALUES(?,?,?,?)', (i, name, kind, 'cdr'))
            connections.append(c)
        origin = 1000*10**9
        manifest = dict(schema=1, complete=True, lidar_topic='/lidar', imu_topic='/imu', px4_namespace='test',
                        clock_resets=int(case in ('clock', 'reorder')), reference_resets=1)
        for i in range(151 if case == 'multiple' else 101):
            t = origin+i*10**7
            reset = i >= 50
            messages = {}
            cloud, imu = PointCloud2(), Imu()
            for msg in (cloud, imu):
                msg.header.stamp.sec = t//10**9
                msg.header.stamp.nanosec = t % 10**9
                msg.header.frame_id = 'mid360s'
            if case in ('clock', 'reorder') and i == 75:
                imu.header.stamp.nanosec -= 500000000 if case == 'clock' else 20000000
            messages['/lidar'], messages['/imu'] = cloud, imu
            pose = Odometry();pose.header.stamp = cloud.header.stamp;pose.header.frame_id = 'ego_map';pose.child_frame_id = 'base_link'
            pose.pose.pose.position.x = i*.001+(2. if reset and case == 'position' else 0)
            pose.pose.pose.position.z = 2.+(1. if reset and case == 'height' else 0)
            pose.twist.twist.linear.x = .1
            rotation = .2 if reset else 0.
            if case == 'multiple' and i >= 100:
                rotation -= .07
            pose.pose.pose.orientation.w = math.cos(rotation*.5);pose.pose.pose.orientation.z = math.sin(rotation*.5)
            messages['/ego/odom'] = pose
            metadata = UInt64MultiArray(layout=MultiArrayLayout(dim=[MultiArrayDimension(label='px4_reference_v1', size=4, stride=4)]),
                                        data=[t, (0 if reset else 255) if case == 'wrap' else (5 if reset else 4), t//1000, t//1000])
            if case == 'malformed':
                metadata.layout.dim = []
            messages['/odom/reference_state'] = metadata
            local = VehicleLocalPosition();local.xy_global = local.z_global = True;local.ref_timestamp = 1
            local.ref_lat = 47.+(.001 if reset and case == 'origin' else 0);local.ref_lon = 8.;local.ref_alt = 500.
            if local_origin and not (local_to_global and reset):
                local.xy_global = local.z_global = False
                local.ref_timestamp = 0
                local.ref_lat = local.ref_lon = local.ref_alt = float('nan')
            local.xy_reset_counter = 2 if reset and case == 'position' else 1
            local.z_reset_counter = 2 if reset and case == 'height' else 1
            local.heading_reset_counter = (0 if reset else 255) if case == 'wrap' else (11 if reset and case != 'unknown' else 10)
            local.delta_heading = -.2 if reset else 0.
            messages['/test/fmu/out/vehicle_local_position_v1'] = local
            status = VehicleStatus();status.arming_state = 2
            messages['/test/fmu/out/vehicle_status_v1'] = status
            if case == 'multiple' and i >= 100:
                metadata.data[1] = 6
                local.heading_reset_counter = 12
                local.delta_heading = .07
            connection = connections[1 if split and i >= 50 else 0]
            for topic, msg in messages.items():
                connection.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                                   (names.index(topic)+1, t, serialize_message(msg)))
            if case == 'stale' and i == 51:
                metadata.data = [t-40000000, 4, (t-40000000)//1000, (t-40000000)//1000]
                connection.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                                   (names.index('/odom/reference_state')+1, t-40000000, serialize_message(metadata)))
        for c in connections:
            c.commit();c.close()
        (directory/'bag/metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {'relative_file_paths': files}}))
        return directory, manifest

    def setUp(self):
        self.folder = tempfile.TemporaryDirectory(prefix='survey_audit_')

    def tearDown(self):
        self.folder.cleanup()

    def test_heading_reset_preserves_position_and_original_data(self):
        directory, manifest = self.fixture()
        path = directory/'bag/bag_0.db3'
        before = hashlib.sha256(path.read_bytes()).digest()
        result = inspect_bag(directory, manifest)
        self.assertTrue(result['accepted'], result)
        self.assertEqual(result['reference_events'][0]['classification'], 'HEADING_ONLY_CONTINUOUS')
        self.assertLess(result['reference_events'][0]['position_residual_m'], .001)
        self.assertEqual(before, hashlib.sha256(path.read_bytes()).digest())
        self.assertEqual(len(list((directory/'bag').iterdir())), 2)  # database + metadata only

    def test_frame_breaks_are_not_waived_by_heading_counter(self):
        for case in ('position', 'height', 'origin', 'unknown'):
            with self.subTest(case=case):
                result = inspect_bag(*self.fixture(case))
                self.assertFalse(result['accepted'], result)
                self.assertTrue(result['issues'][0].startswith('UNSAFE_REFERENCE_RESET'))

    def test_gnss_denied_heading_only_does_not_require_fake_latlon(self):
        directory, manifest = self.fixture(local_origin=True)
        result = inspect_bag(directory, manifest)
        self.assertTrue(result['accepted'], result)
        event = result['reference_events'][0]
        self.assertEqual(event['classification'], 'HEADING_ONLY_CONTINUOUS')
        self.assertEqual(event['origin_basis'], 'GNSS_DENIED_LOCAL_FIXED')
        self.assertTrue(event['xy_z_counters_unchanged'])
        self.assertTrue(event['heading_matches'])

    def test_gnss_denied_xy_and_height_resets_remain_unsafe(self):
        for case in ('position', 'height', 'unknown'):
            with self.subTest(case=case):
                result = inspect_bag(*self.fixture(case, local_origin=True))
                self.assertFalse(result['accepted'], result)
                self.assertEqual(result['reference_events'][0]['classification'],
                                 'UNQUALIFIED_REFERENCE_RESET')

    def test_local_to_global_origin_transition_is_not_waived(self):
        result = inspect_bag(*self.fixture(local_origin=True, local_to_global=True))
        self.assertFalse(result['accepted'], result)
        event = result['reference_events'][0]
        self.assertEqual(event['origin_basis'], 'UNQUALIFIED')
        self.assertEqual(event['classification'], 'UNQUALIFIED_REFERENCE_RESET')

    def test_actual_clock_reversal_is_detected_in_acquisition_order(self):
        result = inspect_bag(*self.fixture('clock'))
        self.assertFalse(result['accepted'])
        self.assertTrue(any('CLOCK_REGRESSION' in x for x in result['issues']))

    def test_transport_reorder_is_distinct_from_clock_restart(self):
        result = inspect_bag(*self.fixture('reorder'))
        self.assertTrue(result['accepted'], result)
        self.assertEqual(result['streams']['/imu']['out_of_order'], 1)
        self.assertAlmostEqual(result['streams']['/imu']['max_backstep_s'], .01)

    def test_stale_reset_packet_does_not_invent_two_extra_epochs(self):
        result = inspect_bag(*self.fixture('stale'))
        self.assertTrue(result['accepted'], result)
        self.assertEqual(result['stale_reference_packets'], 1)
        self.assertEqual(len(result['reference_events']), 1)

    def test_counter_wrap_and_numbered_sqlite_split(self):
        result = inspect_bag(*self.fixture('wrap', split=True))
        self.assertTrue(result['accepted'], result)
        self.assertEqual(result['reference_events'][0]['previous_counter'], 255)
        self.assertEqual(result['reference_events'][0]['counter'], 0)
        self.assertEqual(result['streams']['/imu']['count'], 101)

    def test_malformed_reset_metadata_is_not_accepted(self):
        with self.assertRaisesRegex(RuntimeError, 'Malformed PX4'):
            inspect_bag(*self.fixture('malformed'))

    def test_cdr_endianness_and_invalid_time(self):
        self.assertEqual(header_stamp(b'\x00\x00\x00\x00'+struct.pack('>iI', 20, 30)), 20000000030)
        with self.assertRaises(ValueError):
            header_stamp(b'\x00\x01\x00\x00'+struct.pack('<iI', 20, 10**9))

    def test_offline_heading_reconciliation_preserves_raw_measurements(self):
        directory, manifest = self.fixture('wrap', split=True)
        originals = {p.name: hashlib.sha256(p.read_bytes()).digest() for p in (directory/'bag').iterdir()}
        audit = inspect_bag(directory, manifest)
        replay, report = prepare_replay(directory, directory, audit)
        self.assertEqual(report['corrected_reference_samples'], 50)
        self.assertAlmostEqual(report['initial_heading_correction_deg'], math.degrees(.2), places=5)
        for p in (directory/'bag').glob('*.db3'):
            with sqlite3.connect(p) as source, sqlite3.connect(replay/p.name) as derived:
                before = source.execute('SELECT id,topic_id,timestamp,data FROM messages ORDER BY id').fetchall()
                after = derived.execute('SELECT id,topic_id,timestamp,data FROM messages ORDER BY id').fetchall()
                self.assertEqual(len(before), len(after))
                for a, b in zip(before, after):
                    self.assertEqual(a[:3], b[:3])
                    if a[1] != 3:  # Raw clouds, IMU, VLP/reset packets stay byte-identical.
                        self.assertEqual(a[3], b[3])
                    else:
                        old, new = deserialize_message(a[3], Odometry), deserialize_message(b[3], Odometry)
                        self.assertAlmostEqual(yaw([new.pose.pose.orientation.w, new.pose.pose.orientation.x,
                                                   new.pose.pose.orientation.y, new.pose.pose.orientation.z]), .2, places=6)
                        self.assertEqual(old.pose.pose.position, new.pose.pose.position)
                        self.assertEqual(old.twist, new.twist)
                        self.assertEqual(old.header, new.header)
        self.assertEqual(originals, {p.name: hashlib.sha256(p.read_bytes()).digest() for p in (directory/'bag').iterdir()})

    def test_calibration_can_be_disabled_and_does_not_waive_unsafe_resets(self):
        directory, manifest = self.fixture()
        audit = inspect_bag(directory, manifest)
        replay, report = prepare_replay(directory, directory, audit, enabled=False)
        self.assertEqual(replay, directory/'bag')
        self.assertEqual(report['corrected_reference_samples'], 0)
        audit['reference_events'] = []
        self.assertEqual(prepare_replay(directory, directory, audit)[0], directory/'bag')
        audit['accepted'] = False
        with self.assertRaisesRegex(RuntimeError, 'unqualified'):
            prepare_replay(directory, directory, audit)

    def stale_mount(self, directory, manifest):
        """MB hardware may have been recorded by the old flat-mount launch."""
        manifest.update(vehicle_model='iris_mr20_2mmw', base_to_fastlio_body=[0., 0., .08, 0., 0., 0.])
        params = {'/**': {'ros__parameters': {'mapping': {
            'reference_body_translation': [0., 0., .08], 'reference_body_rpy': [0., 0., 0.],
            'extrinsic_T': [0., 0., 0.], 'extrinsic_R': [1., 0., 0., 0., 1., 0., 0., 0., 1.]},
            'mapping.reference_body_translation': [0., 0., .08], 'filter_size_map': .3}}}
        (directory/'fastlio.yaml').write_text(yaml.safe_dump(params))
        (directory/'recording.json').write_text(json.dumps(manifest))
        transforms = []
        for parent, child, xyz in [('base_link', 'mid360s', [0., 0., .08]),
                                   ('mid360s', 'mid360s::mid360s', [0., 0., 0.]),
                                   ('base_link', 'mono_rgb_camera_link', [.28, 0., .02]),
                                   ('mono_rgb_camera_link', 'mono_rgb_optical_frame', [.032, 0., 0.]),
                                   ('map', 'ego_map', [0., 0., 0.])]:
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.header.stamp.sec = 1000
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = xyz
            transform.transform.rotation.w = 1.
            transforms.append(transform)
        for path in (directory/'bag').glob('*.db3'):
            with sqlite3.connect(path) as connection:
                topic = connection.execute('SELECT MAX(id)+1 FROM topics').fetchone()[0]
                connection.execute('INSERT INTO topics VALUES(?,?,?,?)', (topic, '/tf_static', 'tf2_msgs/msg/TFMessage', 'cdr'))
                connection.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',
                                   (topic, 1000*10**9, serialize_message(TFMessage(transforms=transforms))))
        work = directory/'override';work.mkdir()
        return work

    def test_explicit_model_override_preserves_historical_calibration_and_sensor_extrinsics(self):
        directory, manifest = self.fixture()
        work = self.stale_mount(directory, manifest)
        original = (directory/'fastlio.yaml').read_bytes()
        path, report = prepare_mount(directory, work, manifest)
        self.assertEqual(path, directory/'fastlio.yaml')
        self.assertFalse(report['overridden'])
        self.assertEqual(report['base_to_fastlio_body'], [0., 0., .08, 0., 0., 0.])
        self.assertEqual(list(work.iterdir()), [])
        path, report = prepare_mount(directory, work, manifest, 'MB-01A')
        self.assertTrue(report['overridden'])
        self.assertEqual(report['recorded_vehicle_model'], 'iris_mr20_2mmw')
        self.assertEqual(report['vehicle_model'], 'MB-01A')
        node = yaml.safe_load(path.read_text())['/**']['ros__parameters']
        self.assertNotIn('mapping.reference_body_translation', node)
        self.assertEqual(node['mapping']['reference_body_translation'], [.08, 0., .08])
        self.assertAlmostEqual(node['mapping']['reference_body_rpy'][1], math.radians(7), places=8)
        self.assertEqual(node['mapping']['extrinsic_T'], [0., 0., 0.])
        self.assertEqual(node['mapping']['extrinsic_R'], [1., 0., 0., 0., 1., 0., 0., 0., 1.])
        self.assertEqual(node['filter_size_map'], .3)
        self.assertEqual(original, (directory/'fastlio.yaml').read_bytes())

    def test_mount_override_repairs_static_tf_even_without_heading_calibration(self):
        directory, manifest = self.fixture('wrap', split=True)
        work = self.stale_mount(directory, manifest)
        originals = {str(p.relative_to(directory)): hashlib.sha256(p.read_bytes()).digest()
                     for p in directory.rglob('*') if p.is_file()}
        _, mount = prepare_mount(directory, work, manifest, 'MB-01A')
        audit = inspect_bag(directory, manifest)
        replay, report = prepare_replay(directory, work, audit, enabled=False, mount_override=mount)
        self.assertEqual(report['corrected_reference_samples'], 0)
        self.assertEqual(report['corrected_static_transforms'], 6)
        self.assertIn('base_link/mid360s', report['static_edges'])
        for path in (directory/'bag').glob('*.db3'):
            with sqlite3.connect(path) as before, sqlite3.connect(replay/path.name) as after:
                tf_id = before.execute("SELECT id FROM topics WHERE name='/tf_static'").fetchone()[0]
                for a, b in zip(before.execute('SELECT id,topic_id,timestamp,data FROM messages ORDER BY id'),
                                after.execute('SELECT id,topic_id,timestamp,data FROM messages ORDER BY id')):
                    self.assertEqual(a[:3], b[:3])
                    if a[1] != tf_id:
                        self.assertEqual(a[3], b[3])  # Includes raw sensors, reference poses and reset metadata.
                        continue
                    old, new = deserialize_message(a[3], TFMessage), deserialize_message(b[3], TFMessage)
                    self.assertEqual(len(old.transforms), len(new.transforms))
                    edges = {t.child_frame_id: t for t in new.transforms}
                    lidar = edges['mid360s'].transform
                    self.assertEqual(lidar.translation.x, .08)
                    self.assertEqual(lidar.translation.z, .08)
                    self.assertAlmostEqual(2*math.atan2(lidar.rotation.y, lidar.rotation.w), math.radians(7), places=8)
                    self.assertEqual(edges['mono_rgb_camera_link'].transform.translation.x, .08)
                    optical = edges['mono_rgb_optical_frame'].transform.rotation
                    self.assertAlmostEqual(optical.x, -.5)
                    for index in (1, 4):  # Identity alias and map alignment must remain exact.
                        self.assertEqual(old.transforms[index], new.transforms[index])
                    for a_tf, b_tf in zip(old.transforms, new.transforms):
                        self.assertEqual(a_tf.header, b_tf.header)
        for relative, digest in originals.items():
            self.assertEqual(digest, hashlib.sha256((directory/relative).read_bytes()).digest())

    def test_mount_and_heading_corrections_share_one_derived_bag(self):
        directory, manifest = self.fixture()
        work = self.stale_mount(directory, manifest)
        _, mount = prepare_mount(directory, work, manifest, 'MB-01A')
        replay, report = prepare_replay(directory, work, inspect_bag(directory, manifest), mount_override=mount)
        self.assertEqual(report['corrected_reference_samples'], 50)
        self.assertEqual(report['corrected_static_transforms'], 3)
        self.assertEqual(replay, work/'calibrated_replay')
        self.assertFalse(report['source_modified'])

    def test_mount_override_rejects_missing_static_edge_and_unsafe_survey(self):
        directory, manifest = self.fixture()
        work = self.stale_mount(directory, manifest)
        _, mount = prepare_mount(directory, work, manifest, 'MB-01A')
        audit = inspect_bag(directory, manifest)
        audit['accepted'] = False
        with self.assertRaisesRegex(RuntimeError, 'unqualified'):
            prepare_replay(directory, work, audit, mount_override=mount)
        self.assertFalse((work/'calibrated_replay').exists())
        with sqlite3.connect(directory/'bag/bag_0.db3') as connection:
            connection.execute("DELETE FROM messages WHERE topic_id IN (SELECT id FROM topics WHERE name='/tf_static')")
        audit['accepted'] = True
        with self.assertRaisesRegex(RuntimeError, 'no recorded base_link'):
            prepare_replay(directory, work, audit, mount_override=mount)

    def test_attitude_covariance_rotates_without_rotating_enu_position(self):
        pose = Odometry()
        pose.pose.pose.orientation.w = 1.
        for i in range(6):
            pose.pose.covariance[i*7] = i+1.
        pose.pose.covariance[3] = pose.pose.covariance[18] = .1
        correct_heading(pose, math.pi*.5)
        self.assertAlmostEqual(pose.pose.covariance[0], 1.)
        self.assertAlmostEqual(pose.pose.covariance[21], 5.)
        self.assertAlmostEqual(pose.pose.covariance[28], 4.)
        self.assertAlmostEqual(pose.pose.covariance[35], 6.)
        self.assertAlmostEqual(pose.pose.covariance[3], 0.)
        self.assertAlmostEqual(pose.pose.covariance[4], .1)
        self.assertAlmostEqual(pose.pose.covariance[24], .1)

    def test_multiple_corrections_are_backpropagated_by_acquisition_epoch(self):
        directory, manifest = self.fixture('multiple')
        audit = inspect_bag(directory, manifest)
        self.assertTrue(audit['accepted'], audit)
        self.assertEqual(len(audit['reference_events']), 2)
        replay, report = prepare_replay(directory, directory, audit)
        self.assertEqual(report['corrected_reference_samples'], 100)
        with sqlite3.connect(replay/'bag_0.db3') as derived:
            for data, in derived.execute('SELECT data FROM messages WHERE topic_id=3 ORDER BY id'):
                q = deserialize_message(data, Odometry).pose.pose.orientation
                self.assertAlmostEqual(yaw([q.w, q.x, q.y, q.z]), .13, places=6)


if __name__ == '__main__':
    unittest.main()
