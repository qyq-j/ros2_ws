#!/usr/bin/env python3
"""Static package/schema regression; runtime Gazebo is validated separately."""
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models/mid360s_driver_compatible/model.sdf"
CONFIG = ROOT / "config/fastlio_mid360s_sim.yaml"
sys.path.insert(0, str(ROOT/"scripts"))
from verify_mid360s_output import assess_stationary_imu


class Mid360sModelContract(unittest.TestCase):
    def setUp(self):
        self.xml = ET.parse(MODEL).getroot()
        self.params = yaml.safe_load(CONFIG.read_text())["/**"]["ros__parameters"]

    def test_mb01a_dropin_model_preserves_uri_mount_and_sensor_layout(self):
        replacement = ET.parse(
            ROOT/"templates/mb01a_mid360s_dropin.sdf").getroot()
        model = replacement.find("model")
        self.assertEqual(model.attrib["name"], "mid360s")
        self.assertEqual(model.findtext("static"), "false")
        link = model.find("link")
        self.assertEqual(link.attrib["name"], "mid360s")
        self.assertIsNone(model.find("joint[@name='world_anchor']"))
        self.assertIsNone(link.find("sensor[@name='laser']"))
        imu = link.find("sensor[@name='imu_sensor']")
        self.assertIsNotNone(imu)
        self.assertEqual(imu.findtext("pose"), "0 0 0 0 0 0")
        plugin = model.find("plugin[@name='mid360s_livox_ros2']")
        self.assertIsNotNone(plugin)
        self.assertEqual(plugin.findtext("link_name"), "mid360s")
        self.assertEqual(plugin.findtext("frame_id"), "mid360s")
        self.assertEqual(plugin.findtext("xfer_format"), "1")
        self.assertEqual(plugin.findtext("point_rate"), "200000")
        self.assertEqual(len(link.findall("visual")), 56)
        self.assertIsNotNone(link.find("visual[@name='optical_blue_dome']"))
        self.assertEqual(plugin.findtext("lidar_topic"), "/livox/lidar")
        self.assertIn("install(DIRECTORY models config worlds templates",
                      (ROOT/"CMakeLists.txt").read_text())

    def test_guarded_installer_replaces_outdated_plugin_models(self):
        installer = (ROOT/"scripts/install_mb01a_dropin.sh").read_text()
        self.assertIn('if cmp -s -- "$STAGE" "$DST"; then', installer)
        self.assertIn("merge_mid360s_scan.py", installer)
        self.assertIn('len(new.findall("link/visual")) == 56', installer)
        self.assertIn('cp -a -- "$DST" "$BACKUP"', installer)
        self.assertNotIn('Already replaced; nothing changed.', installer)

    def test_official_dimensions_and_mass(self):
        self.assertEqual(self.xml.findtext(".//inertial/mass"), "0.265")
        self.assertEqual(self.xml.findtext(".//collision[@name='housing_collision']/geometry/box/size"),
                         "0.065 0.065 0.060")

    def test_rate_and_imu_share_sensor_link(self):
        self.assertEqual(self.xml.findtext(".//plugin[@name='mid360s_livox_ros2']/point_rate"), "200000")
        self.assertEqual(self.xml.findtext(".//plugin[@name='mid360s_livox_ros2']/frame_rate_hz"), "10")
        self.assertEqual(self.xml.findtext(".//plugin[@name='mid360s_livox_ros2']/slice_rate_hz"), "200")
        self.assertEqual(self.xml.findtext(".//sensor[@name='mid360s_imu']/update_rate"), "200")
        self.assertEqual(self.xml.findtext(".//plugin[@name='mid360s_livox_ros2']/link_name"), "mid360s")
        self.assertEqual(self.xml.findtext(".//plugin[@name='mid360s_imu_ros']/frame_name"), "mid360s")

    def test_custom_message_mode_and_fastlio_profile(self):
        self.assertEqual(self.xml.findtext(".//plugin[@name='mid360s_livox_ros2']/xfer_format"), "1")
        self.assertEqual(self.params["common"]["lid_topic"], "/livox/lidar")
        self.assertEqual(self.params["common"]["imu_topic"], "/livox/imu")
        self.assertEqual(self.params["preprocess"]["lidar_type"], 1)
        self.assertFalse(self.params["mapping"]["reference_pose_assist"])

    def test_sensor_time_is_not_synthesized_from_ray_order(self):
        src = (ROOT/"src/mid360s_gazebo_plugin.cpp").read_text()
        self.assertIn("point.offset_time = static_cast<uint32_t>(stampNs - frameStartNs_)", src)
        self.assertIn("msg.point_num = static_cast<uint32_t>(framePoints_.size())", src)
        self.assertIn("msg.timebase = firstPointNs", src)
        self.assertIn("const uint32_t initialOffsetNs = framePoints_.front().offset_time;", src)
        self.assertIn("point.offset_time -= initialOffsetNs", src)
        self.assertIn("point.tag = 0x00", src)
        self.assertIn("point.line = static_cast<uint8_t>", src)
        self.assertIn('point.reflectivity = 100', src)
        self.assertIn("ScanAnglesForRay(", src)
        self.assertIn("rayIndex, raysPerFrame_", src)
        self.assertIn("frameRayIndex_ = 0", src)
        self.assertIn("frameRayIndex_++", src)
        self.assertNotIn("raySequence_", src)
        self.assertIn("mid360s_scan_pattern.hpp", src)
        self.assertIn("msg.point_step = 26", src)
        self.assertIn("mid360s_scan_pattern_contract", (ROOT/"CMakeLists.txt").read_text())

    def test_survey_launch_defaults_to_current_custommsg_profile(self):
        launch_source = (ROOT.parent / "px4_slam_cpp/launch/gnssless_survey_localization.launch.py").read_text()
        self.assertIn("DeclareLaunchArgument('fastlio_params_file'", launch_source)
        self.assertIn("'fastlio_params_file': v('fastlio_params_file')", launch_source)
        self.assertIn("'mid360s_gazebo'), 'config', 'fastlio_mid360s_sim.yaml'", launch_source)
        self.assertIn("'fastlio_lidar_topic', default_value='/livox/lidar'", launch_source)
        self.assertIn("'fastlio_imu_topic', default_value='/livox/imu'", launch_source)

    def test_observability_world_is_closed_and_asymmetric(self):
        world = ET.parse(ROOT/"worlds/mid360s_constraint_room.world").getroot()
        self.assertEqual(world.tag, "sdf")
        models = {m.attrib["name"]: m for m in world.findall("./world/model")}
        for name in ("floor", "ceiling", "wall_east", "wall_west",
                     "wall_north", "wall_south", "column_a", "column_b",
                     "imu_test_pedestal"):
            self.assertIn(name, models)
            self.assertEqual(models[name].findtext("static"), "true")
            self.assertIsNotNone(models[name].find("./link/collision/geometry/box/size"))

    def test_isolated_world_anchor_fixture_only(self):
        fixture_path = ROOT / "models/mid360s_driver_compatible/world_anchor_test.sdf"
        fixture = ET.parse(fixture_path).getroot()
        self.assertEqual(fixture.findtext("./model/static"), "false")
        joint = fixture.find("./model/joint[@name='world_anchor']")
        self.assertIsNotNone(joint)
        self.assertEqual(joint.attrib["type"], "fixed")
        self.assertEqual(joint.findtext("parent"), "world")
        self.assertEqual(joint.findtext("child"), "mid360s")
        self.assertEqual(fixture.findtext(".//plugin[@name='mid360s_livox_ros2']/point_rate"), "20000")
        # Do not accidentally anchor the production/aircraft-compatible model.
        original = ET.parse(MODEL).getroot()
        self.assertIsNone(original.find("./model/joint[@name='world_anchor']"))

    def test_imu_gate_reports_acceleration_and_gyro_independently(self):
        pure_gyro = [(i*5000000, 9.81, .11) for i in range(201)]
        res = assess_stationary_imu(pure_gyro)
        self.assertEqual(res["rejected_acceleration_samples"], 0)
        self.assertEqual(res["rejected_gyro_samples"], 201)
        self.assertEqual(res["rejected_samples"], 201)
        pure_accel = [(i*5000000, 7.86, .001) for i in range(201)]
        res = assess_stationary_imu(pure_accel)
        self.assertEqual(res["rejected_acceleration_samples"], 201)
        self.assertEqual(res["rejected_gyro_samples"], 0)
        self.assertEqual(res["rejected_samples"], 201)

    def test_fastlio_matching_funnel_instrumented_read_only(self):
        source = (ROOT.parent /
                  "third_party/fast_lio_ros2/FAST_LIO_ROS2/FAST_LIO/src/laserMapping.cpp").read_text()
        for key in ("match_map_valid=", "match_search_enabled=",
                    "match_nn_insufficient=", "match_nn_distance=",
                    "match_plane_failed=", "match_score_failed=",
                    "match_selected=", "match_unclassified=",
                    "match_before_rank=", "match_observability_rank="):
            self.assertIn(key, source)
        self.assertIn("std::vector<uint8_t> match_stage(feats_down_size, 0)", source)
        self.assertIn("if (points_near.size() < NUM_MATCH_POINTS) match_stage[i] = 1", source)
        self.assertIn("else if (pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5) match_stage[i] = 2", source)
        self.assertIn("last_match_before_rank = effct_feat_num;", source)
        self.assertIn("last_match_observability_rank = lidar_observability.rank;", source)
        self.assertEqual(source.count("esti_plane(pabcd, points_near, 0.1f)"), 1)

    def test_fastlio_constraint_diagnostics_are_observational(self):
        fastlio = (ROOT.parent /
                   "third_party/fast_lio_ros2/FAST_LIO_ROS2/FAST_LIO/src/laserMapping.cpp").read_text()
        guard = (ROOT.parent /
                 "third_party/fast_lio_ros2/FAST_LIO_ROS2/FAST_LIO/src/mapping_guard.hpp").read_text()
        self.assertEqual(fastlio.count(
            "mapping_guard.constrained(Measures.lidar_end_time, effct_feat_num, feats_down_size)"), 1)
        for field in ("constraint_pass_frames=", "constraint_fail_frames=",
                      "last_constraint_effective=", "last_constraint_total=",
                      "last_constraint_ratio=", "last_constraint_reason="):
            self.assertIn(field, fastlio)
        self.assertIn("effective >= min_effective_points", guard)
        self.assertIn("static_cast<double>(effective) / total >= min_effective_ratio", guard)

    def test_dense_ab_profile_preserves_mapping_safety_gates(self):
        dense = yaml.safe_load(
            (ROOT/"config/fastlio_mid360s_dense_test.yaml").read_text()
        )["/**"]["ros__parameters"]
        original = self.params
        self.assertEqual(dense["preprocess"]["lidar_type"], 1)
        self.assertEqual(dense["point_filter_num"], 1)
        self.assertEqual(dense["filter_size_surf"], 0.20)
        self.assertEqual(dense["filter_size_map"], 0.20)
        self.assertEqual(original["point_filter_num"], 4)
        for name in ("min_effective_points", "min_effective_ratio",
                     "max_unconstrained_s", "degeneracy_eigen_ratio",
                     "long_run_recovery", "imu_initialization_min_duration_s",
                     "imu_initialization_min_samples", "startup_stable_s", "startup_min_frames",
                     "startup_max_gap_s", "startup_max_speed_mps", "startup_max_gyro_radps",
                     "startup_max_accel_error_mps2", "startup_max_position_span_m", "startup_max_angle_span_rad"):
            self.assertEqual(dense["mapping"][name], original["mapping"][name])

    def test_mid360s_history_waits_for_stationary_lio_startup(self):
        mapping=self.params['mapping']
        self.assertEqual(mapping['imu_initialization_min_duration_s'],3.0)
        self.assertEqual(mapping['imu_initialization_min_samples'],600)
        self.assertEqual(mapping['startup_stable_s'],5.0)
        self.assertEqual(mapping['startup_min_frames'],50)

    def test_stationary_imu_gate_accepts_gravity_and_low_gyro(self):
        samples = [(i*5000000, 9.81, .003) for i in range(201)]
        result = assess_stationary_imu(samples)
        self.assertEqual(result['status'], 'STATIONARY_GATE_PASS')
        self.assertEqual(result['rejected_samples'], 0)

    def test_stationary_imu_gate_rejects_observed_786_acceleration(self):
        samples = [(i*5000000, 7.8627, .003) for i in range(201)]
        result = assess_stationary_imu(samples)
        self.assertEqual(result['status'], 'REJECTED_BY_FASTLIO_STATIONARY_GATE')
        self.assertEqual(result['rejected_samples'], 201)
        self.assertAlmostEqual(result['acceleration_norm_mps2_median'], 7.8627, places=4)

    def test_stationary_imu_gate_requires_complete_window(self):
        result = assess_stationary_imu([(i*5000000, 9.81, .003) for i in range(30)])
        self.assertEqual(result['status'], 'INSUFFICIENT_WINDOW')

    def test_humble_stamp_conversion_uses_builtin_fields(self):
        src = (ROOT/"src/mid360s_gazebo_plugin.cpp").read_text()
        # One conversion in CustomMsg branch and one in PointCloud2 branch.
        self.assertNotIn(".to_msg()", src)
        self.assertEqual(src.count(
            "msg.header.stamp.sec = static_cast<int32_t>(firstPointNs / 1000000000ULL);"), 2)
        self.assertEqual(src.count(
            "msg.header.stamp.nanosec = static_cast<uint32_t>(firstPointNs % 1000000000ULL);"), 2)
        for ns in (0, 123456789, 1000000001, 1001045600789):
            seconds, nanos = divmod(ns, 1000000000)
            self.assertLess(nanos, 1000000000)
            self.assertEqual(seconds * 1000000000 + nanos, ns)

    def test_pointcloud_fields_follow_official_schema(self):
        src = (ROOT/"src/mid360s_gazebo_plugin.cpp").read_text()
        self.assertIn('"x","y","z","intensity","tag","line","timestamp"', src)
        self.assertIn("{0,4,8,12,16,17,18}", src)
        self.assertIn("const double timeNs = static_cast<double>(p.offset_time)", src)


if __name__ == "__main__":
    unittest.main()
