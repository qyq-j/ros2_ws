"""Static regression for strict MB-01A GNSS-denied scene wiring (no ROS runtime)."""
from pathlib import Path
import ast
import unittest

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / "px4_slam_cpp/launch/inspection_scene.launch.py"
FASTLIO = ROOT / "px4_slam_cpp/launch/fastlio_runtime.launch.py"
LOCALIZATION = ROOT / "px4_slam_cpp/launch/gnssless_survey_localization.launch.py"
GATE = ROOT / "px4_slam_cpp/scripts/survey_record_gate.py"
BRIDGE = ROOT / "px4_slam_ego_bridge/src/lio_px4_ev_bridge.cpp"

class GnsslessLaunchTest(unittest.TestCase):
    def test_launch_files_parse(self):
        ast.parse(SCENE.read_text(encoding="utf-8"))
        ast.parse(FASTLIO.read_text(encoding="utf-8"))
        ast.parse(LOCALIZATION.read_text(encoding="utf-8"))
        ast.parse(GATE.read_text(encoding="utf-8"))

    def test_inspection_launch_enforces_pure_lio(self):
        source = SCENE.read_text(encoding="utf-8")
        self.assertIn("gnssless_lio_ev", source)
        self.assertIn("forwarded['fastlio_reference_pose_assist'] = 'false'", source)
        self.assertIn("forwarded['fastlio_reference_motion_calibration'] = 'false'", source)
        self.assertIn("executable='lio_px4_ev_bridge'", source)
        self.assertIn("'pose_frame_mode': value('gnssless_ev_pose_frame')", source)
        self.assertIn("'gravity_imu_topic': value('fastlio_imu_topic')", source)
        self.assertIn("'gravity_align_mode': 'stationary_imu'", source)
        self.assertIn("DeclareLaunchArgument('gnssless_ev_gravity_align', default_value='true'", source)
        self.assertIn("DeclareLaunchArgument('gnssless_ev_pose_frame', default_value='local_ned'", source)
        self.assertIn("'execute_mission': 'false'", source)

    def test_persistent_localization_and_record_only_are_separate(self):
        source = LOCALIZATION.read_text(encoding="utf-8")
        self.assertIn("fastlio_start': 'true'", source)
        self.assertIn("fastlio_reference_pose_assist': 'false'", source)
        self.assertIn("executable='lio_px4_ev_bridge'", source)
        self.assertIn("'gravity_align_mode': 'stationary_imu'", source)
        self.assertNotIn("inspection_survey", source.replace('gnssless_survey_localization', ''))
        scene = SCENE.read_text(encoding="utf-8")
        self.assertIn("'--require-ev-ready'", scene)
        self.assertIn("if external_localization:", scene)
        self.assertIn("record_external_localization", scene)
        self.assertIn("Stopping recorder keeps external localization running", scene)
        self.assertIn("record_external_localization requires record_live_map:=false", scene)
        gate = GATE.read_text(encoding="utf-8")
        self.assertIn("stable_s=10.0", gate)
        self.assertIn("reset_signature", gate)
        self.assertIn("vehicle_healthy", gate)
        self.assertIn("bridge_healthy", gate)

    def test_pure_lio_disconnects_px4_feedback(self):
        source = FASTLIO.read_text(encoding="utf-8")
        self.assertIn("'mapping.reference_odometry_topic': ''", source)
        self.assertIn("'mapping.reference_state_topic': ''", source)
        self.assertIn("'mapping.reference_velocity_assist': False", source)

    def test_bridge_outputs_only_ev_without_backfeed(self):
        source = BRIDGE.read_text(encoding="utf-8")
        self.assertIn('"/fmu/in/vehicle_visual_odometry"', source)
        self.assertIn("POSE_FRAME_FRD", source)
        self.assertIn("POSE_FRAME_NED", source)
        self.assertIn('declare_parameter<std::string>("pose_frame_mode", "frd")', source)
        self.assertIn('pose_frame_mode_ == "local_ned"', source)
        self.assertIn('gravityLevelingRotation(', source)
        self.assertIn('world_level_rotation_ * world_to_base.translation()', source)
        self.assertIn('world_level_rotation_ * world_to_base.linear()', source)
        self.assertIn('gravity_alignment_locked_ = true', source)
        self.assertIn('WAIT_STATIC_IMU_GRAVITY', source)
        self.assertIn("VELOCITY_FRAME_UNKNOWN", source)
        self.assertIn("MULTIPLE_PX4_EV_PUBLISHERS_RESTART_REQUIRED", source)
        self.assertNotIn('create_subscription<px4_msgs::msg::VehicleOdometry>', source)
        self.assertNotIn('"/ego/odom"', source)

if __name__ == "__main__":
    unittest.main()
