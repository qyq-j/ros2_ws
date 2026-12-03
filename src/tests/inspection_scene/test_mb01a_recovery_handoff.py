#!/usr/bin/env python3
"""MB-01A regression for checked stopped-relocalization handoff (no ROS runtime).

Run: python3 tests/inspection_scene/test_mb01a_recovery_handoff.py
"""
import ast
from pathlib import Path
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
COORDINATOR = ROOT / "sc_global_localization/scripts/localization_coordinator.py"
SCENE = ROOT / "px4_slam_cpp/src/mission/inspection_scene_node.cpp"
TRACKER = ROOT / "px4_slam_ego_bridge/src/ego_offboard_tracker.cpp"
GOAL = ROOT / "px4_slam_ego_bridge/src/ego_goal_bridge.cpp"
FUSION = ROOT / "px4_slam_ego_bridge/src/ego_fastlio_map_fusion.cpp"
FSM = ROOT / "ego_planner/src/ego_replan_fsm.cpp"


def checked_seed():
    tree = ast.parse(COORDINATOR.read_text(encoding="utf8"))
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == "checked_scene_seed")
    namespace = {"np": np}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(COORDINATOR), "exec"),
         namespace)
    return namespace["checked_scene_seed"]


def example():
    return dict(schema=1, session="session", epoch=2, backend="sc_seeded",
                map_id="saved-map", map_frame="inspection_map",
                local_frame="ego_map", eligible=False, reference_revision=1,
                verified_local_seed=np.eye(4).tolist())


class RecoveryHandoff(unittest.TestCase):
    def test_code_parses(self):
        ast.parse(COORDINATOR.read_text(encoding="utf8"))

    def test_verified_scene_seed_requires_fresh_revision_and_binding(self):
        check = checked_seed()
        self.assertIsNotNone(check(example(), "inspection_map"))
        for key, value in (
            ("backend", "btc_seeded"), ("map_frame", "map"), ("local_frame", "odom"),
            ("eligible", True), ("reference_revision", 0), ("epoch", 0),
            ("session", ""), ("map_id", "")):
            with self.subTest(key=key):
                sample = example();sample[key] = value
                self.assertIsNone(check(sample, "inspection_map"))

    def test_invalid_map_transform_rejected(self):
        check = checked_seed()
        for transform in (
            [[1, 0], [0, 1]], np.full((4, 4), np.nan),
            np.diag([2., 1., 1., 1.]),
            np.array([[1., 0., 0., 0.], [0., 0., -1., 0.],
                      [0., 1., 0., 0.], [0., 0., 0., 1.]])):
            with self.subTest(transform=str(transform)):
                sample = example();sample["verified_local_seed"] = np.asarray(transform).tolist()
                self.assertIsNone(check(sample, "inspection_map"))

    def test_flight_gate_and_stopped_verification_stay_authoritative(self):
        scene = SCENE.read_text(encoding="utf8")
        self.assertIn('mission_revision_>0', scene)
        self.assertIn('context["verified_local_seed"]=matrix', scene)
        self.assertIn('ready()&&age(verified_)<localization_timeout_', scene)
        self.assertIn('if(++recovery_confirmations_<3)', scene)
        self.assertIn('age(verified_)<localization_timeout_', scene)

    def test_localizer_must_be_reset_and_healthy_before_scene_seed(self):
        coord = COORDINATOR.read_text(encoding="utf8")
        self.assertIn("health.get('state')!='WAITING_FOR_SEED'", coord)
        self.assertIn("health.get('initialized') is not False", coord)
        self.assertIn("self.applied_scene_seed==key", coord)
        self.assertIn("self.seed(p,scene_verified=True)", coord)
        self.assertIn("self.scene_context.get('eligible') is not True", coord)
        # Before the first accepted map reference, global SC and the scene ICP
        # may finalize in either callback order; do not reject the initial seed.
        self.assertIn("self.scene_context.get('reference_revision',0)>0", coord)

    def test_bounded_reacquisition_is_opt_in_and_keeps_flight_gate(self):
        localizer = (ROOT / "sc_global_localization/src/local_tracking/localizer_tracking_node.cpp").read_text(encoding="utf8")
        policy = (ROOT / "sc_global_localization/scripts/recovery_policy.py").read_text(encoding="utf8")
        scene_launch = (ROOT / "sc_global_localization/launch/scene_localization.launch.py").read_text(encoding="utf8")
        self.assertIn('declare_parameter("enable_bounded_reacquisition",false)', localizer)
        self.assertIn('if(!initialized||!odom||awaiting_seed||state!="TRACKING")return;', localizer)
        self.assertIn('recovery_needed<3', localizer)
        self.assertIn('reason="confirming_bounded_reacquisition"', localizer)
        self.assertIn('recovery_verified=true', localizer)
        self.assertIn("h.get('recovery_verified') is True", policy)
        self.assertIn("DeclareLaunchArgument('enable_bounded_reacquisition', default_value='false')", scene_launch)

    def test_scene_lio_stabilization_gate(self):
        scene = SCENE.read_text(encoding="utf8")
        self.assertIn('declare_parameter<double>("lio_stabilization_s",5.0)', scene)
        self.assertIn('validLioEvStatus(m->data)', scene)
        self.assertIn('lio_stable_since_', scene)
        self.assertIn('age(lio_stable_since_)>=lio_stabilization_s_', scene)
        self.assertIn('{"lio_initialization_ready",lioReady()}', scene)
        self.assertIn('age(position_receipt_)<1&&lioReady()', scene)

    def test_sc_verified_candidate_replay_survives_subscriber_startup(self):
        online = (ROOT / "sc_global_localization/scripts/sc_localizer.py").read_text(encoding="utf8")
        adapter = (ROOT / "sc_global_localization/scripts/scene_adapter.py").read_text(encoding="utf8")
        self.assertIn("self.verified_result=self.create_publisher(String,'/sc/verified_result',qos)", online)
        self.assertIn("self.create_subscription(String, '/sc/verified_result', self.on_result, latched)", adapter)
        self.assertIn("self.candidates = self.create_publisher(String, '/inspection_scene/global_candidate', latched)", adapter)
        self.assertIn("candidate['source_stamp_ns'] <= self.last_candidate", adapter)
        # The adapter parses once to preserve source-stamp diagnostics before
        # validating the map-bound candidate; do not assert the old inline form.
        self.assertIn("verified = json.loads(message.data)", adapter)
        self.assertIn("scene_candidate(verified, self.scene_context, self.manifest,", adapter)

    def test_scene_adapter_retains_verified_result_rejection_diagnostics(self):
        adapter = (ROOT / "sc_global_localization/scripts/scene_adapter.py").read_text(encoding="utf8")
        self.assertIn('last_verified_result_stamp_ns', adapter)
        self.assertIn('last_candidate_error=self.last_candidate_error', adapter)
        self.assertIn('candidate_rejections=self.candidate_rejections', adapter)
        self.assertIn("self.reason = 'SC_CANDIDATE_REJECTED: ' + self.last_candidate_error", adapter)
        self.assertIn("self.reason.startswith('SC_CANDIDATE_REJECTED')", adapter)

    def test_scene_eligible_search_persists_until_candidate_is_accepted(self):
        coordinator = COORDINATOR.read_text(encoding="utf8")
        tree = ast.parse(coordinator)
        function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                        and n.name == "scene_initial_search_allowed")
        namespace = {}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(COORDINATOR), "exec"),
             namespace)
        allowed = namespace["scene_initial_search_allowed"]
        context = dict(schema=1, session="mb01a", epoch=0, backend="sc_seeded",
                       map_frame="inspection_map", local_frame="ego_map",
                       eligible=True)
        self.assertTrue(allowed(context, "inspection_map", .2))
        self.assertFalse(allowed(context, "inspection_map", 1.2))
        self.assertFalse(allowed(context, "another_map", .2))
        for key, value in (("eligible", False), ("eligible", "true"),
                           ("backend", "local_icp"), ("session", ""),
                           ("epoch", -1), ("local_frame", "odom")):
            with self.subTest(key=key):
                changed = dict(context); changed[key] = value
                self.assertFalse(allowed(changed, "inspection_map", .2))
        self.assertIn('desired_search=self.policy.search or scene_pending', coordinator)

    def test_sc_worker_has_periodic_search_state_heartbeat(self):
        online = (ROOT / "sc_global_localization/scripts/sc_localizer.py").read_text(encoding="utf8")
        self.assertIn("self.last_status_heartbeat", online)
        self.assertIn("search_enabled=self.search_enabled", online)
        self.assertIn("scene_eligible=self.scene_eligible()", online)
        self.assertIn("input_age_seconds=now-self.last", online)

    def test_scene_adapter_exposes_input_reset_diagnostics(self):
        adapter = (ROOT / "sc_global_localization/scripts/scene_adapter.py").read_text(encoding="utf8")
        for marker in ("binding_resets=self.binding_resets",
                       "cloud_callbacks=self.cloud_callbacks",
                       "odom_callbacks=self.odom_callbacks",
                       "floor_stamp_ns=self.floor_stamp",
                       "last_raw_cloud_stamp_ns=self.last_raw_cloud_stamp_ns"):
            self.assertIn(marker, adapter)

    def test_sc_global_seed_has_gravity_constrained_refinement(self):
        online = (ROOT / "sc_global_localization/scripts/sc_localizer.py").read_text(encoding="utf8")
        helper = (ROOT / "sc_global_localization/scripts/gravity_registration.py").read_text(encoding="utf8")
        scene = (ROOT / "sc_global_localization/scripts/scene_support.py").read_text(encoding="utf8")
        self.assertIn("pose=gravity_constrained_refine(a,free_pose,self.tree,coverage=observed) if self.scene_required else free_pose", online)
        self.assertIn("gravity_fit_acceptable(raw_overlap,overlap,mse)", online)
        self.assertIn("SC_GRAVITY_CONSTRAINT_REJECTED", online)
        self.assertIn("gravity_fit='XYZ_YAW'", online)
        self.assertIn("gravity_constrained_refine(query, seed, tree, coverage=coverage)", online)
        self.assertIn("source = sample[within]", helper)
        self.assertIn("np.diag([1., 1. if reflection >= 0 else -1.])", helper)
        # Never remove the original gravity-frame scene admission gate.
        self.assertIn("SC scene transform violates gravity-aligned navigation frames", scene)

    def test_replan_never_pulses_flight_gate(self):
        tracker = TRACKER.read_text(encoding="utf8")
        goal = GOAL.read_text(encoding="utf8")
        self.assertIn('"/ego/goal_retry"', tracker)
        self.assertIn('goal_retry_pub_->publish(std_msgs::msg::Empty{});', tracker)
        self.assertIn('"/ego/goal_retry"', goal)
        self.assertIn("if (enabled_ && !hold_ && !landing_ && have_goal_)", goal)
        self.assertNotIn("!receiptFresh(last_goal_enable_receipt_ns_, 2.0)", tracker)
        self.assertIn('!need_new_trajectory_ || ego_cmd_.trajectory_id != blocked_trajectory_id_', tracker)

    def test_live_map_before_visibility_work_and_specific_route_failures(self):
        fusion = FUSION.read_text(encoding="utf8")
        callback = fusion[fusion.index('void visibilityCallback'):fusion.index('void processVisibility')]
        self.assertNotIn("processVisibility();", callback)
        segment = fusion[fusion.index('void publishFused()'):fusion.index('void updateRuntimeStatus(')]
        self.assertLess(segment.rfind('cloud_pub_->publish(out);'), segment.rfind('processVisibility();'))
        self.assertIn('visibility_min_interval_s_', fusion)
        fsm = FSM.read_text(encoding="utf8")
        for code in ("ROUTE_GOAL_MISMATCH", "ROUTE_PREFIX_TOO_SHORT_OR_OUTSIDE_MAP",
                     "ROUTE_PREFIX_OCCUPIED", "ROUTE_DETOUR_BLOCKED"):
            self.assertIn(code, fsm)


if __name__ == "__main__":
    unittest.main()
