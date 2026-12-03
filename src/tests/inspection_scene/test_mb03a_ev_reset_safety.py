#!/usr/bin/env python3
"""Static safety regression: EKF reset must close mission but not stop good EV."""
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[2]
BRIDGE=(ROOT/'px4_slam_ego_bridge/src/lio_px4_ev_bridge.cpp').read_text()
SCENE=(ROOT/'px4_slam_cpp/src/mission/inspection_scene_node.cpp').read_text()
class Safety(unittest.TestCase):
    def test_armed_reset_latches_execution_gate(self):
        for phrase in ('EKF_RESET_IN_FLIGHT','safety_fault_latched_ = true',
                       'max_armed_xy_reset_m','max_armed_z_reset_m','max_armed_ev_gap_s',
                       'EV_INPUT_GAP_IN_FLIGHT',
                       'versioned_topic<px4_msgs::msg::VehicleLocalPosition>',
                       'vehicle_status_receipt_'):
            self.assertIn(phrase, BRIDGE)
        self.assertIn('m->data.find("fault_latched=0")', SCENE)
        self.assertIn('lio_ev_healthy_&&age(lio_ev_receipt_)<1', SCENE)
    def test_healthy_ev_publishing_continues_after_reset_latch(self):
        start=BRIDGE.index('void onOdom(')
        end=BRIDGE.index('void report()',start)
        part=BRIDGE[start:end]
        self.assertNotIn('if (safety_fault_latched_) return;', part)
        self.assertIn('output_->publish(out);', part)
        self.assertIn('if (!safety_fault_latched_)',part)
    def test_no_px4_position_feedback_to_lio(self):
        self.assertNotIn('"/ego/odom"', BRIDGE)
        self.assertNotIn('create_subscription<px4_msgs::msg::VehicleOdometry>',BRIDGE)
if __name__=='__main__': unittest.main()
