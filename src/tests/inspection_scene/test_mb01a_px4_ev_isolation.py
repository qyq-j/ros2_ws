#!/usr/bin/env python3
"""Regression for two independent PX4 v1.17 MAVLink visual uORB writers."""
import importlib.util
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location("iso",ROOT/"scripts/mb01a_px4_ev_isolation.py")
iso=importlib.util.module_from_spec(spec);spec.loader.exec_module(iso)

def sample(rel):
    if rel==iso.FILES[0]:
        return '\n'.join([iso.GENERAL_VISION_OLD,iso.GENERAL_ODOM_OLD,iso.MOCAP,
                          'case MAVLINK_MSG_ID_ODOMETRY: handle_message_odometry(msg);'])
    return '\n'.join([iso.SIM_ODOM_OLD,
                      'void SimulatorMavlink::handle_message_vision_position_estimate(const mavlink_message_t *msg) {',
                      iso.SIM_VPE_OLD, iso.MOCAP,
                      'case MAVLINK_MSG_ID_ODOMETRY: handle_message_odometry(msg);'])
class Test(unittest.TestCase):
    def test_roundtrip_both_paths(self):
        for rel in iso.FILES:
            with self.subTest(path=str(rel)):
                before=sample(rel)
                self.assertEqual(iso.state(before,rel),"unpatched")
                patched=iso.transform(before,rel,"apply")
                self.assertEqual(iso.state(patched,rel),"patched")
                self.assertEqual(iso.transform(patched,rel,"apply"),patched)
                self.assertIn(iso.MOCAP,patched)
                self.assertIn("handle_message_odometry(msg);",patched)
                self.assertEqual(iso.transform(patched,rel,"revert"),before)
    def test_partial_patch_rejected(self):
        for rel in iso.FILES:
            partial=sample(rel).replace(iso.SIGNATURES[rel][0][0],iso.SIGNATURES[rel][0][1])
            with self.assertRaises(RuntimeError):
                iso.state(partial,rel)
if __name__=="__main__":
    unittest.main()
