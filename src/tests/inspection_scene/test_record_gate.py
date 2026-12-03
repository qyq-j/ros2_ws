#!/usr/bin/env python3
"""Read-only survey record preflight regressions. No ROS graph needed."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root/'px4_slam_cpp/scripts'))
from survey_record_gate import bridge_healthy, vehicle_healthy, reset_signature

class RecordGateTest(unittest.TestCase):
    def bridge(self, **override):
        fields = dict(state='PUBLISHING_LIO_LOW_RATE', tracking='1',
                      fault_latched='0', safety_fault_latched='0',
                      gravity_locked='1', gravity_align_mode='stationary_imu',
                      pose_frame_mode='local_ned', lio_hz='10.0', last_sample_age_s='0.10')
        fields.update(override)
        return ' '.join(f'{k}={v}' for k, v in fields.items())
    def vlp(self, **override):
        params = dict(xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True,
                      heading_good_for_control=True, dead_reckoning=False,
                      x=1.0, y=2.0, z=-1.5, vx=0.0, vy=0.0, vz=0.0,
                      xy_reset_counter=4, z_reset_counter=3, heading_reset_counter=1)
        params.update(override)
        return SimpleNamespace(**params)
    def test_healthy_low_rate_allowed_but_stale_and_fault_not(self):
        self.assertTrue(bridge_healthy(self.bridge()))
        for change in (dict(fault_latched='1'), dict(safety_fault_latched='1'),
                       dict(gravity_locked='0'), dict(pose_frame_mode='frd'),
                       dict(lio_hz='4'), dict(last_sample_age_s='0.5'),
                       dict(state='LIO_INPUT_STALE')):
            with self.subTest(change=change):
                self.assertFalse(bridge_healthy(self.bridge(**change)))
    def test_px4_local_validity_and_stationarity(self):
        self.assertTrue(vehicle_healthy(self.vlp()))
        for change in (dict(xy_valid=False), dict(dead_reckoning=True),
                       dict(heading_good_for_control=False), dict(vx=4.0)):
            with self.subTest(change=change):
                self.assertFalse(vehicle_healthy(self.vlp(**change)))
    def test_reset_counters_keyed_without_absolute_initial_values(self):
        self.assertEqual(reset_signature(self.vlp()), (4, 3, 1))
        self.assertNotEqual(reset_signature(self.vlp()), reset_signature(self.vlp(xy_reset_counter=5)))

if __name__ == '__main__':
    unittest.main()
