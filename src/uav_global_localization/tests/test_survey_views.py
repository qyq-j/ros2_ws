import importlib.util
from pathlib import Path
import tempfile
import unittest
import numpy as np

spec = importlib.util.spec_from_file_location('survey_views', Path(__file__).parents[1]/'tools/survey_views.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class SurveyViewsTest(unittest.TestCase):
    def test_pure_lio_first_keyframe_does_not_end_disarmed_windows(self):
        first = 1000000000000
        # Native-LIO starts forming trusted keyframes at +0.5s.
        # Pre-arm collection continues through +42s despite that anchor.
        statuses = [(first+i*500000000, 1) for i in range(0, 85)]
        statuses += [(first+42500000000, 2)]
        start, stop = module.prearm_interval(statuses, first,
                                             first+120000000000, 1)
        self.assertEqual(start, first)
        self.assertEqual(stop, first+42500000000)
        anchor_stamp = first+500000000
        self.assertGreater(stop-anchor_stamp, 40000000000)

    def test_no_arm_message_cannot_grant_unbounded_coverage(self):
        first = 1000000000000
        statuses = [(first+i*1000000000, 1) for i in range(12)]
        _, stop = module.prearm_interval(statuses, first, first+90000000000, 1)
        self.assertEqual(stop, first+13500000000)

    def test_arming_or_stale_telemetry_closes_ground_interval(self):
        first = 1000000000000
        cases = [
            ([(first, 1), (first+500000000, 2), (first+2000000000, 1)],
             first+500000000),
            ([(first, 1), (first+1000000000, 1), (first+8000000000, 1)],
             first+3500000000)
        ]
        for statuses, expected in cases:
            with self.subTest(statuses=statuses):
                _, stop = module.prearm_interval(statuses, first,
                                                 first+10000000000, 1)
                self.assertEqual(stop, expected)

    def test_acquisition_interpolation_and_quaternion_sign(self):
        samples = [(100000000, [0, 0, 0], [0, 0, 0, 1]),
                   (200000000, [2, 0, 0], [0, 0, 0, -1])]
        pose = module.interpolate(samples, [s[0] for s in samples], 150000000)
        np.testing.assert_allclose(pose[:3, 3], [1, 0, 0])
        np.testing.assert_allclose(pose[:3, :3], np.eye(3))
        for stamp in [99999999, 200000001]:
            with self.assertRaises(ValueError):
                module.interpolate(samples, [s[0] for s in samples], stamp)

    def test_no_interpolation_over_a_sensor_gap(self):
        samples = [(1, [0, 0, 0], [0, 0, 0, 1]), (500000001, [0, 0, 0], [0, 0, 0, 1])]
        with self.assertRaises(ValueError):
            module.interpolate(samples, [s[0] for s in samples], 100000001)

    def test_mount_composition_and_negative_voxel_cells(self):
        pose = module.mounting([.08, 0, .08, 0, np.pi/2, 0])
        np.testing.assert_allclose(pose@np.array([1, 0, 0, 1]), [.08, 0, -.92, 1], atol=1e-9)
        cloud = np.array([[-.15, 0, 0], [-.05, 0, 0], [.05, 0, 0]])
        reduced = module.voxel(cloud)
        self.assertEqual(len(reduced), 2)
        np.testing.assert_allclose(sorted(reduced[:, 0]), [-.1, .05])

    def test_nonfinite_and_oversized_references_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'view.pcd'
            for cloud in [np.full((300, 3), np.nan), np.zeros((130001, 3)), np.zeros((299, 3))]:
                with self.assertRaises(ValueError):
                    module.write_cloud(path, cloud)
            module.write_cloud(path, np.zeros((300, 3)))
            self.assertTrue(path.read_bytes().endswith(bytes(300*3*4)))


if __name__ == '__main__':
    unittest.main()
