#!/usr/bin/env python3
"""Verify that scan upgrades never erase the detailed MB-01A Mid360S model."""
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"scripts"))
from merge_mid360s_scan import VISUAL, patch_model

CANONICAL = (ROOT/"templates/mb01a_mid360s_dropin.sdf").read_text()
CUBE_VISUALS = """
      <visual name="housing_visual">
        <geometry><box><size>0.065 0.065 0.060</size></box></geometry>
      </visual>
      <visual name="optical_ring">
        <geometry><cylinder><radius>0.031</radius><length>0.012</length></cylinder></geometry>
      </visual>
"""


def cube_fixture():
    without_visuals = VISUAL.sub("", CANONICAL)
    marker = '      <sensor name="imu_sensor"'
    assert marker in without_visuals
    return without_visuals.replace(marker, CUBE_VISUALS + marker, 1)


class VisualPreservation(unittest.TestCase):
    def test_canonical_has_mid360s_appearance(self):
        root = ET.fromstring(CANONICAL)
        model = root.find("model")
        link = model.find("link[@name='mid360s']")
        self.assertEqual(len(link.findall("visual")), 56)
        for visual in ("optical_blue_dome", "housing_aluminum_body",
                       "heat_sink_left_fin_01", "optical_ring_knurled"):
            self.assertIsNotNone(link.find(f"visual[@name='{visual}']"))
        self.assertEqual(model.find("plugin[@name='mid360s_livox_ros2']").findtext("point_rate"), "200000")

    def test_detailed_existing_visual_tags_remain_byte_identical(self):
        original = CANONICAL.replace("<point_rate>200000</point_rate>",
                                     "<point_rate>20000</point_rate>")
        old_visuals = VISUAL.findall(original)
        updated, reason = patch_model(original, CANONICAL)
        self.assertEqual(VISUAL.findall(updated), old_visuals)
        self.assertEqual(reason, "preserved existing detailed appearance")
        self.assertIn("<point_rate>200000</point_rate>", updated)
        self.assertNotIn("<point_rate>20000</point_rate>", updated)

    def test_previous_box_model_recovers_all_original_visuals(self):
        cube = cube_fixture()
        before = ET.fromstring(cube)
        after_text, reason = patch_model(cube, CANONICAL)
        after = ET.fromstring(after_text)
        self.assertEqual(reason, "restored 56 original Mid360S visual elements")
        self.assertEqual(len(after.findall("model/link/visual")), 56)
        self.assertIsNotNone(after.find("model/link/visual[@name='optical_blue_dome']"))
        self.assertIsNone(after.find("model/link/visual[@name='housing_visual']"))
        self.assertEqual(
            ET.tostring(before.find("model/link/collision")),
            ET.tostring(after.find("model/link/collision")))
        self.assertEqual(
            ET.tostring(before.find("model/link/sensor[@name='imu_sensor']")),
            ET.tostring(after.find("model/link/sensor[@name='imu_sensor']")))

    def test_unknown_custom_visuals_are_never_overwritten(self):
        custom = cube_fixture().replace('name="housing_visual"', 'name="custom_artwork"')
        with self.assertRaisesRegex(ValueError, "Unknown/custom appearance"):
            patch_model(custom, CANONICAL)


if __name__ == "__main__":
    unittest.main()
