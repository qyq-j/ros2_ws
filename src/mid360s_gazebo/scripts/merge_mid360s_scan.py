#!/usr/bin/env python3
"""Patch only the scanner on the existing Mid360S SDF.

If a previous whole-file replacement reduced the appearance to two primitives,
restore the original 56 visual elements from the MB-01A canonical model.
Otherwise preserve every existing visual tag byte-for-byte.
"""
from __future__ import annotations

import argparse
import re
import xml.etree.ElementTree as ET
from pathlib import Path

VISUAL = re.compile(r"(?m)^[ \t]*<visual\b[^>]*>.*?^[ \t]*</visual>[ \t]*\n?", re.S)
SCANNER = re.compile(
    r"(?m)^[ \t]*<plugin\s+name=[\"']mid360s_livox_ros2[\"'][^>]*>.*?"
    r"^[ \t]*</plugin>[ \t]*\n?", re.S)
LEGACY_LASER = re.compile(
    r"(?m)^[ \t]*<sensor\s+name=[\"']laser[\"'][^>]*>.*?"
    r"^[ \t]*</sensor>[ \t]*\n?", re.S)
NAME = re.compile(r"<visual\s+name=[\"']([^\"']+)[\"']")


def patch_model(original: str, canonical: str) -> tuple[str, str]:
    before = ET.fromstring(original)
    source = ET.fromstring(canonical)
    old_model, canonical_model = before.find("model"), source.find("model")
    if old_model is None or canonical_model is None:
        raise ValueError("SDF must contain one model")
    if old_model.get("name") != "mid360s" or canonical_model.get("name") != "mid360s":
        raise ValueError("Only model://mid360s may be patched")
    if old_model.find("link[@name='mid360s']") is None:
        raise ValueError("Existing Mid360S link name differs")
    if canonical_model.find("link[@name='mid360s']") is None:
        raise ValueError("Canonical Mid360S link absent")
    originals = VISUAL.findall(original)
    reference = VISUAL.findall(canonical)
    names = [NAME.search(v).group(1) for v in originals]
    source_names = [NAME.search(v).group(1) for v in reference]
    if len(reference) != 56 or "optical_blue_dome" not in source_names:
        raise ValueError("Expected complete 56-part Mid360S appearance template")
    if len(names) != len(set(names)):
        raise ValueError("Duplicate visual element names")
    scanner = SCANNER.findall(canonical)
    if len(scanner) != 1:
        raise ValueError("Expected one canonical ray scanner plugin")

    result = original
    if "optical_blue_dome" in names and "housing_aluminum_body" in names:
        appearance = "preserved existing detailed appearance"
    elif set(names).issubset({"housing_visual", "optical_ring"}) and len(names) <= 2:
        # Repair the box-like SDF written by the previous replacement script.
        # Keep original link, IMU, collision, inertia and aircraft joint.
        result = VISUAL.sub("", result)
        marker = re.search(r"(?m)^[ \t]*<sensor\s+name=[\"']imu_sensor[\"']", result)
        if marker is None:
            raise ValueError("Can't locate IMU; refusing visual restoration")
        result = result[:marker.start()] + "".join(reference) + result[marker.start():]
        appearance = "restored 56 original Mid360S visual elements"
    else:
        raise ValueError("Unknown/custom appearance: refuse to overwrite visuals")

    # Drop only the known redundant legacy lidar sensor if present.
    result = LEGACY_LASER.sub("", result)
    old_scan = SCANNER.findall(result)
    if len(old_scan) > 1:
        raise ValueError("Multiple scanner plugins")
    if old_scan:
        result = SCANNER.sub(scanner[0], result, count=1)
    else:
        end = result.rfind("</model>")
        if end < 0:
            raise ValueError("Missing </model>")
        result = result[:end] + scanner[0] + "  " + result[end:]

    final = ET.fromstring(result)
    model = final.find("model")
    link = model.find("link[@name='mid360s']")
    if link is None or link.find("sensor[@name='imu_sensor']") is None:
        raise ValueError("Sensor link or IMU lost")
    if len(link.findall("visual")) != 56:
        raise ValueError("Mid360S visual restoration incomplete")
    plugins = model.findall("plugin[@name='mid360s_livox_ros2']")
    if len(plugins) != 1 or plugins[0].get("filename") != "libmid360s_gazebo_plugin.so":
        raise ValueError("Scanner plugin mismatch")
    for key, value in {
        "link_name": "mid360s",
        "xfer_format": "1",
        "lidar_topic": "/livox/lidar",
        "point_rate": "200000",
        "slice_rate_hz": "200",
        "frame_rate_hz": "10",
    }.items():
        if plugins[0].findtext(key) != value:
            raise ValueError(f"Scanner parameter {key} mismatch")
    if link.find("sensor[@name='laser']") is not None:
        raise ValueError("Legacy laser not removed")
    return result, appearance


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True, type=Path)
    ap.add_argument("--existing", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()
    patched, appearance = patch_model(
        args.existing.read_text(), args.source.read_text())
    args.output.write_text(patched)
    print(f"PATCH_OK: {appearance}; scanner=360x59 ray raster; type=Livox CustomMsg")


if __name__ == "__main__":
    main()
