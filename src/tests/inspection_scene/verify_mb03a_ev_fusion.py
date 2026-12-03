#!/usr/bin/env python3
"""Read-only ULog CSV regression: compare the EKF's EV height observation to
the same-timestamp vehicle_visual_odometry. No ROS, PX4 or third-party packages.
Run with --expect reproduce for the original log and --expect clean for new SITL.
"""
import argparse
import bisect
import csv
import io
import json
import math
import zipfile


def rows(archive, name):
    with archive.open(name) as stream:
        return list(csv.DictReader(io.TextIOWrapper(stream, encoding="utf-8", newline="")))


def inspect(source):
    result = {"matched_samples": 0, "conflicting_samples": 0,
              "max_height_disagreement_m": 0., "largest_ev_gap_s": 0., "windows": []}
    with zipfile.ZipFile(source) as archive:
        names = set(archive.namelist())
        windows = sorted({n.split("/")[0] for n in names if n.startswith("reset_") and "/" in n})
        if not windows:
            raise RuntimeError("No reset windows; use ULog extractor to generate diagnostics")
        for window in windows:
            ev_name = f"{window}/vehicle_visual_odometry_0.csv"
            aid_name = f"{window}/estimator_aid_src_ev_hgt_0.csv"
            if ev_name not in names or aid_name not in names:
                raise RuntimeError(f"Missing EV CSV topics in {window}")
            ev = sorted((int(r["timestamp_sample"]), float(r["position[2]"]))
                        for r in rows(archive, ev_name))
            aid = [(int(r["timestamp_sample"]), float(r["observation"]), float(r["time_rel_event_s"]))
                   for r in rows(archive, aid_name)]
            if not ev or not aid:
                raise RuntimeError("Missing EV samples")
            stamps = [s[0] for s in ev]
            gap = max(((b-a)*1e-6 for a, b in zip(stamps, stamps[1:])), default=0.)
            result["largest_ev_gap_s"] = max(result["largest_ev_gap_s"], gap)
            conflicts = []
            for sample, observation, relative in aid:
                if not math.isfinite(observation):
                    continue
                index = bisect.bisect_left(stamps, sample)
                candidates = [ev[i] for i in (index-1, index) if 0 <= i < len(ev)]
                nearest = min(candidates, key=lambda row: abs(row[0]-sample))
                if abs(nearest[0]-sample) > 60000: # >60ms: cannot compare same source
                    continue
                diff = abs(observation-nearest[1])
                result["matched_samples"] += 1
                result["max_height_disagreement_m"] = max(result["max_height_disagreement_m"], diff)
                if diff > 1.0:
                    result["conflicting_samples"] += 1
                    conflicts.append({"event_s": relative, "aid_m": observation,
                                      "uorb_m": nearest[1], "disagreement_m": round(diff, 3)})
            result["windows"].append({"window":window, "largest_ev_gap_s":round(gap,3),
                                       "conflicts":conflicts[:5], "conflict_count":len(conflicts)})
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("diagnostics_zip")
    parser.add_argument("--expect", choices=["reproduce", "clean"], required=True)
    args = parser.parse_args()
    result = inspect(args.diagnostics_zip)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    if result["matched_samples"] < 20:
        raise SystemExit("FAIL insufficient paired EV samples")
    bad = result["conflicting_samples"] > 0
    if bad == (args.expect == "reproduce"):
        print("PASS: " + args.expect)
    else:
        raise SystemExit("FAIL: EV source inconsistency expectation not met")


if __name__ == "__main__":
    main()
