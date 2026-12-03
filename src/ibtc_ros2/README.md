# iBTC ROS2 port — integration in progress

LATEST: frontend and global relocalization now launch separately. Use
[SPLIT_START.md](SPLIT_START.md), `mapping_frontend.launch.py` and
`global_relocalization.launch.py`. The old combined online_test entry is disabled.
New pipeline supports MB-01A calibration, sensor-time windows and optional localizer
initialization; earlier online notes below are historical.

Online diagnostic node is now available: `ros2 launch ibtc_ros2 online_test.launch.py`.
See [ONLINE_TEST.md](ONLINE_TEST.md) for complete simulator/frontend/iBTC commands,
RViz setup and limitations. It loads the reference once, accepts live raw images
and world clouds with native sensor-time EVO poses, and publishes diagnostic
candidate/verified poses. It does not control the aircraft, broadcast TF, or
hand off to localizer. Offline experiment notes below describe earlier stages.

2026-11-03 correction: previous v1-v3 experiments used annotated `/rgb_img`
and processing-time poses and are not valid visual performance benchmarks.
New replays correct Pcl to [0, -0.06, -0.112] and save the frontend's native
sensor-time EVO trajectory as sensor_time_poses.txt. New exports require
`--sensor-bag PATH_TO_SENSOR_TIME_BAG` and read original raw camera images.
Old replay directories intentionally fail export without that trajectory.
Regenerate both reference and query before evaluating; do not mix old/new data.

This package builds the genuine official iBTC core from
`../../external/iBTC/iBTC` (upstream commit 9f3bf49). The original repository
and FAST-LIVO2 are not modified. Build-tree adaptation removes ROS1 visualization
helpers and updates Ceres quaternion manifold APIs. Upstream GPL-2.0 applies.

Status: core library, raw-sensor replay preparation, image/pose/depth association,
and an experimental offline reference/query iBTC + ICP evaluator.
No map->odom TF or flight commands
are published. Do not substitute this package for the working BTC localizer yet.

Build with `colcon build --base-paths src --packages-select ibtc_ros2`.
Run the core test after sourcing install: `ros2 run ibtc_ros2 ibtc_core_smoke`.
That test exercises upstream BRIEF extraction on a deterministic synthetic image;
it does not prove place recognition, camera pose alignment or map accuracy.

Outstanding integration: visual association quality, multimodal descriptor database
persistence (currently rebuilt once at startup), and tracking handoff.
Full RGB PCD files alone do not contain the
historical images and camera poses required for this pipeline.

Capture reference and query bags with the existing script:
`bash ~/indoor_uav_ws/src/uav_global_localization/tools/record_ibtc_session.bash reference`
and separately with `query`, with FAST-LIVO2 already running. Stop recording with
Ctrl+C after each manually flown route. The latest reference/query recordings
are selected in `test_sessions.yaml`.

## Offline evaluation (2026-11-02)

Original bags had incompatible image and frontend time domains. New bags in
`datasets/ibtc/derived` use sensor header time for playback. FAST-LIVO2 is replayed
with simulated time and fully remapped input/output topics; original sources,
recordings and saved maps are not changed. Domain remains 20. Frontend PCD saves
are disabled in the generated replay configuration.

`tools/export_offline.py REPLAY_DIR CALIBRATION_DIR` creates a new `offline`
directory (refuses overwrite): 2-second world point-cloud submaps, four images
per submap, interpolated published IMU poses, camera projection, z buffer,
Harris corners with LiDAR depth within two pixels. This is an experimental
adapter, not an exact reproduction of the upstream image frontend. The upstream
BRIEF extraction, geometric/visual triangle generation, retrieval and RANSAC
are used, followed by PCL ICP. Camera extrinsics follow the existing FAST-LIVO2
configuration; their physical correctness has not been independently calibrated.

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
export ROS_DOMAIN_ID=20
REF=~/indoor_uav_ws/datasets/ibtc/derived/reference_20261102_175923_frontend_20261102_195427/offline/frames.txt
QUERY=~/indoor_uav_ws/datasets/ibtc/derived/query_20261102_180149_frontend_20261102_195809/offline/frames.txt
RESULT=~/indoor_uav_ws/datasets/ibtc/derived/ibtc_eval_$(date +%Y%m%d_%H%M%S).csv
ros2 run ibtc_ros2 ibtc_offline_eval \
  ~/indoor_uav_ws/external/iBTC/iBTC/config/config_avia_drone.yaml \
  "$REF" "$QUERY" "$RESULT"
python3 ~/indoor_uav_ws/src/ibtc_ros2/tools/summarize_eval.py "$RESULT"
```

Queries are never inserted in the reference database. CSV `accepted` means only
single-query threshold pass: plane score >=0.3, ICP convergence, >100 inliers,
overlap >=0.6 within 0.5 m, inlier squared-distance mean <=0.1 m². It is NOT a
tracking health flag, ground-truth correctness or flight-ready initialization.
The summary also checks three independent windows causally (0.5 m / 5 degrees,
8-window lookback); this diagnostic does not publish any pose or TF.

Build-tree fixes additionally protect the upstream shared visual matching pair
with its existing mutex. The upstream `is_rgb_case` output is never assigned in
this revision; this adapter derives branch statistics from actual inlier types.
Keep v1/v2 results as diagnostics; v1 visual-branch counts are invalid.
