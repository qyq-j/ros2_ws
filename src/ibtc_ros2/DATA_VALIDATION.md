# Latest reference/query validation — 2026-11-02

Reference: reference_20261102_175923. Query: query_20261102_180149.
Read-only sqlite3 quick_check: both ok. Required messages deserialized successfully.
No timestamp reversal/duplicates detected in inspected streams; odometry quaternions
normalized and positions finite. Calibration snapshots match.

|Metric|Reference|Query|
|---|---:|---:|
|Recorded wall duration s|121.99|184.33|
|Image header duration s|102.10|166.399|
|Images|1022|1665|
|Odometry/body clouds|1023/1023|1666/1666|
|Body-cloud nearest odom p95 ms|8.28|7.07|
|Body-cloud nearest odom max ms|11.51|15.78|
|Trajectory length m|63.40|67.96|
|Maximum odom translation step m|0.230|0.206|

Images sampled every 50 frames (21 and 34): 640x360, payload sizes valid,
pixel standard deviation at least 41 (not uniformly blank); not a full visual
quality/blur assessment. Camera fx/fy=319.9988246, cx=320.5, cy=180.5, zero distortion.
Sampled clouds have finite XYZ fraction=1.0, max range about30.1m.

BLOCKER: image and IMU headers use simulator time; odometry/body-cloud headers
use Unix/system time. Direct header synchronization cannot associate them.
Source inspection: LIVMapper.cpp stamps odometry and cloud with nh_->now(),
while image callback retains incoming sensor time. No /clock or /tf_static in bags.
Neither a constant offset nor simply relabeling receipt times establishes true
measurement synchronization: simulation/wall durations differ, processing delay
also exists. Need an explicit time-domain conversion/replay strategy and validation.

Assuming a shared unchanged odometry origin, query positions are within2m of
reference positions for89.1% of samples; nearest-distance median0.99m. Reference
last/query first positions differ0.00293m with23.82s between odometry timestamps.
These suggest spatial revisit, but are not independent ground truth, point-cloud
overlap measurements, or iBTC accuracy metrics.

Conclusion: bags are readable and useful, but not directly ready for multimodal
iBTC matching. Do not discard/re-record until a synchronization strategy is chosen.
No iBTC retrieval+ICP success rate was measured. Online pipeline remains incomplete.

## Clock investigation and derived replay inputs

Raw image and raw lidar nearest header difference is exactly0ms for all images
in both recordings. Linear mapping from receipt time to sensor time has maximum
residual4.09s (reference) and4.23s (query); it is not an acceptable synchronization
fix. Pairing odometry to nearest lidar receipt time reuses206/313 lidar matches,
so receipt-time pairing must not be presented as exact acquisition alignment.

Generated separate raw-only replay bags under datasets/ibtc/derived:
- reference_20261102_175923_sensor_time:23507 messages,102.202 sensor seconds.
- query_20261102_180149_sensor_time:38284 messages,166.450 sensor seconds.

Message payloads are copied unchanged; bag indexing uses each raw message header
and all messages are sorted by that timestamp. No original recording was edited.
These outputs omit the incorrectly timestamped frontend outputs. They are inputs
for regenerating odometry, not corrected complete datasets. Keep domain20 and
isolate topics and /clock by remapping during future replay to avoid live nodes.
Enabling use_sim_time alone still stamps frontend processing time, not necessarily
the exact acquisition time: replay latency must be checked before image-pose use.
