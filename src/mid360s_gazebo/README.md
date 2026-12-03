# Gazebo Classic 11 Livox Mid-360S (MB-01A)

**Experimental; not yet compiled or flown.** The purpose is to reproduce the
ROS2 Livox message interface and time units while approximating Mid-360S
geometry and moving-beam acquisition.

## Technical specification and limitations

Official specs: https://www.livoxtech.com/mid-360s/specs

- Dimensions 65 x 65 x 60 mm; mass 265 g; simulated box inertia.
- Horizontal FOV 360 deg; vertical FOV -7..+52 deg.
- Range 0.1..100 m; typical 40 m at 10% reflectivity.
- First return 200,000 points/s; normal frame period 100 ms (10 Hz).
- IMU provided by Gazebo IMU at 200 Hz with approximate Gaussian noise.
- The plugin performs up to 1000 ray intersections per actual 5ms simulation
  slice (200 slices/second), publishing results every 100ms.
- CustomPoint.offset_time is the ACTUAL sim slice time minus frame timebase
  in nanoseconds (5ms resolution); lagged slices are discarded, never backfilled.
- The scan path is an approximate deterministic quasi-nonrepeating curve;
  not Livox optical mirror firmware. Simulated reflectivity=100, tag=0 and
  line=0..3 are placeholders. No real PTP, intensity, multipath or IMU bias.

## ROS2 output (official Livox driver2 schemas)

Default SDF xfer_format=1:

- /livox/lidar : livox_ros_driver2/msg/CustomMsg
- /livox/imu : sensor_msgs/msg/Imu
- frame_id mid360s in both messages.
- CustomMsg.timebase uint64 nanoseconds; header.stamp matches timebase.
- CustomMsg.point_num uint32 equals number of valid returned points.
- CustomPoint.offset_time uint32 nanoseconds relative to timebase.
- CustomPoint x,y,z float32 meters in the sensor frame.
- CustomPoint reflectivity, tag and line uint8.
- Official definitions:
  https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomMsg.msg
  https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomPoint.msg

Optional SDF xfer_format=0 changes /livox/lidar to sensor_msgs/PointCloud2
with fields x,y,z,intensity (float32 offsets 0,4,8,12), tag/line
(uint8 offsets 16,17) and timestamp (float64 offset 18; *relative
nanoseconds*). point_step 26, row_step 26*width, height 1. This is
the upstream driver's packed PointXYZRTLT schema. Never publish both
types at the same name.

For the repository's patched FAST-LIO, default CustomMsg is preferred:
preprocess.lidar_type=1 (AVIA handler accepts CustomMsg and real offset_time).
Do not use old type=5: it zeroes point-relative time. The MID360 type=4
handler infers offset from azimuth and is not suitable as the timing truth.

## Build on your ROS2 Humble / Gazebo Classic 11 WSL2 system

The source is in the new mid360s_gazebo ROS2 package. Build separately:

    cd ~/ros2_ws
    source /opt/ros/humble/setup.bash
    colcon build --packages-select mid360s_gazebo --symlink-install --executor sequential
    source install/setup.bash

Gazebo ROS packages, Gazebo 11 headers and livox_ros_driver2 must be installed.
If missing, install ros-humble-gazebo-ros-pkgs, ros-humble-gazebo-plugins,
ros-humble-gazebo-dev and libgazebo11-dev through apt.

    python3 ~/ros2_ws/src/mid360s_gazebo/tests/test_model_contract.py
    ctest --test-dir ~/ros2_ws/build/mid360s_gazebo -R '^mid360s_model_contract$' --output-on-failure

**The C++ Gazebo plugin has not yet been built on the user's WSL2.** It should
be compiled and inspected there before connecting to PX4 or recording a mission.

## Isolated standalone smoke test

Start a separate Gazebo Classic world with gazebo_ros factory enabled,
then, from a ROS2 sourced shell:

    export GAZEBO_PLUGIN_PATH="$(ros2 pkg prefix mid360s_gazebo)/lib:$GAZEBO_PLUGIN_PATH"
    export GAZEBO_MODEL_PATH="$(ros2 pkg prefix --share mid360s_gazebo)/models:$GAZEBO_MODEL_PATH"
    ros2 run gazebo_ros spawn_entity.py -entity mid360s_trial \
      -file "$(ros2 pkg prefix --share mid360s_gazebo)/models/mid360s_driver_compatible/model.sdf" \
      -x 0 -y 0 -z 1.5

The standalone device is a physical body and may fall; it does NOT attach to
your aircraft. For MB-01A, transplant the model's mid360s link (including its
IMU sensor) and plugin into the actual drone SDF, and add a fixed joint
parent=base_link, child=mid360s. Set link pose to the **actual measured**
translation/rotation. Nominal down-tilt magnitude 7 deg = 0.122173 rad;
sign, yaw and mounting offsets must match real aircraft TF. Delete/disable
the old simulation LiDAR publisher while testing to avoid duplicate topics.

## Validation and FAST-LIO smoke test

    ros2 topic info /livox/lidar --verbose
    ros2 topic info /livox/imu --verbose
    ros2 topic hz /livox/lidar
    ros2 topic hz /livox/imu
    ros2 run mid360s_gazebo verify_mid360s_output \
      --lidar-topic /livox/lidar --imu-topic /livox/imu --frames 10

Preserve original CustomMsg for further replay:

    ros2 bag record -o ~/ros2_ws/records/mid360s_format_trial \
      /clock /livox/lidar /livox/imu /tf /tf_static

Run FAST-LIO as an isolated process, with no PX4 EV output bridge:

    ros2 run fast_lio fastlio_mapping --ros-args \
      --params-file "$(ros2 pkg prefix --share mid360s_gazebo)/config/fastlio_mid360s_sim.yaml" \
      -p use_sim_time:=true

Inspect /Odometry, /cloud_registered, /fastlio/tracking_status,
and /fastlio/runtime_diagnostics before flight integration. Ensure a single
/clock publisher for ROS2 simulation time.

**Important:** the stable inspection_survey record script currently expects
PointCloud2. It is **NOT** ready to record this CustomMsg directly. Use
ros2 bag record above until recorder and offline replay are updated.

## Performance

200,000 Gazebo physics ray intersections per simulated second is expensive,
especially on WSL2 with PX4 and other sensors. To smoke-test output, lower
the model SDF point_rate from 200000 to 20000. This actually produces
~20,000 ray attempts/s, not a simulated 200,000 points/s. Restore 200000
and monitor real-time factor for a fair rate benchmark. Unmatched rays
produce no return, so published point_num may be below nominal ray attempts.


## Optional integration with existing MB-01A survey launch

This feature branch also adds a backwards-compatible launch argument
fastlio_params_file to gnssless_survey_localization.launch.py. Its default
remains the original px4_slam_cpp/config/fastlio_sim.yaml. The new model
requires the alternative profile; merely remapping topics is insufficient.

After confirming CustomMsg and IMU topics in an **unarmed** simulator, the
candidate command is:

    ros2 launch px4_slam_cpp gnssless_survey_localization.launch.py \
      vehicle_model:=MB-01A px4_namespace:=uav_1 \
      use_sim_time:=true \
      fastlio_lidar_topic:=/livox/lidar \
      fastlio_imu_topic:=/livox/imu \
      fastlio_imu_reliable:=false \
      fastlio_params_file:="$(ros2 pkg prefix --share mid360s_gazebo)/config/fastlio_mid360s_sim.yaml"

This launch also starts the PX4 EV bridge and collision-assistance chain.
It must **not** be used to authorize actual flight until independent
LIO/TF/clock/timebase checks and simulation safety tests pass. Do not run
a second FAST-LIO process simultaneously. The old sensor and new plugin
should never publish to the same ROS2 topic concurrently.


## Humble build fix (2026-11-11)

The first WSL2 compilation reached PublishFrame(), but failed because
ROS2 Humble rclcpp::Time has no to_msg() member. Both CustomMsg and
PointCloud2 paths now assign header.stamp.sec and header.stamp.nanosec
explicitly from the integer nanosecond simulation timestamp.

After pulling the latest feature branch, rebuild ONLY the plugin first:

    cd ~/ros2_ws
    source /opt/ros/humble/setup.bash
    colcon build --packages-select mid360s_gazebo --symlink-install       --executor sequential --event-handlers console_direct+
    source install/setup.bash

Run 7 static model/schema regression tests:

    python3 ~/ros2_ws/src/mid360s_gazebo/tests/test_model_contract.py
    ctest --test-dir ~/ros2_ws/build/mid360s_gazebo       -R '^mid360s_model_contract$' --output-on-failure

The earlier Gazebo FindPkgConfig CMake *developer warning* is not the cause
of that failed build. The missing install/mid360s_gazebo/local_setup.bash
is a consequence of the package not installing; do not edit it manually.
Compile/runtime testing on WSL2 is still required before integration.


## 2026-11-11: first FAST-LIO runtime diagnosis

The operator successfully built the plugin and validated the Livox CustomMsg
and IMU. A reduced 20k-ray/s empty-world test produced only ~430 valid
returns/frame. FAST-LIO completed IMU initialization but repeatedly reported
No Effective Points / insufficient lidar constraints / LIDAR_UPDATE_REJECTED,
and retained ~185 history points. This is consistent with an extremely sparse
or degenerate geometric scene, not proof of a time sync error.

New separate test world: worlds/mid360s_constraint_room.world. This is an
asymmetric 12x8m enclosed geometry with ceiling, walls, columns, obstacles
and Gazebo collision surfaces. It never modifies an existing MB-01A scene.

### Isolated room test (run after rebuild to install the new world)

All terminals must source ROS2/workspace and use ROS_DOMAIN_ID=16 and
GAZEBO_MASTER_URI=http://127.0.0.1:11356. Stop only the previous isolated
test gzserver instance before restarting this new test world:

    gzserver --verbose -s libgazebo_ros_init.so -s libgazebo_ros_factory.so \
      "$(ros2 pkg prefix --share mid360s_gazebo)/worlds/mid360s_constraint_room.world"

Spawn a DYNAMIC device at (0,0,1.53), resting on the central physical pedestal. Do not set model static=true, because that can invalidate the expected stationary IMU specific force:

    cp "$(ros2 pkg prefix --share mid360s_gazebo)/models/mid360s_driver_compatible/model.sdf" /tmp/mid360s_room_smoke.sdf
    sed -i -e 's#<point_rate>200000</point_rate>#<point_rate>20000</point_rate>#' /tmp/mid360s_room_smoke.sdf
    ros2 run gazebo_ros spawn_entity.py -entity mid360s_room_test \
      -file /tmp/mid360s_room_smoke.sdf -x 0 -y 0 -z 1.53

    ros2 run mid360s_gazebo verify_mid360s_output --frames 10 --timeout-s 60
    ros2 topic echo /livox/imu --field linear_acceleration --once

After the device settles onto the pedestal, stationary IMU acceleration
norm should be near 9.81 m/s^2 (specific force). If near zero or oscillating
strongly, fix the physical fixture before tuning FAST-LIO. This avoids using
a massless/static-object IMU as a false calibration reference.

Start FAST-LIO only after checking sufficient returns and correct IMU
specific force. Use another terminal to inspect ROS2 discovery:

    pgrep -af 'fastlio_mapping|gzserver'
    ros2 node list
    ros2 topic list -t | grep -E 'livox|Odometry|fastlio|Laser_map|cloud_registered'
    ros2 topic echo /fastlio/tracking_status --field data --once
    ros2 topic echo /fastlio/runtime_diagnostics --field data --once

If tracking/runtime topics vanish completely, first confirm that the
FAST-LIO process remains alive and the second terminal has the same
ROS_DOMAIN_ID and RMW. Geometric degeneracy alone does not delete ROS2
publishers. Never disable outlier-rejection thresholds merely to make
TRACKING_OK appear in an empty room.

## 2026-11-11: why FAST-LIO remains in WAIT_IMU_INITIALIZATION

During the enclosed-room run, valid lidar returns rose to 2000/frame at
20k ray queries/s with 95 ms point-time span and no format errors. However,
the sampled IMU acceleration was (0.0041, -0.0056, 7.8627) m/s2, norm
about 7.8627 m/s2. This is about 1.944 m/s2 below standard gravity.

The repository's FAST_LIO/src/IMU_Processing.hpp, with
mapping.imu_initialization_min_duration_s=1.0, calls Reset() for any
IMU sample whose acceleration norm differs from G_m_s2 by > 0.5 m/s2
or whose gyro norm is > 0.05 rad/s. Thus persistent 7.86 m/s2 data
prevent initialization independent of lidar point count. The observed
single IMU sample is NOT sufficient proof of a persistent sensor bias;
the dynamic model may have been moving or colliding on its pedestal.

The verify_mid360s_output tool now reports stationary_imu_gate using the
last 1.0 second of data, including acceleration/gyro norm medians, extrema
and the number of rejected samples. Use a longer observation window:

    ros2 run mid360s_gazebo verify_mid360s_output --frames 50 --timeout-s 90

Look for stationary_imu_gate.status=STATIONARY_GATE_PASS. A status of
REJECTED_BY_FASTLIO_STATIONARY_GATE indicates persistent acceleration
or gyro violations; inspect Gazebo model pose and angular movement before
changing FAST-LIO configuration. INSUFFICIENT_WINDOW
means not enough IMU timestamps were collected over a full second.

Do NOT reduce FAST-LIO's gravity threshold, disable stationary
initialization, or rewrite the acceleration stream to 9.81: this conceals
simulation kinematics errors and invalidates later odometry comparisons.

If a dynamic sensor on the support pedestal cannot settle, test on a
larger flat support with realistic friction/damping and inspect Gazebo
world gravity. Static=true is appropriate only for an *isolated*
message/IMU control experiment, not proof of a dynamics-faithful sensor.

## 2026-11-11: world-anchored static-IMU isolation test

Operator observed 2,000 valid points/frame, 95ms point-time span,
and a 1s window with 201/201 IMU samples failing the FAST-LIO
stationary initialization gate. Acceleration median was 9.809m/s2
(range 7.819..12.001); gyro median was 0.1011rad/s (limit 0.05).
Gazebo model pose was almost unchanged over two seconds, but this
does NOT rule out high-frequency contact jitter from the pedestal.

The validator now reports rejected_acceleration_samples and
rejected_gyro_samples separately; these identify which signal violates
the native initialization gate.

A separate model test fixture is included:
models/mid360s_driver_compatible/world_anchor_test.sdf.
It uses a FIXED JOINT between a non-static sensor link and the world.
Gazebo Classic permits a joint with parent=world. This eliminates
contact constraints while retaining the IMU sensor plugin. It is a
diagnostic fixture ONLY and must never be attached to a flying vehicle.
The original model.sdf contains no world anchor.

Run in an independent test Gazebo master (ROS_DOMAIN_ID=16). Keep the
enclosed world loaded, but stop any previous standalone FAST-LIO before
switching to the new fixture. Delete the previous room sensor first
to ensure there is only one /livox/imu and one /livox/lidar publisher:

    ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \
      "{name: mid360s_room_test}"

    ros2 run gazebo_ros spawn_entity.py -entity mid360s_anchor_test \
      -file "$(ros2 pkg prefix --share mid360s_gazebo)/models/mid360s_driver_compatible/world_anchor_test.sdf" \
      -x 0 -y 0 -z 1.70

Observe the static window (50 lidar frames ~5s):

    ros2 run mid360s_gazebo verify_mid360s_output --frames 50 --timeout-s 90

Expected stationary gate status is STATIONARY_GATE_PASS, with gyro
and accelerometer failure counts both zero, if physics/IMU plugins
generate physically valid stationary specific force. Not guaranteed:
actual behavior must be confirmed in Gazebo Classic 11.

If the anchored sensor STILL reports gyro ~0.1rad/s, inspect raw IMU
and the Gazebo IMU plugin/noise/physics. If it passes, the earlier
floor-pedestal contact dynamics were the likely cause. Do not change
FAST-LIO initialization thresholds or inject synthetic gravity.

Only after the static IMU gate passes should FAST-LIO be restarted
using fastlio_mid360s_sim.yaml, checking IMU Initial Done and
consistent TRACKING_OK without runaway rejected_updates.


## 2026-11-11: 120s intermittent constraint acceptance A/B test

Operator report from isolated, world-anchored Mid360S + 20k rays/s:
- 123 TRACKING_OK and 122 DEGRADED status-change messages in 120s.
- rejected_updates remained 6 -> 6; no newly rejected large state update.
- This is not continuous tracking: status() in laserMapping.cpp publishes
  only on CHANGE, so transition counts are not frame success ratios.
- MappingGuard::constrained() requires effective >=20 and
  effective/downsampled >=0.05; failure causes DEGRADED and suppresses
  that scan's mapped odometry/update, even without rejected_updates growth.

New isolated dense A/B config fastlio_mid360s_dense_test.yaml retains
the same CustomMsg, IMU, degeneracy ratio, all initialization parameters,
minimum effective constraints, update rejection, and safety watchdog;
ONLY changes point_filter_num=4 -> 1 and both voxel leaves 0.30 -> 0.20m.
This is an observability experiment, NOT a validated operational profile.

For an A/B test, run exactly one FAST-LIO process at a time, reinitialize
its map on each profile switch, and do not connect test odometry to PX4:

    ros2 run fast_lio fastlio_mapping --ros-args \
      --params-file "$(ros2 pkg prefix --share mid360s_gazebo)/config/fastlio_mid360s_dense_test.yaml" \
      -p use_sim_time:=true

Repeat the 120s status and runtime record; compare status transitions,
the slope of rejected_updates, /Odometry intervals, processing_ms,
and the /cloud_effected output (only emitted on accepted updates).
Do not lower min_effective_points=20, min_effective_ratio=0.05,
or disable degeneracy detection to force TRACKING_OK.

If the dense profile improves stability: investigate ray distribution,
point_filter_num, voxel leaf, geometric coverage and actual ray rate.
If not: instrument FAST-LIO correspondence rejection reasons (fewer than
5 near map neighbors, neighbor max squared distance >5m2, plane fit
residual >0.1m, residual score <=0.9) and verify sensor/model extrinsics.
Continue to treat these as separate from global relocalization/PGO issues.

## 2026-11-11: denser-filter A/B did NOT improve constraint stability

From 120s tests (status() publishes only when status changes):
- A: TRACKING_OK 123, DEGRADED 122, rejected_updates delta 0.
- B: TRACKING_OK 180, DEGRADED 178, rejected_updates delta 0.
These are *status transitions*, not per-scan failure percentages.
More input points from point_filter_num=1 and voxel 0.20m did NOT
fix the intermittent loss of valid scan-matching constraints. It may
worsen relative acceptance with the same 5% constraint ratio gate.
Do not adopt dense B as a flight configuration based on these results.

Source inspection: MappingGuard::constrained requires effective>=20 and
effective/downsampled>=0.05. The rejected_updates counter covers a
DIFFERENT class of EKF update rejection, so zero delta does not prove
good point-to-plane matching.

Read-only FAST-LIO instrumentation added on this experimental branch.
After building fast_lio, /fastlio/runtime_diagnostics includes:
  constraint_pass_frames, constraint_fail_frames,
  last_constraint_effective, last_constraint_total,
  last_constraint_ratio, last_constraint_reason.
Possible reasons are EFFECTIVE_POINTS_BELOW_MIN,
EFFECTIVE_RATIO_BELOW_MIN, NO_DOWNSAMPLED_POINTS, GUARD_STOPPED or PASS.
This does NOT change the guard, EKF, pointcloud, or map. Its counters
are process-lifetime accumulations; compare deltas over equal windows.

Build only the changed ROS2 FAST-LIO package in WSL2:

    cd ~/ros2_ws
    colcon build --packages-select fast_lio --symlink-install \
      --executor sequential --event-handlers console_direct+
    source install/setup.bash

Restart a single FAST-LIO process with original baseline profile A:

    ros2 run fast_lio fastlio_mapping --ros-args \
      --params-file "$(ros2 pkg prefix --share mid360s_gazebo)/config/fastlio_mid360s_sim.yaml" \
      -p use_sim_time:=true

Then capture runtime diagnostics at least twice, ~30 seconds apart.
Differentiate points below minimum vs ratio below minimum. If few
effective points even with large downsampled count, next instrument
point-to-plane rejection by nearest-neighbor availability / distance,
plane fit and residual. Keep min_effective_points and ratio untouched.

## 2026-11-11: zero effective correspondences, investigate each matching gate

After rebuilding with the first constraint counters, the operator measured
constraint_pass_frames=1 and constraint_fail_frames=410, then 531.
Both valid snapshots showed last_constraint_effective=0 despite
last_constraint_total=161 and 142, with last_constraint_reason=
EFFECTIVE_POINTS_BELOW_MIN. That proves the cloud was not empty; it does
NOT distinguish zero geometric correspondences from a later zero-rank
observability rejection. The occasional empty grep outputs are not
evidence that the counters are zero; first confirm a fresh diagnostics
message and that the node has been rebuilt.

A second, read-only FAST-LIO matching funnel has been instrumented:
- match_map_valid: size of local map used for neighbor search
- match_search_enabled: whether nearest search ran in latest ESKF iteration
- match_nn_insufficient: fewer than NUM_MATCH_POINTS nearby map neighbors
- match_nn_distance: 5th-neighbor squared distance >5m2
- match_plane_failed: plane fit failed with residual threshold 0.1m
- match_score_failed: post-fit score <=0.9
- match_selected: matched points surviving filters
- match_unclassified: no fresh nearest search or no matching stage tagged
- match_before_rank: correspondences before pose observability projection
- match_observability_rank: retained pose rank (0 means rejection)

These are per-latest-ESKF-iteration snapshots. Aggregate
constraint_pass_frames / constraint_fail_frames are per processed scan.
Do not interpret last_* snapshots as totals over 120 seconds.

Rebuild fast_lio after pulling this branch:

    cd ~/ros2_ws
    source /opt/ros/humble/setup.bash
    colcon build --packages-select fast_lio mid360s_gazebo \
      --symlink-install --executor sequential --event-handlers console_direct+
    source install/setup.bash

Restart exactly ONE FAST-LIO node with baseline config A, then inspect:

    ros2 topic echo /fastlio/runtime_diagnostics --field data --once \
      | tr ' ' '\\n' | grep -E '^(constraint_|last_constraint_|match_)'

Expected classification:
- match_before_rank=0 and many match_nn_insufficient: map sparse,
  ray distribution insufficient for local nearest-neighbor matching.
- match_before_rank=0 and many match_nn_distance: map coverage/position
  overlap or predicted pose alignment fails the distance gate.
- many match_plane_failed: local geometry is not plane-consistent or
  0.1m fit rejection is too frequent; validate geometry/noise first.
- many match_score_failed: large point-to-plane error or pose drift.
- match_before_rank>0 but match_observability_rank=0: Jacobian rank
  / eigen-conditioning rejection after collecting correspondences.

Don't lower min_effective_points or min_effective_ratio, disable the
rank guard, add synthetic stationary odometry to PX4, or merge the
diagnostic branch into the stable MB-01A branch without runtime tests.


## 2026-11-11: MB-01A direct replacement of model://mid360s

MB-01A.sdf and MB-01A.sdf.jinja both include model://mid360s, at
0.08 0 0.08 0 0.122173048 0 per vehicle_mounts.json. They are
external Gazebo model files, not in ego_upgrade GitHub repository.
Do NOT add a second sensor include or repeat the +7-degree pitch.

Drop-in SDF shipped under templates/mb01a_mid360s_dropin.sdf:
- model name = mid360s; link name = mid360s (preserves scoped joint names)
- ROS Livox CustomMsg on /livox/lidar, one IMU on /livox/imu
- old imu_sensor sensor name retained; old ray sensor removed
- no world anchor; initial ray attempts/s only 20,000

WSL2 installation after rebuilding package (stop PX4 Gazebo first):

    find "$HOME" -type f \( -path '*/models/MB-01A/MB-01A.sdf' \
      -o -path '*/models/mid360s/model.sdf' \) -print 2>/dev/null
    MODELS_DIR=/actual/absolute/path/to/models
    test -f "$MODELS_DIR/MB-01A/MB-01A.sdf"
    test -f "$MODELS_DIR/mid360s/model.sdf"
    BACKUP="$MODELS_DIR/mid360s/model.sdf.bak.$(date +%Y%m%d_%H%M%S)"
    cp -a "$MODELS_DIR/mid360s/model.sdf" "$BACKUP"
    cp "$(ros2 pkg prefix --share mid360s_gazebo)/templates/mb01a_mid360s_dropin.sdf" \
      "$MODELS_DIR/mid360s/model.sdf"

Launch the usual PX4 MB-01A Gazebo instance with:

    export GAZEBO_PLUGIN_PATH="$(ros2 pkg prefix mid360s_gazebo)/lib:${GAZEBO_PLUGIN_PATH:-}"

Do not copy the standalone world_anchor_test.sdf to an aircraft.
Preserve the original MB-01A parent SDF, joints, camera mounts and
the existing mid360s/model.config. Confirm the actual parent fixed
joint child is mid360s before applying this template. Ensure there is
only one /livox/lidar and one /livox/imu publisher. Test on the real
MB-01A PX4 simulation ROS Domain, not isolated test domain 16.

Start standalone FAST-LIO in unarmed SITL with fastlio_mid360s_sim.yaml
after confirming /livox/lidar and /livox/imu, and never start a second
FAST-LIO instance or send its output to PX4 before validation.

IMPORTANT: manual_collision_assist.launch.py currently depends on
Gazebo LaserScanStamped (gazebo_obstacle_rays) produced by the OLD
ray sensor, and inspection_survey.py currently records PointCloud2.
Replacing the sensor removes those data sources. A tested one-way
CustomMsg -> PointCloud2 converter / avoidance adaptation and updated
recording schema are required before manual flight, autonomous
inspection or full gnssless_survey_localization.launch.py integration.
Do not assume the CustomMsg works with those consumers directly.

Rollback: stop MB-01A Gazebo, restore backup to
$MODELS_DIR/mid360s/model.sdf, then restart old simulation launch.
