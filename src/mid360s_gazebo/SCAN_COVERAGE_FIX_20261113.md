# MB-01A Mid360S Gazebo: simple rays + Livox CustomMsg (2026-11-13)

This candidate branch replaces the simulated Livox **nonrepeating optical path**
with a simple Gazebo physics **ray raster**. Only the output message structure
and sensor interfaces are aligned with Mid360S/Livox ROS Driver 2.
The ray direction distribution intentionally does not reproduce vendor optics.

## Behavior

- Horizontal emission: 360°, full circle in **each** 0.1-second frame.
- Vertical emission: **-7° to +52°**, a 59° envelope. Both limits included.
- Uniform angular raster: approximately square angular cells; direction law
  repeats in every frame, and does NOT rely on accumulated scans.
- The MB-01A drop-in SDF defaults to **200,000 ray attempts/s**,
  **10 frames/s**, with **200 simulation time slices/s**.
- Actual Gazebo RayShape intersections yield XYZ points in the sensor frame.
  Only **hit** returns go to FAST-LIO. Missed rays are not made into points.
- The existing side-channel ray evidence is left untouched and does NOT
  imply that unobserved directions are collision-free.

## Output compatibility

| Interface | Output | Remarks |
| --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/msg/CustomMsg` | Same message type and field layout as hardware |
| `header.stamp` / `timebase` | First valid return's scan timestamp | The same nanosecond timebase |
| `point_num` | Number of valid returned points | May be less than attempted rays |
| `points[].offset_time` | Nanoseconds since `timebase` | Real Gazebo 5ms slice stamps, **not** fabricated per-ray timestamps |
| `points[].x,y,z` | Sensor-local hit coordinates in meters | Ready for FAST-LIO |
| `points[].reflectivity,tag,line` | Present, correctly typed | Reflectivity is currently a placeholder (100), tag=0, line cycles 0..3; NOT realistic intensity or line physics |
| `/livox/imu` | `sensor_msgs/msg/Imu` | Existing Gazebo ROS IMU, 200Hz with acceleration in SI units |

The actual hardware's scan optical law, multiple returns and reflectance are
out of scope. For hardware-to-simulation algorithm tests, prioritize ROS schema,
full instant FOV, scan cadence and pose/IMU timestamps. PointCloud2 mode is
retained for compatibility but FAST-LIO should consume CustomMsg directly.

## Build/check safely

The fix is on branch `fix/mid360s-single-frame-coverage-20261113`,
based on `MB-01A`. It has **not** been merged into MB-01A.

```bash
cd ~/ros2_ws/src/ego_upgrade
git fetch github fix/mid360s-single-frame-coverage-20261113
# If you already use local branch sim_mid360s_ray, update it instead:
git switch sim_mid360s_ray
git merge --ff-only github/fix/mid360s-single-frame-coverage-20261113
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select mid360s_gazebo
source install/setup.bash
ctest --test-dir build/mid360s_gazebo --output-on-failure
```

The C++ geometry test checks **both** 200k/s and 20k/s ray budgets:
all 432 coarse angular cells (36 azimuth x 12 elevation) should be
emitted within a single 0.1s frame, before physics occlusion.

The replacement template is copied from the full 56-visual Mid360S
model in `2023106256/PX4-SITL_gazebo-classic`, `MB-01A` branch: silver
body, dark heat-sink fins, ring and blue optical dome. **Do not install a
simplified box appearance again.** The guarded installer preserves all 56
visuals if the detailed model is already installed. If a previous installer
replaced them with the two primitive `housing_visual` / `optical_ring`
shapes, it restores the original 56 visuals. Other custom appearances are
rejected, not overwritten.

It updates the scanner plugin in the existing `models/mid360s/model.sdf`
without replacing the aircraft model, sensor link, collision or IMU.
The aircraft `model://mid360s` fixed joint and its existing pitch remain
unchanged; do not apply another rotation. Stop Gazebo before running:

```bash
bash ~/ros2_ws/src/ego_upgrade/mid360s_gazebo/scripts/install_mb01a_dropin.sh
```

The installer checks the aircraft model, prepares an appearance-preserving
patched SDF, compares it with the installed version, creates a timestamped
backup and atomically installs the patch. If the installed model was already
detailed, its `<visual>` blocks are preserved byte-for-byte. The new plugin
must be on the Gazebo plugin search path before restarting gzserver.

## Runtime acceptance criteria

1. `ros2 topic info /livox/lidar -v`: a **single** CustomMsg publisher.
2. `ros2 topic hz /livox/lidar`: approx. 10Hz **simulation time**;
   `ros2 topic hz /livox/imu`: approx. 200Hz (subject to real-time factor).
3. `ros2 topic echo /livox/lidar --field point_num`:
   compare **hit returns** with actual hardware, not ray attempts.
   In a sufficiently enclosed test volume the full-rate configuration
   has a nominal upper bound of 20k returns per 0.1-second frame.
4. In RViz, display converted `/livox/lidar_points` at Decay Time 0,
   with fixed frame set to the radar frame. Confirm continuous 360°
   distribution and -7°..+52° sensor-frame vertical coverage.
   The MB-01A mount pitch changes **body-frame** envelope by about 7°.
5. Verify `/Odometry`, `/fastlio/tracking_status`, IMU initialization,
   and timebase/offset monotonicity without relaxing LIO safety gates.

At 200k CPU ray intersections per second Gazebo Classic may run substantially
slower than real time. For build and geometry smoke tests temporarily set
`point_rate=20000` (still full FOV, but ~2k attempts/frame).
Do not mistake a slowed Gazebo real-time factor or clipped geometry for a
message-schema problem.

This change has not yet been tested inside the user's Gazebo installation;
the standalone pattern test does not cover physics, CPU, sensor occlusion,
IMU time synchronization or flight tracking.
