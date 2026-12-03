# MB-01A permanent localization, Position CP and independent survey preview

One permanent LIO/EV/TF owner and one Position-only horizontal obstacle bridge.
No task starts/stops LIO or CP. CP is active only with fresh PX4 POSCTL status;
OFFBOARD and other modes put it in standby: no scan projection or obstacle
distance output, keep lightweight DDS subscriptions and short attitude buffer
for immediate pilot takeover. Never change PX4 modes or parameters from CP.

| Mode | LIO/EV | Internal LIO history | CP | Independent preview |
|---|---|---|---|---|
| Position manual | on | off | active on fresh data | off |
| First survey in Position | on | off | active on fresh data | on |
| Offline rebuild | isolated LIO, no EV | on | none in replay | off |
| Inspection OFFBOARD | same LIO/EV | off | standby | off |
| Pilot takeover to Position | same LIO/EV | off | automatically active after fresh scan | off |
| Other/stale mode | same LIO/EV | off | standby | off |

Source Humble/workspace, set ROS_DOMAIN_ID=6, RMW_IMPLEMENTATION=rmw_fastrtps_cpp.
Start PX4/Agent using the verified GNSS-denied SITL configuration.
One permanent owner, start on ground. For the validated MB-01A simulation:

    ros2 launch px4_slam_cpp gnssless_localization.launch.py vehicle_model:=MB-01A use_sim_time:=true publish_sensor_clock:=true manual_assist_use_sim_ray_evidence:=true manual_assist_corridor_mode:=true manual_assist_rviz:=true

Pair corridor mode with verified PX4 CP_CORRIDOR=1, CP_DIST=0.55,
CP_GO_NO_DATA=0 and the previously tested PX4 parameters. The default launch
uses hit-only physical-style evidence and legacy angular inflation unless
explicitly opting into the above simulator/corridor options. Hardware must
never use simulator ray evidence; select the calibrated hardware YAML and
physical sensor QoS. Set RViz false onboard.

Do NOT start a second manual_collision_assist.launch.py or use scene-owned CP.
Inspect /manual_collision_assist/status:
assist_runtime_state STANDBY / WAIT_FRESH_SCAN / ACTIVE, assist_output_enabled,
observations_fresh, projection_scans, standby_dropped_scans, published_scans.
Position selection alone is not proof of obstacle data or native PX4 CP health.
After manual takeover wait for fresh observations before movement; PX4 CP
remains configured, unknown sectors blocked, no cached scan is replayed.
No 3D/vertical avoidance in this manual bridge. The existing Offboard tracker
stops after losing acquired Offboard mode; do not assume automatic mission
resume or re-arm after takeover.

The permanent LIO uses localization YAML. /fastlio/mapping_status remains
LOCALIZATION_ONLY in all online tasks; /Odometry and registered scans continue.

## First survey, no LIO or CP restart

    ros2 launch px4_slam_cpp survey_record.launch.py vehicle_model:=MB-01A scene_name:=site_02 rviz:=true

The raw recorder and independent C++ preview/RViz are task-owned. The 10-second
stable disarmed EV/EKF2 preflight remains. Preview uses registered world scans
and odometry, 0.30 m representative voxels, maximum 500000, publishes /Laser_map,
/survey/preview_path and /survey/preview_status every 2 seconds. At capacity
new voxels omitted. Surfaces are not certified free space.
Record stationary 35–45 seconds before arming, then scan with CP in Position.
Record RGB separately if needed. Land/disarm; stop recording normally:

    ros2 run px4_slam_cpp inspection_scene stop-recording

Preview/RViz terminate, LIO/EV and Position CP remain alive.

## Offline rebuild

    ros2 run px4_slam_cpp inspection_survey rebuild --scene-directory "$HOME/ros2_ws/maps/scenes/site_02" --rate 0.5

Run on ground workstation or isolated replay domain while aircraft safely
disarmed. Offline rebuild forces internal history ON; saved bag is authoritative.
Complete edit, mission save, BTC/SC and coverage export using existing SOP.

## Saved-map inspection

Stop only recorder/preview while disarmed. Leave permanent LIO and CP alive.

    ros2 launch px4_slam_cpp inspection_navigation.launch.py vehicle_model:=MB-01A scene_name:=site_01 execute_mission:=false rviz:=true

The entry checks unique LIO/EV/odom and obstacle publishers, Position-only CP,
internal history off, no previous /Laser_map owner. No duplicate CP is started.
Existing scene health and match gates remain. After ground precheck, stop
task while disarmed and restart execute_mission:=true. Keep permanent owner
unchanged. In OFFBOARD the CP process stays dormant. Change to Position via
pilot/QGC for manual takeover; CP automatically resumes after fresh scan.
Do not kill a task controller or sole EV source airborne. If PX4 is restarted,
restart LIO together on ground; never reuse a stale EV origin.

## Verification

    python3 tests/inspection_scene/test_task_mode_wiring.py

Build and run collision-assist regression and SITL. Check same fastlio_mapping,
lio_px4_ev_bridge and manual_collision_assist PIDs before/during/after survey
and Position/OFFBOARD takeover. Check /Odometry stamps and PX4 reset counters.
Obstacles must stop publishing and projection_scans must not advance during
OFFBOARD; WAIT_FRESH_SCAN then ACTIVE and new output after Position. Test stale
vehicle status and fresh scan gating. Verify actual PX4 CP feedback, not only
ROS status. Measure CPU and DDS: standby still receives the live cloud to
avoid subscription discovery latency on takeover. Full hardware and flight
safety validation remain required.
