#!/usr/bin/env bash
# Manual SITL dropout test for the LIO-primary fusion.
# Run only the fusion node and this probe on an isolated ROS domain.
source "$HOME/indoor_uav_ws/config/setup_indoor_uav.bash" >/dev/null 2>&1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_TEST:-42}"
HERE="$(cd "$(dirname "$0")" && pwd)"
ros2 run uav_vio_fusion fuse_odometry --ros-args \
  -p use_sim_time:=false \
  -p inputs_share_body:=true \
  -p lio_child_frame:=body \
  -p vio_child_frame:=imu0 \
  -p gravity_reference:=lio \
  -p lio_topic:=/btc/odom \
  -p vio_topic:=/uav_vio/openvins_odom \
  -p imu_topic:=/sim/imu \
  > /tmp/fusion_dropout_test_node.log 2>&1 &
PID=$!
sleep 1
timeout 35 python3 -u "$HERE/dropout_probe.py"
RC=$?
kill -TERM "$PID" 2>/dev/null
sleep 1
kill -KILL "$PID" 2>/dev/null
echo "probe rc=$RC"
echo '--- fusion node log ---'
tail -40 /tmp/fusion_dropout_test_node.log
