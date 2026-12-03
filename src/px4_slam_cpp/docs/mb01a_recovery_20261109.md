# MB-01A 地图复用巡检：定位恢复与 EGO 连续执行修复（2026-11-09）

## 本次修复的可复现故障

基于用户提供的 247.2 s rosbag 诊断：
- 地图 ICP 校验连续 5 s 未通过后，`/inspection_scene/ready=false`，Offboard 保持位置；
- 停止状态重新配准成功后，SC 局部 ICP 在地图参考 `epoch` 改变时被清空，却没有收到对应的已验证初值；
- EGO 轨迹 59 / 61 完成后，`GUIDE_OR_LOCAL_TARGET_UNAVAILABLE` 多次发生，新的 B-spline 无法持续生成；
- Offboard Tracker 原先每约 2 s 脉冲式关闭 `/ego/enabled`，EGO 再次丢失活动目标；
- 地图融合的历史可见性处理单次可达数百 ms，干扰点云发布延迟。

## 修改范围和安全边界

1. `ego_replan_fsm.cpp`：明确局部路线/滚动网格/障碍/绕障搜索失败原因。保留占据栅格与路线完整性验证；不会将未知空间视作空闲。
2. `ego_offboard_tracker.cpp`、`ego_goal_bridge.cpp`：增加 `/ego/goal_retry`。在 `WAIT_EGO` 内用 5 s 间隔发起**受控**目标重发与实测状态重规划；不再脉冲式撤销执行许可。只有新轨迹 ID、完整时序与安全检查全部通过，Tracker 才可恢复 `MISSION`。场景门控或规划数据不新鲜时仍停机等待。
3. `inspection_scene_node.cpp`、`localization_coordinator.py`：停止状态的三次 ICP 确认完成且新场景任务准备好之后，通过已绑定的 `session/map_id/epoch/reference_revision` 将**只读、已验证的地图-里程计变换**播种给 SC 局部 ICP；协调器验证刚体/重力对齐、局部定位器已进入 `WAITING_FOR_SEED`、时间新鲜和每个 epoch 只播种一次。SC 候选在场景不再允许全局搜索时不能取代这一初值。
4. `ego_fastlio_map_fusion.cpp`：实时点云及其规划就绪状态**优先发布**，之后才处理历史可见性证据；可见性处理最低间隔默认 0.5 s，扫描回调不运行 O(历史地图规模) 工作。跳过的观测不能清除旧障碍，符合保守占据假设。

**没有做的事：** 未放宽 5 s 的定位有效期、0.25 m 表面校验门限、EGO 点云新鲜度要求；未关闭 PX4 或 ROS 的飞行保护；未让局部 ICP 直接写入 PX4 EKF2 或飞行 TF。

## WSL2 更新与编译（确保无人机已落地解除锁定）

```bash
cd ~/ros2_ws/src/ego_upgrade
git status --short
git fetch github MB-01A
git switch MB-01A
git pull --ff-only github MB-01A

# 先加载 ROS，再加载本地工作空间，不在 source 期间开启 set -u。
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-up-to ego_planner px4_slam_ego_bridge px4_slam_cpp sc_global_localization \
  --event-handlers console_direct+
source install/setup.bash

python3 src/ego_upgrade/tests/inspection_scene/test_mb01a_recovery_handoff.py
python3 src/ego_upgrade/tests/inspection_scene/test_gnssless_pipeline.py
ctest --test-dir build/px4_slam_cpp -R inspection_scene --output-on-failure
```

如 `git status --short` 显示本地未提交改动，不要强制覆盖；先保存/审阅改动再继续。

## 安全回归顺序

- **S0 静态/构建**：上述测试和 `colcon build` 均通过。
- **S1 禁止自动执行**：`inspection_scene.launch.py` 使用此前正确的场景、传感器、命名空间和时钟参数，并指定 `execute_mission:=false`。验证 `/lio/px4_ev_bridge_status` 持续发布、`xy_valid/z_valid` 稳定、SC 全局初始化能使场景 `ready=true`。
- **S2 受控 SITL**：在实际起飞前确认安全控制和高度/航向就绪；再测试 `execute_mission:=true`，观察任务点推进。每次门控关闭之后要求得到一个新的 B-spline ID，且 `/ego/enabled` 不再每 2 s 反复开关。
- **S3 受控停止恢复**：由异常触发的安全暂停必须继续保持位置；只有停止状态的 ICP 多帧确认并生成新任务参考之后，场景 `ready` 才能重新开放；随后局部 ICP 应自动返回 `TRACKING`，且 Tracker 需收到新的安全轨迹才可恢复 `MISSION`。
- **S4 性能**：记录 `/ego/cloud_map` 的实际最大间隔、`/ego/map_source_status` 中的 `visibility_ms`、`/ego/planning_status` 的失败原因和系统 CPU。

## 建议录制话题

```bash
ros2 bag record -o ~/mb01a_debug/mb01a_recovery_regression \
  /clock /tf /tf_static \
  /Odometry /ego/odom \
  /fastlio/tracking_status /fastlio/runtime_diagnostics \
  /lio/px4_ev_bridge_status \
  /inspection_scene/status /inspection_scene/ready /inspection_scene/localization_context \
  /localization/status /localization/mode /localization/map_to_odom \
  /ego/map_source_status /ego/planning_inputs_ready /ego/enabled /ego/goal_retry \
  /ego/planning_status /ego/replan_from_odometry \
  /drone_0_planning/bspline /drone_0_planning/pos_cmd \
  /mission/active_waypoint /mission/inspection_hold \
  /uav_1/fmu/out/vehicle_local_position_v1 \
  /uav_1/fmu/in/vehicle_visual_odometry /rosout
```

原始点云、历史全图与飞控控制输出由用户根据诊断需求单独选择，避免大 rosbag 导致新的 DDS 负载。不要把包含飞控控制话题的 bag 回放到活动 PX4。

## 通过/失败判定

| 检查项目 | 通过标准 |
| --- | --- |
| 场景定位与任务 | `ready=true` 持续有效，定位验证不能因漂移持续超时 |
| 局部 ICP | 已验证停止恢复后自动重播种，返回 `TRACKING` |
| EGO 局部目标 | 新 `/ego/planning_status` 精确原因；正常航段可持续发布新 B-spline |
| 恢复握手 | `WAIT_EGO` 不再周期性使 `/ego/enabled=false`；新轨迹被检查通过后恢复 |
| 地图数据 | /ego/cloud_map 在当前仿真硬件上无超过 1 s 的断流 |
| 安全 | 定位失锁/规划未知/飞控参考异常，继续安全等待而非自动放行 |

**验证范围限制**：代码已经提交 GitHub；此环境没有 ROS 2 Humble 和 PX4 SITL，无法直接完成编译、仿真及飞行验收。若局部目标仍被拒绝，新增加的 `ROUTE_...` 状态码会指明待解决的地图几何/网格冲突，而不应直接降低碰撞保护。
