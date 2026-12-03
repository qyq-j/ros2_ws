# MB-01A 无 GNSS 地图复用：FAST-LIO2 → PX4 EKF2 → SC/GICP → A* → EGO-Swarm

> 仅用于受控仿真与台架验证。源码已接入，但**尚未经本机 colcon/px4 SITL 实际运行验收**。必须先完成地面预检，禁止直接以此文为实飞放行依据。

## 一、单向定位链路（禁止估计反馈环）

```text
/rplidar_ros/out (LiDAR) + /sim/imu (IMU)
              ↓
FAST-LIO2：纯 LiDAR/IMU 里程计，不订阅 /ego/odom
        /Odometry (camera_init -> body)
        /cloud_registered_body (body)
              │
              ├── LIO EV bridge (位姿健康检查、机体外参、坐标转换)
              │         └── /uav_1/fmu/in/vehicle_visual_odometry
              │                       ↓
              │                 PX4 EKF2 + 飞控 IMU
              │                       ↓
              │                /vehicle_odometry
              │                       ↓
              │                /odom → /ego/odom
              │                       │
              └── SC/GICP ←───────────┘
                    ↓ 三窗口全局候选 + 无歧义检验
             场景 ICP 再验证三次
                    ↓ localized
          三维 A* 所有航段预计算
                    ↓ global_route_ready
          EGO-Swarm 局部地图/轨迹优化
                    ↓ 执行门控 ready
               Offboard（单独显式启用）
```

**严格限制**：历史地图重定位所得 `inspection_map → ego_map` 只用于任务路径和局部规划，不向 PX4 EKF2 反馈。FAST-LIO 不接收 PX4 位姿参考；PX4 不启用 GPS；同一个 EV 输入话题只能由本桥接节点发布。

## 二、PX4 v1.17 配置（SITL 控制台 pxh>）

确保飞机未解锁，停止旧任务后执行：

```text
param set EKF2_GPS_CTRL 0
param set EKF2_OF_CTRL 0
param set EKF2_EV_CTRL 11
param set EKF2_MAG_TYPE 5
param save
param show EKF2_GPS_CTRL
param show EKF2_OF_CTRL
param show EKF2_EV_CTRL
param show EKF2_HGT_REF
```

- `EKF2_OF_CTRL=0`：禁止光流作为另一路水平辅助信息（若当前固件包含该参数）。
- `EKF2_EV_CTRL=11`：融合视觉/外部里程计水平、垂直位置及 yaw（bit 0、1、3）。**不融合外部速度**（bit 2 未开启），因为本桥不伪造速度数据。
- `EKF2_HGT_REF` 可以继续保持当前气压计参考；如改成 EV 高度参考（值 3），应单独审查气压计/高度故障策略，不能与其他改动一起盲目切换。
- `EKF2_MAG_TYPE=5` 需要连续有效外部 yaw 初始化，真实环境未验证前禁止解锁。
- 关闭 GPS 输入融合，并不意味着 PX4 只使用一颗 IMU：飞控自带 IMU、可用气压计仍参与状态估计。本项目要求的是**唯一水平/外部定位源来自 LiDAR-IMU**。
- PX4 参数持久化后正常重启 SITL；若历史 EKF 已发散，更需重启。
- 需保证 ROS 仿真时间与 PX4 uXRCE-DDS 时间同步；`UXRCE_DDS_SYNCT=1` 应经实际联调确认。桥接节点沿用 FAST-LIO 原始采样戳，不重标记旧采样为当前时间。

## 三、首次更新代码与编译

```bash
cd ~/ros2_ws/src/ego_upgrade
git status --short
git pull --ff-only github MB-01A

source /opt/ros/humble/setup.bash
cd ~/ros2_ws
export PYTHONNOUSERSITE=1
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon build --symlink-install --executor sequential \
  --packages-up-to fast_lio px4_slam_ego_bridge sc_global_localization px4_slam_cpp
source install/setup.bash

ctest --test-dir build/px4_slam_ego_bridge -R lio_ev_geometry --output-on-failure
ctest --test-dir build/sc_global_localization --output-on-failure
python3 src/ego_upgrade/tests/inspection_scene/test_launch.py
python3 src/ego_upgrade/tests/inspection_scene/test_gnssless_pipeline.py
```

## 四、准备旧地图

已保存地图的目录应包含 `scene.json`、`mission.json`、`versions/<map_id>.pcd`、`localization/sc_seeded/<map_id>/`。

```bash
ros2 run sc_global_localization prepare_scene_reference \
  --scene-directory ~/ros2_ws/maps/scenes/site_mb01a --check
```

若参考库尚未导出，参考主操作手册第 5 节处理 BTC 归档与地面样本；**不要重新录制或重建旧地图**。

## 五、按阶段地面预检

先启动 Gazebo/PX4、MicroXRCEAgent 并加载相同 `ROS_DOMAIN_ID=6`、`uav_1` 与 `use_sim_time`；`GPS` 融合应已在飞控中关闭，`EKF2_EV_CTRL=11`。

只启动**一套**下列场景入口，它会启动 FAST-LIO 与 EV 桥、SC 和巡检路线/规划节点。虽然节点同时创建，但其**数据与控制条件必须按下面阶段逐级满足**：

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A \
  scene_name:=site_mb01a \
  scene_mode:=inspection \
  localization_backend:=sc_seeded \
  gnssless_lio_ev:=true \
  execute_mission:=false \
  px4_namespace:=uav_1 \
  use_sim_time:=true \
  publish_sensor_clock:=true \
  fastlio_imu_reliable:=true \
  ego_max_vel:=1.0 \
  global_resolution:=0.5 \
  global_clearance:=0.8 \
  global_height_margin:=5.0 \
  rviz:=false
```

### 阶段 1：LIO 先建立稳定连续定位

```bash
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered_body
ros2 topic echo /fastlio/tracking_status --field data --qos-durability transient_local --once
ros2 topic echo /lio/px4_ev_bridge_status --field data --qos-durability transient_local --once
ros2 topic info /uav_1/fmu/in/vehicle_visual_odometry --verbose
```

目标：FAST-LIO `TRACKING_OK`，桥接 `PUBLISHING_LIO`，没有 `fault_latched`，EV 只有一个 ROS 发布者。**如果 `/Odometry` 不存在，暂停排查传感器时间/QoS/FAST-LIO STOPPED，不能开启巡检。**

桥只接收 `camera_init → body`，通过当前 MB-01A `base_link → body` 安装外参修正。最新 GNSS-denied 场景默认 `gnssless_ev_pose_frame:=local_ned`（PX4 `POSE_FRAME_NED=1`，允许 EKF2 航向对齐），并用 `gnssless_ev_gravity_align:=true` 从独立静止 IMU 比力计算一次固定的 LIO 世界重力水平旋转，统一修正 EV 的位置和姿态。它不是地理真北，禁止未经坐标校验时混合 GPS/磁航向。检测到轨迹突变、时间倒退或第二个 EV 发布者时锁存停止；需修复根因后重启场景。完整 SITL 启动命令见主 README 最新“完整闭环测试手册”。

**采样率限制**：当前仿真雷达约 10 Hz，FAST-LIO 输出可能也仅约 10 Hz。PX4 官方外部定位建议约 30–50 Hz；即使桥正常发布，低频也可能无法稳定融合。请先观察 `listener vehicle_visual_odometry` 和 EKF 创新，不满足时需提升 LIO 更新率或增加经过验证的高频 IMU 传播输出（不是重复发布相同旧位姿）。这里没有假定 10 Hz 已满足飞行要求。

### 阶段 2：EKF2 获取有效本地位置和速度

PX4 控制台：

```text
listener vehicle_visual_odometry -n 1
listener vehicle_local_position -n 1
listener estimator_status -n 1
```

目标：EV 数据更新，`xy_valid/z_valid/v_xy_valid/v_z_valid=true`，航向有效，估计重置不再持续增长，误差界可接受。PX4 `/ego/odom` 仍为控制/规划统一参考，但它现在被 LIO 驱动，而不是 GPS。若不符合要求，SC 的 `eligible=false` 是正常安全行为，**不要绕过此门控**。

### 阶段 3：SC + GICP 全局重定位，建立历史地图坐标关系

```bash
ros2 topic echo /inspection_scene/localization_context --field data --once
ros2 topic echo /sc/scene_adapter/status --field data --once
ros2 topic echo /sc/status --field data --once
ros2 topic echo /localization/mode --field data --once
ros2 run px4_slam_cpp inspection_scene status
```

阶段门槛：`eligible=true`，自动 SC 检索三窗口确认、无歧义，`SC_SEED_DELIVERED`，场景 ICP 三次确认，最后 `localized=true`。不把旧地图坐标作为 EKF2 动态观测反馈。

### 阶段 4：A* 全局规划

检查 `global_route_ready=true`、`global_route_legs` 大于零，预先规划巡检点、返航航段；仍然 `execute_mission=false`，飞机不可自动起飞。

访问顺序依据 A* 避障路线长度自动优化，包含返航；18 点以内精确排序，19–50 点采用多起点最近邻与 2-opt 近似优化。
检查 `mission_visit_order` 中每个原任务点编号各出现一次，`mission_route_length_m <= recorded_route_length_m`。
`mission_order_optimal=false` 表示大任务快速近似结果，原任务文件仍保留点击顺序。

### 阶段 5：EGO-Swarm 局部轨迹优化与执行

确认阶段 1–4 通过，检查 `/ego/cloud_map`、`/ego/planning_inputs_ready`、地图 TF 和局部障碍感知；仅在**独立仿真与安全人员验收**之后，再由操作者明确将 `execute_mission:=true` 启用执行。地面定位失败、重定位丢失、规划失败时保持禁止任务执行。

## 六、已知限制

1. 此提交加入纯 LIO 的 EV 桥接和现有 SC 场景的 GNSS-free 参数传递；**不包含额外 VIO 或 ESKF 融合**，严格采用用户当前指定的 LiDAR-IMU 单一外部定位源。
2. 未用当前用户 WSL2 实例编译验证，未对 EKF2 创新比、时间同步、长程漂移、位姿跳变、重定位及自动巡检做实测验收。
3. SC/ICP 的全局地图修正不会回灌 PX4，因此 PX4 本地 EKF2 位姿仍可能随 LIO 漂移。历史地图定位只修正任务层的地图坐标关系；如果要长期校正 EKF2，应单独设计连续、协方差一致的地图约束融合，而不能向 PX4 直接输入会跳变的全局配准位姿。
4. EV 中速度与角速度未提供，相关数组设为 NaN、速度帧 UNKNOWN；不要启用 EV 速度融合位。EV orientation/position 方差当前为保守固定初值，实机应按 LIO 实测误差与场景退化动态估计，不能把常数误当成真实精度。
5. 如果 PX4 仍融合 GPS、存在第二 EV 发布者或 FAST-LIO 继续使用 PX4 位姿参考，这条链路就不满足“只接收 LiDAR-IMU 外部定位”的目标。将三类问题检查为验收失败而不是悄悄回退。

## 七、仿真中 LIDAR_IMU_TIME_DISCONTINUITY 诊断（2026-11）

实测故障：

```text
FASTLIO_INPUT_TIMING LIDAR_IMU_TIME_DISCONTINUITY:
 lidar_end=1389.857 imu_last=1389.560
 end_gap_s=0.297 fault_kind=GAP
FASTLIO_TRACKING STOPPED: LIDAR_IMU_TIME_DISCONTINUITY
FASTLIO_RUNTIME processing_ms=345.348
```

- **先确保无人机未解锁**，关闭当前 ROS 2 巡检入口，不能对锁存的 STOPPED 原地强制恢复。
- 故障不是 QoS 不兼容：当前 `/sim/imu` Publisher 与 FAST-LIO Subscriber 均为 `RELIABLE`。
- 从采样时间看，LiDAR 帧结束前缺少约 297 ms 的同步 IMU。要判断是上游 IMU 数据空档、时间戳不一致，还是 DDS/进程调度造成的有序消息缺失，不能只看 `ros2 topic hz` 平均值。
- `fastlio_sim.yaml` 现将 `point_filter_num` 从 2 降到 4、`max_iteration` 从 3 降到 2、地图及表面体素滤波改为 0.30 m，仅作为 WSL2/Gazebo **性能验证基线**。首次建图/复用地图必须做匹配精度回归，不能把滤波加大当成最终实机定值。
- 保持 `mapping.max_imu_gap_s=0.10` 及停机保护，**不要**擅自放宽到 0.3–0.5 s，也不要对缺失的 IMU 数据插值伪造测量。
- 全量构建脚本调用 `scripts/apply_fastlio_history_map_fix.sh`；`patches/laserMapping.cpp` 已与 vendored `src/laserMapping.cpp` 同步，故诊断代码不再被覆盖。
- 启动后观察 `ros2 topic echo /fastlio/tracking_status --field data --qos-durability transient_local --once` 和 `/fastlio/runtime_diagnostics` 的 `guard_reason`、`processing_ms`，确认独立 LIO 稳定且处理耗时低于帧间隔，之后再验证 PX4 EV 和 SC。
- 用下述命令核实原始 LiDAR/IMU 频率、采样时间与执行资源：

```bash
ros2 topic hz /rplidar_ros/out
ros2 topic hz /sim/imu
ros2 topic echo /clock --once
ros2 topic echo /fastlio/runtime_diagnostics --field data --qos-durability transient_local --once
ros2 topic echo /fastlio/tracking_status --field data --qos-durability transient_local --once
top -H -p $(pgrep -f '/fastlio_mapping|fastlio_mapping' | head -n 1)
```

若 CPU 持续饱和、`processing_ms` 经常大于 `1000 / lidar_hz`，应进一步缩小输入点云计算规模、减少同步发布及降低 Gazebo 负荷。若处理耗时降低后仍出现 `end_gap_s≈0.3`，则应优先调查传感器发布节点的时钟和消息完整性。

## 八、2026-11-09 site_mb03a PX4 双视觉来源冲突修复

原 ULog 经 EKF aid 与视觉 uORB 的同采样时间比较，证实约 7.788 m 的高度来源不一致。PX4 v1.17 的常规 `MavlinkReceiver` 和 Gazebo `SimulatorMavlink` 都可能写入 `vehicle_visual_odometry`；`ros2 topic info` 只能看到 ROS 中的发布者，无法证明 uORB 没有第二来源。新 SITL 专用隔离脚本 `scripts/mb01a_px4_ev_isolation.py` 需要在 PX4 完全关闭后用 `--check` 核对签名，再用 `--apply` 修改这两处路径并重新编译 PX4。该补丁可用 `--revert` 回滚。

LIO 桥增加飞行中 EKF XY/Z 大重置和外部视觉消息空档的锁存监测，**自动巡检停止放行但保持有效 EV 输入**；此状态不可在空中清除。完整操作、飞控参数、增量编译、测试和再次巡检门槛见 [主 README 的 site_mb03a 修复章节](../../README_EGO_SWARM_PX4_V1.17.md)。

## 九、无 GNSS 航向预检 `heading estimate not stable` 修复（2026-11-10）

PX4 v1.17 对 `POSE_FRAME_FRD=2` 的 EV yaw 融合刻意保持 `yaw_align=false`；`POSE_FRAME_NED=1` 融合分支在初始航向重置时置为 `true`。新桥接增加 `pose_frame_mode=local_ned`，在 **GNSS/磁航向关闭、局部 ENU 坐标轴从启动到降落固定、只需本地导航** 的条件下用 LIO 轴映射为本地 NED。它不是地理真北，不能通过编造航向角来制造全局位置。默认场景 launch 参数 `gnssless_ev_pose_frame:=local_ned`；需要保留旧行为可显式用 `frd`，但旧模式预期不能通过依赖 `yaw_align` 的 PX4 Position 解锁检查。

完整增量编译、航向验证命令和验收条件见 [主 README](../../README_EGO_SWARM_PX4_V1.17.md)。

## 十、7° 倾斜传感器 LIO 世界重力水平化（2026-11-10）

当前实际数据确认 7° 安装外参已生效，但 FAST-LIO 初始局部世界相对水平世界存在约 6.9° 的姿态差异。新增场景参数 `gnssless_ev_gravity_align:=true`，桥接在未解锁的静止期汇总独立 LIO IMU 的比力、固定一次世界调平并将同一旋转用于 EV 的位置和姿态；标定完成前不会发布 EV。未直接修改原始 FAST-LIO 点云或地图，后续 SC/map→ego 的坐标一致性需要单独验收。完整命令及门槛见主 README 的“7° 下倾雷达的 LIO 世界重力水平化”章节。
