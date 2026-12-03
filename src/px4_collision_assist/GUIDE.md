## Position-only collision-assist integration with inspection_scene (2026-11-09)


当前 MB-01A `local_obstacle_mapper` 使用实时去畸变点云、里程计和估计重力生成水平距离；历史地图和 Gazebo 射线入口已移除。实物测试与完整命令见 [Mid360S 实物手册](../README_MID360S_HARDWARE.md)。旧 `manual_collision_assist` 文档保留供原有独立桥接工具使用。

`scene_mode:=record` and `scene_mode:=inspection` automatically start this bridge by default (launch option `manual_assist_position_only:=true`). Do not launch another copy manually. Fresh PX4 Position state is required to publish `obstacle_distance`; Offboard/other modes and stale/missing status suppress outputs. Sensor pipeline, odom and clock remain owned by the scene; no extra publishers are created.

PX4 `CP_DIST=0.60` remains configured while disarmed, with `MPC_POS_MODE=4`, `CP_GO_NO_DATA=0`. Do **not** change PX4 parameters on flight-mode transitions. PX4 native Collision Prevention is the horizontal manual Position protection; EGO-Swarm owns Offboard. See [site_mb03a instructions](../README_EGO_SWARM_PX4_V1.17.md).

# PX4 人工辅助避障独立包

## MB-01A 窄通道可选模式（需配对更新 PX4）

上一版在所有方向使用 CP_DIST+0.15m 速度保护，会将附近斜侧扇区的约束
乘到整个速度矢量，造成近侧墙并行运动锁死。新 PX4 支持 CP_CORRIDOR=1，
使用真实中心径向距离、按运动方向计算半径 CP_DIST 的水平扫掠圆与障碍的
首次接触距离，并保留预测制动、未知方向保护及低速速度参考限制。
ROS 端使用 manual_assist_corridor_mode:=true（独立入口 corridor_mode:=true），
仅在确认已编译新 PX4 且 CP_CORRIDOR=1 时使用；关闭 ROS 角度膨胀以避免
重复扩大机体包络。两项默认关闭，不能单独开启 ROS 原始径向模式。
推荐初次 SITL 验证 CP_DIST=0.60、CP_GUARD_M=0.05、CP_DELAY=0.4、
CP_LOOKAHEAD=0.6、CP_GO_NO_DATA=0、CP_GUIDE_ANG=0、MPC_VEL_MANUAL=0.5。
CP_GUARD_M 是沿运动路径的额外余量，不改变机体半径或 CP_DIST。
两侧墙净距、点云时间、安装外参和真实碰撞体必须另行验证。RViz 原有诊断
仍是距离/方向预警，不能当作新 PX4 扫掠圆约束的精确可视化。
恢复旧模式应同时将 CP_CORRIDOR=0、CP_GUARD_M=0.15、ROS corridor_mode=false。
此模式是待 SITL 验证的改进，不是实机安全认证。

## MB-01A 原版实时水平辅助避障（Mid360S 接口）

原版 `manual_collision_assist` 默认读取 `/livox/lidar_points`（由
`mid360s_cloud_bridge` 将原始 CustomMsg 转换而来），使用 PX4 /odom
采集时刻姿态进行重力平面投影，计算 72 个 5° 水平扇区，输出
`/uav_1/fmu/in/obstacle_distance`。无历史地图或 FAST-LIO 地图匹配依赖；
无上下避障或 Offboard 接管。未知扇区保持 UINT16_MAX，不将缺失回波判断为空闲；
PX4 必须保持 CP_GO_NO_DATA=0。新版全帧处理通过真实有效回波路径补充观测：
高度范围外的回波不作为直接水平障碍，只截取传感器到回波之间、位于碰撞高度
范围内的有限路径；仅五个 1° 子扇区均有证据且最小路径距离达到原有 1.5m
门限时才补充未知 5° 扇区。直接障碍优先，未知无回波不填最大距离。
status / RViz 显示 full_cloud_sectors（整帧回波覆盖）、direct_obstacle_sectors
（直接障碍覆盖）、path_filled_sectors（补充路径覆盖）、known_sectors（最终）。
使用 use_hit_path_evidence: false 重启节点可恢复仅直接障碍点的处理。
路径证据不是扫掠体积无障碍的证明，动态飞行前需验证时间、外参、盲区及制动。
### 空旷区与量程外回波（仿真可选模式）

普通 PointCloud2 缺失回波不等同于净空。真实距离超过避障配置的 30m 的有效
回波仍可提供至碰撞高度范围内的有限路径证据。对于 Gazebo 空旷场景，
使用 `manual_assist_use_sim_ray_evidence:=true` 启动 GNSS-less survey：
仅辅助避障输入切换至 Mid360S 插件的完整 `/mid360s/obstacle_ray_cloud`
PointCloud2（ray_return=1 命中、2 有效无回波）；FAST-LIO 和转换节点不变。
也可使用独立入口 `cloud_topic:=/mid360s/obstacle_ray_cloud use_ray_evidence:=true use_gazebo_rays:=false`。
每帧重新计算 72 扇区，不填补缺失射线。no_return_filled_sectors 表示
完全具有五个 1° 无回波子扇区支持的补充观测数，并不表示整个扫掠体积已证实无障碍。
距离按实际射线与碰撞高度范围截取，保留原 1.5m 门限和真实障碍优先，
不将无回波直接编码为无限距离。实机禁止模拟无回波；保留普通点云路径，
若需在无回波情况下继续通行，需要真实传感器射线状态或其他独立感知证据。
保留 CP_GO_NO_DATA=0；先在 SITL 未解锁状态验证覆盖和时间，再动态验收。

旧 Gazebo LaserScanStamped 射线桥仅显式
use_gazebo_rays:=true 时启动，不用于当前 Mid360S 普通 PointCloud2。

已运行 GNSS-less 定位入口时，直接通过
`gnssless_survey_localization.launch.py manual_assist_rviz:=true`
开启原版辅助避障界面；保持默认 enable_legacy_manual_assist:=true。
不要另启 manual_collision_assist、local_obstacle_mapper 或 v10，
确保只存在一个 PX4 obstacle_distance 发布者。独立入口依赖已有
/livox/lidar_points 与 /odom（或者显式启动自身 odometry adapter），
不自动启动 CustomMsg 转换器。飞行前确认实际机体到雷达的安装外参
与 vehicle_mounts.json 一致，尤其是 z 高度；不得直接沿用不匹配的模型。


**在完整 ego_upgrade 中同时使用辅助避障：**见 [完整启动流程 README](docs/FULL_STACK_STARTUP_GUIDE.md)。
该流程共用完整工程的姿态和时钟，适用于首次人工 Position 操作。

本包仅提供水平辅助避障，升降由 PX4 原有人工控制负责。本入口不启动 SLAM 或实时建图。

新增[提前预警与制动](docs/early_obstacle_warning.md)：保持 0.60 m 静态中心间距，推荐
`CP_LOOKAHEAD=0.6` 随接近速度提前制动，RViz 显示范围为 6 m。需同步更新 PX4，并配置新参数。

低速贴障的日志分析和新增 PX4 补丁见 [低速贴障与松杆制动修复](docs/low_speed_collision_diagnosis.md)。

`px4_collision_assist` 可独立构建和运行，依赖 ROS 2、`px4_msgs release/1.17`、Eigen、JSON 和 TF。
不依赖 `px4_slam_cpp`、FAST-LIO、EGO、PCL、地图或巡检任务。Gazebo Classic 射线桥接可选。

默认机型为 MB-01A。当前为**水平辅助防碰撞**，保持 PX4 人工 Position 控制；不接管摇杆、
不切换 Offboard、不自动解锁或写 PX4 参数。上下避障尚未实现。

PX4 也需包含 [Collision Prevention 非有限指令修复](patches/px4-collision-prevention-finite-compensation.patch)。旧实现遇到全部距离
低于最小量程时可能产生 NaN，导致距离恢复后仍不响应；只更新 ROS 包不能修复飞控积分状态。
补丁和对应 PX4 回归测试随本包提供；同事部署时按[补丁说明](patches/GUIDE.md)应用、编译并重启仿真。
`native_feedback_valid=false` 且 `native_feedback_state=INVALID_NONFINITE_SETPOINT` 时，
RViz 标红提示飞控异常，不能把方向通畅提示当作控制器正常。详见使用说明。

## 密闭空间配置

| 项目 | 当前配置 |
|---|---|
| 保守水平包络半径 | 0.40 m（模型最大电机中心半径约 0.256 m，加桨叶半径 0.128 m） |
| 请求的机体外缘净空 | 0.20 m |
| 对应中心距离 / PX4 `CP_DIST` | **0.60 m** |
| 人工水平速度上限 / `MPC_VEL_MANUAL` | **1.5 m/s** |
| ROS 诊断恢复迟滞 | 0.02 m，仅影响提示 |

20 cm 是静态目标净空。实际制动会随接近速度、延迟、制动能力提前开始，贴墙时速度可能低于
1.5 m/s。传感器噪声、厘米量化和姿态误差会影响实际净空，不能把这组设置视为已验收的 20 cm
飞行精度。紧通道按包络计算至少需要约 1.20 m 宽，还需留出实际误差余量。

## 构建

环境为 Ubuntu 22.04 / ROS 2 Humble，PX4、Gazebo Classic 和通信 Agent 按仿真环境准备。
先给同事本私有仓库的读取权限，再克隆独立包：

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --branch MB-01A https://192.0.2.118:3000/lz/px4_collision_assist.git
```

也可以从 GitHub 获取相同的 `MB-01A` 分支，两种地址任选其一：

```bash
git clone --branch MB-01A https://github.com/2023106256/px4_collision_assist.git
```

工作空间需要匹配的 `px4_msgs release/1.17`。尚未准备时执行：

```bash
cd ~/ros2_ws/src
git clone --branch release/1.17 https://github.com/PX4/px4_msgs.git
```

已有对应目录时更新现有仓库，不要重复克隆。ROS 依赖安装与编译：

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src/px4_collision_assist src/px4_msgs --ignore-src --rosdistro humble -y
colcon build --packages-up-to px4_collision_assist --symlink-install
source install/setup.bash
```

`rosdep` 首次使用需先执行 `sudo rosdep init`。如果 `px4_msgs` 来自已加载的其他工作空间，
依赖安装的路径只保留 `src/px4_collision_assist`。物理传感器部署可用
`--cmake-args -DBUILD_GAZEBO_BRIDGE=OFF` 关闭 Gazebo 桥接。

## 启动

保持 Gazebo、PX4、Agent 正常运行。在 ROS 终端中：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=6
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch px4_collision_assist manual_collision_assist.launch.py \
  vehicle_model:=MB-01A px4_namespace:=uav_1 use_sim_time:=true \
  start_sensor_pipeline:=true publish_sensor_clock:=true rviz:=true
```

已有录制/巡检/传感器入口提供 `/odom`、`/clock` 时，两个入口参数设为 `false`，避免重复发布。
新包的传感器入口仅提供 PX4 姿态/时间适配，不启动 SLAM、地图、相机或规划。

先在未解锁时于 PX4 控制台同步实际参数：

```text
param set MPC_POS_MODE 4
param set CP_DIST 0.60
param set CP_DELAY 0.4
param set CP_LOOKAHEAD 0.6
param set CP_GO_NO_DATA 0
param set CP_GUIDE_ANG 0
param set MPC_VEL_MANUAL 1.5
param set MPC_VEL_MAN_SIDE -1
param set MPC_VEL_MAN_BACK -1
param save
```

同样的指令保存在 [config/confined_space.px4](config/confined_space.px4)，launch 不会自动执行。
修改 [ROS 配置](config/manual_collision_assist.yaml) 不会改 PX4 的实际参数。
等 `observations_fresh=true` 后进入 Position；此前已进入 Hold 时需要手动切回 Position。

## 依赖与接口

- `manual_collision_assist`：雷达输入、姿态补偿、72 个水平扇区、PX4 障碍输入、状态及 RViz。
- `gazebo_obstacle_rays`：保留 Gazebo 有效无回波证据，填补已观察的空旷方向。缺失/无效射线仍未知。
- `collision_assist_odometry`、`collision_assist_clock`：包内自带 PX4 时间和姿态适配。
- `/odom` 约定为世界 NWU、机体 FLU，`twist.linear` 在世界轴表达，时间为采集时刻。
  外部里程计必须匹配这些约定；不能仅凭话题同名替换。
- 刚体安装由本包 [vehicle_mounts.json](config/vehicle_mounts.json) 管理，`sensor_x/y/z/roll/pitch/yaw`
  可覆盖；旧参数 `fastlio_body_*` 作为兼容别名，不会启动 FAST-LIO。
- PX4 里程计/时钟适配实现集中在本包头文件；旧包只保留入口，不维护重复的时钟转换算法。

独立安装使用 `ros2 launch px4_collision_assist manual_collision_assist.launch.py ...`。
原 `ego_upgrade` 工作空间中的 `px4_slam_cpp` 兼容入口由旧包提供，本仓库不包含旧包。
同一个工作空间只能保留一份名为 `px4_collision_assist` 的 ROS 包；已有旧仓库内的副本时，
应先将该副本移出工作空间或按工作空间管理方式忽略，再使用独立仓库。

完整数据语义、排查和测试说明见 [manual_collision_assist.md](docs/manual_collision_assist.md)。
