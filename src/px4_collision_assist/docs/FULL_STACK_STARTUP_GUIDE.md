# 完整 ego_upgrade 与人工辅助避障启动流程

本页用于 MB-01A 单机仿真：运行完整工程的 FAST-LIO、历史/实时地图融合和 EGO 规划节点，
首次飞行由操作者在 PX4 **Position/位置模式**中控制，同时启用水平辅助防碰撞。
人工阶段设置 `mission_execution_enabled:=false`，不启动自动任务执行和 Offboard 跟踪节点。
升降仍由操作者控制。

前提是完整 `~/ros2_ws` 已构建，包含 `px4_slam_cpp`、`px4_slam_ego_bridge`、`fast_lio`、
`ego_planner` 和 `px4_collision_assist`；PX4/Gazebo 模型及插件也已构建。
只安装独立 `px4_collision_assist` 包时，不能使用本页的完整工程入口。
PX4 应包含 [NaN 修复和前瞻制动支持](../patches/GUIDE.md)。

| 终端 | 运行内容 |
| --- | --- |
| A | Micro XRCE-DDS Agent，UDP 8881 |
| B | PX4 + Gazebo + MB-01A，包含 `pxh>` 控制台 |
| C | 完整 FAST-LIO / EGO 混合入口，人工操作阶段 |
| D | 辅助避障和单独的避障 RViz 窗口 |
| E | 数据和状态检查 |

已有正确配置的 PX4、Gazebo 和 Agent 时，保持它们运行；为新增终端加载第 1 节环境后，从第 4 节开始。
先退出旧 ROS 任务、传感器和辅助避障 launch，保证只有一套完整工程提供 `/odom`、`/clock`。

## 1. 每个终端加载同一环境

以下环境块在 A–E 各终端启动程序前执行：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source /usr/share/gazebo/setup.bash

export ROS_DOMAIN_ID=6
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
export PX4_UXRCE_DDS_NS=uav_1
export PX4_UXRCE_DDS_PORT=8881
export GAZEBO_MODEL_PATH="$HOME/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models:${GAZEBO_MODEL_PATH}"
export GAZEBO_PLUGIN_PATH="$HOME/PX4-Autopilot/build/px4_sitl_default/build_gazebo-classic:/opt/ros/humble/lib:${GAZEBO_PLUGIN_PATH}"
export LD_LIBRARY_PATH="$HOME/PX4-Autopilot/build/px4_sitl_default/build_gazebo-classic:${LD_LIBRARY_PATH}"
```

域号 `6` 是本机示例。同一局域网里的独立仿真应分配不同域号，并同步修改各自所有终端。
PX4/Gazebo 已运行时，只修改新 ROS 终端的环境不会改变旧进程的域号。

## 2. 终端 A：启动 Agent

```bash
MicroXRCEAgent udp4 -p 8881
```

保持运行。已有监听该端口的 Agent 时，复用现有进程。

## 3. 终端 B：启动 PX4、Gazebo 和 MB-01A

下面使用 PX4 自带的 `empty.world` 验证启动链路。需要加载本机障碍场景时，将
`PX4_SITL_WORLD` 改为实际世界文件，例如 `$HOME/worlds/Sense1.world`；同事电脑需要有对应场景资源。

```bash
cd "$HOME/PX4-Autopilot"
unset DONT_RUN
export PX4_SYS_AUTOSTART=10015
export PX4_SITL_WORLD="$HOME/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/empty.world"

bash Tools/simulation/gazebo-classic/sitl_run.sh \
  "$PWD/build/px4_sitl_default/bin/px4" \
  none MB-01A none "$PWD" "$PWD/build/px4_sitl_default"
```

保持 Gazebo 正常运行、处于播放状态。终端出现的 `pxh>` 用于第 6 节的 PX4 参数设置。
本仓库的 PX4 启动脚本会使用第 1 节中的域号、命名空间和 Agent 端口。

## 4. 终端 C：启动完整工程，保留人工操作

```bash
ros2 launch px4_slam_cpp bringup_ego_fastlio_hybrid_corridor.launch.py \
  vehicle_model:=MB-01A \
  px4_namespace:=uav_1 \
  use_sim_time:=true \
  publish_sensor_clock:=true \
  fastlio_reference_pose_assist:=true \
  fastlio_global_backend:=true \
  mission_execution_enabled:=false \
  rviz:=true
```

此入口提供传感器时间适配、TF、`/odom`、`/clock`、FAST-LIO、地图融合、EGO 规划节点和建图 RViz。
`mission_execution_enabled:=false` 控制人工阶段的任务执行：任务管理、任务点监督、目标桥接和
Offboard 跟踪节点不会启动。该参数默认值为 `true`，首次人工操作时需显式传入 `false`。

## 5. 终端 D：启动辅助避障，共用姿态和时钟

```bash
ros2 launch px4_collision_assist manual_collision_assist.launch.py \
  vehicle_model:=MB-01A \
  px4_namespace:=uav_1 \
  use_sim_time:=true \
  start_sensor_pipeline:=false \
  publish_sensor_clock:=false \
  rviz:=true
```

这里两个参数均为 **`false`**，因为终端 C 已提供 `/odom` 和 `/clock`。
辅助入口使用 `/odom` 的 NWU/FLU 姿态约定，保持默认 `odometry_topic:=/odom`，不要替换成 `/ego/odom`。
Gazebo 原始射线由辅助入口单独转换至 `/manual_collision_assist/ray_cloud`，
原始 `/rplidar_ros/out` 继续供 FAST-LIO 使用。

终端 D 会另开一个辅助避障 RViz 窗口；终端 C 的建图窗口继续保留。

## 6. 在终端 B 的 PX4 控制台配置参数

飞机保持未解锁。以下命令在 **`pxh>` 控制台**输入：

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
param set UXRCE_DDS_SYNCT 1
param save
param show CP_LOOKAHEAD
uxrce_dds_client status
```

`CP_LOOKAHEAD` 应为 `0.6`；参数不存在时需先更新、构建并重启配套 PX4。
如果本次把禁用的 `UXRCE_DDS_SYNCT` 改为启用，保存后重启 PX4/Gazebo 和两套 ROS 入口，再检查时间同步。
这些配置不会由 ROS launch 自动写入 PX4。

使用 QGC 虚拟摇杆或 USB 手柄时，再执行：

```text
param set COM_RC_IN_MODE 1
param save
```

在 QGC 中连接此 PX4 并启用、校准摇杆。使用真实 RC 接收机时沿用对应 RC 输入配置。
QGC 的 MAVLink 连接与 ROS Agent 的 DDS 连接分别检查。

## 7. 终端 E：确认数据，再进入 Position 人工飞行

```bash
ros2 topic info /uav_1/fmu/out/vehicle_odometry
ros2 topic info /odom
ros2 topic echo /manual_collision_assist/status --field data --once
```

两个被检查话题的 `Publisher count` 应各为 `1`。
话题存在只表示 ROS 图发现了接口，还需根据状态确认数据实际到达且新鲜。

| 阶段 | 检查项 |
| --- | --- |
| 起飞前 | `observations_fresh=true`，`published_scans` 持续增加；FAST-LIO 和地图正常更新 |
| QGC 已发送人工输入 | `manual_input_fresh=true`、`manual_input_valid=true` |
| 切换 Position 后 | `position_mode=true` |
| 原生防碰撞运行时 | `native_feedback_fresh=true`、`native_feedback_valid=true`，指令无 NaN |

等待有效观测后，在 QGC 选择 **Position/位置模式**，再解锁、人工起飞。
人工水平速度上限为 1.5 m/s；静态中心距离 0.60 m 对应保守机体外缘余量约 0.20 m，
运动时 PX4 还会根据速度和延迟提前制动。上升和下降由操作者负责。
若曾因数据过期进入 Hold，有效观测恢复后由操作者主动切回 Position。

本页组合用于人工 Position 阶段。后续自动 Offboard 任务使用 EGO 轨迹规划与跟踪，
不应将人工位置模式的 Collision Prevention 当作 Offboard 的避障保证。

## 8. 出现 NO_FRESH_OBSERVATIONS 时

先查看上面状态输出中的 `reason`：

| `reason` / 提示 | 优先检查 |
| --- | --- |
| `WAIT_CLOUD` | Gazebo 未暂停，唯一 mid360s 原始射线可用；射线桥和 Gazebo 使用同一个 master |
| `WAIT_FRESH_ODOMETRY_ATTITUDE` | `/odom` 是否持续更新、PX4 DDS 域/命名空间/端口是否一致 |
| `WAIT_ACQUISITION_ATTITUDE_BRACKET` | 点云采集时刻是否有匹配的前后姿态 |
| `STALE_CLOUD_OR_CLOCK` | `/clock` 是否更新、仿真是否暂停或过慢、数据是否超时 |
| `SENSOR_OR_ODOMETRY_PUBLISHER_CONFLICT` | 是否重复启动完整入口或额外的姿态适配节点 |
| `NO_VALID_RC` | QGC/遥控器是否发送有效摇杆输入，也需检查 PX4 DDS 数据是否送达 |
| `FEEDBACK_ABSENT` | 是否处于适用控制模式、防碰撞是否运行、反馈 DDS 话题是否有数据 |

`CP_DIST not verified` / `px4_parameters_verified=false` 表示节点没有自动读回 PX4 参数，
实际值以 `pxh>` 的 `param show` 为准。

本页是在线 FAST-LIO / EGO 混合入口的组合启动说明。
如需“首飞录制原始数据 → 离线重建 → 选点 → 固定场景巡检”，使用
[固定场景操作流程](../../px4_slam_cpp/GUIDE.md)。
其录制入口也提供 `/odom` 和 `/clock`，叠加本页第 5 节的辅助避障命令即可；
录制入口与本页第 4 节的完整混合入口二选一。
