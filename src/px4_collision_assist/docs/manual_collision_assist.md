# 人工操纵辅助防碰撞

**需要启动完整 ego_upgrade 并同时人工辅助避障时，先看 [完整启动流程 README](FULL_STACK_STARTUP_GUIDE.md)。**
其中集中列出了各终端命令、共用 `/odom`/`/clock` 的配置、PX4 参数和起飞前检查。

桥接节点 `manual_collision_assist` 将原始雷达量测转换成 PX4 原生
`ObstacleDistance`。飞机继续由遥控器或 QGC 摇杆操纵，PX4 Collision Prevention
在人工位置模式中按障碍距离约束水平加速度、减速制动。ROS 节点不发布摇杆替代值、
Offboard 指令、解锁指令或模式切换，也不会自动修改 PX4 参数。

```mermaid
flowchart LR
  L[原始点云 + 采集时刻机体姿态] --> B[72 个水平距离扇区]
  B --> C[PX4 Collision Prevention]
  R[遥控器 / QGC 摇杆] --> P[PX4 人工位置控制]
  P --> C
  C --> S[受约束的水平运动指令]
  R --> D[ROS 方向风险诊断]
  B --> D
  C --> D
```

当前 PX4 源码已在 `dds_topics.yaml` 开放障碍输入、摇杆输入观察及约束反馈接口，
桥接接口已具备；当前部署还需包含下述 PX4 非有限指令修复。适用条件为 **Position 模式、
`MPC_POS_MODE=4`、`CP_DIST>0`**。它处理水平运动，不约束上升、下降；
Altitude、Stabilized、Acro、Mission 和 Offboard 不由这项人工位置防碰撞保证。
参见 [PX4 官方 Collision Prevention 文档](https://docs.px4.io/main/en/computer_vision/collision_prevention)。

## UNKNOWN_DIRECTION 与脱离方向被锁住

`UNKNOWN_DIRECTION` 是诊断结果，表示请求方向没有完整的有效距离覆盖；它本身不发送控制指令。
此前 Gazebo ROS 点云丢弃了无回波射线：近墙方向有数据，但空旷的后方/侧方可能全是未知。
`CP_GO_NO_DATA=0` 时 PX4 会禁止进入未知方向。设成 `1` 也不能保证解除限制：PX4 仍会限制
曾经有数据、后来过期的方向；全局无有效距离时仍会制动，持续超时还会进入 Hold。

现在 `use_sim_time:=true` 默认启用 `use_gazebo_rays:=true`。新增的 `gazebo_obstacle_rays`
读取 Gazebo Classic 原始 `LaserScanStamped`，保留有限回波、有效无回波和无效射线的区别，
送至独立的 `/manual_collision_assist/ray_cloud`。原有 `/rplidar_ros/out`、建图和录包不变。
只有覆盖完整、位于避障高度带内的真实射线才能提供清空旧近障碍的距离证据；近障碍优先。
有效无回波会得到量程内的保守距离，缺失/NaN 射线仍未知。这样前方近墙时，后方/侧方
确实被观察为空旷便能退出，仍可保留 `CP_GO_NO_DATA=0`。

射线桥接更新只需停止旧辅助 launch 后重启；下面说明的 NaN 故障修复则还需更新 PX4。
若已因丢数进入 **Hold**，恢复有效数据后，需要用遥控器/QGC 主动切回 **Position**；
桥接不会擅自切换飞行模式。飞机大角度倾斜造成的真实盲区仍可能受限。

物理雷达和只录了原始 XYZ 的旧录包应指定 `use_gazebo_rays:=false`；旧录包无法补回已丢失射线。
多机仿真时指定 `gazebo_scan_topic:=/gazebo/<world>/<model>/.../laser/scan` 的实际完整话题；
单机自动选择唯一的 mid360s 扫描，发现歧义时不输出距离，防止接错飞机。

## 方向通畅但仍不响应：检查 PX4 无效指令

如果 RViz 显示 `CLEAR_WITHIN_OBSERVED_RANGE`、`Observed 72/72`，飞机仍不响应，
检查 `native_feedback_valid` 和 PX4 `listener collision_constraints 1`。
距离覆盖通畅只说明传感器观察结果；`adapted_setpoint` 含 `nan` 表示飞控计算已异常，
不能将收到反馈等同于控制器健康。现在 RViz 将这类状态标红为 `INVALID_NONFINITE_SETPOINT`，
终端持续提示，状态话题提供原始/调整后指令（非有限分量为 JSON `null`）。

2026-11-02 的现场日志证实：距离扇区短暂全部降至 19 cm，而最小量程为 20 cm，
PX4 Collision Prevention 没有找到可用的速度补偿项，原实现计算 `INFINITY * 0` 得到 NaN，
污染人工速度积分，随后距离恢复正常仍无法脱离。PX4 源码已将“无补偿项”的初值改为零；
近障碍约束和未知方向限制仍保留。ROS 桥接未放大距离、未关闭 Collision Prevention。

**此项需要同时更新 PX4，单独重启 ROS 节点不能清除飞控中的异常状态。**
同事部署使用随包提供的 [PX4 补丁及应用说明](../patches/GUIDE.md)，将修复与对应回归测试同步到 PX4。
先落地、解除解锁并停止当前 PX4/Gazebo 仿真，再编译，然后沿用原仿真命令重启：

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

随后重启本包 launch，确认 `native_feedback_valid=true`，并在前/后/左/右操纵时
核对 `collision_constraints` 的两个指令数组均为有限数值。桥接不会自动切模式或重启飞控。

## 密闭空间默认配置与包结构

本仓库只包含独立 ROS 2 包 `px4_collision_assist`。配置以本包的
`config/manual_collision_assist.yaml` 为准，使用本包自己的 launch 入口。

用户请求的静态外缘净空为 **20 cm**，当前 MB-01A 包络半径为 **0.40 m**，
所以 ROS 诊断中心距离和 PX4 `CP_DIST` 对应 **0.60 m**，人工水平速度上限为 **1.5 m/s**。
原生制动仍按速度、延迟和加速度提前介入，20 cm 不是“到达 20 cm 才刹车”，也不是已验收的贴墙精度。
近墙和窄通道中，PX4 可能把实际速度降到 1.5 m/s 以下。

PX4 配置脚本见 `config/confined_space.px4`，ROS launch 不会自动执行。修改 YAML 只改 ROS 诊断，
需要在未解锁状态同步设置 PX4 的实际参数。上方/下方辅助避障仍未实现。

本包内置的姿态/时钟入口与旧包共用同一份审计过的实现；独立入口不启动
`sensor_time_fixer`、雷达 TF、相机或任何 SLAM 节点。

## 1. 构建与环境

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select px4_collision_assist --symlink-install
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=6
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

Gazebo 射线桥接编译依赖 `ros-humble-gazebo-dev`（当前机器已安装）；同事首次部署时
通过 `rosdep install --from-paths src --ignore-src -r -y` 安装功能包声明的依赖。

PX4、Gazebo、Agent、ROS 节点应使用同一 ROS 域和 `uav_1` 命名空间。
当前 WSL 的分进程链路验证使用 `ROS_LOCALHOST_ONLY=0`；所有终端保持一致。
启动后先确认 `observations_fresh=true`，再进入 Position 进行低速验证。

## 2. 启动桥接

已有录制、场景或传感器时间/TF 入口，且 `/odom`、`/clock` 正常时，只增加桥接：

```bash
ros2 launch px4_collision_assist manual_collision_assist.launch.py \
  vehicle_model:=MB-01A px4_namespace:=uav_1 use_sim_time:=true
```

只启动了 Gazebo/PX4/Agent、尚未启动 ROS 传感器入口时：

```bash
ros2 launch px4_collision_assist manual_collision_assist.launch.py \
  vehicle_model:=MB-01A px4_namespace:=uav_1 use_sim_time:=true \
  start_sensor_pipeline:=true publish_sensor_clock:=true rviz:=true
```

在启动命令末尾添加 `rviz:=true` 可打开辅助防碰撞视图。绿色弧线表示有回波的较远距离，
红色为接近/制动风险，黄色为提前预警区，灰色短弧表示未知或过期方向；蓝环为 ROS 有效诊断间距，
青色箭头为摇杆意图，紫色为实际水平速度。图形超过 `visualization_range_m` 时截断显示，
实际发送给 PX4 的量程不受显示范围影响，当前默认显示 6 m。视图固定在 `base_link`，只显示距离、方向和状态。

`start_sensor_pipeline` 默认关闭。只能运行一套 `/odom` 和 `/clock` 发布入口；
配合首次手动测绘时，保留录制 launch 的传感器入口，辅助节点不再启动它。
真正的传感器使用墙钟时指定 `use_sim_time:=false`，无需传感器模拟时钟。

## 3. 在 PX4 控制台配置原生防碰撞

先在未解锁的仿真中配置，再选择 Position 模式。以下是初始低速验证参数，
`CP_DIST` 是从机体中心量起的距离，需要包含机体尺寸：

```text
param set MPC_POS_MODE 4
param set CP_DIST 0.60
param set CP_DELAY 0.4
param set CP_LOOKAHEAD 0.6
param set CP_GO_NO_DATA 0
param set CP_GUIDE_ANG 0
param set MPC_VEL_MANUAL 1.5
```

`CP_GUIDE_ANG=0` 时，PX4 限制朝障碍方向的输入，操作者自行选择绕行方向。
需要 PX4 在摇杆方向附近提供小角度绕行引导时，可以另行试验 `CP_GUIDE_ANG=15`；
它不是全局路径规划，也不会自动绕完整栋建筑。停止使用辅助后，如需恢复原配置，
在未解锁状态恢复你原来的参数；`CP_DIST=-1` 用于关闭 Collision Prevention。

## 4. 距离与方向处理

- 输入为 `/rplidar_ros/out` 的原始传感器坐标点云，禁止改接历史地图或世界坐标融合点云。
- 从 `vehicle_mounts.json` 读取装配，MB-01A 当前为前移 0.08 米、上移 0.08 米、向下 7°。
- `/odom` 采用本项目 `odom_tf_publisher` 的 NWU/FLU 约定：姿态由机体转到世界，
  速度在世界轴表达。使用采集时刻的前后姿态进行插值，只补偿横滚/俯仰，不使用地图位置。
- 转为重力水平的前/右/下方向，按顺时针分成 72 个 5° 扇区，0 前、18 右、36 后、54 左。
  输出 `MAV_FRAME_BODY_FRD`，距离单位厘米；围绕障碍点按 0.40 米机体水平半径收紧邻近的已观察扇区。
  角度膨胀不增加已观察范围，没有真实回波的扇区仍保持未知。
  MB-01A 最远电机中心半径约 0.256 米，加桨叶半径 0.128 米后约 0.384 米。
- 过滤机体内部点、明显地面/上方点、非有限点和量程外点。默认障碍带为机体水平面以上
  0.6 米、以下 0.45 米；这些尺寸需与实际飞机包络和姿态误差一起验证。
- **无点不等于无障碍。** 当前 Gazebo `gazebo_ros_ray_sensor` 会丢弃无回波射线并输出
  无组织点云，因此单靠这份点云无法恢复缺失射线的方向。未观察扇区保留 `65535`，
  不伪造 `max_distance+1`。`CP_GO_NO_DATA=0` 时，开阔无回波方向也可能限制飞行。
  仿真入口现使用独立原始射线桥接补足这份证据；关闭 `use_gazebo_rays` 时仍遵守上述点云限制。
  射线按机体装配和采集时刻姿态投影，清空范围受上下高度带、实际量程与传感器偏移约束，
  每个 5° 方向需覆盖其五个 1° 子方向；不会从一束斜向天空的射线推断整圈空旷。
- 点云或姿态超过 0.25 秒、姿态没有采集时刻的有效插值区间、点云时间倒退、数据结构错误、
  没有有效水平扇区或存在重复的点云/里程计/ROS 障碍发布源时停止发布。不会靠定时重发刷新旧障碍时间。
  PX4 接收端使用 DDS Agent 系统时间，原生控制器随后按自己的超时规则制动/进入 Hold。
  PX4 uXRCE-DDS 时钟同步应保持启用。仿真时钟重置后应重启辅助入口。

## 5. 检查是否生效

```bash
ros2 topic echo /manual_collision_assist/status
ros2 topic echo /uav_1/fmu/in/obstacle_distance
```

在 PX4 控制台检查：

```text
listener obstacle_distance 1
listener collision_constraints 5
```

诊断字段：

| 字段 | 含义 |
|---|---|
| `observations_fresh`、`known_sectors` | 当前距离数据是否新鲜、观察到了多少方向 |
| `explicit_ray_evidence`、`ray_observed_sectors` | 是否启用了保留无回波的射线输入，以及具有完整射线覆盖的方向数 |
| `manual_input_fresh`、`manual_input_valid` | 是否收到新鲜、有效的 PX4 摇杆输入 |
| `position_mode` | 新鲜的 PX4 状态是否为 Position 模式 |
| `direction_assessment` | 摇杆水平意图对应的距离风险 |
| `direction_distance_m` | 所请求方向的最近有效距离 |
| `direction_coverage_ratio` | 请求方向附近检查角度内的覆盖比例，默认检查两侧各 10° |
| `motion_assessment` | 按实际速度方向判断的风险，松杆或反向打杆时仍检查惯性运动 |
| `diagnostic_stopping_distance_m` | 配置间距 + 接近速度×(延迟+前瞻) + 速度平方/(2×减速度)，仅为风险提示 |
| `early_warning`、`early_warning_state` | 基于实际运动及摇杆期望速度的提前提示，区分提前预警与当前制动风险 |
| `early_warning_distance_m`、`time_to_clearance_s` | 当前预测预警阈值与到静态间距的估计时间 |
| `bridge_wait_ms`、`bridge_processing_ms`、`acquisition_to_publish_s` | 成功发布时等待、处理耗时和采集数据年龄 |
| `native_feedback_fresh` | 最近是否收到 PX4 真正执行 Collision Prevention 的反馈 |
| `native_feedback_valid`、`native_feedback_state` | 反馈中的原始/调整指令是否均为有限数值；非有限指令为 `INVALID_NONFINITE_SETPOINT`，不能视为正常放行 |
| `native_setpoint_modified` | PX4 原始与调整后水平指令是否存在明显差异 |
| `native_original_setpoint`、`native_adapted_setpoint` | PX4 水平指令数组；无反馈时为 `null`，非有限分量也为 `null` |
| `native_invalid_feedback_messages` | 节点启动以来收到非有限原生指令反馈的次数 |
| `configured_diagnostic_clearance_m`、`effective_diagnostic_clearance_m` | 用户设置的诊断间距与至少覆盖机体半径的有效诊断间距 |
| `clearance_below_body_radius` | 用户设置是否小于机体半径 |
| `px4_parameters_verified` | 当前为 false，尚未通过独立接口读回 PX4 参数，ROS 值不能代表实际 CP_DIST |

摇杆 `pitch>0` 表示前进、`roll>0` 表示向右，二者共同构成斜向输入。
没有水平输入时不把纯偏航或油门解释为水平避障请求。未知方向不会被显示为安全。
方向诊断按当前机头方向近似，检查周围一段角度。发现近障碍立即提示，恢复为通畅需要额外
0.02 米迟滞间距，减少临界距离附近反复切换；覆盖不完整时保持未知，不能仅靠中间一束回波判定通畅。
这个迟滞只影响 ROS 提示，不延迟向 PX4 发布近障碍量测。PX4 内部还考虑航向设定、速度限幅、制动和引导，
所以是否真正介入以 `collision_constraints` 反馈为准。诊断配置里的间距/延迟不会修改 PX4 参数。

先在仿真低速验证前/后/左/右、斜向接近与松杆，确认向远离障碍的方向仍能操纵；
再停止点云发布验证超时制动。桥接回归测试覆盖消息与坐标转换，不等同于整机飞行验收。

## 6. 运行时调整与后续方向

以下 ROS 参数支持热更新，无需重启：`diagnostic_clearance_m`、`diagnostic_delay_s`、
`diagnostic_deceleration_mps2`、`direction_probe_half_angle_deg`、`diagnostic_release_hysteresis_m`、
`diagnostic_preview_s`、`diagnostic_warning_horizon_s`、`diagnostic_manual_speed_mps`、
`stick_deadzone` 和 `visualization_range_m`。数值必须为合法浮点数；失败的原子批量修改不会部分生效。
安装位置、量程、障碍高度带和数据源等参数需要重启节点。
热更新不会自动写回 YAML；希望下次启动沿用时，还需修改配置文件。

```bash
ros2 param set /manual_collision_assist diagnostic_clearance_m 0.60
ros2 param set /manual_collision_assist direction_probe_half_angle_deg 10.0
ros2 param set /manual_collision_assist diagnostic_release_hysteresis_m 0.02
```

这些命令只调整 ROS 的风险提示。实际防碰撞距离仍应在 PX4 控制台设置、核对：

```text
param set CP_DIST 0.60
param show CP_DIST
```

配置小于机体半径时，保留用户配置，但有效 ROS 诊断间距至少为机体半径，并明确报告
`clearance_below_body_radius=true`。这不会自动修正 PX4 中可能过小的 CP_DIST。

后续优先方向：通过独立只读接口取得 PX4 实际 CP_DIST/CP_DELAY/MPC_POS_MODE；保留无回波射线的
有效量测的物理雷达接入；针对上下方向设计独立约束；在仿真中测量不同速度、延迟、
薄杆和动态障碍下的制动距离与误报率。当前的水平 ObstacleDistance 接口不能直接代替垂直防碰撞。
