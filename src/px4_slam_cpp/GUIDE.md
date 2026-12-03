# px4_slam_cpp：PX4 v1.17、FAST-LIO 与 EGO-Swarm

此包负责传感器预处理、采样时间 TF、PX4 里程计、任务航点和启动集成。
FAST-LIO 估计器位于 `../third_party/fast_lio_ros2/`，EGO 局部规划器位于
`../third_party/ego-swarm-ros2/`；跟踪和混合地图节点位于 `../px4_slam_ego_bridge/`。
完整使用说明见 [集成文档](../README_EGO_SWARM_PX4_V1.17.md)。

同事提供的 BTC 全局定位包与本工程的接口差异、地图复用方式和待实施步骤见
[全局定位融合方案](docs/global_localization_integration.md)。

**完整工程同时启用人工辅助避障：**直接使用 [完整启动流程 README](../px4_collision_assist/docs/FULL_STACK_STARTUP_GUIDE.md)，
按终端启动 PX4/Gazebo、Agent、完整混合入口和辅助避障，并核对人工阶段参数。

## MB-01A 装配与统一外参

使用 MB-01A 时，在 EGO-Swarm、FAST-LIO 混合入口和场景入口增加 `vehicle_model:=MB-01A`。
该选择同时配置静态 TF、FAST-LIO 参考位姿、世界坐标对齐器及相机；默认兼容选择仍为
`iris_mr20_2mmw`。切换后需退出旧 launch 再启动，不能同时发布两套安装 TF。

以下位置已按当前 `MB-01A.sdf` 及其引用组件重新核对，坐标为 base_link 的 FLU，长度单位米：

| 装配 | XYZ | RPY（弧度） |
| --- | --- | --- |
| MID360S 雷达与专用 IMU | `(0.08, 0, 0.08)` | `(0, 0.122173048, 0)`，前向轴下俯 7° |
| PX4 自身 IMU link | `(0, 0, 0.02)` | `(0, 0, 0)`；不是 FAST-LIO 使用的 IMU |
| 相机外壳 | `(0.08, 0, 0.02)` | `(0, 0, 0)` |
| 相机光心 | `(0.112, 0, 0.02)` | 光学轴 Z 向前、X 向右、Y 向下 |
| GPS | `(0.05, 0, 0.04)` | `(0, 0, 0)` |

装配入口是 [vehicle_mounts.json](config/vehicle_mounts.json)，相机使用
[rgb_camera_mb01a.yaml](config/rgb_camera_mb01a.yaml)。`base_link → mid360s` 带上述位置和旋转，
`mid360s → mid360s::mid360s` 仅是同一实体的恒等别名。雷达与专用 IMU 共点共轴，
所以 LiDAR→IMU 的 FAST-LIO `extrinsic_T=0`、`extrinsic_R=I`，不应再次添加 7°。
机体→IMU 的位置和 7° 旋转则共同用于参考对齐、姿态先验、恢复及轨迹显示。
MB-01A 没有 MR20 毫米波组件，所选入口默认不发布其 TF，也不订阅不存在的雷达输入。

```bash
# 原 EGO-Swarm 入口
ros2 launch px4_slam_cpp bringup_ego_swarm.launch.py \
  vehicle_model:=MB-01A px4_namespace:=uav_1 \
  use_sim_time:=true publish_sensor_clock:=true

# 手动测绘录制；MB-01A 和旧场景使用不同名称，避免混淆采集外参
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_mb01a scene_mode:=record \
  px4_namespace:=uav_1 use_sim_time:=true publish_sensor_clock:=true record_live_map:=true rviz:=true
```

新录包的 `recording.json` 和 `fastlio.yaml` 固定本次装配参数。离线重建读取录制时的
位置/旋转；旧录包不因当前选择 MB-01A 而套用新外参。原始 bag 与已有场景保持不变。
如果采集时用了 MB-01A，但忘记给录制入口传 `vehicle_model:=MB-01A`，可以用下述
重建命令的 `--vehicle-model MB-01A` 显式修正录包中保存的旧装配信息。

## 人工遥控辅助防碰撞

已拆为同仓库的独立 ROS 2 包 [px4_collision_assist](../px4_collision_assist/GUIDE.md)。
新包不依赖 SLAM、地图、EGO 或 PCL，自带 PX4 姿态/时钟适配及可选 Gazebo 射线桥接。
当前密闭空间配置为机体外缘净空 20 cm（包络半径 0.40 m、中心距离 0.60 m），
人工水平速度上限 1.5 m/s。PX4 参数需要按新包说明单独同步；ROS launch 不自动写参数。

新入口为 `ros2 launch px4_collision_assist manual_collision_assist.launch.py ...`。
原 `ros2 launch px4_slam_cpp manual_collision_assist.launch.py ...` 和旧 `ros2 run` 入口仍可转发。
原始点云、地图重建、任务和规划入口保持原有接口。使用细节见
[完整辅助避障说明](../px4_collision_assist/docs/manual_collision_assist.md)。

## 旧 Iris 机头 RGB 相机配置（兼容入口）

`iris_mr20_2mmw` 通过固定关节安装 `mono_rgb_camera`，相机朝机体前方。
模型采用可运动的 30 g 组件，机壳位于 `base_link` 的 `(0.28, 0, 0.02)` 米处，
镜头在机壳前方 0.032 米，光心相对机体为 `(0.312, 0, 0.02)` 米。
配置见 [rgb_camera.yaml](config/rgb_camera.yaml)，距离单位米，角度单位弧度。

| 数据/坐标系 | 配置 |
| --- | --- |
| 原始 RGB 图像 | `/sim_camera/rgb/image_raw`，1280×720，目标频率 30 Hz |
| 相机内参 | `/sim_camera/rgb/camera_info`，以传感器实际发布的 K、D、P 为准 |
| 镜头 | 理想针孔、水平视场 90°、零畸变，名义 fx=fy=640 像素 |
| 安装 TF | `base_link → mono_rgb_camera_link → mono_rgb_optical_frame` |
| 光学轴 | X 向右、Y 向下、Z 向前；光学帧相对机壳 RPY 为 `(-π/2, 0, -π/2)` |
| 标定检查状态 | `/sim_camera/calibration_status`，正常为 `CALIBRATED` |

MID360S 仍在机体 `(0, 0, 0.08)` 米处，雷达和 IMU 外参不变。
将 MID360S 点转换到相机光学帧时，使用 TF 查询
`lookupTransform("mono_rgb_optical_frame", "mid360s", 点云采样时间)`。
当前固定安装对应 `p_camera = R × p_lidar + t`：

```text
R = [ 0 -1  0 ]      t = [ 0.000 ] 米
    [ 0  0 -1 ]          [-0.060 ]
    [ 1  0  0 ]          [-0.312 ]
```

混合入口 `bringup_ego_fastlio_hybrid_corridor.launch.py` 和场景入口
`inspection_scene.launch.py`（录制、在线建图、巡检模式）默认启用相机外参节点；
纯地图编辑模式不启动传感器节点。无需相机时加 `use_rgb_camera:=false`，
它只关闭 ROS 相机外参/检查节点；Gazebo 相机由 SDF 单独控制。
安装参数改变时同时修改 Gazebo 模型与 YAML，并重启；ROS 配置参数为只读，避免运行时修改后 TF 未同步。
相机没有接入 FAST-LIO 状态估计，也不提供深度；本次接入提供图像、内参和相机/雷达几何关系。

只检查相机 TF/内参、不启动规划或飞行控制时，在已 source 的终端执行：

```bash
ros2 run px4_slam_cpp camera_extrinsics_node --ros-args \
  --params-file "$(ros2 pkg prefix --share px4_slam_cpp)/config/rgb_camera.yaml" \
  -p use_sim_time:=true
ros2 topic echo /sim_camera/calibration_status --once
```

以上节点会常驻；状态命令需在另一个终端执行。完整 launch 已启动时不要再单独启动同名节点。
RViz 的 **Front RGB Camera** 图像项默认关闭，勾选后显示；也可以运行 `rqt_image_view`，
选择 `/sim_camera/rgb/image_raw`。图像保留 Gazebo 采样时间，不用当前接收时间重打时间戳。
原测绘录包继续记录点云、IMU、位姿和 TF；如需留存 RGB，可另行录制图像和 CameraInfo。

更新模型后须重新加载 Gazebo 中的无人机，已有实例不会自动增加相机。
先确认 `camera_info` 与图像都有输出，再检查 `CALIBRATED`；该状态验证内参/帧名匹配，
物理安装的一致性通过 SDF/YAML 对照检查，不是在线视觉外参估计。

## 固定场景：首飞录制 → 离线重建 → 地图选点 → 地图复用巡检

本节命令以 MB-01A 为例，录制和巡检都显式选择该模型。使用旧 Iris 时改为
`vehicle_model:=iris_mr20_2mmw`，并使用与该模型实际采集数据对应的场景。

新流程使用 `inspection_scene.launch.py`；原有 hybrid 入口仍用于在线建图和一次性任务。
RViz 按模式加载精简配置：录制默认显示 FAST-LIO 累积地图、当前扫描与轨迹；编辑只显示保存地图、
选点和编号；巡检显示保存地图、航点编号、全局/局部路径、实际轨迹和当前位姿。
编辑使用 `inspection_scene.rviz`，巡检使用 `inspection_navigation.rviz`。
默认不叠加 EGO 膨胀栅格、融合点云、FAST-LIO 历史图和调试 TF，避免把不同来源的点云当作保存地图。
先退出原有任务控制 launch，保留 PX4 仿真、通信 Agent 和 QGC。首次由你手动飞行；
录制阶段启动传感器时间、TF、PX4 位姿转换、录包和 FAST-LIO 实时建图预览，不启动自动起飞或 Offboard 控制。

巡检会先通过重定位、连续三次确认及全局路线检查，再交给 EGO 和 Offboard。
若 EGO 显示 `WAIT_TARGET`，先查看 `/inspection_scene/status` 的 `reason`、`rms`、`overlap`；
`HIGH_RESIDUAL` 表示地图配准未通过，并不表示激光雷达或 FAST-LIO 没有输出。
精配准最多执行 120 次迭代，改善重启后航向初值有偏差时的收敛；
0.25 米残差、0.65 重叠率和 0.001 几何质量门槛保持生效，连续确认前不会解锁任务。

### PX4 数据源与参考重置

同一个 ROS 域和 `/uav_1` 命名空间只能有一套 PX4 发布源。局域网内另一台电脑也使用
相同配置时，会混入两套位置、里程计和状态。典型表现是重置计数 `4→5→4`、
`1→2→1` 反复交替，并持续显示 `origin=1`；此时不能通过放宽定位门槛解决。
场景节点和跟踪器会明确报告 `PX4_SOURCE_CONFLICT` 并阻止任务继续。

本流程示例使用独立 ROS 域 **6**。应在启动 Gazebo、PX4、Agent 和 ROS 任务的
各个终端统一设置；Gazebo 的传感器插件需重启后才会使用新域。
本仓库 PX4 的启动脚本会根据启动终端的 `ROS_DOMAIN_ID` 设置 `UXRCE_DDS_DOM_ID`。
仅修改巡检 launch 所在终端不能改变已运行的 PX4 或 Gazebo。

如果需要在已运行、未解锁的 PX4 上切换 DDS 域，以下命令在 **PX4 的 `pxh>` 控制台**执行，
本机 Agent 端口沿用 8881：

```text
uxrce_dds_client stop
param set UXRCE_DDS_DOM_ID 6
uxrce_dds_client start -t udp -h 127.0.0.1 -p 8881 -n uav_1
```

重新启动仿真和 ROS 任务后检查：

```bash
ros2 topic info /uav_1/fmu/out/vehicle_local_position_v1
ros2 topic info /uav_1/fmu/out/vehicle_odometry
ros2 topic info /uav_1/fmu/out/vehicle_status_v1
```

三个话题的 `Publisher count` 均应为 **1**。冲突消除后重新启动巡检；若保持原场景节点，
在未解锁状态执行 `inspection_scene reset`，不能直接沿用冲突前的定位和轨迹。
每套独立仿真分配不同的域号，不要求固定为 6，也不要让所有同事统一改成 6。
确实需要共享 ROS 域时，各飞机必须使用不同命名空间。

单一数据源的正常参考更新按阶段处理：未解锁时重新定位；起飞爬升且 EGO 从未启用时，
仅允许有界、单次、未改变地理原点的更新，先制动等待参考稳定，再通过三次独立配准和
全部全局航段检查。保留原地面返航点，并按 PX4 报告的位置重置量修正起飞目标，
不会把空中悬停点当作新的地面。已经进入局部巡检后、真正的原点变化或超出范围的更新，
仍会锁定任务，需在未解锁状态重置。定位质量门槛不变。

每个终端先执行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=6
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

### 1. 首次手动飞行，记录原始数据

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_01 scene_mode:=record px4_namespace:=uav_1 \
  use_sim_time:=true publish_sensor_clock:=true record_live_map:=true rviz:=true
```

`record_live_map` 默认开启。录制窗口固定在 `camera_init`，按高度着色的 **Accumulated survey map**
显示已经积累的观测表面，橙色 **Current registered scan** 显示当前扫描，粉色 **Survey trajectory**
显示轨迹。结合表面缺口判断哪里还需补扫；轨迹经过不能证明所有周边表面已被观察。
该预览只增加 FAST-LIO 估计器，原始录制继续独立运行；不创建正式 `scene.json`，不替代下一步离线重建。
预览的分块缓存位于场景下 `preview/<会话>/`。如需降低计算负载，设 `record_live_map:=false`，
录制窗口恢复当前一帧原始点云和 PX4 轨迹。已有辅助避障继续共用 `/odom` 和 `/clock`，不重复启动适配节点。

等待 `SURVEY_COUNTS` 中点云、IMU、`/ego/odom` 数量持续增加，再手动起飞，覆盖起降区、
巡检区及连接通道。记录原始 PointCloud2（保留字段和逐点时间）、IMU、同步 ENU 位姿、
PX4 参考/重置状态、TF 和静态外参；同时保存本次 FAST-LIO 配置。数据按 1 GiB 分包写磁盘。
开始时静止至少数秒，便于后续离线 IMU 初始化。录制数据不会因在线建图显示异常而丢失。

手动降落后在另一个终端停止录制；等待 `RECORDING_SAVED` 后再重建：

```bash
ros2 run px4_slam_cpp inspection_scene stop-recording
```

`Ctrl+C` 也会正常关闭录包；强制杀死、磁盘写入失败或不完整的数据不会自动导入地图。
录制状态：`ros2 topic echo /inspection_scene/recording_status`。

### 2. 离线重建地图

```bash
ros2 run px4_slam_cpp inspection_survey rebuild \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_01" --rate 0.5
```

这里会真实回放录制的雷达、IMU、同步参考位姿，运行 FAST-LIO 前端和关键帧优化后端，
再保存完整 PCD。默认半速回放给估计器更多处理时间；不是把在线 PCD 改名或简单叠加原始扫描。
重建在独立 ROS 域运行，不启动任务控制节点；无需连接在线飞机。原始 bag 保留，可重复重建。
成功时输出 `REBUILD_SAVED`，才生成可选点的 `scene.json` 和不可变地图版本。
保存前会停止回放估计器，固定完整关键帧归档，再运行离线跨关键帧表面配准。
配准使用其他关键帧作为目标，固定首帧坐标及每帧的俯仰/横滚，只修正有几何约束的
XYZ/航向；相对初始位姿最多修正 0.75 米、3°。没有重叠或不可观测的方向保持原样。
还使用未参与拟合、间隔至少 20 秒的重复扫描检查结果；明显退化时保留原位姿。
不删除未匹配的真实表面来压低误差，也不修改原始 bag、PX4、飞控 TF 或已保存场景。
`refinement.json` 和对应 `.poses.txt` 保存配准前后残差、重叠率、独立检查结果及每帧修正。
这些是跨帧一致性指标，不是对 Gazebo 场景真值的精度认证。
已存在地图时拒绝覆盖；重新测绘或比较参数请换场景目录，通过
`--recording /完整路径/recordings/<会话>` 复用同一原始数据。

如果实际采集模型是 MB-01A、录包却保存了旧 Iris 的平装外参，指定原录制会话，重建到新目录：

```bash
ros2 run px4_slam_cpp inspection_survey rebuild \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_01_mb01a_rebuild_02" \
  --recording "$HOME/ros2_ws/maps/scenes/site_01/recordings/<原录制会话>" \
  --vehicle-model MB-01A --rate 0.5
```

此参数只用于已确认实际使用该模型的录制。它在新的重建目录生成 `replay_fastlio.yaml`
及 `calibrated_replay/`，统一 LiDAR/IMU 到机体外参和对应的静态装配 TF；原始
`recording.json`、`fastlio.yaml` 与 bag 保持不变。当前 MB-01A 外参为
`[0.08, 0, 0.08, 0, 0.122173048, 0]`（米、弧度），即向下倾斜 7°。
`mount_calibration.json`、`replay_calibration.json` 记录所选参数和修正的 TF 边。
不传此参数时继续使用录制时保存的外参；已有地图仍拒绝覆盖。重复重建前应先结束上一轮重建。

重建前会只读检查原始采集顺序与 PX4 参考重置。单独的航向修正，在位置/高度重置计数、
地理原点不变且位置、速度连续、航向变化与 PX4 报告一致时允许重建，
不会仅因重置次数非零要求重录。原始录包保持不变；默认根据已核实的航向修正，
在单独的派生回放包中回溯修正早期参考姿态，再初始化 FAST-LIO 的固定坐标关系。
这样避免把起飞前尚未收敛的航向永久锁入地图。导航位置、速度、雷达/IMU 数据、
采样时间和 PX4 重置元数据均保持不变；多个修正按时间累计处理。
真实时钟回退、位置/高度/原点变化或证据不足时仍拒绝，错误会给出时刻和检查报告路径。
只读查看某次录制的检查结果：

```bash
ros2 run px4_slam_cpp inspection_survey audit \
  --recording "$HOME/ros2_ws/maps/scenes/site_01/recordings/<录制会话>"
```

每次重建的 `rebuilds/<会话>/input_audit.json` 保存输入检查详情；
`replay_calibration.json` 记录回放校准来源、修正量和样本数，`calibrated_replay/` 保存派生包；
无航向重置时直接使用原包。`--heading-calibration off` 可关闭校准作对比。
`reconstruction.log`、`result.json` 保存过程和输出统计。
已有地图不会被自动替换：比较重建效果请指定新场景目录，并用 `--recording` 指向原始录制会话。
重建成功表示流程完成；选点前仍应检查墙面重影、结构厚度与轨迹一致性。
默认拒绝明显提前停止的重建；如确实是末段没有回波，应检查日志与缺失范围后再使用
`--allow-gaps` 接受部分地图。离线回放不会消除传感器标定错误或凭空补出未扫描区域。
`REBUILD_PROGRESS` 同时显示前端等待原因，例如 `WAIT_REFERENCE_ORIGIN_QUALITY`。
`result.json` 的 `head_gap_s` 记录首个可信输出前的空缺；超过 5 秒会明确警告，
不能把 `REBUILD_SAVED` 当成起降区已完整覆盖的证明。

已有一次成功重建时，可以直接复用其关键帧归档生成对照地图，不需要重新录制或再次回放：

```bash
ros2 run px4_slam_cpp inspection_survey refine \
  --source-rebuild "$HOME/ros2_ws/maps/scenes/site_01/rebuilds/<已完成重建会话>" \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_01_refined"
```

目标场景必须没有 `scene.json`。完成时输出 `REFINEMENT_SAVED`；随后将编辑命令的
`scene_name` 改成 `site_01_refined`，检查几何结构后重新选点保存。原场景及任务保持原样。
新地图无法补回原重建没有接纳的早期扫描；`first_keyframe_gap_s` 和质量警告保留这一限制。

### 3. 加载重建地图，选点并保存任务

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_01 scene_mode:=edit rviz:=true
```

编辑阶段不连接飞行控制。RViz2 的 Fixed Frame 为 `inspection_map`，用 **Publish Point**
依次点击地图，编号用于标识原任务点；巡检时自动优化访问顺序。默认目标位于点击表面上方 5 米；每个点带高度标签。
调整高度、撤销、保存：

```bash
ros2 param set /inspection_scene waypoint_height 8.0
# 若希望固定地图 z=8 米，另外执行：
ros2 param set /inspection_scene height_relative_to_click false
ros2 run px4_slam_cpp inspection_scene undo
# 清空：ros2 run px4_slam_cpp inspection_scene clear
ros2 run px4_slam_cpp inspection_scene save-mission
```

选点间距使用 `global_clearance`，最低为 0.8 米；坐标无效或超出地图边界的点不保存。
编辑与巡检应使用相同间距；例如选点按 0.8 米通过后，巡检改成 1 米可能使某个航点失效。
任务绑定地图版本、校验值和 ENU 三维坐标，不改写原 GPS `mission_file/mission.json`。
保存后在编辑终端按 `Ctrl+C`，等待编辑节点和 RViz 退出，再启动巡检。
同一个 ROS 域只允许一个地图会话；不同 `scene_name` 也不能同时运行编辑和巡检。
重复启动会直接提示现有会话的 PID、模式和场景，不会继续启动新的任务节点。

### 4. 后续巡检：重定位 → 地图全局规划 → EGO 局部规划 → Offboard

下面的 `scene_name` 必须与选点并保存任务的场景一致。当前 MB-01A 示例使用已保存的 `site_mb01a`、无 GNSS LIO→EKF2、SC/GICP 和 1.0 m/s；其他场景只修改 `scene_name`，并验证其参考库和地图版本。

下面命令**明确设置** `execute_mission:=false`，用于地面预检。该模式运行真实传感器、
重定位、全部全局路线和局部地图输入，但不启动任务监督器、目标桥或 Offboard 跟踪器，
因此不会自动解锁或起飞。`ready=true` 表示定位与路线检查完成；地面检查不替代飞行验收。
检查结束后退出该 launch，再将下述命令中的 `execute_mission:=false` 改为 `execute_mission:=true` 启动实际巡检，不能同时运行两套。新增 `gnssless_lio_ev:=true` 和 `fastlio_imu_reliable:=true`，并确保 PX4 `EKF2_HGT_REF=3` 已在未解锁时保存并重启生效。详细 SHM/时钟告警及命令见 [完整使用文档](../README_EGO_SWARM_PX4_V1.17.md)。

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
  rviz:=true
```

地面静止、未解锁时进行雷达与保存地图的配准，连续三次确认后固定地图到本次 PX4 ENU 的变换。
然后基于完整地图对起飞位置和所有任务点之间的点对运行三维加权 A*（启发式权重 1.05），检查障碍间距，
用逐段碰撞检查缩短路线。以这些避障折线的实际长度作为代价，优化遍历全部任务点并返航的访问顺序。
18 点以内使用 Held-Karp 精确排序，19–50 点使用多起点最近邻和 2-opt 快速近似优化；
默认 `mission_order_max_points=50`，大任务排序预算 `mission_order_timeout_s=2.0` 秒，A* 点对计算耗时另计。
原任务文件及原点编号保留，任务下发、总路线和 EGO 当前航段使用同一优化顺序。全部路线准备成功才发布任务；失败保持等待。
搜索缓存网格净空，并用完整碰撞检查后的可见走廊连接终点；保留每段 5 秒/30 万搜索单元上限。
终端输出 `Mission A* pair ... ready`、最终访问顺序及优化前后的含返航距离，或具体失败点对。
状态中的 `mission_visit_order` 给出原点编号，`mission_order_method` / `mission_order_optimal` 标明精确或近似，
`mission_route_length_m` / `recorded_route_length_m` 给出优化后与原顺序长度。近似结果不会比原顺序更长。
精确排序只针对已计算的点间路线代价，不代表加权 A*、EGO 平滑及动态避障后的连续飞行轨迹也严格最短。
EGO 停在 `WAIT_TARGET` 时，先执行 `ros2 run px4_slam_cpp inspection_scene status`，
查看 `localized`、`global_route_ready` 和 `reason`，区分重定位、全局搜索和任务下发阶段。
起飞与返航高度沿用跟踪器/监督器的起飞位置上方 2.5 米。

`/global_path` 显示地图规划总路线，`/inspection_scene/active_route` 为当前航段。
EGO 直接以该航段作为参考，在滚动局部地图里连续优化可执行轨迹；实时发现新障碍时局部绕行。
重复路线消息不重置进度，路径交叉处不跳到远处航段。B 样条优化和完整碰撞检查仍然执行，
最终只有 `ego_offboard_tracker` 一个节点发送 PX4 设定值。
全局路线不会与局部路线分别争用飞控，也不会仅显示在 RViz 而不参与规划。

`global_resolution` 是全局搜索栅格大小（0.2～2 米）；`global_clearance` 是到地图障碍点的
最小距离（0.5～5 米）；`global_height_margin` 限定高于地图最高点的搜索余量（0～30 米）。
全局搜索有点数/时间限制；复杂场景可适当增加中间巡检点。点云只表示已观测的障碍表面，
不能证明所有未观测空间可通行；首飞应覆盖后续飞行通道，实时局部地图继续负责在线检查。
10 m/s 是速度上限，转弯、窄通道和避障时由规划器降低速度。

```bash
ros2 run px4_slam_cpp inspection_scene status
# 地图中的 x y z、航向角（度）：缺少地理初值时，未解锁状态设置初值
ros2 run px4_slam_cpp inspection_scene initial-pose 2.0 -1.0 0.3 90.0
# 排除故障后，未解锁状态重新定位：
ros2 run px4_slam_cpp inspection_scene reset
```

定位需要有效 PX4 局部里程计；地理参考或 RViz **2D Pose Estimate** 给配准初值。
当前是约 8 米/30 度初值范围的局部匹配，没有无初值全地图搜索。
任务执行期间固定地图变换；定位验证过期时，制动等待、暂停规划并停用旧轨迹。
完全停止后可以受控重新定位，再以新坐标表达同一任务；任务进行中的 PX4 原点重置仍需人工处理。
每次启动执行一轮任务，完成巡检后按原监督器流程返航、降落；下一轮需重新启动。

首次重定位使用重力约束 ICP（XYZ 平移和航向四个自由度），保留 0.25 米点间残差、
0.65 重叠率、0.001 几何质量门槛。两个 ENU 坐标系共享向上方向，不能用局部地图噪声
拟合额外的横滚/俯仰；否则约 1 度倾斜会在飞出 30 米后产生约 0.5 米的高度/横向错位。
完成对齐后，飞行监测直接检验固定地图变换下的点到表面残差，避免不同视角、
体素采样相位使自由 ICP 追逐稀疏点阵，产生虚假的地图原点平移。
飞行监测同时要求表面残差不超过 0.25 米、重叠率至少 0.65、四维位置/航向几何质量至少 0.001，
且局部推算修正不超过 0.25 米及约 2 度。只见地面、明显漂移、低重叠及错误点云仍拒绝。
地图与扫描的表面方向必须一致，排除不可靠的高曲率邻域；至少 200 个且不少于扫描点数 5% 的
可靠表面对应点参与验证。空间重叠率与可靠表面支持率分别统计，避免把墙边的地面点当作墙面约束。
另外要求每个有效表面方向的空间覆盖率至少 40%，防止大量地面匹配掩盖某一墙面方向的完全失配。
正常飞行的修正量仅供验证，不应用到地图 TF 或飞控。
若验证过期，执行门控关闭、旧轨迹作废，EGO 同时暂停规划，避免历史地图撤下后仍对旧目标反复优化。
速度降至 0.2 m/s 以下且 EGO 已停用后，允许在当前位置 2 米/3 度范围内进行重力约束重新定位；
仍须通过独立的表面、重叠和几何检查，并在同一参考周期内连续三次确认新变换。
确认后更新地图 TF、全局路线和任务的局部坐标表达，地图文件与地图中的航点保持不变。
任务带 `scene_mission_id` 和递增的 `reference_revision`，监督器检查刚性关系并保留已完成的航点编号，
返航位置随同一坐标变换更新。过期版本、任务形状改变或超出重新定位范围时不会恢复旧任务。
恢复后从实测位置重新规划，并要求新轨迹；正常路线重规划沿用已有样条和已确认的绕行侧，
通过软路径约束抑制横向摆动，碰撞和动力学检查继续生效。
状态中的 `verification_metric=fixed_surface`、`rms` 为表面残差；`euclidean_rms` 保留点间距离诊断，
`surface_correction_m`、`surface_correction_deg` 显示未应用的局部修正量。
`CONFIRMING_STOPPED_RELOCALIZATION` / `recovery_confirmations` 表示悬停重定位确认中；
`STOPPED_RELOCALIZATION_CONFIRMED` / `reference_revision` 表示已重新发布同一地图任务。
连续确认按扫描接收时刻之间的间隔计算，配准耗时不会重复计入；每次结果仍须满足原有 5 秒输入有效期。
`match_source_age_s` 显示配准完成时扫描的年龄，`recovery_source_gap_s` / `verification_source_gap_s`
显示相邻确认扫描的间隔。过期结果明确报告 `MATCH_RESULT_STALE`，不计入确认次数。

当前提交已通过离线回归、真实点云回放和初始定位检查；尚未完成 `site_01_calibrated` 的完整巡检飞行验收。
该场景实际运行中仍出现 `RECOVERY_OUTSIDE_LOCAL_ENVELOPE`：恢复变换超过 2 米或约 3 度时继续保持悬停。
本版本保留这些检查，供后续定位与规划开发、复测使用。

### 文件位置

默认根目录 `~/ros2_ws/maps/scenes/site_01/`，可用 `scene_root` 修改：

- `recordings/<日期时间_会话>/bag/`：原始 rosbag2 SQLite 数据，按大小分包。
- 同目录 `recording.json`、`fastlio.yaml`：关闭状态、话题计数/时间间隔、地理参考与标定配置。
- `latest_recording.json`：最近一次正常关闭的录制路径。
- `rebuilds/<日期时间_会话>/`：离线重建日志、统计、完整优化地图、关键帧归档。
- `scene.json`、`versions/<版本>.pcd`：校验过的固定场景地图。
- `mission.json`：地图版本绑定的巡检点。

`scene_mode:=auto` 在无数据时进入录制；已有原始数据时提示先重建；地图未保存任务时进入编辑；
地图和任务完整时进入重定位巡检。`scene_mode:=mapping` 保留旧在线建图快照流程作为兼容入口。

## 原有单激光雷达仿真启动

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=6
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch px4_slam_cpp bringup_ego_fastlio_hybrid_corridor.launch.py \
  px4_namespace:=uav_1 \
  use_sim_time:=true \
  publish_sensor_clock:=true \
  fastlio_reference_pose_assist:=true \
  fastlio_global_backend:=true \
  mission_file:=$HOME/ros2_ws/src/ego_upgrade/px4_slam_cpp/mission_file/mission.json \
  ego_max_vel:=10.0 \
  rviz:=true
```

此入口默认 `use_radar_sensors:=false`，只启动当前模型的激光雷达过滤链。
毫米波传感器的兼容代码保留；使用有毫米波雷达的旧模型时同时设置
`use_radar_sensors:=true publish_radar_mounts:=true`。
单独的 `CPP_dynamic_tf.launch.py`、`CPP_sensors_filters.launch.py` 和普通 EGO 启动仍默认支持原多传感器模型。

可用入口还包括 `bringup_ego_fastlio.launch.py`、`bringup_ego_swarm.launch.py`，
以及对应的 `navigation_ego_fastlio.launch.py`、`navigation_ego_swarm.launch.py`。
旧文档中的 `bringup.launch.py`、`navigation_mandatory_inspection.launch.py` 已不存在，故移除这些失效示例。

## 通道居中与障碍物间距

当前入口默认启用通道居中偏好：两侧有障碍物时尽量平衡左右间距，只有一侧时适当远离。
几何引导先选择较居中的种子，轨迹优化和时间细化同时保留横向居中代价，减少优化后再次贴边。
这是软偏好，窄通道不会因为达不到期望间距而被额外封死；任务起终点保持准确，碰撞和动力学检查继续生效。

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `ego_center_weight` | `2.0` | 居中偏好强度，`0` 关闭，允许范围 0–10 |
| `ego_center_probe_range` | `5.0` | 每侧水平障碍物探测范围，单位米，允许 0.5–8 |
| `ego_center_clearance` | `1.5` | 单侧障碍物的期望额外间距，单位米，不超过探测范围 |

期望间距以已经膨胀的占据边界为参考，不保证在所有通道宽度、入口或任务终点处都达到该值。
只对观测到的障碍物施加偏好，不把地图外未知空间当作墙。探测范围内没有障碍时保留直行。
上述参数在启动时设置；原命令即可使用默认值。希望偏好更明显时，可在原命令末尾添加
`ego_center_weight:=3.0 ego_center_probe_range:=6.0 ego_center_clearance:=2.0`；
若分行书写，在上一行末尾补上续行符 `\`。

## 减少不必要的绕行

已经选定的绕行路线会检查可见捷径，但保留拐点的转弯余量，不主动将拐点拉向障碍边缘。
候选路线保留通道居中偏好，经过当前膨胀地图的逐段检查后才参与比较；综合考虑长度、升降和转弯，
改善不足时沿用原路线。可行捷径须至少连续确认 3 次并保持 1 秒；默认综合代价至少改善 5% 且超过 0.75。
如果优化器和恢复规划都无法生成可执行轨迹，会恢复原绕行路线，再重新检查，不反复锁定失败的捷径。
移动中的确认比较共同前方路线，并按候选自身的起终点判断绕行方向，避免飞机沿旧路线前进时反复重置确认。
每次额外改进的默认预算为 4 毫秒，并服从原有总规划预算；未完成时继续使用已检查的旧路线。
切换后仍由 B 样条优化器按当前入口位置、速度和加速度生成轨迹，保留碰撞、动力学及交接检查。
日志 `CONFIRMED_LINE_OF_SIGHT` 表示恢复直行，`CONFIRMED_SHORTCUT` 表示确认了更短的绕行。
这些改进只使用当前局部地图中已通过检查的路线，不保证整段任务的全局最短路径。

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `ego_shortcut_confirmation_s` | `1.0` | 可行捷径的最短持续确认时间，仍须至少 3 次检查 |
| `ego_shortcut_min_gain` | `0.75` | 长度、升降和转弯综合代价的最小改善量 |
| `ego_shortcut_min_ratio` | `0.05` | 综合代价至少改善 5%，同时满足最小改善量 |

上述参数不修改物理障碍膨胀距离。默认启动命令即可使用；局部地图没有可靠通路时，
仍保留旧安全轨迹或制动等待，不以减少绕行为由穿过占据或地图外区域。

## 连续性和恢复

优化器的初始约束、碰撞反弹和精修都覆盖整段局部轨迹，避免后段障碍只在最终检查时才被发现。
曲线碰撞采样按导数控制点包络限制每步距离，包含终点，不再按起终点直线距离估算采样间隔。

引导走廊默认 2 米用于维持所选通道。曲线因入口速度需要更宽转弯时，只有在整条轨迹无碰撞，
且超出走廊的采样点能通过膨胀地图中的无障碍连接线回到引导路线时才接受，避免任意换到墙体另一侧。
复杂连续弯道无法一次恢复时，会在共享的 40 ms 恢复预算内尝试较短的前向引导段，
保持入口位置、速度、加速度及完整安全检查；全局任务终点保持，后续继续滚动规划。


- 位置指令由 EGO traj_server 约 100 Hz 发布；新规划失败时保持经过检查的旧轨迹，必要时制动。
- 旧局部轨迹耗尽后发布 `TRAJECTORY_STATUS_COMPLETED`。跟踪器保持重规划开启，先按实际速度减速，
  停稳后锁定实际停止位置；不会继续追踪旧终点。新轨迹到达后恢复，过期轨迹和旧序号指令不会重新接管。
  正常重规划按未来切换时刻衔接 p/v/a；临近旧终点也保留完整计算窗口，超出旧段时按实测状态重新规划，
  并检查预测衔接区间。提前补段的时间还考虑当前速度对应的制动余量。
- 跟踪器同时检查 B 样条截止时间和实测前进进度。尚为 READY、但飞机已超过尾段的轨迹，以及
  时间戳和序号都很新、参考位置却已落后的下一段，均会被拒绝。拒绝后通知规划器按实测位置和速度重规划，
  不直接把旧局部终点作为位置设定点。正常绕行、转向和从实测位置开始的返向路径仍可执行。
- EGO 指令超时、地图暂停等等待分支统一先减速；曾在运动的飞机须连续低速 0.25 秒后才锁定实际停止位置，
  避免瞬间速度过零或滑行造成“先前进、再回到等待起点”。超时后也要求新的轨迹 ID 才恢复。
  默认规划完成距离由 1.5 米收紧至 0.3 米，位于任务接受范围内，避免规划先结束、任务仍等待到点。
- 规划器和跟踪器的位置输入只保留最新一帧。规划器按时间戳补偿最多 0.2 秒的位姿采样延迟，
  再预测未来交接点；超出范围时报告 `ODOMETRY_STALE` 并保留原已验证轨迹。
  跟踪器日志中的 `STALE_HANDOVER`、`PASSED_TAIL`、`EXPIRED` 分别表示新段空间落后、已超过尾段和时间过期。
- 绕行恢复优先使用圆滑样条和非零内部通过速度；空间过窄或边界状态无法满足约束时保留停车回退。
  所有候选仍经过碰撞、机间距离、局部地图边界和动力学检查。
- 仿真 IMU 订阅使用 RELIABLE，与 `mid360s_imu_ros` 发布者匹配。使用 BEST_EFFORT 发布的硬件时，
  可添加 `fastlio_imu_reliable:=false`，或在自定义参数文件中设置 `common.imu_reliable: false`，避免 QoS 不兼容。
- `mapping.imu_gap_recovery: true` 仅在 PX4 辅助及子图/无回波恢复均启用时生效。
  默认只允许最多 0.5 秒的正向 IMU 缺帧；暂停写历史，等待至少 0.5 秒连续 IMU 和独立验证的参考定位，
  然后重建并验证局部子图。恢复参考须在故障起点后 2 秒内合格；超过此窗口继续降级等待人工处理。参考异常不允许接管，回退、非有限输入或过大时间断层仍受保护。
- 原任务配置的航点检查悬停保留。历史地图置信度更新继续只影响规划输入，保存的历史点云保持原逻辑。

```bash
ros2 topic echo /ego/planning_status std_msgs/msg/String --qos-durability transient_local
ros2 topic echo /fastlio/tracking_status std_msgs/msg/String --qos-durability transient_local
ros2 topic echo /fastlio/runtime_diagnostics std_msgs/msg/String --qos-durability transient_local
```

规划状态提供 `start_source=ACTIVE_TRAJECTORY/ODOMETRY` 和 `guide_profile=SMOOTH/STOP_AT_CORNERS/NONE`；FAST-LIO 状态区分 IMU 恢复等待与永久停止，
运行诊断提供 `imu_gap_pending`、`imu_gap_recoveries`。时间异常输出具体的前后 IMU 时间戳和差值。

## 编译与接口

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select fast_lio ego_planner px4_slam_cpp px4_slam_ego_bridge \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

使用 `px4_msgs release/1.17`。`include/px4_slam_cpp/px4_v117_topics.hpp` 按消息
`MESSAGE_VERSION` 生成版本化话题；例如 `/uav_1/fmu/out/vehicle_local_position_v1`。
默认任务文件为 `mission_file/mission.json`，可通过 `mission_file` 启动参数覆盖。
配置、launch、任务文件随包安装；生成的 `__pycache__` 和 `.pyc` 不作为资源安装。
