# 密闭空间无人机 ROS 2 工作区

面向无 GNSS 环境的激光／视觉惯性定位、建图和巡检研发。包含 FAST-LIO、FAST-LIVO2、OpenVINS、独立 LIO＋VIO 松耦合融合、PGO 回环后端、旧图重定位、EGO 规划与 PX4 接口，以及 3DGS 数据处理工具。

这是实机开发工作区的源码快照，目标环境为 **Ubuntu 22.04 + ROS 2 Humble**。建议把实机传感器、仿真定位和飞控接入分开验收。仓库中有历史实验入口，使用前可用 `ros2 launch <package> <file> --show-args` 核对当前版本的参数。

## 1. 功能包

| 功能 | ROS 2 包 | 说明 |
| --- | --- | --- |
| 雷达仿真 | `mid360s_gazebo` | Gazebo Classic 11 雷达模型、量测插件和隔离验证场景 |
| 雷达与相机 | `livox_ros_driver2`、`seeker_camera_rgb` | Livox CustomMsg／IMU，Seeker 四目彩色原图 |
| LIO | `fast_lio`（`src/FAST_LIO`） | 激光与 IMU 里程计，原生入口输出 `/Odometry` |
| LIVO | `fast_livo`（`src/uav_fastlivo2`） | 激光、视觉、IMU 融合，发布原生里程计、机体系点云和彩色点云 |
| VIO 与松耦合 | `uav_openvins`、`uav_vio_fusion` | OpenVINS 双目里程计；独立 ESKF，LIO 主更新、VIO 异步补充 |
| 建图后端 | `pgo`、`interface` | 关键帧、回环约束、位姿图优化、地图与子图导出 |
| 重定位 | `sc_global_localization`、`uav_global_localization`、`ibtc_ros2`、`localizer` | Scan Context 与局部跟踪、BTC/iBTC 实验入口 |
| 规划和飞控接口 | `ego_planner`、`plan_env`、`path_searching`、`bspline_opt`、`traj_utils`、`quadrotor_msgs`、`px4_msgs`、`px4_slam_ego_bridge`、`px4_slam_cpp`、`px4_collision_assist` | 地图、轨迹、PX4 外部位姿、巡检与避障相关组件 |
| 标定与重建 | `calib_ros2`、`uav_3dgs` | 雷达相机外参工具，3DGS 采集／数据导出及网格生成 |
| 相机模型依赖 | `vikit_common`、`vikit_ros` | 常用投影模型、标定及图像工具 |

`external/iBTC` 保存历史参考实现。ROS 2 工作区的编译范围是 `src`。仓库中的第三方源码保留各自的许可证和署名。

## 2. 获取与编译

```bash
git clone https://github.com/qyq-j/ros2_ws.git
cd ros2_ws
source /opt/ros/humble/setup.bash

sudo apt update
sudo apt install \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-scipy \
  libeigen3-dev libpcl-dev libopencv-dev libceres-dev \
  libyaml-cpp-dev libfmt-dev nlohmann-json3-dev v4l-utils

# 新系统尚未初始化 rosdep 时执行一次 sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y \
  --skip-keys 'Ceres GTSAM PCL Eigen3 nlohmann_json ceres-solver'

colcon list --base-paths src
colcon build --base-paths src --symlink-install \
  --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
```

源码中的 `GTSAM` 与 `Sophus` 需要系统可找到对应的 CMake 包。安装后可用 `GTSAM_DIR`／`Sophus_DIR` 或 `CMAKE_PREFIX_PATH` 指定安装位置。参考 [GTSAM](https://github.com/borglab/gtsam) 与 [Sophus](https://github.com/strasdat/Sophus)。

Livox 驱动在自身目录查找 `liblivox_lidar_sdk_shared.so` 和 `include_sdk/`。随库的 SDK 共享库为 **Linux x86-64**。移植到 ARM 等平台时，用适配当前雷达型号的 [Livox SDK2](https://github.com/Livox-SDK/Livox-SDK2) 重新编译，并替换驱动目录里的共享库。只验证独立融合节点时，可以先编译对应包：

```bash
colcon build --base-paths src --symlink-install \
  --packages-up-to uav_vio_fusion
```

每个终端加载同一工作区，并按传感器端的设置选择 DDS。以下采用 Fast DDS 和域 20：

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=20 ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

## 3. Mid-360S 和 Seeker 相机

### Mid-360S

启动前按实际有线网卡和雷达地址修改 [MID360s 配置](src/livox_ros_driver2/config/MID360s_config.json)。文档中的 `192.0.2.x` 是公开示例占位地址。驱动绑定的是本机网卡 IP，接收的则是对应雷达发出的 UDP 数据。

```bash
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
```

在另一终端检查 `ros2 topic hz /livox/lidar` 和 `ros2 topic hz /livox/imu`。出现 `bind failed` 时，核对配置的本机 IP 是否已经分配给有线网卡，以及是不是有另一份驱动占用了 UDP 端口。

### Seeker 彩色输入

仓库内的彩色入口发布经过 180° 旋转的四路 BGR 图，适用于下文使用对应标定的彩色建图示例。相机已由外部驱动打开时，应使用已有图像话题。

```bash
ros2 launch seeker_camera_rgb seeker_rgb.launch.py
ros2 topic echo /fisheye/bright/image_raw --once --field encoding
```

p12 对应 `bright` 和 `right`。OpenVINS 的 `p12_estimator_v3.yaml` 使用**未旋转的原始双目图**。可由提供原始图的相机驱动发布这两路话题，或使用已经录下的同方向双目数据；彩色建图示例的 180° 输出配套的是另一份标定。分辨率、镜头模型、旋转状态和外参必须使用同一套标定。

## 4. FAST-LIO 与彩色 FAST-LIVO2 建图

在单独终端运行纯 LIO：

```bash
ros2 launch fast_lio mapping.launch.py \
  config_file:=mid360.yaml use_sim_time:=false rviz:=true
```

输出 `/Odometry`、`/cloud_registered` 和 `/path`。使用彩色 FAST-LIVO2 时切换到下面的入口，并使用已经核验的 p12 鱼眼标定。

```bash
CFG="$PWD/src/uav_fastlivo2/config"
mkdir -p "$PWD/src/uav_fastlivo2/Log/PCD"

ros2 run fast_livo fastlivo_mapping --ros-args \
  -r __node:=laserMapping \
  --params-file "$CFG/mid360_p12_rot180.yaml" \
  --params-file "$CFG/camera_p12_equi_rot180.yaml" \
  -p common.img_en:=1 \
  -p publish.pub_scan_num:=1 \
  -p pcd_save.pcd_save_en:=true \
  -p pcd_save.interval:=-1 \
  -p pcd_save.colmap_output_en:=false
```

启用 `interval:=-1` 时，正常退出后生成 `Log/PCD/all_raw_points.pcd` 和 `all_downsampled_points.pcd`。每次采集后及时归档，因为同名文件会在后续运行中更新。长时间运行时需要留意 PCD 累积的内存用量。正数间隔用于分段 PCD，适合较长的采集。

```bash
rviz2 -d "$(ros2 pkg prefix fast_livo)/share/fast_livo/rviz_cfg/fast_livo2.rviz"
ros2 topic echo /cloud_registered --once --field fields --qos-reliability best_effort
```

RViz 中的固定坐标系为 `camera_init`，彩色点云字段为 `rgb`。检查边缘是否与相机图像贴合。`/livo/body_cloud` 是机体系几何点云，`/aft_mapped_to_init` 是原生里程计；PGO 可另行订阅 `/livo/rgb_scan`。

### 可调后方遮罩

`preprocess.rear_mask.sector` 依次为中心方位角、方位半宽、最小仰角、最大仰角、最小距离和最大距离。角度以度为单位，距离以米为单位。`180°` 表示雷达 `-X`。先对照实际安装方向和原始点云，再设置扇区，近距离范围还受前端盲区限制。

```bash
ros2 param get /laserMapping preprocess.rear_mask.sector
ros2 param set /laserMapping preprocess.rear_mask.enabled false
```

## 5. PGO 与旧地图重定位

FAST-LIVO2 已在发布点云与里程计时，新终端启动匹配该接口的后端：

```bash
ros2 launch pgo fastlivo_pgo.launch.py use_rviz:=true dense_rgb:=true
```

采完后前端与 PGO 继续运行，在另一终端保存：

```bash
MAP_DIR="$PWD/maps/run_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$MAP_DIR"
ros2 service call /pgo/save_maps interface/srv/SaveMaps \
  "{file_path: '$MAP_DIR', save_patches: true}"
ls -lh "$MAP_DIR"
```

`map.pcd`、`poses.txt` 和 `patches/` 应来自同一次保存。回环通过几何验证后才会进入位姿图，判断回环是否生效要结合后端日志或 RViz 约束显示。原生彩色 PCD 和 PGO 输出可能对应不同的位姿版本。

使用已有参考库时，先启动能提供当前观测的前端，再启动重定位：

```bash
ros2 launch sc_global_localization localization_pipeline.launch.py \
  reference_dir:="$MAP_DIR" map_pcd:="$MAP_DIR/map.pcd" \
  cloud_topic:=/livo/body_cloud odom_topic:=/aft_mapped_to_init \
  use_sim_time:=false rviz:=true
```

分别观察 `/sc/status` 和 `/localization/status`。全局检索负责给出初值，局部配准负责持续跟踪。详见 [重定位包说明](src/sc_global_localization/README.md) 和 `src/px4_slam_cpp/launch` 中的集成入口。

## 6. LIO＋VIO 松耦合测试

235 实机的测试链路使用 `fast_lio /Odometry`、OpenVINS 的 p12 双目位姿和同一颗 Livox IMU。随仓库的转换脚本针对当前 p12 联合标定：

- 对以 `g` 为单位的原始 Livox 加速度做 SI 单位转换，角速度和传感器时间戳原样保留。
- 对当前 OpenVINS 包发布的相机时刻位姿，应用约 `−138.92 ms` 的 cam0→IMU 偏移。别的标定或已对齐的 VIO 输出需相应调整。
- `body`、`imu0` 和 Livox IMU 必须表示同一个物理 IMU 原点和轴向。不同挂载或不同 IMU 需要先变换外参。

先启动纯 LIO 和未旋转的 p12 双目图。以下三条分别在不同终端执行：

```bash
python3 tools/p12_fusion_bridge.py
```

```bash
ros2 launch uav_openvins openvins.launch.py \
  config_file:="$PWD/src/uav_openvins/config/p12_estimator_v3.yaml" \
  left_topic:=/fisheye/bright/image_raw right_topic:=/fisheye/right/image_raw \
  imu_topic:=/livox/imu_si use_sim_time:=false
```

```bash
ros2 run uav_vio_fusion fuse_odometry --ros-args \
  --params-file "$PWD/src/uav_vio_fusion/config/fusion_livox_imu.yaml" \
  -p use_sim_time:=false -p lio_topic:=/Odometry \
  -p vio_topic:=/uav_vio/openvins_odom_imu_time \
  -p imu_topic:=/livox/imu_si -p imu_frame_id:=livox_frame \
  -p gravity_reference:=vio -p reorder_window_s:=0.25
```

```bash
ros2 topic echo /uav_vio/fusion_status --full-length
```

台架验收先观察 `FUSED` 和不断增长的 `vio_updates`，再录三条轨迹。短暂遮挡相机时看 `LIO_ONLY` 是否继续输出，恢复后看 VIO 更新是否重新被接受。比较静止漂移、闭合误差和恢复时间。`0.25 s` 是台架测试排序缓冲，接入飞控前需要另行验证时延。更多诊断字段见 [融合包说明](src/uav_vio_fusion/README.md)。

## 7. 航点规划、避障与巡检任务

本工作区有两种任务入口。**无 GNSS 固定场景巡检**使用保存地图上的三维坐标。**旧地理航点任务**读取经纬高 JSON，用于具备对应全球位置和地理参考的配置。先确认任务类型和当前位姿来源。

| 流程 | 入口 | 用途 |
| --- | --- | --- |
| 固定场景测绘、地图编辑、巡检 | `px4_slam_cpp/inspection_scene.launch.py` | `record` 录制，`edit` 选点，`inspection` 重定位和规划 |
| 常驻定位与独立巡检 | `gnssless_localization.launch.py`、`survey_record.launch.py`、`inspection_navigation.launch.py` | LIO → PX4 EKF2 常驻，按需切换测绘或巡检 |
| 旧经纬高任务 | `CPP_mission_tsp.launch.py`、`navigation_ego_swarm.launch.py` | GPS 航点及原 EGO-Swarm 任务入口，示例在 `mission_file/mission.json` |
| 手动辅助避障 | `px4_collision_assist/manual_collision_assist.launch.py` | 独立于航点任务的遥控防碰撞，输入当前局部障碍 |
| Mid-360S 测试和仿真 | `mid360s_hardware_lio.launch.py`、`mid360s_gazebo` | 真机传感器检查和 Gazebo Classic 雷达模型 |

### 7.1 仿真与接口准备

使用 ROS 2 Humble、Gazebo Classic 11、PX4 SITL v1.17 及 Micro XRCE-DDS Agent。仿真和任务终端使用同一 `ROS_DOMAIN_ID`，每架 PX4 使用独立命名空间。下例使用 `uav_1`。启动 PX4 和飞行器模型后先核对三路 PX4 输出，每路应只有一个发布者：

```bash
ros2 topic info /uav_1/fmu/out/vehicle_local_position_v1
ros2 topic info /uav_1/fmu/out/vehicle_odometry
ros2 topic info /uav_1/fmu/out/vehicle_status_v1
```

雷达仿真模型、SDF 载荷模板和隔离验证 world 随 [Mid-360S Gazebo 包](src/mid360s_gazebo/README.md) 提供。该包的构建依赖可用 `sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-plugins ros-humble-gazebo-dev libgazebo11-dev` 安装。可先独立起一个雷达验证场景：

```bash
gzserver --verbose -s libgazebo_ros_init.so -s libgazebo_ros_factory.so \
  "$(ros2 pkg prefix --share mid360s_gazebo)/worlds/mid360s_constraint_room.world"
```

另开终端加载同一 ROS 环境，插入雷达并检查量测：

```bash
ros2 run gazebo_ros spawn_entity.py -entity mid360s_trial \
  -file "$(ros2 pkg prefix --share mid360s_gazebo)/models/mid360s_driver_compatible/model.sdf"
ros2 run mid360s_gazebo verify_mid360s_output --frames 10 --timeout-s 60
```

完整飞机仿真需另装匹配的 PX4 SITL、飞机模型和 DDS Agent。地图巡检依赖与采集时相匹配的飞机外参、参考场景和连续的 PX4 局部位置。PX4 的外部位姿输入是 `vehicle_visual_odometry`，无 GNSS 模式先在仿真验证 EV 融合和本地位置有效性。

### 7.2 首次测绘、离线重建及 RViz 选点

例子在新场景 `site_demo` 下运行。先启动对应传感器和 PX4 仿真基础，在单独终端录制：

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_demo scene_mode:=record \
  px4_namespace:=uav_1 use_sim_time:=true publish_sensor_clock:=true \
  record_live_map:=true rviz:=true
```

录好起降区、通道和巡检区后，停止录包并重建：

```bash
ros2 run px4_slam_cpp inspection_scene stop-recording
ros2 run px4_slam_cpp inspection_survey rebuild \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_demo" --rate 0.5
```

重建成功后关闭录制会话，启动编辑。RViz 的固定坐标系使用 `inspection_map`；用 **Publish Point** 选航点。点地面时可设置相对表面的飞行高度，例子中的 `1.5` 仅用来说明参数单位，场景高度按实测设置。

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_demo scene_mode:=edit rviz:=true
```

在另一终端设置高度，点选后保存任务：

```bash
ros2 param set /inspection_scene waypoint_height 1.5
ros2 param set /inspection_scene height_relative_to_click true
# 选错最后一个点时，执行 undo
# ros2 run px4_slam_cpp inspection_scene undo
ros2 run px4_slam_cpp inspection_scene save-mission
```

`height_relative_to_click:=false` 表示直接取地图 Z。航点用地图中的 ENU 米制坐标，绑定场景和地图版本。

### 7.3 全局路线、EGO 局部轨迹与 Offboard

退出编辑节点，再用同一场景做**地面规划预检**：

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_demo scene_mode:=inspection \
  localization_backend:=sc_seeded gnssless_lio_ev:=true \
  px4_namespace:=uav_1 use_sim_time:=true publish_sensor_clock:=true \
  execute_mission:=false ego_max_vel:=0.5 \
  global_resolution:=0.5 global_clearance:=0.8 rviz:=true
```

`execute_mission:=false` 用于验收定位和路线，不启动飞控任务输出。在另一终端查看当前状态：

```bash
ros2 run px4_slam_cpp inspection_scene status
ros2 topic echo /inspection_scene/status --once --full-length
ros2 topic info /global_path
ros2 topic info /inspection_scene/active_route
```

定位和路线通过后，在独立的 SITL 任务试验中退出预检，再把同一条命令的 `execute_mission` 改为 `true`。如果已经启动了常驻的 `gnssless_localization.launch.py`，使用 `inspection_navigation.launch.py` 复用它，避免第二套估计器、时钟和 EV 发布源。

| 阶段 | 处理与检查 |
| --- | --- |
| 重定位 | SC 给候选位姿，几何配准确认地图与当前 ENU 的关系。看 `localized`、`reason` 和匹配质量。 |
| 全局规划 | 三维加权 A* 搜索可用航段，以避障后的路径长度选择访问顺序。18 点以内使用 Held–Karp，大任务使用近似优化。看 `global_route_ready`、`mission_visit_order` 和 `/global_path`。 |
| 局部规划 | EGO 在滚动局部地图内优化当前航段的 B 样条。看 `/inspection_scene/active_route`、`/ego/cloud_map` 和 `/drone_0_planning/pos_cmd`。 |
| 任务与跟踪 | 任务监督器推进当前航点。`ego_offboard_tracker` 把经检查的轨迹转成 PX4 设定值。定位失效、轨迹过期或估计器参考重置时，先看状态中的原因及当前阶段。 |

RViz 里总路线与实际飞行轨迹分别显示。判断任务是否执行，要一起看定位状态、局部轨迹、Offboard 模式与飞控反馈。若只有全局路径，先查 `execute_mission` 与 `global_route_ready`，然后看 EGO 是否收到有效的当前目标和局部地图。

更多命令与接口见 [巡检详细指南](src/px4_slam_cpp/GUIDE.md)、[MB-01A 任务模式](src/px4_slam_cpp/docs/mb01a_task_modes.md)、[EGO 与 PX4 接口](src/px4_slam_ego_bridge/docs/接口说明.md) 和 [人工辅助避障](src/px4_collision_assist/GUIDE.md)。旧 EGO 独立四旋翼模拟器的一些 launch 使用上游示例包，重定位目录中的 PGO 航点预览入口另需 `inspection_planner`。本仓库的固定场景航点由 `px4_slam_cpp` 提供。

## 8. 标定、BTC／iBTC 与工具索引

| 任务 | 入口 |
| --- | --- |
| LiDAR–相机标定和离线点云 | `calib_ros2` 的 `calib.launch.py`、`multi_calib.launch.py`、`bag_to_pcd.launch.py`。先替换示例路径及当前相机内参。 |
| p12 双目和 Livox IMU | `src/uav_openvins/config/p12_imu_chain_v3.yaml`，与分辨率、旋转和 IMU 单位核对；松耦合测试见第 6 节。 |
| BTC 参考库与定位 | `uav_global_localization/btc_localizer.launch.py` 及相关导出工具。 |
| iBTC 集成测试和视觉重定位 | `ibtc_ros2/mapping_frontend.launch.py`、`global_relocalization.launch.py`、`online_test.launch.py`，见 [iBTC 集成说明](src/ibtc_ros2/README.md)。 |
| SC 全局与局部跟踪 | `sc_global_localization/localization_pipeline.launch.py`，输入 PGO 参考库和实时机体系点云，见第 5 节。 |
| 失帧和航点回归 | 融合测试在 `src/uav_vio_fusion/test`，巡检回归在 `src/tests/inspection_scene`。 |
| 3DGS 与网格化 | `uav_3dgs` 内有初始点云导出、点云网格化和 RGB 网格工具，见下一节。 |

## 9. 3DGS 数据采集与重建

建议先录原始数据，另建隔离的 ROS 域回放并运行 FAST-LIVO2：

```bash
RUN="$PWD/datasets/p12_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN/calibration"
cp src/uav_fastlivo2/config/{mid360_p12_rot180,camera_p12_equi_rot180}.yaml "$RUN/calibration/"
ros2 bag record -s sqlite3 -o "$RUN/bag" \
  /fisheye/bright/image_raw /livox/lidar /livox/imu
```

结束后用 `ros2 bag info "$RUN/bag"` 检查每路消息数。另开终端使用相同域配置回放，FAST-LIVO2 在回放进程发布数据前启动。根据目标选择：

- **先检查原生彩色地图**：运行第 4 节，正常退出后检查彩色 PCD 的 `FIELDS` 是否有 `rgb`。
- **复现针孔仿真 3DGS**：参见 [uav_3dgs 说明](src/uav_3dgs/README.md)。工具可以导出 COLMAP 文本格式的内参、相机位姿和初始点云。
- **p12 实机＋Global-LVBA**：保留原始鱼眼图、IMU 和雷达数据。生成训练集前需要鱼眼去畸变、逐帧时间对齐及 LVBA 输入导出。现有 p12 配置下保持原生 `pcd_save.colmap_output_en:=false`，该开关对应针孔导出。Global-LVBA 和 Graphdeco 训练环境单独部署。

参考 [Global-LVBA](https://github.com/xuankuzcr/Global-LVBA) 与 [Graphdeco Gaussian Splatting](https://github.com/graphdeco-inria/gaussian-splatting)。

## 10. 发布范围与维护

- 本仓库包含源码、启动文件、示例标定与配置、Mid-360S 仿真插件、第三方声明和测试工具。`build/`、`install/`、录包、现场地图及日志在本地生成。
- 上机前逐项核对传感器型号、网卡配置、标定、时间基准、QoS 和坐标系。PX4 外部位姿和任务执行需单独完成仿真与实机验收。
- 提交问题时，可附 ROS 发行版、包版本、启动命令、输入与输出话题频率，以及一小段脱敏的诊断日志。
