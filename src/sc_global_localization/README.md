# SC＋GICP 全局重定位（ROS 2 Humble）

本功能包提供 Scan Context 候选检索、空间区域去重、邻域初值搜索、粗 ICP、精 GICP 和 ROS 2 可视化。SC 源码、局部 ICP 跟踪、协调器、C++ worker、Python 节点、点云工具、配置、launch、RViz 均在包内；运行不依赖旧的 tools/sc_gicp 或 external 源码目录。

有两种入口：`sc_localizer.launch.py` 是独立全局匹配诊断；`localization_pipeline.launch.py` 是“SC 初始化/恢复＋localizer 持续跟踪”。两种都不向 PX4 发布位姿或控制指令。集成入口由 localizer_tracking_node 单独发布 map→odom TF。

`VERIFIED` 只表示 SC 几何和连续窗口检查通过；真正交接成功还要查看 `/localization/mode` 的 `TRACKING`。

## 0. 推荐：全局初始化＋持续局部定位＋失锁恢复

全局初始化默认启用近邻复核。第一个窗口全图搜索，后续独立窗口以该次全局初值和当前里程计预测匹配位置。保留三个窗口、重叠率和位姿一致性门限。首窗有重叠率相差不超过 5 个百分点且位姿不一致的合格候选时，继续全图搜索；近邻复核未通过时，本窗口回退到全图搜索。日志的 `candidate.search_method` 会显示 `FULL_SEARCH`、`LOCAL_VERIFY` 或 `FULL_FALLBACK`。对照测试可加 `nearby_confirmation:=false`。

已有前端、Gazebo、PX4、Agent、传感器链路沿用下面终端 1～6。先停止旧的 SC launch 和旧 localizer_node，不要让多个节点同时发布同一条 map→odom TF。首次使用集成流程，单任务编译本包即可：

```bash
source /opt/ros/humble/setup.bash
source ~/indoor_uav_ws/install/setup.bash
cd ~/indoor_uav_ws
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon build --base-paths src \
  --packages-select sc_global_localization \
  --executor sequential --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

下面命令替代旧的“终端 7”，不要再单独启动 SC 或旧 localizer：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
source ~/indoor_uav_ws/install/setup.bash
MAP_DIR="$HOME/indoor_uav_ws/maps/rgb_saved_20261103_155756"

ros2 launch sc_global_localization localization_pipeline.launch.py \
  reference_dir:="$MAP_DIR/sc_reference" \
  map_pcd:="$MAP_DIR/sc_reference/map.pcd" \
  cloud_topic:=/btc/body_cloud \
  odom_topic:=/btc/odom \
  candidate_regions:=6 \
  region_separation:=8.0 \
  seed_translation_step:=2.0 \
  proposal_max_distance:=0.7 \
  tracking_hz:=2.0 \
  rviz:=true
```

此 launch 启动：

1. `sc_localizer`：收到管理器许可才搜索；三窗口验证后交出 map→odom，暂停搜索。
2. `localizer_tracking_node`：复用现有 localizer 的 ICP 实现，地图只加载一次；用最新里程计预测，再低频扫描匹配修正。
3. `localization_coordinator`：确认两个新的局部配准结果后进入 TRACKING；连续三次失败、数据超时或健康消息超时后重新开启 SC。

交接计算严格使用同一个查询窗口的机体位姿和里程计：

```text
T_map_odom = T_map_body(query) × inverse(T_odom_body(query))
T_map_body(now) = T_map_odom × T_odom_body(now)
```

交接的是完整变换矩阵对应的位姿，不经过旧 Relocalize 服务的特殊欧拉角约定，也不把旧查询机体位姿当作当前位置。只由局部跟踪节点发布 map→odom，前端继续提供自己的连续里程计。实际 odom/body 名称取自输入消息，不强行把 frame 改名为 odom/base_link。

查看流程模式和局部健康（分别运行）：

```bash
ros2 topic echo /localization/mode --full-length
ros2 topic echo /localization/status --full-length
ros2 topic echo /localization/current_pose --once
```

- `SEARCHING / RECOVERING`：SC 搜索，尚无新的可信地图定位。
- `INITIALIZING`：已交接偏移，等待新的局部配准，不能拿旧健康状态冒充成功。
- `TRACKING`：局部定位持续修正；全局 SC 暂停，节省 CPU。
- `DEGRADED`：暂时配准失败，沿用里程计预测；不立刻启动全局搜索。
- `LOST / STALE`（局部健康话题）：连续失败或输入超时。局部 ICP 暂停等待新初值，管理器恢复 SC 搜索。

新局部跟踪额外要求 0.3m 内点云重叠率至少 65%，并限制单次相对预测的修正为 1m、0.25rad。地图不更新、只读定位。默认按 2Hz 尝试新的扫描；这不是已测得的实时保证，实际配准耗时可能限制频率。

`/localization/current_pose` 在同步输入到达时发布，红色箭头用于显示最近地图位姿；`/localization/map_to_odom` 是当前偏移。初始化后即便 DEGRADED/LOST 时，也可能继续输出沿旧偏移传播的预测，必须结合健康状态使用，不能仅凭话题有数据认定定位健康。

SC 的黄/蓝点云仍是历史查询快照，不等于最新飞机位置。新紫色点是候选中心，红色箭头才是局部跟踪的最新地图位姿。

前端时间戳倒退或 odom 父坐标系变化会清除初始化并重新搜索。同名坐标系中、时间戳仍递增的前端原点重置无法可靠自动识别；这种情况应显式重置：

```bash
ros2 topic pub --once /localization/reset std_msgs/msg/Empty '{}'
```

集成模式已将局部 ICP 及 localizer_tracking_node 收入本包，不再依赖 FASTLIO2_ROS2/localizer 或自定义 interface 包。移植时复制整个 sc_global_localization 源码目录，安装 package.xml 声明的 ROS/PCL 等依赖并重新编译；地图和前端另外提供。

原 FASTLIO2_ROS2/localizer 是局部定位包，原 px4_collision_assist 是辅助避障包。两者作用不同；本次只合并 SC 与局部定位。原 localizer 包保留兼容旧流程，不能与本包跟踪入口同时发布相同 TF。

当前验收：恢复策略及 SC 管理共 9 项单元测试通过；隔离话题上的移动合成数据已验证首次交接、连续位姿、输入超时恢复、连续几何失败恢复、重新交接和手动重置。集成测试向管理器注入已知的全局偏移，不代表 SC 在真实地图上的全流程识别已验收。整套 launch 的隔离启动、搜索使能及正常退出也已验证。实际 MB-01A 地图下的漂移、误匹配、失锁恢复时间和 CPU 性能仍需飞行仿真验证。没有启用 PX4 外部定位输入或自动飞行。

## 1. 环境与编译

本项目固定 `ROS_DOMAIN_ID=20`。所有终端先加载同一个环境，不混用不同 DDS 配置：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
source ~/indoor_uav_ws/install/setup.bash
```

其中 setup_indoor_uav.bash 已加载 ROS 2、工作空间、Gazebo 和 Agent 路径。第二次加载工作空间是为了明确使用刚编译的功能包。

需要重新编译本包时，使用单任务构建：

```bash
source /opt/ros/humble/setup.bash
cd ~/indoor_uav_ws
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 \
  colcon build --base-paths src \
  --packages-select sc_global_localization \
  --executor sequential --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

移植时将整个 sc_global_localization 目录复制到目标 ROS 2 工作空间 src 下，安装 package.xml 声明的依赖，再编译。前端、仿真和地图不打包在本包内，需要分别配置。第三方来源与许可情况见 THIRD_PARTY.md。

## 2. 完整仿真启动流程

下面各段分别在独立 WSL 终端执行。已有同类进程时先正常退出，避免重复节点、重复飞机或多个时钟源。终端编号用于区分用途；建议先启动终端 6 的传感器链路，再启动终端 5 的前端。

### 终端 1：Gazebo server

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 daemon stop

gzserver --verbose ~/indoor_uav_ws/config/world/Sense1.world
```

`ros2 daemon stop` 在切换 DDS 配置后执行一次即可，不用每个终端都执行。

### 终端 2：Gazebo 界面

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
gzclient --verbose
```

等待世界加载完成，手动插入一次 **MB-01A**。世界已有飞机时不要重复插入。

### 终端 3：Micro XRCE-DDS Agent

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
MicroXRCEAgent udp4 -p 8888
```

### 终端 4：PX4 SITL

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash

BUILD="$HOME/indoor_uav_ws/external/PX4-Autopilot/build/px4_sitl_default"
cd "$BUILD/rootfs"
export PX4_SIM_MODEL=gazebo-classic_iris
export PX4_UXRCE_DDS_PORT=8888
unset PX4_UXRCE_DDS_NS

"$BUILD/bin/px4" -i 0 "$BUILD/etc"
```

本流程使用根命名空间 `/fmu/...`，因此辅助避障使用 `px4_namespace:=/`。若实际采用 uav_1 命名空间，须同时调整 PX4 和辅助避障配置。Gazebo 中插入 MB-01A，PX4_SIM_MODEL 保持本项目原有 gazebo-classic_iris 启动配置。

### 终端 5：前端（二选一，不要同时启动）

FAST-LIO：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
export OMP_NUM_THREADS=2
ros2 launch uav_global_localization fastlio_frontend.launch.py
```

或 FAST-LIVO2：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
export OMP_NUM_THREADS=2
ros2 launch uav_global_localization fastlivo_frontend.launch.py \
  vehicle_model:=MB-01A \
  bounded_memory:=true \
  pcd_save_en:=false \
  rviz:=false
```

两种前端均直接输出 `/btc/body_cloud` 和 `/btc/odom`，不需要新建轨迹文件。本轮为加载旧地图测试，关闭前端 PCD 保存。

### 终端 6：辅助避障及仿真传感器链路

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash

ros2 launch px4_collision_assist manual_collision_assist.launch.py \
  vehicle_model:=MB-01A \
  px4_namespace:=/ \
  use_sim_time:=true \
  start_sensor_pipeline:=true \
  publish_sensor_clock:=true \
  gazebo_scan_topic:=/gazebo/default/MB-01A/mid360s/mid360s/laser/scan \
  rviz:=false
```

注意 launch 参数必须使用 `gazebo_scan_topic:=...`，不能写成 `gazebo_scan_topic=...`。本流程由该终端启动传感器链路和时钟；前端无输入时先检查本终端，而不是重复启动前端。节点启动不代表 PX4 的避障参数和观测数据已经生效，需要按已验收流程检查。

### 终端 7：SC＋GICP，加载当前旧地图

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
source ~/indoor_uav_ws/install/setup.bash

MAP_DIR="$HOME/indoor_uav_ws/maps/rgb_saved_20261103_155756"

ros2 launch sc_global_localization sc_localizer.launch.py \
  reference_dir:="$MAP_DIR/sc_reference" \
  map_pcd:="$MAP_DIR/sc_reference/map.pcd" \
  cloud_topic:=/btc/body_cloud \
  odom_topic:=/btc/odom \
  candidate_regions:=6 \
  region_separation:=8.0 \
  seed_translation_step:=2.0 \
  proposal_max_distance:=0.7 \
  rviz:=true
```

`rviz` 默认 false，按需设为 true。SC 默认使用系统时间驱动诊断和显示；若希望使用仿真时钟，可加 `use_sim_time:=true`，前提是 `/clock` 正常且只有一个正确的时钟源。点云与里程计按输入消息时间戳配对。

### 终端 8：检查状态与输入

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 topic echo /sc/status --full-length
```

按需分别检查（每条持续运行，Ctrl+C 退出）：

```bash
ros2 topic hz /btc/body_cloud
ros2 topic hz /btc/odom
ros2 topic hz /clock
```

停止 SC 时在终端 7 按 Ctrl+C，会关闭该 launch 管理的节点和 RViz；其他终端的 PX4、Gazebo、前端不受影响。

## 3. 参考地图

当前地图目录 `~/indoor_uav_ws/maps/rgb_saved_20261103_155756/sc_reference`：

- `map.pcd`：0.2 m 去重的几何地图，869,765 点。
- `poses.txt`：107 个参考位置，格式为 `name.pcd x y z qw qx qy qz`。
- `patches/`：点云表达在对应参考位姿的局部系。
- `manifest.json`：来源与生成参数。

原始 RGB 文件未修改。这里的参考子图来自累计地图的空间裁剪，不能等同于真实历史扫描；遮挡与可见结构可能不同。PCD Python 读取器目前支持二进制、每字段 4 字节的交错布局，不支持 binary_compressed。

其他兼容的保存目录若含 `all_downsampled_points.pcd` 和 `btc_geometry_reference_r30/manifest.json`，可转换为 SC 格式：

```bash
ros2 run sc_global_localization prepare_saved_map /path/to/saved_map
```

会生成新的 sc_reference/，已存在时拒绝覆盖。直接移植现有 sc_reference/ 无需重新转换。点云和位姿必须属于同一地图坐标系。

## 4. 候选区域与邻域搜索参数

| 参数 | 默认值 | 含义 |
|---|---:|---|
| candidate_regions | 6 | 最多验证的空间区域数，允许 1～12 |
| region_separation | 8.0 m | 候选中心的最小三维距离 |
| seed_translation_step | 2.0 m | X/Y 初值扰动步长；Z 使用一半 |
| proposal_max_distance | 0.7 | SC 提议门限，不是最终匹配通过门限 |
| query_frames | 10 | 每个查询累积帧数 |
| rviz | false | 是否启动配套 RViz |

流程：全部参考描述子按 SC 距离排序 → 贪心去除相邻候选 → 每区评估 9 个初值 → 每区最多两个初值做粗 ICP → 最多三个区域结果做精 GICP → 最终几何检查 → 连续窗口一致性验证。

9 个初值包括中心、X/Y ±step、Z ±step/2、yaw ±6°。这些是独立轴扰动，不是全部平移与角度组合的穷举。区域只有在 SC 分数满足提议门限时才能入选，不保证覆盖整张地图。

粗 ICP 使用 0.5 m 点云、最多 15 次迭代、3 m 对应距离；粗结果要求 1 m 内重叠率至少 20% 才进入后续排序。精 GICP 使用 0.2 m 点云、最多 40 次迭代、1 m 对应距离。

最终要求：0.3 m 内重叠率至少 65%，0.75 m 内对应点的有界均方误差不超过 0.1 m²。连续三个通过的窗口，其 map→odom 假设需在 0.5 m、0.15 rad 内一致。失败会清除连续计数。

粗阶段有 9 秒软预算，搜索阶段有 18 秒软预算，均在配准调用之间检查；单次配准可能超出软预算。Python 子进程超时为 25 秒。每次仅处理一个查询，处理中不积压新窗口。

## 5. 状态和可视化

| 状态 | 含义 |
|---|---|
| READY | 参考初始化完成，等待同步输入 |
| MATCHING | 正在计算当前窗口 |
| SEARCHING | 没有得到可供最终验证的结果 |
| REJECTED | 配准有输出，但最终几何验证未通过 |
| VERIFYING | 几何通过，正在累积一致窗口 |
| VERIFIED | 至少三个窗口通过几何及位姿一致性检查 |
| STALE | 超过 5 秒没有收到同步输入 |
| ERROR | worker 超时或其他运行错误 |

| 颜色 | 话题 | 含义 |
|---|---|---|
| 灰色 | /sc/map | 固定的旧地图 |
| 紫色 | /sc/candidate_regions | 本次选中的参考区域中心 |
| 橙黄 | /sc/query_raw | 所选结果对应的邻域初值点云，不是原始传感器点云 |
| 青蓝 | /sc/query_aligned | GICP 对齐后的点云，失败结果也可能显示 |

黄、蓝点云都是查询窗口的快照，不是逐帧更新的实时雷达显示。查看颜色必须结合状态；显示对齐点云不等于通过验证。新查询开始时清空青色结果，橙色和紫色可能仍保留上个已完成窗口的显示。

## 6. 日志、性能和已知限制

调试文件在 `~/.ros/sc_global_localization/`，同名覆盖，不逐窗口无限累积：

- latest_query_level.pcd、latest_query_meta.npz：最近的查询和坐标变换。
- latest_worker.log：最近 worker 输出。
- latest_ranking.tsv：全部参考的 SC 排名。
- latest_regions.tsv：空间去重后的区域。
- latest_attempts.tsv：各区域邻域初值的粗评分。
- latest_candidates.tsv：精配准输出与参考 ID 的对应关系。

2026-11-05 同一份离线查询对照：旧流程候选 66、67、65 的最佳最终重叠率约 8.0%；新流程覆盖 5 个不同区域，最佳约 61.3%，仍未达到 65% 验收门限。该样本证明搜索范围改善，不证明真实位置正确或全图可靠。

候选选择 CTest 已通过。新大地图流程的在线耗时仍需重新测量，不能沿用之前小地图的性能数据。增加区域和邻域搜索会增加运算量。

目前每个窗口仍启动 worker 并重建参考描述子、地图索引；常驻缓存和跨窗口保留未确认假设尚未实现。输入点云必须是里程计 child/body 系，时间戳配对，里程计世界竖直方向必须可靠。对单帧内部畸变依赖前端处理，不能靠窗口间运动补偿修复。

## 7. 合并后的源码结构

```text
sc_global_localization/
├── src/sc_gicp_worker.cpp
├── src/local_tracking/
│   ├── localizer_tracking_node.cpp
│   └── localizers/             # ICP 与点云类型，已收入本包
├── scripts/sc_localizer.py
├── scripts/localization_coordinator.py
├── scripts/recovery_policy.py
├── third_party/scancontext/
├── licenses/localizer_LICENSE
├── launch/localization_pipeline.launch.py
├── config/
├── rviz/
└── tests/
```

所有集成入口均来自同一个包：

```bash
ros2 pkg executables sc_global_localization
```

应包含 sc_localizer、sc_gicp_worker、localizer_tracking_node、localization_coordinator、prepare_saved_map。不再调用 `ros2 run localizer localizer_tracking_node`。主启动命令仍是 `ros2 launch sc_global_localization localization_pipeline.launch.py ...`。

## 局部定位拒绝原因诊断（2026-11-05）

`/localization/status`新增reason、rough_score_m2、refine_score_m2、correction_translation_m、correction_angle_rad。失败时控制台同时输出拒绝原因。-1表示该阶段没有计算，不是有效评分；前级ICP被拒绝时overlap仍为0，不能据此声称实际几何重叠为0。此次仅增加诊断，没有改变ICP算法或门限。

保留的累积查询在附近已验证位姿下，经私有话题重放复现rough_score_rejected：粗配准全点MSE约0.276，大于0.2，连续三次失败后LOST。输入新鲜度正常。这个重放不是当时失败的原始单帧，因此不能替代下一轮真实单帧诊断。全局GICP的有界评分和局部ICP的无界getFitnessScore评分规则不同；少量参考图外远点可拉高局部评分。后续应统一距离限制/评分并保留重叠率和修正量验证，而非直接提高总门限。
