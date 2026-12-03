# BTC 全局定位与 ego_upgrade 集成

从同事的 `uav_global_localization.rar` 适配，BTC 核心固定为
`hku-mars/btc_descriptor@742af157036144edad9a8350330c0158ea1a40d5`。
本包使用 BTC、重力约束全局几何候选、多候选 ICP、完整参考地图复核和独立窗口确认，向场景节点提供初始候选。
场景节点继续执行重力约束 ICP、三次确认和路线检查。本包不发布导航 TF、解锁或飞行指令。

2026-11-05 已实现混合视角参考、经固定地图验证的地面视图库、采集时刻 TF 有界等待及过期任务隔离。
真实录包中未参与建库的窗口已通过 BTC → 场景 ICP → 9 段全局路径 → `ready=true` 的隔离验证；
这不是独立新录包精度或实际飞行验收。见 [优化与验证记录](OPTIMIZATION_20261105.md)。
此前失败的证据见 [现场原因排查](DIAGNOSIS_SITE_MB01A_20261104.md)。
本轮现场初始定位反复失败已复现：在线点序与二次降采样后的离线点序导致 BTC 候选不同；仅排序或重力约束仍不能解决首窗失败。
新增全图几何候选和高质量候选连续确认后，现场三份独立查询已通过真实场景节点的三次 ICP 与 9 段路线检查。
原因、实现、耗时和验证边界见 [初值确认排查](INITIAL_CONFIRMATION_20261105.md)。
飞行中停顿的门控、里程计时序及地图验证排查见
[巡检停顿记录](../px4_slam_cpp/docs/flight_pause_diagnosis_20261105.md)。

## 给同事的修改要求

目标：改进地面起飞前、无人工初值的全局检索，使 `btc_seeded` 能提供有效候选，继续进入现有
场景 ICP、全局路径规划和任务执行。保留本指南 定义的 ROS 2 数据接口、出口含义和现有启动入口，
不要求 `px4_slam_cpp`、任务执行器或 RViz 为新算法更换接口。

当前 `local_icp` 已验证能进入任务，但不等于其全部飞行工况都已验收；此前主要阻塞是 BTC 初始检索，
本轮已在同一测绘录包的独立时间窗口中跑通，仍需不同日期、起点和朝向的独立数据验证。
以下改进已有初版实现，后续修改继续遵守本节要求：

1. **参考视角覆盖**：利用已有原始录包补充地面窗口，先确定其在保存地图中的位姿并做几何验证，再加入参考库。
   原始录包从约 29 s 开始，现有精修关键帧从约 203 s 开始；不能继续假设精修关键帧已覆盖起飞前视角。
2. **参考/查询尺度一致**：评估相同短扫描窗口与单视角参考的组合，修正“最多 11 个关键帧合成参考、10 帧实时扫描查询”的差异。
   仅将 `submap_half_frames` 改成 0 已验证不能解决地面查询失败。
3. **采集时刻 TF 等待**：增加有界缓存与重试，TF 暂未到达时保留扫描，过期再丢弃；仍查询原采集时间，不能用最新 TF 代替。
4. **查询与计算解耦**：检索/配准保持异步，持续处理点云、TF、时钟和场景上下文；计算耗时不能被当作传感器断流。
5. **诊断和验收**：检索失败也能留下查询及失败阶段，使用独立地面扫描验证真实识别，不能以参考帧自匹配代替现场验收。

`src/btc_localizer.cpp`、`tools/export_scene.py`、配置及内部检索实现可以修改；
`src/icp_refine.*`、`src/hypothesis_selection.*` 是包内实现，允许重构。
允许增加可选参数、附加缓存和诊断话题；现有消息字段、字段类型、坐标方向、时间语义、话题名及 QoS 兼容性必须保持。
不得通过改写 `/inspection_scene/ready`、跳过场景确认或放宽最终质量要求，让失败的检索进入起飞。

## 固定的 ROS 2 输入接口

节点名为 `btc_global_localizer`，可执行文件为 `btc_localizer`。以下为当前默认、无额外命名空间时的完整话题名。
`global_pose`、`global_localization/status` 和 `btc/*` 在源码中是相对名称；保持当前命名空间/重映射能力，默认仍解析为下表中的根话题。

| 输入 | 消息类型 | 当前订阅要求 | 含义 |
| --- | --- | --- | --- |
| `/rplidar_ros/out` | `sensor_msgs/msg/PointCloud2` | SensorDataQoS，best effort、volatile、depth=2 | 原始雷达点云；通过 `cloud_topic` 可配置，场景入口通过 `fastlio_lidar_topic` 传入 |
| `/inspection_scene/localization_context` | `std_msgs/msg/String`，内容为 JSON | reliable、transient local、depth=1 | 场景节点发布的地图、会话、参考周期及是否允许查询 |
| `/tf`、`/tf_static` | `tf2_msgs/msg/TFMessage` | 兼容标准 `tf2_ros::TransformListener` | 必须可在点云采集时间查询 `ego_map ← cloud.header.frame_id` 的完整变换，包含传感器外参 |
| `/clock`，仿真时 | `rosgraph_msgs/msg/Clock` | ROS 标准时钟接口 | `use_sim_time=true` 时的时间基准；本包不发布 `/clock` |

点云使用有限的 `x/y/z`，单位 m；当前不依赖 intensity 的测量含义。
`header.frame_id` 是点云实际坐标系，不能将原始雷达点直接当作 `base_link` 或 `ego_map` 中的点。
`header.stamp` 必须是原始采集时间；不得使用接收时间或计算完成时间冒充。
TF 来源由外部定位/里程计链路负责，本包当前不直接订阅 PX4 状态、IMU 或 `/ego/odom` 作为业务输入。

### 场景上下文 JSON：输入字段保持不变

| 字段 | JSON 类型 | 要求 |
| --- | --- | --- |
| `schema` | integer | 当前为 `1` |
| `session` | string | 当前场景进程会话标识，作为不透明字符串使用，原样回传 |
| `epoch` | integer | 当前参考周期，原样回传；参考/时钟重置后不能沿用旧周期结果 |
| `map_id` | string | 当前保存地图版本 ID，不能改成数字 |
| `map_digest` | string | 当前场景地图摘要，原样绑定；不是另行生成的 SHA-256 字段 |
| `map_frame` | string | 当前集成为 `inspection_map` |
| `local_frame` | string | 当前集成为 `ego_map` |
| `eligible` | boolean | 只有 `true` 才允许形成并交付新的初始候选 |

场景节点根据未解锁、尚未取得初值、遥测新鲜、参考稳定、无冲突等条件决定 `eligible`。
当前 BTC 还要求上下文按单调时钟计算的接收年龄小于 1 s；扫描和候选源时间使用 ROS 时钟。
会话/周期变化、失去 eligibility 或结果超时后，旧的未确认窗口和异步计算结果不能用于本次确认。
长期异步计算期间仍需接收上下文更新；不能自行伪造 `session`、`epoch` 或 `eligible=true`。

## 固定的 ROS 2 输出接口

### 正式交接出口：`/inspection_scene/global_candidate`

类型固定为 `std_msgs/msg/String`，`data` 为 JSON；当前发布 QoS 为 reliable、volatile、depth=10。
场景节点只从这个接口接收 BTC 初始候选。不得改成只发布 `/global_pose`、仅写文件，或要求旧工程的 `Relocalize` 服务。

| 字段 | JSON 类型 | 固定语义 |
| --- | --- | --- |
| `schema` | integer | `1`；保持现有接收端可读 |
| `session` | string | 来自当前上下文 |
| `epoch` | integer | 来自当前上下文 |
| `map_id` | string | 来自当前上下文，并与加载的参考库一致 |
| `map_digest` | string | 来自当前上下文，并与加载的参考库一致 |
| `map_frame` | string | `inspection_map` |
| `local_frame` | string | `ego_map` |
| `source_stamp_ns` | integer，int64 范围 | 查询窗口最后一帧的采集时间，单位 ns；与 ROS 时钟同一基准，不能转成浮点秒或改用发布时间 |
| `query_id` | integer | 本节点的查询编号；只对新的实际查询递增 |
| `confirmations` | integer | 当前会话/周期内通过一致性检查的独立查询窗口数，至少 3 |
| `overlap` | number | 最终对齐后，查询点到固定参考的最近邻距离严格小于 0.30 m 的点数 / 查询点总数，范围 `[0,1]` |
| `mse` | number | 最终对齐后的欧氏最近邻平方距离均值，单位 m²；当前仅统计距离不超过 0.75 m 的对应点，不得替换成 RMSE 或平面残差 |
| `ambiguous` | boolean | 正式交付只能为 `false`；质量接近的不同位置候选不能强行选一个发布 |
| `scene_from_ego` | 4×4 number array | 按行存储的齐次矩阵 `T_inspection_map_ego_map`，见下方公式 |

所有数值必须有限，不能输出 NaN/Infinity。新增字段可以是可选诊断，但不能删除、重命名或改变上述字段含义。

采用列向量，必须满足：

```text
p_inspection_map = scene_from_ego × p_ego_map
scene_from_ego   = T_scene_sensor × inverse(T_ego_sensor)
```

不能输出逆矩阵，不能直接把 `T_scene_sensor` 填进 `scene_from_ego`，也不能在这里改成 PX4 NED。
`inspection_map`、`ego_map` 是以 m 为单位、Z 向上的重力对齐导航帧。
旋转必须正交、行列式为 +1，最后一行为 `[0,0,0,1]`；场景接收端限制两导航帧的重力方向差约 3°，
随后只保留 yaw 作为导航旋转。传感器自身 roll/pitch 和安装角必须在 `T_ego_sensor` 中处理。

示例只说明格式；会话、周期、源时间和结果必须使用当前真实数据：

```json
{
  "schema": 1,
  "session": "example-session-from-context",
  "epoch": 42,
  "map_id": "1793691412818057323",
  "map_digest": "e75b65046bb7b7a2",
  "map_frame": "inspection_map",
  "local_frame": "ego_map",
  "source_stamp_ns": 1000000000000,
  "query_id": 3,
  "confirmations": 3,
  "overlap": 0.89,
  "mse": 0.04,
  "ambiguous": false,
  "scene_from_ego": [
    [0.0, -1.0, 0.0, 10.0],
    [1.0, 0.0, 0.0, -2.0],
    [0.0, 0.0, 1.0, 0.1],
    [0.0, 0.0, 0.0, 1.0]
  ]
}
```

保持当前质量和交接条件：

- 最终 `overlap >= 0.65`、`0 <= mse <= 0.10 m²`，配准收敛，候选无歧义；完整参考复核不能掺入查询点来提高重叠率。
- 至少 3 个互不重叠的查询窗口；当前相邻确认的 `scene_from_ego` 平移差小于 0.5 m、旋转差小于 0.15 rad。
  不能用重复发送同一缓存扫描或同一匹配结果凑确认次数。
- `confirmation_tracking=true` 时，本周期 overlap≥0.80、MSE≤0.06 m² 的高质量未交付候选可为下一独立窗口提供 ICP 假设。
  新窗口仍须有描述子，并通过固定地图的同等强质量、平面复核及小于 0.5 m/0.15 rad 的校正检查；
  同时继续检查本窗口全局检索的竞争位姿，歧义仍拒绝。首个全局位姿必须来自本周期 BTC 或全图几何搜索，不使用 GPS 初值或旧会话结果。
  最终交付仍须三个连续独立窗口及原一致性、源时间、eligibility/epoch 检查；重置后不能继续跟随旧候选。
- `geometric_seeding=true` 时，已校验完整地图的平面几何可提供全图 XYZ/yaw 假设，随后独立对固定原地图配准。
  这条补充搜索仅使用采集 TF 的重力方向，不使用全局位置或航向初值；最终还须 overlap≥0.80、MSE≤0.06 m²，
  并与 BTC、其他几何候选一起消歧。地图无地面/水平面、查询几何退化或粗栅格超出容量时不提供此类候选。
- 在线查询先按 XYZ 规范点序；ICP 使用采集时刻的传感器姿态约束导航重力，只优化 XYZ 和 yaw，保留雷达安装俯仰。
  未提供采集位姿的旧 `query_pcd` 入口继续使用原离线行为，不能单独代表完整在线链路验证。
- 当前原始扫描要求源年龄在 `[-0.1, 0.5] s`、时间戳递增；扫描间隔超过 0.5 s 会重置窗口/确认。
  计算期间仍观察真实采集连续性，不能把计算耗时直接当作采集间隔。
- 全局结果允许的计算年龄默认 60 s，受 `max_query_age_s` 限制；场景接收端另有默认 60 s 的 `btc_candidate_max_age_s`。
  这是首次地面候选的年龄上限，不是飞行中定位健康有效期。
- 场景拒绝地图/会话/周期/坐标帧不符、时间过旧/未来、同周期重复或倒退的源时间及已解锁状态下的初值。
- 候选被接收后只设置初始 `guess_`，仍须场景 ICP 三次确认、有效性检查和全部全局路线通过。
  `MATCH_ACCEPTED` 不等于 `/inspection_scene/ready=true`。

### 其他现有出口：名称、类型和用途保持不变

| 话题 | 消息类型 | 当前 QoS | 用途/坐标帧 |
| --- | --- | --- | --- |
| `/global_pose` | `geometry_msgs/msg/PoseStamped` | reliable、volatile、depth=10 | 最后确认查询时刻的 `T_scene_sensor`，`header.frame_id=inspection_map`，时间为原始采集时间 |
| `/global_localization/status` | `std_msgs/msg/String` | reliable、transient local、depth=1 | 可读状态字符串，当前附带 `[query=N]`；不是候选 JSON |
| `/btc/reference_cloud` | `sensor_msgs/msg/PointCloud2` | reliable、transient local、depth=1 | 固定参考显示，`inspection_map` |
| `/btc/query_cloud` | `sensor_msgs/msg/PointCloud2` | 同上 | 查询显示，`btc_query`，窗口末帧传感器局部坐标 |
| `/btc/candidate_cloud` | `sensor_msgs/msg/PointCloud2` | 同上 | 候选参考子图显示，`inspection_map` |
| `/btc/initial_alignment` | `sensor_msgs/msg/PointCloud2` | 同上 | 初始对齐显示，`inspection_map` |
| `/btc/icp_alignment` | `sensor_msgs/msg/PointCloud2` | 同上 | 配准后查询显示，`inspection_map` |
| `/btc/state_marker` | `visualization_msgs/msg/Marker` | 同上 | 状态文字，`inspection_map` |
| `/btc/query_triangles` | `visualization_msgs/msg/Marker` | 同上 | 查询三角形，`btc_query` |
| `/btc/match_links` | `visualization_msgs/msg/Marker` | 同上 | 匹配连线，`inspection_map` |

`/global_pose` 的位置和姿态是点云传感器位姿，不能在不改接口说明的情况下改成机体位姿或 `scene_from_ego`。
它是历史结果，不是连续主定位、飞行许可或健康证明；不能持续更新旧结果的时间戳来伪装新鲜定位。

保留状态前缀 `READY`、`MATCHING`、`SEARCHING`、`VERIFYING`、`MATCH_ACCEPTED`、`MATCH_ERROR`、
`RESULT_STALE_OR_REFERENCE_CHANGED`、离线模式的 `DATABASE_READY`，可在后面增加诊断文字。
拒绝原因应区分无描述子、粗检索、三角验证、平面复核、最终 ICP、歧义、超时/周期变化。
当前 `WAIT_SENSOR_TF` 是日志警告，不是成功定位状态。

本包只发布 `inspection_map → inspection_map_btc_display` 和 `btc_query → btc_query_btc_display` 的静态显示 TF。
不得接管 `inspection_map ↔ ego_map`、`map ↔ odom` 或机体导航 TF；不得发布 `/inspection_scene/ready`、任务航点、Offboard、解锁/起飞或 PX4 控制命令。
本包没有需要其他包调用的自定义业务 ROS 服务；ROS 参数服务属于标准节点接口。

## 固定的文件、命令和参数接口

### 启动与导出入口

以下入口必须继续可用，现有命令不增加新的必填参数：

```bash
ros2 run uav_global_localization btc_localizer --ros-args -p map_dir:=... -p btc_config:=...
ros2 launch uav_global_localization btc_localizer.launch.py map_dir:=...
ros2 run uav_global_localization btc_export_scene --scene-directory ...
```

`btc_export_scene` 保留可选 `--source-rebuild`，新增可选 `--include-survey-views` 补充地面参考，成功返回 0，并输出 `BTC_REFERENCE_EXPORTED <目录>`；失败非零退出。
同一来源重复导出保持可复用，不能静默覆盖另一版本的参考库或修改保存地图、`scene.json`、`mission.json`。

### 参考库文件

当前目录为 `<scene>/localization/btc/<map_id>/`，以下格式须保持向后兼容：

```text
manifest.json
poses.txt
patches/<filename>.pcd
reference_map.pcd                 新导出的固定地图副本
reference_views/<recipe>/views.json  可选地面视图索引及同目录 PCD
```

- `manifest.json` 保留 `schema=1`、字符串 `map_id/map_digest`、`map_sha256`、`pose_sha256`、
  `frame_id=inspection_map`、整数 `keyframes`、`btc_commit`；`source_refinement/source_archive` 是来源记录，
  不能变成迁移电脑后必须存在的绝对路径依赖。
- `poses.txt` 每行固定为 `filename x y z qw qx qy qz`，空白分隔，位置单位 m；四元数顺序是 **w x y z**。
  该位姿将对应 PCD 的局部点坐标变换到 `inspection_map`，点云局部帧和位姿必须成对一致。
- PCD 保留有限的 XYZ 坐标，当前单帧读取上限为 2 MiB；文件名是目录内的 basename，不能含目录跳转。
- 导出时维持保存地图和精修来源的 SHA-256 一致性校验；地图版本改变后不能复用旧版本描述子。
- 新导出会追加 `reference_map_file`，指向与保存地图 SHA-256 一致的副本；最终质量对该固定地图计算。
  旧库没有此字段时仍用原关键帧参考并集，可通过原导出命令补齐，不修改旧 `poses.txt/patches`。
- `--include-survey-views` 验证至少三个独立地面窗口后，才追加 `views_manifest_file`；视图索引绑定地图 ID/摘要/SHA-256，
  每帧保存源时间、采样区间、位姿、overlap、mse 和 PCD SHA-256。载入时再次检查绑定和文件校验。
- 新增地面/多尺度视图库使用附加文件和可选索引，旧导出库仍可加载；不要破坏原导出入口的幂等性。
  缓存应记录生成配置、来源、采样时间和地图绑定信息，不能把新旧描述子配置混在同一索引中。

### 参数兼容基线

下面列的是**当前默认值**，不代表要求永久保留有问题的建库算法。
现有参数名、类型、旧值解析能力必须保留；优化算法默认值时需列明前后差异、兼容方式和真实扫描验证结果。
新增参数应可选；最终质量、坐标、时间和交接语义仍按前述合同执行。

| 参数 | 类型 | 当前默认值/含义 |
| --- | --- | --- |
| `map_dir` | string | 必填参考库目录，节点默认空字符串 |
| `btc_config` | string | launch 默认安装目录的 `config/btc_sim.yaml`；直接运行节点时需提供 |
| `cloud_topic` | string | `/rplidar_ros/out` |
| `use_sim_time` | boolean | 独立 launch 为 `false`，完整仿真场景传入 `true` |
| `query_frames` | integer | `10` |
| `submap_stride` | integer | `10` |
| `submap_half_frames` | integer | `5` |
| `confirmations` | integer | `3`，至少为 3 |
| `use_full_reference` | boolean | `true` |
| `top_k_candidates` | integer | `3` |
| `max_query_age_s` | double | `60.0` |
| `voxel_size` | double | `0.2` m，点云降采样；与 BTC YAML 中的特征体素参数不同 |
| `query_max_range_m` | double | `32.0` m |
| `max_fitness` | double | `0.10` m²，最终 MSE 上限，当前不允许放宽至大于 0.10 |
| `min_overlap` | double | `0.65`，当前不允许放宽至小于 0.65 |
| `plane_score_threshold` | double | `-1.0` 表示从 BTC YAML 的 `icp_threshold` 读取 |
| `ambiguity_overlap_margin` | double | `0.05` |
| `ambiguity_mse_margin` | double | `0.02` |
| `hypothesis_translation_tolerance` | double | `1.0` m |
| `hypothesis_angle_tolerance` | double | `0.26` rad |
| `map_frame` | string | `inspection_map`，当前场景集成要求此值 |
| `local_frame` | string | `ego_map`，当前场景集成要求此值 |
| `diagnostic_dir` | string | 空，非空时保存诊断 PCD 和变换 |
| `debug` | boolean | `false`；开启 BTC 调试及每 5 秒一次的输入计数、eligibility、待处理 TF 和时钟诊断 |
| `database_only` | boolean | `false`；建库后离线退出 |
| `test_keyframe` | integer | `-1`；非负时运行参考子图自测后退出 |
| `query_pcd` | string | 空；非空时运行离线 PCD 查询后退出 |
| `single_view_references` | boolean | `true`，在原时间邻域子图之外保留传感器局部单视角描述子；`false` 关闭这一附加层 |
| `tf_wait_timeout_s` | double | `0.3` s，按墙钟有界等候采集时刻 TF，范围 0–0.45；0 为立即尝试，不等候 |
| `tf_queue_size` | integer | `16`，待 TF 扫描容量，范围 1–128 |
| `confirmation_tracking` | boolean | `true`，仅为当前未解锁周期的高质量候选增加下一独立窗口假设；`false` 可对照旧的逐窗重新检索 |
| `geometric_seeding` | boolean | `true`，为已校验完整地图增加无全局初值的粗几何搜索；独立配准达到强质量后才能参与确认 |

独立 launch 公开原前 11 个参数和新增的 `single_view_references/tf_wait_timeout_s/tf_queue_size/confirmation_tracking/geometric_seeding`；其余为节点参数。
完整场景入口默认采用这些优化值，不要求新增必填启动参数；不要假定其他节点参数已全部由场景 launch 透传。
当前算法参数在启动时读取，修改配置后需重启算法节点，不能把参数存储值改变当作描述子库已经重建。
保持 `config/btc_sim.yaml`、`config/mb01a_sparse.yaml` 可显式选择，参考与查询必须使用一致的描述子配置。

## 同事交付验收要求

1. 现有启动、导出和旧参考库读取可用；消息类型、QoS、JSON 字段、矩阵方向和时间单位逐项对照上述接口。
2. 新增真实扫描回归：库内单视角查询、多尺度查询、未参与建库的地面窗口、重复结构歧义、无匹配场景。
   自匹配成功只能验证实现，不能替代独立识别；运行时不能偷偷使用地图真值、地理或人工初值冒充无初值检索。
3. TF 延迟到达时能按原采集时间形成查询；过期扫描、乱序/重复时间、时钟回退、会话/周期变化及计算超时不交付旧候选。
4. `/global_pose` 与候选矩阵可由同一采集时刻 TF 互相校验；已解锁或 `eligible=false` 时不交付新的初始候选。
5. 保留多候选消歧、固定参考最终复核和至少三个独立窗口；记录候选数量、点数、MSE、overlap、时延及拒绝阶段。
6. 完整工程先用 `execute_mission:=false` 验证：BTC 候选 → 场景 ICP 三次确认 → 全部航段 → `ready=true`。
   不修改 `local_icp` 行为，不改变地图、任务或场景执行门槛；实际起飞验收单独记录。
7. 交付源码、参数/缓存迁移说明、独立测试数据来源与测试结果；仅构建成功或参考派生测试通过不能标为全局定位已验收。

现有基础检查入口：

```bash
cd "$HOME/ros2_ws"
ctest --test-dir build/uav_global_localization --output-on-failure
ctest --test-dir build/px4_slam_cpp --output-on-failure
```

场景候选接收校验源码见 [global_candidate_regression.cpp](../tests/inspection_scene/global_candidate_regression.cpp)。
本包和场景之间的固定 JSON 出口以本指南 及 [场景接收端](../px4_slam_cpp/src/mission/inspection_scene_node.cpp) 为准。

## 构建、参考库导出与运行

```bash
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
cd "$HOME/ros2_ws"
colcon build --packages-select uav_global_localization px4_slam_cpp --symlink-install --executor sequential
source "$HOME/ros2_ws/install/setup.bash"

ros2 run uav_global_localization btc_export_scene \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_mb01a" \
  --include-survey-views
```

导出读取 `refinement.json` 指向的精修位姿和机体系关键帧，检查精修地图与保存地图的 SHA-256
一致，输出自包含参考库到场景的 `localization/btc/<map_id>/`。重复运行复用相同导出。
没有精修归档的地图不能用该命令凭空生成原始关键帧。补充地面视图还需要原始完整 SQLite3 `.db3` 录包、
重建结果及合格的参考校准记录；工具保留早期窗口供独立验证，仅选未解锁阶段，并拒绝不连续时钟/未校准参考重置。
至少三个窗口通过固定地图的有界配准、歧义、几何与连续性检查后才提交索引。
迁移时复制完整缓存目录即可运行，运行节点不依赖原电脑的录包绝对路径。

完整巡检命令增加 `localization_backend:=btc_seeded`。第一次验证使用 `execute_mission:=false`：

```bash
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_mb01a scene_mode:=inspection \
  localization_backend:=btc_seeded execute_mission:=false \
  px4_namespace:=uav_1 use_sim_time:=true publish_sensor_clock:=true rviz:=true
```

BTC 使用真实采样时刻的 `ego_map → 点云帧` TF，默认输入 `/rplidar_ros/out`；
可在场景命令中用 `fastlio_lidar_topic` 改变输入。每个查询由 10 帧组成，三个非重叠查询窗口
通过一致性检查后输出候选。候选携带地图 ID/摘要、场景会话、参考周期和源时间，
只在未解锁且尚未取得初值时接收。它不会在飞行中改变任务坐标。

候选只提供 `guess_`；场景还要通过原有 ICP 三次确认和全局路线检查才能 `ready=true`。
原入口的默认后端仍是 `local_icp`，原有地理初值和 RViz 初值继续使用。
室内真机仍需先接入独立 LIO/VIO 与 PX4 外部里程计，这不由 BTC 替代。

2026-11-05 补充修复：`btc_seeded` 已确认地图后，任务开始前的合格 PX4 参考重置，
由场景节点把最近已验证的地图关系按重置量转换为 ICP 初值，重新完成三次新扫描确认与全部路线准备。
要求原定位仍在有效期内、遥测新鲜、计数连续、平移/航向变化有界且没有地理原点变化；
重置前异步结果不参与新周期确认，地图中的原返航点保持对应。
BTC 在已解锁状态仍不接受新的全局候选。缺少可信恢复初值时显示 `WAIT_DISARMED_BTC_GLOBAL_SEED`，
应先接管、降落并解除解锁后重新做地面检查。
现场的 13.01° 起飞重置、代码原因及验证范围见 [起飞重置排查](TAKEOFF_RESET_20261105.md)。

诊断：`/global_localization/status`、`/global_pose` 和 `/btc/*`。
配置 `diagnostic_dir` 后，即使检索被拒绝也保存最新 `query.pcd` 和 `match_report.json`；成功时另保存对齐结果。
TF 超时使用 `SENSOR_TF_TIMEOUT` 日志，原 `WAIT_SENSOR_TF` 表示仍在等候原采集时刻 TF。
`VERIFYING` 显示实际确认次数和位姿差；过期结果显示源年龄、输入周期及最近重置原因。
`CONFIRMATION_TRACK` 显示高质量候选对新窗口的独立验证，诊断文件中的候选 ID `-1` 表示该假设；显示点云使用固定地图的稀疏副本。
`debug:=true` 的 `INPUT_STATE` 可区分未收到上下文/扫描/时钟与匹配被拒绝；不能把零输入解释为 BTC 检索失败。
`/global_pose` 是最后确认查询的历史位姿，不表示持续定位健康。
完整参考库启动时构建内存描述子，大地图启动和查询耗时取决于关键帧数量。

改动清单见 [COLLEAGUE_CHANGES.md](COLLEAGUE_CHANGES.md)。
构建、测试数据范围和本机耗时见 [验证记录](VALIDATION_20261104.md)。

## 验证范围

构建、参考库导出、多候选选择、采集时刻 TF、场景候选接收和原巡检回归覆盖代码流程。
本轮主要数据流验证使用 `tests/ground_scene_regression.py`，在隔离域 222 中运行真实 BTC 和场景节点。
它读取已生成视图库的原录包，选择晚于全部建库窗口、仍未解锁的独立扫描；需要原始录包留在本机。

```bash
ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=0 python3 \
  "$HOME/ros2_ws/src/ego_upgrade/uav_global_localization/tests/ground_scene_regression.py" \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_mb01a" \
  --btc-binary "$HOME/ros2_ws/install/uav_global_localization/lib/uav_global_localization/btc_localizer" \
  --scene-binary "$HOME/ros2_ws/install/px4_slam_cpp/lib/px4_slam_cpp/inspection_scene_node" \
  --output-directory "$HOME/ros2_ws/log/diagnostics/btc_ground_scene_check"
```

测试保持部署的 10 帧窗口和 32 米传感器范围，验证 BTC 三窗口确认、出口/采集 TF 一致性、真实场景 ICP、
全部 9 段路线和 `ready=true`；不启动飞控或任务执行器。它仍是同一测绘录包的时间留出验证，不能代表独立新录包精度。

保留 `tests/live_candidate_regression.py` 作为旧的参考派生接口夹具（域 223，单帧窗口、64 米聚合范围）。
本轮该夹具出现 DDS 零输入/等待超时，未计为通过；其日志与已通过的真实录包全链路证据分开保存。
带噪参考派生查询此前也出现过候选区域跳变，被连续确认拒绝；不同起点、重复结构和实际飞行验收仍需完成。
当前本机 OpenCV 与系统 PCL/TBB 依赖组合有 `libtbb.so.2`/`.12` 混用链接警告，
记录于构建日志；分发到其他电脑时应使用一致的依赖环境。

## GNSS-denied pure-LIO prearm window boundary (2026-11-10)

Pure LIO can produce its first refined keyframe before takeoff; it is a coordinate-registration anchor, not the end of pre-arm data. The survey view exporter now uses first non-disarmed status and freshness bounds to cut off candidate windows, preserving the 8-second held-out interval, 10 LiDAR frames/window, three independently verified disarmed windows, and fixed-map geometric checks. A recording with too little disarmed time still fails, with the measured coverage and anchor offset in the error. Never use airborne scans as pre-arm references.
