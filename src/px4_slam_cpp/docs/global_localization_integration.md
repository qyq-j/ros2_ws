# BTC 全局定位集成

同事提供的 `uav_global_localization.rar` 已适配为工程内的独立功能包
`ego_upgrade/uav_global_localization`。原归档 SHA-256：
`508fcec67533f36704e64b023a38a70e4d2c47cce20f8d34e55c88121d2fe660`。

## 当前实现

```mermaid
flowchart LR
    A[保存地图与精修关键帧] --> B[地图版本绑定的 BTC 参考库]
    C[实时点云与采样时刻 TF] --> D[非重叠查询窗口]
    B --> E[BTC 多候选检索、完整地图配准与消歧]
    D --> E
    E --> F[候选变换与会话、地图、周期、时间校验]
    F --> G[现有重力约束 ICP 和三次确认]
    G --> H[全局路线与任务检查后放行]
```

场景入口增加 `localization_backend:=local_icp|btc_seeded`，默认仍是 `local_icp`。
BTC 只在显式选择 `btc_seeded` 的巡检模式中启动；录制和编辑不会启动 BTC。
完整流程 README 的地图复用步骤已给出 BTC 命令。

第一阶段用于首次地面定位：只在未解锁、尚未取得初值、遥测有效且参考稳定时查询和接收候选。
BTC 不在飞行中修改任务坐标；现有 `verifyCloud()` 与有界停稳恢复继续工作。
BTC 候选不能直接发布 `ready=true` 或飞行控制指令。

## 启动

```bash
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
ros2 run uav_global_localization btc_export_scene \
  --scene-directory "$HOME/ros2_ws/maps/scenes/site_mb01a"
ros2 launch px4_slam_cpp inspection_scene.launch.py \
  vehicle_model:=MB-01A scene_name:=site_mb01a scene_mode:=inspection \
  localization_backend:=btc_seeded execute_mission:=false \
  px4_namespace:=uav_1 use_sim_time:=true publish_sensor_clock:=true rviz:=true
```

检查 `/global_localization/status` 与 `inspection_scene status`。
BTC 的 `MATCH_ACCEPTED` 表示已发布候选；仍需等待场景的 `localized=true`、路线和 `ready=true`。
原地理参考/RViz 初值入口可通过 `localization_backend:=local_icp` 使用。

## 同事包的修改

保留 BTC、三角形候选聚类、轻量 ICP 后平面复核、多候选消歧、完整参考地图和三窗口确认。
具体差异见 [同事包修改清单](../../uav_global_localization/COLLEAGUE_CHANGES.md)。

- 补齐固定提交的 [BTC 源码](https://github.com/hku-mars/btc_descriptor/commit/742af157036144edad9a8350330c0158ea1a40d5)，构建脚本兼容 ROS 2 和 Ceres 2.0。
- 移除原 `interface/Relocalize` 服务，改为本工程的地图、会话和参考周期绑定候选接口。
- 点云采用 SensorData QoS，按真实采样时刻查询 `ego_map → 传感器帧` TF；不轮询轨迹文本文件。
- 昂贵查询放入单个异步任务，参考变化或结果过期时拒绝输出。
- 场景节点校验候选后，仅把它作为 ICP 初值；15 秒仍未确认时可以重新请求候选。

## 参考库与地图版本

导出工具使用 `refinement.json` 指向的 `pose_journal`，也就是最终精修位姿，
以及对应机体系关键帧 PCD。它检查精修输出与当前保存地图的 SHA-256 一致，
输出到 `localization/btc/<map_id>/`，带有地图 ID、摘要、精修位姿摘要和上游提交记录。
导出包含关键帧副本，可随完整场景目录迁移，不依赖外部符号链接。

现有 `site_mb01a`、`site_mb02a` 已分别导出 624、579 帧。地图和任务版本保持原值。
新地图版本或不同精修结果不能复用旧参考库。只有 PCD 而缺少关键帧归档的地图需要先补齐归档。

## 候选协议

场景节点在 `/inspection_scene/localization_context` 发布 JSON 上下文：
`schema/session/epoch/map_id/map_digest/map_frame/local_frame/eligible`。
BTC 在 `/inspection_scene/global_candidate` 以单条 JSON 消息原子携带上述绑定字段及
`source_stamp_ns/query_id/confirmations/overlap/mse/ambiguous/scene_from_ego`。

查询最后一帧的 TF 与估计结果配对计算：

```text
T_scene_ego = T_scene_sensor(t) × inverse(T_ego_sensor(t))
```

地面全局候选源时间默认最多 60 秒（全图检索可能耗时数十秒），拒绝未来时间、旧会话、跨参考重置、旧地图、非刚体变换和重力方向不符。
三个查询窗口确认之后，当前场景 ICP 仍需三次确认；已有初值或已经定位时，BTC 不覆盖它。
RViz 手动提供初值仍可使用。

## 验证与范围

```bash
ctest --test-dir "$HOME/ros2_ws/build/uav_global_localization" --output-on-failure
ctest --test-dir "$HOME/ros2_ws/build/px4_slam_cpp" -R inspection_scene --output-on-failure
python3 "$HOME/ros2_ws/src/ego_upgrade/tests/inspection_scene/test_launch.py"
```

新增导出、候选接收和启动回归分别验证：精修归档/保存地图绑定，错误时间/地图/会话/周期/帧、
歧义和空中候选拒绝，正确候选经过实际 ICP 三次确认，预检入口无飞行控制所有者。
参考关键帧查询属于实现冒烟检查，不能替代未知扫描的识别准确性验证。

此次集成不实现 LIO/VIO 融合或 PX4 外部里程计回传，也不能据此认定此前飞行中的
`SURFACE_POSE_INCONSISTENT` 已修复。那仍需地图、实时扫描、位姿和时序的独立核查。
