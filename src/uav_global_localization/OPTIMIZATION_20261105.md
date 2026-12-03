# 2026-11-05 全局初始重定位优化与验证

## 改动

正式交接话题、JSON 14 个字段、坐标方向和时间语义保持不变。BTC 仍只提供未解锁阶段的初始候选，
场景 ICP、定位有效期、全局路线和起飞条件的验证门槛保持不变。
后续现场运行发现 BTC 后端在起飞航向重置后的恢复分支缺少初值，补充修复见
[起飞重置排查](TAKEOFF_RESET_20261105.md)。此前地面回放未覆盖这条起飞状态转换。

- **混合参考**：保留时间邻域子图，并默认加入单视角参考。单视角先在传感器局部坐标生成描述子，
  再将顶点、中心、平面点和法向量变换到保存地图坐标，减少参考/查询表示差异。
- **地面参考补充**：`btc_export_scene --include-survey-views` 从完整、合格的原始测绘录包选取独立未解锁窗口。
  用精修关键帧关联记录轨迹，只在离线建库时提供有界位姿先验；运行时 BTC 不接收这个全局先验。
  对固定地图进行多起点、有界校正、重力约束、歧义、几何和窗口连续性验证，至少三个窗口成功后才提交索引。
- **固定地图质量复核**：导出保存地图的逐字节副本 `reference_map.pcd`，载入时检查 SHA-256。
  最终 overlap/MSE 对此固定地图计算，补充视图不被加入质量评估目标来抬高得分。
- **旧库兼容**：原 manifest、poses、patches 保持可读；新增字段 `reference_map_file`、`views_manifest_file` 可选，
  旧库仍能启动，原导出命令可补齐固定地图。新索引位于 `reference_views/<recipe>/`，逐帧绑定 SHA-256。
- **采集时刻 TF 缓冲**：默认 16 帧、最多等待 0.3 s，始终查询原采集时间。0 等待模式也保留立即可用的 TF 查询。
  过期、队列溢出、时钟回退、流中断、eligibility/会话/周期变化会清理未确认数据；旧异步结果不能跨内部输入周期交付。
- **拒绝诊断**：配置 `diagnostic_dir` 后，检索失败也保留最新 `query.pcd`、`match_report.json`，成功时保留对齐结果。

新增三个可选参数：`single_view_references=true`、`tf_wait_timeout_s=0.3`、`tf_queue_size=16`。
最终 MSE≤0.10 m²、overlap≥0.65、多候选消歧、三个独立窗口和场景三次确认没有放宽。

## 本机 site_mb01a 参考库

地图版本 `1793691412818057323`，地图摘要 `e75b65046bb7b7a2`，原 624 个精修关键帧保持不变。
已生成 8 个地面参考窗口，末帧时间约 38、43、48、53、58、63、68、73 s，均在原始记录第一次解锁之前。
各窗口经固定地图验证的 overlap 为 0.846–0.889、MSE 为 0.0426–0.0517 m²。

原始记录的合格航向校正重放用于关联轨迹；不连续时钟或未完成合格参考校准的记录会拒绝建库。
工具当前读取 SQLite3 `.db3` 录包。重新生成视图库需要原始录包与重建归档；迁移完整缓存后，运行节点不依赖它们的绝对路径。

## 未参与建库的查询对照

保留此前诊断提取的 31–34 s 地面窗口，没有把这些查询加入新参考库。

| 查询 | 优化前 | 优化后 overlap | 优化后 MSE |
| --- | --- | --- | --- |
| start_0，14,173 点 | 三角验证失败 | 0.892 | 0.04055 m² |
| start_1，13,174 点 | 本轮未逐项运行旧程序 | 0.887 | 0.04136 m² |
| start_2，11,949 点 | 本轮未逐项运行旧程序 | 0.888 | 0.04130 m² |
| 原库单帧 reference_0 | 默认合成库错配、overlap 0.280 被拒绝 | 1.000 | 0.00370 m² |

优化后四个离线查询均成功。以上前三项来自同一原始测绘录包的不重叠时间窗口，第四项是库内实现回归；
它们不是独立新日期场景识别准确率或真机精度结果。
两 CPU 亲和条件下，前三次实际匹配各约 2.1–2.5 s；总程序耗时约 6.4–7.3 s，含参考载入。

## 真实节点全链路验证

`tests/ground_scene_regression.py` 在隔离 ROS 域 222 中启动真实 BTC 与真实 `inspection_scene_node`。
使用原录包约 74.273–80.777 s 范围内、晚于全部建库窗口的未解锁扫描和局部采集时刻 TF。
只发布测试时钟、传感器/遥测数据，未启动 PX4、EGO 执行器、Offboard tracker 或 RViz。

记录结果：

- TF 人为晚到 0.1 s，点云仍通过原采集时刻变换进入查询。
- 三个独立查询确认后发布候选，overlap≈0.887、MSE≈0.04153 m²。
- `scene_from_ego × T_ego_sensor` 与同采集时间 `/global_pose` 的平移一致性误差约 1 µm，旋转一致性误差接近数值零。
  这是出口/TF 一致性校验，不是地图绝对定位精度。
- 场景继续执行真实 ICP，取得 `localized=true`、`confirmations=3`。
- 原任务全部 9 段全局路线成功，`global_route_ready=true`、`ready=true`，总览路径 23 个点。
- `armed=false`、`execution_started=false`，测试未发送飞行命令。
- 在 0.18 倍速录包输入、受限 CPU 条件下，完整检查约 30 s；不能当作现场原速启动耗时承诺。

这是传感器/上下文 → BTC → 场景确认 → 路线准备的数据流验收。历史里程计自身存在航向误差，
测试未把它当成独立真值，也未用人工或地理初值替代运行时 BTC 检索。
仍需独立新录包、不同起点/朝向、重复结构、实际 Gazebo 执行和真机验收。

## 回归与证据

- `btc_query_input`：真实节点检查延迟/插值 TF、重复源时间、超时、0 等待、容量、eligibility、周期/时钟重置、校验和及路径边界。
- `btc_scene_export`：保留原导出测试，并覆盖固定地图副本、旧缓存升级、缓存被改动时的拒绝。
- `btc_survey_views`：采集时刻插值、四元数符号、缺少时间括号、外参、负体素及非有限/过大视图。
- `btc_hypothesis_selection` 和现有场景候选、定位、规划回归继续执行。

本轮包内 4 项和场景 9 项 CTest 均通过，共 13 项。
旧 `live_candidate_regression.py` 参考派生夹具在额外复核中出现 DDS 零输入/等待超时，未计为通过。
调试日志显示节点已就绪但上下文、扫描计数均为 0；这项夹具的通信原因尚未查明，
不能据此判断匹配算法失败，也不能把它列为成功证据。当前数据流证据使用上述真实录包与真实场景节点检查。
`debug:=true` 可输出 `INPUT_STATE`，用于现场区分零输入、时间问题和几何匹配拒绝。

完整产物：`~/ros2_ws/log/diagnostics/btc_optimization_20261105/`。
关键文件为 `heldout_offline.json`、各查询的 `match_report.json`、`ground_scene_verified/result.json`、
原生节点日志、导出日志与构建/测试日志。

## 使用

本机当前场景的固定地图和地面视图库已经准备好。新电脑/其他场景先构建、导出：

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

然后先按完整流程使用 `localization_backend:=btc_seeded execute_mission:=false` 检查定位和路线。
当前优化只改变全局初值提供端；自动巡检的执行开关、人工防碰撞开关及实际飞行参数保持原使用方式。
