# 2026-11-05 现场全局定位初值失败：复现、修复与验证

## 结论与证据

现场会话 `943916/943918` 的 `site_mb01a` 巡检一直停在 `WAIT_BTC_GLOBAL_SEED`，
没有候选交付，因此没有进入场景 ICP、全局路线和飞行。当前这轮的主要阻塞在初始全局检索。

从本次运行的 `/btc/query_cloud` 保存了三个内容不同、互不重叠的真实查询聚合窗口及同期局部采集位姿。
修改后，这三个窗口连续通过确认，并由真实 `inspection_scene_node` 再次完成三次 ICP 和全部路线检查：

| 窗口 | 点数 | 固定地图 overlap | MSE (m²) | 确认数 | 匹配耗时 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 01 | 16797 | 0.8989 | 0.03462 | 1/3 | 42.19 s |
| 02 | 15573 | 0.9023 | 0.03422 | 2/3 | 16.00 s |
| 03 | 15408 | 0.8979 | 0.03485 | 3/3 | 11.81 s |

真实场景节点最终输出：`localized=true`、`confirmations=3`、`global_route_legs=9`、
`global_route_ready=true`、`ready=true`、`reason=GLOBAL_ROUTES_READY`。
最后发布的 `/global_path` 有 23 个路径点；隔离回放全过程飞行指令为 0。
包括建库、候选匹配、场景 ICP 和路线准备共约 83.2 s，匹配进程固定使用两个 CPU 核；不是即时定位。

结果：`~/ros2_ws/log/diagnostics/btc_current_20261105/global_geometry_scene/result.json`。
该目录的 `btc.log`、`scene.log` 和 `btc/result.json` 分别保存检索、真实场景接收和逐窗确认结果。

另将三份原始点云各自随机打乱点序、保持 XYZ 点集逐位一致，再完整回放一次：
同样达到三次候选确认、场景定位成功和 9 段路线就绪，共约 84.1 s。
两轮候选的 `scene_from_ego`、overlap、MSE、confirmations 完全相同，出口仍为 14 个字段。
对应证据：`~/ros2_ws/log/diagnostics/btc_current_20261105/permuted_geometry_scene/result.json`。

## 原因

1. 现场第一窗曾达到 overlap≈0.893、MSE≈0.0363，但在交付时被标为
   `RESULT_STALE_OR_REFERENCE_CHANGED`。旧日志缺少具体原因，不能把这一条直接归为某一种超时。
   后续大部分窗口是 `ICP_REJECTED_ALL`；偶尔通过的单窗也凑不齐连续三窗。
2. 原 `query_pcd` 离线入口会再次做体素降采样。对于已经降采样的实际 `/btc/query_cloud`，
   本例二次处理前后 XYZ 点集逐位相同，但点顺序不同。旧离线输入得到 2887 个描述子并通过，
   实际在线原顺序得到 3067 个描述子且失败。因此此前的单窗离线成功并未忠实复现在线查询。
3. 仅规范点序后，三个现场窗口仍失败；单独增加重力约束也未解决首窗检索。
   这说明还存在 BTC 粗假设召回问题，不能只把离线入口改成和在线一样就认为修复完成。
4. 将候选数量由 3 扩至 10，单窗耗时从约 16.7 s 增至 62.8 s，仍没有改善所选结果，
   还可能超过原有 60 s 结果年龄上限。切换稀疏配置时则没有粗候选。本轮没有采用这些方案。

采集约 90 秒期间上下文持续 eligible、epoch=0，最大上下文间隔约 0.101 s、原始扫描间隔约 0.230 s。
这段采集没有证据表明是原始点云长期断流造成连续失败。

## 实现

### 规范点序与重力约束

在线查询在生成描述子前按 XYZ 排序，使几何完全相同的点集不因序列化/体素哈希顺序产生不同特征选择。
采集 TF 提供 `R_ego_sensor`，粗假设过滤与 ICP 使用它约束导航重力；配准只优化 XYZ 和 yaw。
雷达的安装俯仰保留在最终传感器姿态中，不把传感器本身强行放平。这里没有使用全局位置或 yaw 初值。

`icp_refine.*` 新增 `refineGravity`，原 `refine` 接口保留。
无采集位姿的旧 `query_pcd` 命令保留兼容行为，仍不能单独当作在线全流程测试。

### 全图几何初值

`geometric_seeding=true` 时，`geometric_seeds.*` 从固定地图平面生成方向相关的粗栅格。
按全图 XY、360° yaw 和水平面的高度差搜索假设，再经过粗 ICP、平面复核和完整原地图 ICP。
既不提供 GPS/人工初值，也不硬编码 `site_mb01a` 起点。

- 粗栅格为 1 m，XY 搜索步长 3 m、yaw 步长 10°；最多 12 个粗假设进入配准，按平面分选最多 3 个精配准。
- 高度差来自地图/查询水平面的高度峰。无水平面、法向退化或超过 400 万粗格容量时，几何搜索不提供候选。
- 几何假设和 BTC 假设共同参加既有位姿消歧，不能只保留一个高分结果而跳过竞争位姿。
- 几何结果独立对未掺入查询点的原始固定地图验证，须 overlap≥0.80、MSE≤0.06 m²。
- 本例首窗两个相近几何假设收敛到同一区域，最佳 overlap≈0.899；另一个远处假设 overlap≈0.518，被拒绝。
  全图几何搜索/配准本身约 5.7 s，后面仍会计算 BTC 竞争位姿。

候选 ID `-2` 只用于内部日志/诊断。消息出口仍按原矩阵、坐标系和时间语义交付。

### 连续独立窗口确认

`confirmation_tracking=true` 时，本周期 overlap≥0.80、MSE≤0.06 m² 的高质量未交付候选，
可按下一次局部采集位姿转换成 ICP 初值。下一份新查询仍须有描述子、对固定地图独立配准，
通过同等强质量、平面复核和小于 0.5 m/0.15 rad 的局部校正检查。

同时继续计算本窗口的 BTC 全局竞争位姿；出现歧义仍拒绝。首个全局位姿必须来自本周期 BTC 或全图几何搜索。
输入断流、上下文/参考周期变化、失去资格或时间回退后，旧候选不能继续引导确认。
候选 ID `-1` 只表示内部连续确认假设，不会增加出口字段。

最终交付仍需要三个独立、不重叠的查询窗口和原有 offset 一致性、源年龄、会话/周期检查。
默认 60 s 年龄上限、原有最低质量条件、14 字段候选出口、场景自己的三次 ICP 及路线门控均保持。
两个新参数均可选，默认开启，不增加完整场景命令的必填参数。

### 日志

`VERIFYING` 现在打印实际确认数和位姿差；过期结果打印源年龄、捕获/当前输入周期及最近重置原因。
`GEOMETRIC_SEARCH`、`GEOMETRIC_SEED`、`CONFIRMATION_TRACK` 分别显示几何候选数量/耗时、固定地图质量和连续确认质量。
`MATCH_ACCEPTED` 只表示候选已发送，仍需检查场景的 `GLOBAL_ROUTES_READY`。

## 复验方法与边界

`tests/current_query_scene_regression.py` 在隔离 ROS 域 222 启动真实场景节点和原生匹配/确认回放驱动。
驱动直接读取三份原始聚合点云及对应局部采集位姿，不再二次降采样，也不注入诊断得到的全局变换。
它使用生产 `match/finish`，同步回放时刷新同一上下文以模拟在线异步计算期间的持续上下文接收。
场景接收端仅收到这三份不同的点云，各发送一次；不重复改时间戳制造确认。
飞控地面状态和里程计由隔离夹具提供，原采集时间重排为回放时间；这是算法与接收端验证，不是实时飞行验证。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
python3 ~/ros2_ws/src/ego_upgrade/uav_global_localization/tests/current_query_scene_regression.py \
  --request ~/ros2_ws/log/diagnostics/btc_current_20261105/sequence_request.json \
  --scene-directory ~/ros2_ws/maps/scenes/site_mb01a \
  --btc-driver ~/ros2_ws/build/uav_global_localization/query_input_regression \
  --scene-binary ~/ros2_ws/install/px4_slam_cpp/lib/px4_slam_cpp/inspection_scene_node \
  --output-directory ~/ros2_ws/log/diagnostics/btc_current_20261105/scene_recheck
```

构建方式保持 `colcon build --packages-select uav_global_localization px4_slam_cpp --symlink-install`。
包内 CTest 覆盖候选消歧、重力约束/安装俯仰、全图几何假设、平面退化拒绝、固定地图导出及输入窗口隔离。
本次重新构建成功，定位包 5/5 CTest 通过。场景包其余 8 项已通过，包括真实场景候选交接与起飞参考重置。
原来的 MB-01A TF 测试曾一次未收到静态 TF，单独重跑已通过；不能把那次失败计为通过。

这组数据只证明本次起点的三份现场查询已能走到路线就绪；不同起点、重复建筑、无水平面场景及实际飞行仍需验收。
飞行期间保存地图与主里程计持续对齐、停顿和漂移问题不由这个地面全局初值测试覆盖。

更新后先正常降落、解除解锁并退出旧入口，重新 source 安装环境。
按完整启动流程的地图复用步骤用 `execute_mission:=false` 检查定位和路线；本场景无需重新录制或重建地图。
