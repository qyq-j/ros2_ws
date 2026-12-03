# 2026-11-05 BTC 巡检起飞参考重置排查

## 本次现场结果

现场入口为 `scene_mode:=inspection localization_backend:=btc_seeded execute_mission:=true`，ROS 域 6。
地图为 `site_mb01a`，版本 `1793691412818057323`。实际节点日志显示：

| 本地时间 | 事件 |
| --- | --- |
| 10:51:56 | BTC 参考库就绪，包含 8 个 `survey_ground` 视图 |
| 10:55:27 | 第 35 个查询完成 BTC 三窗口确认，场景收到候选 |
| 10:55:31 | 场景完成验证，全部 9 段全局路线成功，`GLOBAL_ROUTES_READY` |
| 10:55:42 | 起飞阶段 PX4 航向计数 1→2，修正约 13.01°，进入 `TAKEOFF_RELOCALIZE` |
| 10:55:44 | 场景重新停在 `WAIT_BTC_GLOBAL_SEED` |

本轮首次 BTC 确认约需 3 分 32 秒：通过几何门槛的查询之间穿插了平面验证失败、ICP 拒绝和确认等待。
当前实现会在匹配失败、位姿不一致或输入周期变化时重置确认；日志未记录每次清零的具体原因。
新增参考库已加载，单次通过不等于完成三窗口确认。
例如第 22 次 overlap≈0.859，第 23 次≈0.714，仍未达到一致确认；第 33–35 次才完成交付。
这项现场时延尚未作性能保证。

重置后的只读订阅同时观察到：

```text
armed=true
localized=false
recovering_reference=true
global_route_legs=0
ready=false
reason=WAIT_BTC_GLOBAL_SEED
localization_context.eligible=false
```

`/global_localization/status` 仍保留重置前第 35 次的 `MATCH_ACCEPTED`，这是历史结果，
不能据此判断当前参考周期已定位。全局规划曾经成功，随后在参考重置时被清除。

## 代码原因

场景 `position()` 的恢复分支清除了 `localized_`、路线和 `have_guess_`。
`local_icp` 后端可以重新生成地理初值；`btc_seeded` 只能等待 BTC 候选。
BTC 的发布资格和场景候选接收都要求未解锁，因此飞机已解锁时不会再产生可用全局初值，
形成恢复等待。此前通过的地面录包回放没有覆盖这条起飞状态转换。

## 本次修复

修改位于 [inspection_scene_node.cpp](../px4_slam_cpp/src/mission/inspection_scene_node.cpp)。

- 保留 BTC 全局候选只能在未解锁阶段接收的规则。
- 仅在任务尚未开始、之前地图关系已确认且仍在定位有效期内、遥测新鲜、无故障锁存时复用已知关系。
  重置还必须符合现有单次计数、水平 2 m、垂直 1 m、航向约 30° 的边界且没有地理原点变化；
  已解锁时仍受原起飞位置/高度范围约束。
- 按 PX4 的 ENU 平移增量与 NED 航向增量，将旧地图关系转换到新参考，旋转围绕重置时的飞机位置。
  原返航点一起转换，保持其在地图中的物理位置。
- 转换结果只作为场景 ICP 初值。门控立即关闭，增加参考周期，丢弃旧异步结果及旧 BTC 超时状态；
  稳定期后必须通过三次新扫描配准及全部全局路线重建，才能重新就绪。
- 缺少可信初值且已解锁时，明确显示 `WAIT_DISARMED_BTC_GLOBAL_SEED`，避免无限等待一个被资格规则禁止的候选。

没有改变 BTC 话题、候选 JSON 14 字段、矩阵方向、时间语义、场景 ICP 质量门槛或 `local_icp` 初值行为。
超限/不明重置、陈旧旧定位、任务执行中的重置不能通过这个初值恢复分支。

## 验证

[global_candidate_regression.cpp](../tests/inspection_scene/global_candidate_regression.cpp) 新增现场状态转换回归：
先建立真实 BTC 候选接收、实际 ICP 三次确认和全部路线，再模拟无 GPS 的 13.01° 航向修正，
同时加入有界位置/高度修正和非原点起飞位置。
修复前该测试在 `assert(node->have_guess_)` 处失败，重现恢复初值丢失。
测试随后检查实际恢复 ICP、周期隔离、返航点和全部路线，以及陈旧/超限/原点/任务中重置的拒绝。
修复后该用例通过实际场景 `tick()` 完成三次新扫描确认，重建合成场景的全部 2 段路线并恢复 `ready=true`。
场景 9 项、BTC 4 项 CTest 共 13 项通过；构建安装完成。

现场日志快照与修复前后测试证据位于：
`~/ros2_ws/log/diagnostics/btc_takeoff_reset_20261105/`。
本轮不自动重启现场任务，也不发送飞控指令；修复后的实际 Gazebo 起飞流程仍需重新验收。

## 重新运行

先按正常流程接管、降落、解除解锁并退出旧巡检入口，重新加载工作区环境。
按 [完整流程第 6 节](../README_EGO_SWARM_PX4_V1.17.md)
使用 `execute_mission:=false` 检查 `localized=true`、`global_route_ready=true`、`ready=true`。
然后退出检查入口，再按第 12 步执行巡检。当前地图与参考库无需重新重建。
