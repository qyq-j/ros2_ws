# 同事 SC 全局定位包适配状态（2026-11-09）

当前 `MB-01A` 已接入同事的 `sc_global_localization`，新增场景后端 `sc_seeded`。完整实现、协议与验证说明见 [SC 场景接入说明](../../sc_global_localization/EGO_INTEGRATION.md)，实际启动按[完整流程 README](../../README_EGO_SWARM_PX4_V1.17.md)第 0、6、7 节执行。

已完成：

- 修复歧义候选仍可进入 VERIFIED 并交接的问题。
- 增加采样时刻导航机体位姿插值、IMU 安装外参及原子场景候选接口。
- 加入地图、会话、参考周期、查询许可、质量和源时间校验，保留场景 ICP、A* 和起飞门控。
- 明确导航 TF 唯一所有权，场景模式关闭同事包的 TF 发布。
- 配置 SC Python 节点使用系统 NumPy/SciPy，避免用户目录 NumPy ABI 冲突。
- 继续使用 `site_mb01a`，新参考库共 632 帧，包含 8 个已验证起飞前地面视图；原地图与任务不变。

源码来源仍为 `https://192.0.2.118:3000/qyq/ros2_ws.git` 的 `main` 提交 `8875c310a604130766ab1a4e4888f07e1f42aa15`。上游稀疏检出保留在 `~/qyq_ros2_ws_sparse`，工程内代码已包含上述适配修改，更新同事代码时应比较合并。

当前使用 `MB-01A` 的 PX4 导航位姿来源。本次不切换飞控 GPS/外部位姿融合参数，也不把地图优化位姿直接送入 PX4；无 GPS 时仍需要已有的有效外部定位输入。

测试及数据完整性记录：`~/ros2_ws/log/diagnostics/sc_scene_integration_20261109/`。隔离测试与离线查询结果不能替代操作者进行完整仿真飞行验证。
