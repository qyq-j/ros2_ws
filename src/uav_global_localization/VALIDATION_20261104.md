# 验证记录（2026-11-04）

## 构建与回归

- 标准 `colcon build --packages-select uav_global_localization px4_slam_cpp --symlink-install --executor sequential`：两个包通过，已安装。
- `install/setup.bash` 能发现新包，提供 `btc_localizer` 和 `btc_export_scene`。
- BTC 包两项 CTest、场景五项 CTest，以及启动入口回归通过。
- 场景回归包含错误地图、会话、参考周期、时间、坐标帧、歧义、解锁状态的候选拒绝；正确候选仍需实际 ICP 三次确认。
- `site_mb01a`、`site_mb02a` 分别生成 624、579 帧参考库，来源精修地图与保存地图 SHA-256 一致。

## 真实 BTC 节点的隔离数据流

使用独立 ROS 域 223、`ROS_LOCALHOST_ONLY=0`，真实 BTC 节点与独立 Python 发布者跨进程运行。
输入为当前参考关键帧派生的聚合点云，测试显式使用单帧查询窗口、64 米聚合范围；部署默认仍是
10 帧窗口、32 米原始传感器范围。测试没有连接 PX4、Gazebo 或发送飞行指令。

- 连续三个查询窗口确认后输出候选，地图 ID、摘要、会话和周期均匹配。
- 已知坐标变换下，平移误差约 0.006815 m；旋转误差通过正交化后计算并记录在验证 JSON 中。
- 重叠率 1.0，限定对应点均方距离约 0.003179 m²。
- 三轮查询各约 19 秒，整个进程测试约 259 秒。日志中首次等待有效输入阶段约 194 秒，
  该总时长包含本机 ROS 数据发现/输入等待，不能当作纯算法计算时间或其他电脑的性能保证。

这是参考派生的接口、坐标和确认流程验证，不是独立扫描定位准确率或真机精度结果。
早期带噪参考派生查询出现了候选区域跳变；测试还发现并修复了异步计算间隔被误判为断流的问题。
独立录包、重复建筑消歧和真实传感器噪声仍需单独验收。

## 环境与证据

当前本机 OpenCV 与系统 TBB 有 `.so.2`/`.so.12` 混用链接警告，构建及上述测试通过，
迁移电脑时仍应使用一致的依赖环境。本任务的沙箱内 colcon 异步初始化曾挂起，
宿主环境中的标准 colcon 构建已完成。

完整日志与 JSON 保存在：

```text
~/ros2_ws/log/diagnostics/btc_integration_20261104/
├── colcon.log
├── package_tests.log
├── scene_tests.log
├── launch_tests.log
├── btc_transport.log
└── validation.json
```

本次验收范围为首次未解锁的全局初值接入；没有执行完整飞行或真机测试，也没有实现 LIO/VIO 融合和 PX4 外部里程计回传。
