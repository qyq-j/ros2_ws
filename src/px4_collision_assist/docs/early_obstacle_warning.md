# 提前预警与水平制动

低速持续贴障或松杆后继续接近时，参见 [低速贴障排查与松杆制动修复](low_speed_collision_diagnosis.md)。

本功能保留遥控器 Position 控制，不启动 SLAM，也不增加上下控制。
雷达实际量程仍为 30 m；RViz 默认显示范围扩为 6 m，显示截断不会改变发送给 PX4 的距离。

## 飞控提前制动

新增 PX4 参数 `CP_LOOKAHEAD`，单位秒，范围 0–2；固件默认 0 保留原行为，本包配置推荐 0.6。
PX4 在原有静态间距、传感器/控制延迟和量测年龄以外，额外预留：

`额外制动距离 = 朝障碍的接近速度 × CP_LOOKAHEAD`

| 接近速度 | 0.6 秒前瞻带来的额外余量 |
|---|---|
| 1.5 m/s | 0.90 m |
| 0.3 m/s | 0.18 m |
| 静止或远离障碍 | 0 m |

启用前瞻后，飞控取速度参考与新鲜实际水平速度在各障碍方向上的较大接近分量。
无效、未来或超过 0.3 秒的实际速度样本不参与；静态 `CP_DIST=0.60` 保持不变。
侧向墙面不会因前进速度而获得同样的前瞻膨胀，已知安全的反向和侧向仍可脱离。
实际减速还取决于 jerk、加速度、数据年龄和速度跟踪，额外余量不是固定减速触发距离的承诺。

需要新版 PX4；同事的源码尚未包含此功能时，应用 `patches/px4-collision-prevention-lookahead.patch`，
编译并在落地、解除解锁后重启 PX4。已有 NaN 修复的当前 MB-01A 源码可直接应用此补丁；
更旧源码还需先应用包内的 `px4-collision-prevention-finite-compensation.patch`。

然后在 PX4 控制台配置：

```text
param set MPC_POS_MODE 4
param set CP_DIST 0.60
param set CP_DELAY 0.4
param set CP_LOOKAHEAD 0.6
param set CP_GO_NO_DATA 0
param set CP_GUIDE_ANG 0
param set MPC_VEL_MANUAL 1.5
param set MPC_VEL_MAN_SIDE -1
param set MPC_VEL_MAN_BACK -1
param save
```

`CP_DELAY` 继续表示传感器与控制跟踪延迟，前瞻用 `CP_LOOKAHEAD` 单独调节。
希望介入更早时可逐步增加至 0.8 秒；密闭空间低速测试时先保留 0.6 秒。
设置为 0 恢复原制动时间策略，水平 Collision Prevention 仍保持开启。

## 预警与数据时延

ROS 参数 `diagnostic_preview_s` 应与 `CP_LOOKAHEAD` 一致，`diagnostic_manual_speed_mps` 应与
`MPC_VEL_MANUAL` 一致。默认提前警戒时间 `diagnostic_warning_horizon_s=1.5` 秒。
节点结合实际运动与摇杆期望速度估计，在当前制动包络之外提前显示 `EARLY_WARNING` 黄色预警；
进入当前制动风险区时显示 `BRAKING_ENVELOPE`。这些提示不会替代 PX4 的实际限速反馈。

点云到达且姿态括号齐全时立即处理；缺少括号时，新的里程计到达会重试，并保留定时器兜底。
状态新增 `bridge_wait_ms`、`bridge_processing_ms` 和 `acquisition_to_publish_s`，分别记录本次成功
发布前等待、处理耗时和按 ROS 采集时钟计算的总数据年龄。过期数据仍会拒绝，不能用重发旧数据掩盖延迟。

```bash
ros2 topic echo /manual_collision_assist/status --field data
```

观察 `early_warning_state`、`early_warning_distance_m`、`time_to_clearance_s`，同时核对
`native_feedback_valid=true` 和 `native_setpoint_modified`。`px4_parameters_verified=false`
表示本包尚未自动读回飞控参数，不能只凭 ROS 配置认为飞控前瞻已启用。

保持原水平入口启动。先低速比较 `CP_LOOKAHEAD=0` 与 `0.6` 时同一路线的减速过程，再测试窄通道、
后退和侧向脱离。预警与制动计算不会发现传感器没有采样到的障碍，仍需完成新版仿真飞行验证。
