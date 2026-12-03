# PX4 Collision Prevention 配套修复

松杆制动修复见 `px4-collision-prevention-neutral-braking.patch`，应在已有 NaN 修复和
`CP_LOOKAHEAD` 的源码上应用。它让摇杆回中后的速度补偿继续执行，并包含原生 CP 和完整摇杆生成器测试。
本机源码已修复，当前运行的 PX4 需要在落地、解除解锁、停止后重新编译并启动。
日志证据、适用范围和更新指令见 [低速贴障排查](../docs/low_speed_collision_diagnosis.md)。

提前制动功能另见 `px4-collision-prevention-lookahead.patch`，新增 `CP_LOOKAHEAD`、新鲜实际速度补偿
和回归测试。应在已包含下述 NaN 修复的当前 MB-01A 源码上应用。使用方法见
[提前预警与制动](../docs/early_obstacle_warning.md)，应用后重新编译并重启 PX4。

本目录提供 `px4-collision-prevention-finite-compensation.patch`，包含 PX4 核心修复和回归测试。
适用于当前 MB-01A 使用的 PX4 源码；包含 `CollisionPrevention.cpp` 中
`float vel_comp_accel = INFINITY;` 的实现需要此修复。

当所有观察扇区均不大于消息中的最小量程时，速度补偿搜索没有候选项。
旧实现将初值无穷大乘以零方向，产生 NaN 并污染人工速度积分；修复将无补偿项的初值设为零，
保留已有的近障碍约束、未知方向限制与有效制动补偿。

先落地、解除解锁并停止 PX4/Gazebo，再在同事机器上执行：

```bash
cd ~/PX4-Autopilot
git apply --check ~/ros2_ws/src/px4_collision_assist/patches/px4-collision-prevention-finite-compensation.patch
git apply ~/ros2_ws/src/px4_collision_assist/patches/px4-collision-prevention-finite-compensation.patch
make px4_sitl_default
```

功能包复制到其他目录时，相应调整补丁路径。已包含此修复的 PX4 不需要重复应用；
如果检查失败，先检查源码中的初值及配套测试，不能直接强行套用其他版本的补丁。

新增用例 `belowMinimumRangeThenClearEscapeRemainsFinite` 验证 21 → 19 → 20 → 0 → 21 →
2989 cm 的输入变化始终产生有限指令，以及近墙前进受限、后退可脱离。
本机已验证旧代码在 19 cm 时失败，修复后 PX4 Collision Prevention 全部 24 项测试通过。
标准 PX4 测试入口为 `make tests TESTFILTER=CollisionPrevention`，需备齐 PX4 测试依赖。

重启仿真和 ROS 辅助入口后，检查 `native_feedback_valid=true`；
`listener collision_constraints 1` 的原始及调整后水平指令应均为有限数值。
