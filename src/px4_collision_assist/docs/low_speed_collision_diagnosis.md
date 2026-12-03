# 低速贴障排查与松杆制动修复

排查日期：2026-11-04。用户通过 `MPC_VEL_MANUAL` 切换速度，低速会继续贴近障碍，甚至碰撞。

## 已确认的问题

### 降低速度上限，也缩短了静态减速范围

PX4 `src/lib/collision_prevention/CollisionPrevention.cpp::_getScale()` 使用：

```text
L = max(CP_DIST, MPC_VEL_MANUAL / MPC_XY_P)
g = 障碍中心距离 - CP_DIST
朝障碍输入加速度的缩放 = min((g/L)^2, 1)  （g > 0）
```

以中心距离 1.0 m、`CP_DIST=0.60`、`MPC_XY_P=0.95` 为例：

| MPC_VEL_MANUAL | 静态减速范围 L | 保留的朝障碍输入加速度 |
| --- | --- | --- |
| 1.5 m/s | 1.58 m | 6.42% |
| 3 m/s | 3.16 m | 1.60% |
| 10 m/s | 10.53 m | 0.144% |

降低上限后，同一位置仍可能保留更多向前加速度。这里是输入加速度缩放，最终控制还包含速度补偿、
drag、jerk 和底层速度跟踪。此前增加的前瞻余量同样与接近速度相乘，速度接近零时余量也接近零。
这解释了高速更早介入的现象，但单凭公式不能证明碰撞原因，也不能通过提高飞行速度解决。

### 松杆会跳过原生防碰撞速度补偿

旧代码将整个约束分支放在：

```cpp
if (_obstacle_data_present && is_stick_deflected)
```

因此摇杆回中时，既不约束输入方向，也不计算速度补偿。机体可能还有朝障碍惯性，或者速度参考
已经归零而实际速度还未归零，此时只剩摇杆生成器的常规 drag 和底层位置/速度控制。

本次修复将速度补偿放在有新鲜障碍数据的分支中持续执行；方向引导和输入缩放仍只在有摇杆输入时执行。
实际速度参与补偿仍要求 `CP_LOOKAHEAD>0`，且速度数据有效、新鲜、时间戳非零。
静止时不增加主动推离，已知安全方向的后退仍可用。

## 本机飞行日志证据

文件：`~/PX4-Autopilot/build/px4_sitl_default/rootfs/1/log/2026-11-04/08_40_11.ulg`。
这段为已解锁的人工 Position 模式，参数为 `MPC_POS_MODE=4`、`MPC_VEL_MANUAL=3`、
`CP_DIST=0.60`、`CP_DELAY=0.4`、`CP_LOOKAHEAD=0.6`。

下表时间为 PX4 启动后秒数。速度投影到最近障碍方向，正数表示朝障碍。
距离是消息中的中心距离，不是机体外缘净空。

| 时间 | 距离 | PX4 估计速度 | 仿真真值速度 | 速度参考 | 原生 CP 调整后加速度 |
| --- | --- | --- | --- | --- | --- |
| 3206.00 s | 0.60 m | +0.093 m/s | +0.161 m/s | -0.079 m/s | -0.168 m/s² |
| 3208.25 s | 0.53 m | -0.072 m/s | +0.042 m/s | -0.177 m/s | 0（已松杆） |
| 3208.75 s | 0.47 m | +0.121 m/s | +0.227 m/s | 约 0 | 0（已松杆） |
| 3210.00 s | 0.30 m | -0.055 m/s | +0.017 m/s | 约 0 | 0（已松杆） |

可以确认松杆后仍在接近、补偿没有执行，并且距离进入了配置的 0.40 m 机体包络。
这些数据不单独证明物理接触时刻。估计速度与真值存在差异，有时连方向都不一致；这部分仍需校验
EKF 速度估计和底层跟踪，修复松杆分支不能消除定位漂移或替代速度估计修正。

同日 `07_47_57.ulg` 还记录了速度上限 3 → 5 → 7 → 10 → 3 的变化。
7、10 m/s 组也有小于 0.40 m 的测距，不能认定高速一定不会碰撞。
日志中的间歇性 `No obstacle data` 另需关注；关键贴墙时间窗中已有有效测距和有限约束输出，
没有证据将这次现象归因于全局地图重定位。

## 修复位置和验证范围

PX4 源码：

- `src/lib/collision_prevention/CollisionPrevention.cpp`：松杆时继续速度补偿。
- `src/lib/collision_prevention/CollisionPreventionTest.cpp`：新增 4 项，覆盖参考速度、新鲜实际惯性、静止/脱离、过期/无效数据。
- `src/modules/flight_mode_manager/tasks/Utility/StickAccelerationXYTest.cpp`：新增 3 项，检查完整摇杆生成器经过 drag 和 jerk 后的制动、静止及后退。

本机使用现有 SITL 的编译配置、PX4 原生源码/uORB 和系统 GoogleTest 运行定向测试，36 项全部通过。
对照旧控制器时，同一批新增测试中有 3 项失败。完整摇杆测试覆盖 1.5、3、5、7、10 m/s 上限。
PX4 的 `CollisionPrevention`、`FlightTaskUtility` 库编译通过。

带延迟的理想单墙/走廊模型没有复现碰撞，因此没有把静态曲线耦合直接当成唯一碰撞原因。
这些测试检查控制分支和有限指令，不等同于修复后的完整 Gazebo 飞行验证或真机验证。

本次产物保存在 `~/ros2_ws/log/diagnostics/collision_low_speed_20261104/`，包括旧/新控制器测试输出、
ULog 汇总和贴墙时间线。正在运行的 PX4 没有被重启，也没有更改在线飞行参数。

## 更新和运行

本机源码已修复；落地、解除解锁并停止 PX4/Gazebo 后重新编译：

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

随后按完整流程重新启动 PX4 与辅助桥接。此修复不增加参数，原生防碰撞仍需开启，桥接仍需提供新鲜障碍数据。

同事机器若已有 NaN 修复和 `CP_LOOKAHEAD`，先检查再应用新增补丁：

```bash
cd ~/PX4-Autopilot
git apply --check ~/ros2_ws/src/ego_upgrade/px4_collision_assist/patches/px4-collision-prevention-neutral-braking.patch
git apply ~/ros2_ws/src/ego_upgrade/px4_collision_assist/patches/px4-collision-prevention-neutral-braking.patch
make px4_sitl_default
```

标准 PX4 测试入口（需要 PX4 测试依赖）：

```bash
make tests TESTFILTER=CollisionPrevention
make tests TESTFILTER=StickAccelerationXY
```

改变 `MPC_VEL_MANUAL` 后，ROS 的 `diagnostic_manual_speed_mps` 需要同步，才能保持预警显示一致。
该 ROS 参数只影响提示，不改变实际制动。复测应同时记录持续推杆和松杆两段的障碍距离、速度估计、
速度参考、`collision_constraints` 以及仿真真值，确认距离不再侵入机体包络。
