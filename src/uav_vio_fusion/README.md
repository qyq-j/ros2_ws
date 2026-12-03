# uav_vio_fusion

用 IMU 驱动的误差状态卡尔曼滤波器（ESKF）融合 FAST-LIO 与 VIO 位姿。

当前版本是 **LIO 主更新、VIO 异步校正**：不再要求 FAST-LIO 和 VIO 配成一对才发布。LIO 每一帧通过检查就发布；VIO 延迟、掉帧、被拒绝时，LIO 继续输出并报告 `LIO_ONLY`。只有 LIO 和 VIO 都超时，才停止输出并报告 `STALE`。

| 方向 | 默认话题 | 消息 |
|---|---|---|
| 输入 | `/btc/odom` | LIO，`nav_msgs/Odometry` |
| 输入 | `/odom` | VIO，`nav_msgs/Odometry` |
| 输入 | `/sim/imu` | 原始加速度和角速度，`sensor_msgs/Imu` |
| 输出 | `/uav_vio/fused_odom` | 融合位姿，`nav_msgs/Odometry` |
| 输出 | `/uav_vio/fusion_status` | JSON 健康状态，`std_msgs/String` |

## 行为

- **LIO 主更新**：第一个有效 LIO 建立 ESKF 并按 LIO 频率发布；LIO 更新不依赖 VIO。
- **VIO 可选校正**：第一个 VIO 建立 VIO→LIO 世界变换，之后在时间窗口内参与校正。VIO 缺失、延迟、超前或被拒绝时只影响 VIO 状态，不会停掉 LIO。
- **VIO 断流**：超过 `vio_timeout_s` 没有有效 VIO，状态变为 `LIO_ONLY`；LIO 继续发布。
- **LIO 断流**：超过 `lio_output_timeout_s` 没有有效 LIO，允许 VIO 推算并发布 `VIO_ONLY`（`allow_vio_only` 控制）。
- **双断流**：两路都超过各自 timeout，状态 `STALE`，停止发布，由 PX4 执行定位失效保护。
- **VIO 恢复**：先做坐标和位姿连续性检查，要求连续 `vio_reacquire_samples` 帧落在 `vio_reacquire_position_m` / `vio_reacquire_rotation_rad` 内，才从 `LIO_ONLY` 回到 `FUSED`；期间 LIO 不停。
- **VIO 重启**：VIO 时间戳回退或 frame 变化时只重置 VIO anchor，不 invalidate 整个滤波器；LIO 继续。
- **LIO/IMU 重启**：LIO 或 IMU 的 frame/时间戳回退会进入 `RESET_REQUIRED`，因为输出世界系/传播基准已经不可信。

## 启动

三路输入必须使用同一个物理 IMU 原点、轴向和时间基准。默认使用 LIO 世界系的负 Z 作为重力方向；原生 FAST-LIO 的世界系随初始 IMU 姿态建立，可设 `gravity_reference: vio`。

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 launch uav_vio_fusion fusion.launch.py \
  config:=/absolute/path/to/fusion.yaml \
  lio_topic:=/btc/odom vio_topic:=/uav_vio/openvins_odom imu_topic:=/sim/imu use_sim_time:=true
```

MB-02 的整套入口仍走：

```bash
ros2 launch indoor_uav_navigation algorithms.launch.py \
  mode:=mapping frontend:=fastlio start_frontend:=true \
  fastlio_low_latency:=true use_sim_time:=true \
  mb02_fused_px4:=true vio_frontend:=openvins with_pgo:=false rviz:=true
```

`fusion.launch.py` 只启动融合节点；Gazebo、PX4、Agent 和 `/clock` 仍按主启动手册单独启动。

## 状态与诊断

`/uav_vio/fusion_status` 每 0.2 s 发布一次 JSON。常用字段：

| 字段 | 含义 |
|---|---|
| `state` | `FUSED` / `LIO_ONLY` / `VIO_ONLY` / `STALE` / `WAITING_FOR_LIO` / `WAITING_FOR_BODY_FRAME_CONFIRMATION` / `RESET_REQUIRED` |
| `output_source` | 最近一帧输出来自 `LIO` 还是 `VIO` |
| `lio_state` / `vio_state` | `OK` / `STALE` / `REACQUIRING` / `WAITING` / `RESET` |
| `lio_age_ms` / `vio_age_ms` | 距最近一次**被接受**更新的时间 |
| `last_output_age_ms` | 距最近一次发布的时间 |
| `position_m` / `rotation_rad` | 最近一次 VIO 检查时，对齐后 VIO 与 ESKF 的差 |
| `source_skew_ms` / `pair_skew_ms` | 最近一次 LIO/VIO 原始时间戳差；`pair_skew_ms` 只在两路都新鲜时有值；仅诊断，不再要求配对 |
| `lio_nis` / `vio_nis` | 最近一次通过的 NIS |
| `last_reject` | 最近一次拒绝的来源和原因 |
| `lio_updates` / `vio_updates` | 被接受的更新数 |
| `lio_rejected` / `vio_rejected` | NIS 或协方差拒绝数 |
| `vio_late` / `vio_lead` | VIO 太旧 / 超前于 LIO 的样本数 |
| `vio_gaps` / `vio_reacquire_pending` / `vio_reacquired` | VIO 断流与重捕获计数 |
| `vio_frame_resets` | VIO frame 或时间戳重置次数 |
| `queue_drop` | 内部队列溢出丢弃数 |

`FUSED` 表示 LIO 和 VIO 最近都有效，不代表绝对精度；`LIO_ONLY` 是允许的降级状态，PX4 仍可继续使用 LIO。`STALE` 才表示输出已经停止。

## 参数

| 参数 | 默认 | 说明 |
|---|---:|---|
| `lio_timeout_s` | 0.3 | LIO 多久没有有效更新算超时 |
| `vio_timeout_s` | 0.3 | VIO 多久没有有效更新算超时 |
| `lio_output_timeout_s` | 0.25 | LIO 停多久后允许 `VIO_ONLY` |
| `reorder_window_s` | 0.025 | 小缓冲，让同时间戳的 VIO 先入队；会增加少量输出延迟 |
| `max_vio_lag_s` | 0.05 | VIO 比当前状态旧多少仍可应用 |
| `max_vio_lead_s` | 0.05 | VIO 比当前状态新多少仍可应用；更大时等 LIO |
| `allow_vio_only` | true | LIO 断流时是否允许 VIO 单独发布 |
| `vio_reacquire_position_m` | 0.2 | VIO 恢复时的位置连续性门限 |
| `vio_reacquire_rotation_rad` | 0.1 | VIO 恢复时的姿态连续性门限 |
| `vio_reacquire_samples` | 3 | 连续通过多少帧才恢复 VIO 校正 |
| `max_pair_skew_s` | 0.025 | 已废弃；仅保留旧配置兼容，不再要求配对 |

`lio_pose_variances` / `vio_pose_variances` 为六个零时使用消息协方差；填写六个正方差则覆盖对角线。`lio_covariance_scale` / `vio_covariance_scale` 用于放大测量协方差。

## PX4 桥接

`lio_px4_bridge` 是独立节点。要使用融合位姿，桥接输入话题须指向 `/uav_vio/fused_odom`，并匹配该输出的坐标系（LIO 的 `camera_init` / `body`）。`fusion_status` 的 `LIO_ONLY` / `VIO_ONLY` 仍会继续发布融合位姿；桥接不需要因为 VIO 短时断流而重启。双路都 `STALE` 后 PX4 按自身定位失效保护处理。

## 边界

- LIO 和 VIO 可能共用同一 IMU；`lio_covariance_scale` / `vio_covariance_scale` 只是启发式放大，`FUSED` 不等于绝对精度。
- VIO 断流时 LIO 继续，但如果 LIO 本身漂移，融合无法提供绝对真值。`LIO_ONLY` 只是连续性保护，不是精度保证。
- OpenVINS/FAST-LIO 的源码不在本包内修改；VIO 输出本身的掉帧、静止初始化、特征跟踪问题仍需在前端排查。
- 真机使用前需确认三路时间基准、IMU/frame、外参和协方差；`max_pair_skew_s` 不再作为配对门限。

## 手动断流测试

融合包内带一个隔离的断流/恢复探针，不需要 Gazebo、PX4 或 Agent：

```bash
bash ~/indoor_uav_ws/src/uav_vio/fusion/test/run_dropout_test.sh
```

脚本使用 `ROS_DOMAIN_ID=42`，启动一个融合节点并模拟：

| 阶段 | 输入 | 预期 |
|---|---|---|
| `both1` | LIO + VIO | `FUSED`，输出约 10 Hz |
| `lio_only` | 只停 VIO | `LIO_ONLY`，LIO 继续约 10 Hz |
| `both2` | VIO 恢复 | 连续检查 3 帧后回到 `FUSED` |
| `vio_only` | 只停 LIO | 0.25 s 后 `VIO_ONLY`，VIO 继续约 10 Hz |
| `neither` | 两路都停 | 超时后 `STALE`，输出停止 |
| `lio_resume` | LIO 恢复 | `LIO_ONLY`，输出恢复 |

探针只验证融合节点的降级逻辑，不替代真实 SITL/PX4 的 EV 接收、EKF2 和飞行验收。
