# 人工辅助避障已迁移

独立 ROS 2 包为 `px4_collision_assist`，位于同仓库的 `../px4_collision_assist`。

- [完整使用说明](../../px4_collision_assist/docs/manual_collision_assist.md)
- [独立包与密闭空间配置](../../px4_collision_assist/GUIDE.md)
- [当前实际配置](../../px4_collision_assist/config/manual_collision_assist.yaml)

原 `ros2 launch px4_slam_cpp manual_collision_assist.launch.py ...` 保留兼容转发；
配置只在新包维护。新入口为 `ros2 launch px4_collision_assist manual_collision_assist.launch.py ...`。
