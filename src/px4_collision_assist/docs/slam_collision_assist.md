# 水平辅助避障启动入口

完整工程与辅助避障一起运行时，使用 [完整启动流程 README](FULL_STACK_STARTUP_GUIDE.md)。
下面为仅启动辅助避障及其姿态/时钟适配的入口。

本版本只提供水平辅助避障，升降由 PX4 人工控制负责，不运行 SLAM 或实时建图。
旧的三维启动命令不适用于本版本。

收回油门并解除解锁，退出原来的三维入口，重启 PX4 加载回退后的程序，再执行：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=6
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 launch px4_collision_assist manual_collision_assist.launch.py \
  vehicle_model:=MB-01A px4_namespace:=uav_1 use_sim_time:=true \
  start_sensor_pipeline:=true publish_sensor_clock:=true rviz:=true
```

已有 `/odom`、`/clock` 入口时，将对应两个入口参数改为 `false`。本次只启动一套辅助避障入口。
保持 `MPC_POS_MODE=4`、`CP_DIST=0.60`、`MPC_VEL_MANUAL=1.5` 等原有水平配置。
以小幅油门升至约 1 m 后，验证水平接近墙面减速、后退/侧向脱离和松杆制动。

完整配置和排查见 [水平辅助避障说明](manual_collision_assist.md)。PX4 应包含包内提供的水平防碰撞修复，见 [配套补丁说明](../patches/GUIDE.md)。
