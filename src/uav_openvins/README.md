# uav_openvins

ROS 2 双目和 IMU 里程计。将整个 `uav_openvins` 目录复制到新工作空间的 `src/` 下即可编译。功能包包含 OpenVINS 的估计器、初始化器和跟踪器源码，以及 MB-02 仿真的默认参数和双目、IMU 标定。适用环境为 Ubuntu 22.04 和 ROS 2 Humble。

从新工作空间根目录执行。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/uav_openvins --ignore-src -r -y
MAKEFLAGS=-j2 colcon build --packages-select uav_openvins
source install/setup.bash
ros2 launch uav_openvins openvins.launch.py
```

默认订阅 `/sim_camera/stereo/left/image_raw`、`/sim_camera/stereo/right/image_raw` 和 `/sim/imu`，发布 `nav_msgs/msg/Odometry` 到 `/uav_vio/openvins_odom`。左右图像需使用相同时间戳，IMU 和图像使用同一时钟。仿真默认使用 `/clock`。启动时保持机体静止，等待初始化。

移植到另一台相机时，用 `left_topic`、`right_topic`、`imu_topic` 和 `odom_topic` 指定话题。通过 `config_file` 传入本机标定对应的估计器 YAML，并将它引用的两个标定 YAML 放在同一目录下。使用系统时钟时传 `use_sim_time:=false`。

估计器源码来自 [OpenVINS](https://github.com/rpng/open_vins/tree/69488123ed9362dd44b6f28e7f4680abbff1442b) 的 `69488123ed9362dd44b6f28e7f4680abbff1442b`，许可证见 `vendor/open_vins/LICENSE`。
