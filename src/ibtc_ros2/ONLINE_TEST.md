# 在线诊断测试（iris_mr20_2mmw，ROS_DOMAIN_ID=20）

2026-11-03 验证：编译通过，launch 参数检查通过，完整查询录包以 2 倍速
通过真实 ROS2 话题测试最终节点，收到 21 次 VERIFIED 结果、9 次 VERIFYING、
6 次 SEARCHING；断流后最后 verified=false。参考点云订阅收到 90704 点，
frame_id=ibtc_reference。测试记录 `/tmp/ibtc_online_test_agpxkei4/report.json`。
这些是回放中的状态计数，不是准确率；尚未进行现场在线飞行测试。

本节点在线读取原始相机图像和 FAST-LIVO2 世界点云，用当前运行的原生 EVO
日志取得传感器时间位姿；不修改 FAST-LIVO2 算法源码。参考库启动时加载一次，
每个查询使用独立窗口，查询不写入参考库。只输出诊断位姿，没有飞控输出、
localizer 服务交接或 TF 广播。独立参考库坐标不能直接假设等于 PGO map 坐标。

## 编译一次

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
cd ~/indoor_uav_ws
colcon build --base-paths src --packages-select ibtc_ros2 --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
source ~/indoor_uav_ws/install/setup.bash
```

## 启动顺序

已运行的 Gazebo/PX4/Agent 不要重复启动。停止旧的 FAST-LIVO2 launch 后，使用
下方统一 launch；不要同时运行两套前端。无需启动 PGO、BTC 或 localizer。

终端 1，世界：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
gzserver --verbose ~/worlds/Sense1.world
```

终端 2，界面：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
gzclient --verbose
```

在 Insert 中手动加载 `iris_mr20_2mmw`，已有模型无需再次插入。

终端 3，PX4，保留现有已验证的单机配置：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
cd "$PX4_ROOT/build/px4_sitl_default/rootfs"
export PX4_SIM_MODEL=gazebo-classic_iris
export PX4_PARAM_SIM_BAT_MIN_PCT=20
export PX4_PARAM_SIM_BAT_DRAIN=300
../bin/px4 -d ../etc
```

终端 4，DDS Agent（现有 PX4 若配置 8881，则对应使用 8881；本节沿用
当前 README 单机默认 8888，iBTC 本身不依赖 DDS Agent）：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
MicroXRCEAgent udp4 -p 8888
```

终端 5，FAST-LIVO2 + 在线 iBTC：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
export ROS_DOMAIN_ID=20
ros2 launch ibtc_ros2 online_test.launch.py rviz:=true
```

默认加载修正后的参考子地图。如需显式指定：

```bash
ros2 launch ibtc_ros2 online_test.launch.py rviz:=true \
  reference_manifest:=$HOME/indoor_uav_ws/datasets/ibtc/derived/reference_20261102_175923_frontend_20261103_091557/offline/frames.txt
```

该 launch 自动创建唯一 EVO 轨迹文件，启用原生轨迹输出，关闭前端 PCD 保存；
不会更改已有地图。固定校准只支持本机 640×360 相机及 Pcl=[0,-0.06,-0.112]。
不支持任意相机模型或直接替换其他机型。

终端 6，状态：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 topic echo /ibtc/status
```

另一个终端可检查：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 topic echo /ibtc/verified
ros2 topic echo /ibtc/verified_pose --once
```

两个 echo 都是持续命令；先 Ctrl+C 结束第一个，再执行第二个。

## RViz

将 Fixed Frame 设为 `ibtc_reference`：

- PointCloud2：`/ibtc/reference_cloud`，Durability 设为 Transient Local。
- Pose：`/ibtc/candidate_pose`（单次通过候选）。
- Pose：`/ibtc/verified_pose`（三窗口确认结果）。

旧参考点云由 iBTC 参考子地图合并显示，不是 PGO `/map_cloud`。
`/ibtc/reference_from_odom` 是普通 TransformStamped 诊断话题，不是 `/tf`。
在此 Fixed Frame 下看不到未对齐的当前 `camera_init` 点云是预期行为。

## 状态与限制

- WAITING：正在加载库或等待图像/点云/同步轨迹。
- SEARCHING：本次未通过。
- VERIFYING：单次通过，等待两个先前独立窗口支持。
- VERIFIED：三窗口变换差小于 0.5 m / 5°，不是连续跟踪健康保证。
- STALE：超过 8 秒没有新图像，verified 自动 false。
- ERROR / FRAME_ERROR：查看错误；不要据此使用最后一个旧位姿。

忙时跳过新任务，无无限队列；结果传感器年龄超过 8 秒不接受。匹配超过
120 秒停止后台 matcher，需重启节点。诊断 CSV 和 matcher 日志留在节点打印的
`/tmp/ibtc_online_*` 目录。临时查询点云和图像在每次匹配后清理。

当前 2 秒云窗口按接收时间聚合，图像投影使用原生传感器时间轨迹；适用于
静态仿真场景的初步测试。大延迟、运动物体和时间重置需要专门验证。
三窗口规则仍可能被重复结构欺骗，尚未启用自动定位接管。

## 不启动飞行仿真的在线回放验证

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
python3 ~/indoor_uav_ws/src/ibtc_ros2/tools/test_online_replay.py
```

它使用 `/ibtc_test/*` 隔离话题、当前查询录包及新轨迹文件验证真实在线节点，
结束后自动关闭自己启动的进程。不会控制 Gazebo/PX4。
