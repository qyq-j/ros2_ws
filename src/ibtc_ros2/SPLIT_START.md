# 分别启动 FAST-LIVO2 与 iBTC（MB-01A）

更新：默认原始雷达输入 raw_sensor 已使用传感器时间戳插值位姿，不再依赖
世界点云与日志的逐条顺序。因此前端运行期间可以单独重启全局节点，沿用
本次前端的 trajectory_file；不要重新生成前端轨迹。图像和原始点云订阅
使用 Reliable、depth=5，要求发布者提供 Reliable（本机 Gazebo 已核实）。
下文先 A 后 B 仍适用于完整重启；world_ordered 历史回放模式仍要求全新日志。

验证记录（2026-11-03）：新版本编译、两个 launch 参数检查通过。旧 iris 查询
录包以 2 倍速测试统一时间窗口及真实 localizer 服务交接：70 个查询窗口，
42 次 VERIFIED，窗口步长最小 2.0 传感器秒，无重叠；配对 1662 条点云/位姿。
VERIFIED 的结果年龄中位数 2.20、P95 2.89 传感器秒（不是墙钟耗时），
确认变换平移距离其中位数最大约 0.388 m。交接状态达到 INITIALIZED；
停止输入后 verified=false。无独立真值，不能视为准确率；MB-01A 实时几何
和持续局部跟踪仍需实机型仿真测试。记录：/tmp/ibtc_online_test_tayojkie/report.json。

新的独立入口：mapping_frontend.launch.py 仅启动前端和可选 RViz；
global_relocalization.launch.py 仅启动 iBTC 及可选局部定位器。
旧 online_test.launch.py 已停用，避免误用旧外参和启动顺序。

## 本次运行准备

先停止旧 FAST-LIVO2、iBTC 和 localizer。Gazebo、PX4、辅助避障可继续运行。
每次重新启动前端都需要新的 session；不要复用已写入的轨迹文件。

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
printf 'export IBTC_SESSION=%q\n' "mb01a_$(date +%Y%m%d_%H%M%S)" \
  > ~/indoor_uav_ws/config/ibtc_session.env
```

## 终端 A：先启动 iBTC，等待输入

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
source ~/indoor_uav_ws/config/ibtc_session.env
export ROS_DOMAIN_ID=20
ros2 launch ibtc_ros2 global_relocalization.launch.py \
  vehicle_model:=MB-01A \
  trajectory_file:=$HOME/indoor_uav_ws/src/FASTLIO2_ROS2/fast_livo/Log/result/$IBTC_SESSION.txt \
  enable_handoff:=true
```

enable_handoff=false 时仅测试全局定位。true 会启动 namespaced localizer；
它加载 iBTC 参考子地图合成的同坐标地图，不会自动加载或修改其他 PGO 地图。

## 终端 B：再启动 FAST-LIVO2

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
source ~/indoor_uav_ws/config/ibtc_session.env
export ROS_DOMAIN_ID=20
ros2 launch ibtc_ros2 mapping_frontend.launch.py \
  vehicle_model:=MB-01A \
  trajectory_file:=$HOME/indoor_uav_ws/src/FASTLIO2_ROS2/fast_livo/Log/result/$IBTC_SESSION.txt \
  rviz:=true pcd_save_en:=false
```

该入口读取实际 MB-01A SDF 及相机模型推导 Rcl/Pcl，包括雷达 7° 下倾；
不修改 FAST-LIVO2 源码及原有通用配置。若要原生保存彩色地图，使用
pcd_save_en:=true，建图结束正常 Ctrl+C，并按此前方法归档生成的 PCD。

纯建图可以只启动终端 B；后续联合重定位测试应重新选 session 并按 A→B 启动。

## 查看状态

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 topic echo /ibtc/status --full-length
```

另开终端：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 topic echo /ibtc/handoff_status
```

VERIFIED 是全局多窗口通过；SEED_SENT→CHECKING→INITIALIZED 表示局部
定位首次对齐通过。INITIALIZED 不是持续跟踪健康状态，原 localizer 的
valid 会锁存；本版不据此自动判断丢失或反复重新初始化。

局部定位 TF 仅在 `/ibtc/localizer_tf` 诊断话题，不广播到 `/tf`，不发送飞控。
后续需验证局部跟踪质量再启用整机坐标接管。

## 时间与缓存

图像、原生轨迹和点云全部以传感器时间截取同一个不重叠窗口。由于原前端
世界点云 header 使用发布时钟，适配器对本次运行的可靠点云流与原生 EVO
轨迹逐条按序配对，并发布同 stamp 的 `/ibtc/body_cloud`、`/ibtc/odom`。
必须先订阅再启动前端；检测到缓存溢出或时间重置会停止配对并提示
SYNC_ERROR，不能从半程日志盲目恢复。原生两条流仍需保持一更新一输出；
这个前提不支持任意其他前端或点云重放顺序。

忙时等待下一份完整传感器时间窗口，不积累匹配任务。窗口时间和消息数会
在 MATCHING 状态中输出；age_seconds 为图像传感器时间减查询窗口末时刻。

RViz：Fixed Frame=ibtc_reference，PointCloud2=/ibtc/reference_cloud（Transient
Local），Pose=/ibtc/verified_pose。新参考地图帧与先前 PGO map 不可混同。
