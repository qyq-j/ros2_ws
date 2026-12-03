# 固定场景巡检回归

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ctest --test-dir ~/ros2_ws/build/px4_slam_cpp -R inspection_scene --output-on-failure
python3 ~/ros2_ws/src/ego_upgrade/tests/inspection_scene/test_launch.py
```

- `core_regression.cpp`：地图版本与任务绑定、校验、独占锁、快照数量上限、越界/障碍点拒绝；
  实际 PCL 配准恢复已知平移与航向，拒绝平面退化和无关扫描。
- `workflow_regression.cpp`：实际场景节点和 ROS 服务，模拟后端写出的完整 PCD；
  保存地图、选点、撤销、保存任务、重新加载、三次独立扫描确认、地图到 ENU/NED 转换；
  定位前已有地图 TF 根，输入通过实际 TF 转换，验证漂移/超时/坐标重置后的关闭行为。
  覆盖系统时间编辑切换仿真时间巡检：编辑不发布导航 TF/执行门控、不订阅飞控；
  不同地图并发会话被拒绝，关闭后释放会话锁，巡检 TF 保持仿真时间且可查询。
  延迟回归复现单次配准耗时 3 秒时确认计数被错误清零：扫描有效期与扫描间隔分别检查，
  真正的 6 秒输入间断仍重置计数。`test_scene_workflow --recovery-sequence <场景目录> <采集目录>`
  可用独立扫描窗口回放同一问题，读取场景副本，不连接飞控；需设置独立 ROS 域及 `ROS_LOCALHOST_ONLY=1`。
- `gate_regression.cpp`：实际 Offboard 跟踪器与任务监督器，检查定位/任务未就绪时无控制输出，
  门控陈旧时关闭执行、空中故障制动并弃用旧样条，以及非原点起降位置保持。
- `test_launch.py`：解析实际启动链的参数和条件；首飞录制/编辑无飞行控制节点，
  巡检使用历史地图与定位门控，原有 hybrid 启动默认行为保留。
  重复会话在创建任务节点前被拒绝；录制预览可关闭，复用相同传感器和 MB-01A 外参，
  不启动全局后端、任务或飞控节点，也不将预览写成正式场景地图。

原生 ROS 测试使用独立域 `231`、`232` 和本机发现；没有连接 PX4 飞控或启动 Gazebo。
这些测试验证代码流程与合成场景配准，未验证真实场景、对称建筑的消歧能力或完整仿真任务。

- `global_candidate_regression.cpp`：独立域 228，验证 BTC 候选的地图/会话/参考周期、时间、
  帧、歧义和未解锁条件；正确候选必须再经过实际 ICP 三次确认，不能直接放行任务。
  复现 `btc_seeded` 的 13.01° 起飞航向重置：无 GPS，按重置量转换已验证地图初值，
  丢弃旧周期结果，保持原地图返航点，经三次新扫描实际 ICP 和全部路线重建后才能恢复；
  陈旧初值、超限重置、地理原点变化和任务执行中的重置不能使用该分支。
- `uav_global_localization` 的导出与选择测试验证精修关键帧绑定、多候选和参考库完整性；
  该包的 `tests/live_candidate_regression.py` 在隔离域 223 验证真实 BTC 跨进程候选链路，
  使用参考派生输入，不作为独立定位精度证据。

- `route_regression.cpp`：地图三维 A*、端点/逐段间距、碰撞检查后的缩短、直接可通行路线；
  EGO 参考进度单调、有界投影、不丢转角，重复心跳不重置进度。
  缓存/可见终点连接经过独立 2 厘米采样复核，封闭区域和对角线细障碍不能被连接跨越。
- `mission_order_regression.cpp`：小任务访问顺序与穷举闭环结果对比，检查返航代价、非欧氏代价、重合点、不可达和点数限制；
  19/50 点快速优化核对已知凸多边形最短周长，并检查不劣于输入顺序。节点工作流回归核对实际下发顺序、原编号、对应航段及保存任务不被改写。
- `survey_regression.py`：实际跨进程合成点云、IMU、位姿录制，读取 SQLite 核对计数，
  调用真实 FAST-LIO/后端离线回放并验证场景导入。需要本机 DDS 进程间传输正常，
  不连接飞控；独立使用域 181 和重建域 180～219。运行：
  `python3 ~/ros2_ws/src/ego_upgrade/tests/inspection_scene/survey_regression.py`。
- `survey_preview_regression.py`：在独立域 182 启动实际录制 launch，回放合成 MB-01A 原始数据，
  验证录制期间收到累积地图、当前扫描和轨迹；核对原始点云内容、正常停录落盘，
  且未创建正式场景地图或飞控输入发布者。运行：
  `python3 ~/ros2_ws/src/ego_upgrade/tests/inspection_scene/survey_preview_regression.py`。

真实 EGO 参考路线到避障 B 样条的优化测试同时包含在 `tests/offline_planner/run.py`。

录制关闭覆盖 Ctrl+C；同一测试附加 `--stop-with-service` 可验证 `inspection_scene stop-recording` 等待完整落盘后再重建。
附加 `--heading-reset` 会注入位置连续的 PX4 航向修正，验证原始重置状态保留、实际重建和地图导入完整流程；可与 `--stop-with-service` 一起使用。

- `test_input_audit.py`：真实 CDR/SQLite 输入回归，覆盖允许连续航向重置、拒绝位置/高度/地理原点变化及未知重置、时钟回退与乱序区分、陈旧重置消息、计数回绕和分包顺序；检查只读扫描不改录包。
  离线校准回归检查单次/多次航向修正、ENU 位置与原始传感器数据不变、姿态协方差转换及可关闭行为。
