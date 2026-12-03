# FAST-LIVO2 → COLMAP 数据集 → 离线 3DGS

这是独立 ROS2 包，不修改 FAST-LIVO2 估计代码，不启动飞控、不发布飞行指令，也不启动第二个前端。当前第一阶段为小范围几何/图像导出；不是 Global-LVBA 适配，也不是已经验证训练质量的完整系统。

已保存的 PGO/HBA 地图和彩色 PCD 不含原始照片，不能直接替代本包采集数据。本次 map 仍用于定位；3DGS 另建会话，从相机重新采集照片和对应 LIVO 位姿。若有同期原始 rosbag，可另行设计回放导出，但不能把旧点云和新会话图像位姿直接拼在一起。

## 1. 编译（本机已安装；移植时执行）

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
cd ~/indoor_uav_ws
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build \
  --base-paths src/uav_3dgs --packages-select uav_3dgs --executor sequential
source install/local_setup.bash
```

运行依赖 rclpy/cv_bridge/OpenCV/Numpy/Scipy、ibtc_ros2 中的 MB-01A 模型标定读取工具。没有 GPU 也能采集和导出；训练环境另装，不放进 ROS Python。

## 2. 采集前准备

先结束正在运行的 HBA/PGO（优化和保存完成后再退出），本轮不运行 SC/局部定位/规划/Offboard。Gazebo、MB-01A、PX4、Agent、唯一传感器桥和 /clock 按主手册运行。无 GNSS 飞行继续保留独立 lio_px4_bridge。不要重复启动相同前端、传感器桥或 /clock。

终端1启动且仅启动一个 LIVO。若已运行且 publish.btc_inputs_en=true，不要重复执行：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
ros2 launch ibtc_ros2 mapping_frontend.launch.py \
  vehicle_model:=MB-01A \
  publish_btc_inputs:=true \
  gravity_align_en:=true \
  bounded_memory:=true \
  pcd_save_en:=false \
  rviz:=true
```

这里原生 PCD 保存关闭，因为本包自行逐帧落盘并准备初始化点，不依赖 Log/PCD 里的旧文件。已有无 GNSS 飞控流程缺少 EV 桥时，另一个终端执行一次：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 launch lio_px4_bridge bridge.launch.py
```

此命令不启动前端，也不修改 EKF2/GPS 参数。GPS 参数和公共仿真启动见主手册；不要在飞行中重置前端/位姿桥原点。

### 手动建图低速参数

2026-11-08已在当前SITL实例0上锁状态下设置并读回：Position水平上限0.5m/s、手动偏航15°/s、升降各0.5m/s、偏航输入滤波0.3s，并执行param save。换rootfs/参数文件或换飞机时需重新检查。

以下在PX4控制台pxh>执行，不在Ubuntu Bash执行：

```text
param set MPC_VEL_MANUAL 0.5
param set MPC_VEL_MAN_SIDE -1
param set MPC_VEL_MAN_BACK -1
param set MPC_MAN_Y_MAX 15
param set MPC_MAN_Y_TAU 0.3
param set MPC_Z_VEL_MAX_UP 0.5
param set MPC_Z_VEL_MAX_DN 0.5
param save
```

水平速度参数用于遥控Position模式；不要切Altitude/Stabilized后仍假设水平速度受0.5m/s限制。Offboard的水平轨迹由规划器控制，需另外检查规划速度。本轮没有调整加速度/制动/防碰撞参数；上述仅为速度上限，不保证实际建图质量，采集仍需缓慢、平稳、有充分视角重叠。

## 3. 启动独立采集

终端2：本包自行创建新目录，不要提前 mkdir 会话目录。选一小房间/一段走廊，第一轮建议80～200张有平移基线且重叠充分的照片，不直接采整张大地图。

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
GS_SESSION="$HOME/indoor_uav_ws/datasets/3dgs/capture_$(date +%Y%m%d_%H%M%S)"
printf '本次会话：%s\n' "$GS_SESSION"
ros2 launch uav_3dgs capture.launch.py \
  session_dir:="$GS_SESSION" \
  vehicle_model:=MB-01A \
  image_interval:=0.5 \
  max_frames:=300
```

新终端检查：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 topic echo /gs/capture/status --full-length
```

WAITING_FOR_FRONTEND：等待 /laserMapping 的参数服务。通过运行时标定校验后变 WAITING_FOR_INPUT，收到匹配数据变 CAPTURING，frames 应增长。静止且视角不变时不重复保存：相比上次至少移动0.12m或转动3°，且间隔≥0.5秒。该参数是采样上限，不是保证每秒保存两张。

输入：原始 /sim_camera/rgb/image_raw（不是带特征点的 /rgb_img），/btc/odom、/btc/body_cloud。点云/里程计时间必须完全一致，图像校正时间差≤5ms；不取旧姿态外推。校验内参、畸变、图像尺寸、模型外参、IMU-LiDAR外参、时间偏置及 publish.btc_inputs_en。错误帧名、标定不符或时间倒退显示 FAULT，必须另建会话；不会自动“修正”坐标。

慢速绕观察物体运动，保证相邻照片有充分重叠，多拍不同高度/方位，避免只原地旋转、模糊、过曝和剧烈光照变化。相机没看到的表面无法靠点云自动补出真实纹理。

停止采集（终端3）：

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
ros2 service call /gs/capture/stop std_srvs/srv/Trigger '{}'
```

返回保存路径和视图数量；终端2 Ctrl+C 退出。达到300张也自动停止保存但节点保留状态。先停止采集，再按原流程人工落地上锁，结束飞行和仿真后进行训练。正常 Ctrl+C 也会落盘清单，但建议先用 stop 明确结束。

```text
capture_.../
├── capture.json       # 标定快照、状态、配对规则、统计
├── frames.jsonl       # 每张图片的时间、T_world_body、T_camera_world
├── images/            # 原始画面去畸变后的训练图像，不带特征点
└── frames/*.npz       # 各帧body点、相机可见彩色world初始化点、位姿
```

采集缓存有界，原始图片/点云不会无限累计在内存；硬盘占用随视图数增长。npz不是官方Global-LVBA的all_image/all_pcd_body格式，后续适配需单独完成。

## 4. 导出 COLMAP 格式

在终端2保留原 GS_SESSION 变量；换终端必须把它重新指定为第3节打印的实际路径。不要用 date 重新生成一个不存在的采集路径。

```bash
source ~/indoor_uav_ws/config/setup_indoor_uav.bash
# 换终端时先执行：GS_SESSION="/path/to/indoor_uav_ws/datasets/3dgs/实际capture目录"
GS_DATASET="${GS_SESSION}_colmap"
ros2 run uav_3dgs prepare "$GS_SESSION" \
  --output "$GS_DATASET" \
  --leaf 0.08 \
  --max-points 80000
printf '训练数据目录：%s\n' "$GS_DATASET"
```

默认至少20张完整照片，且相机中心相对均值的最大半径≥0.1m（需要平移基线）；过少、FAULT、未STOPPED、缺图、位姿/投影不一致会拒绝输出。导出目录必须不存在。初始化按全轨迹体素哈希有界采样，不只是前面一段；最多8万点控制首轮显存。

```text
capture_..._colmap/
├── images/
├── sparse/0/
│   ├── cameras.txt     # PINHOLE
│   ├── images.txt      # world→camera，四元数wxyz
│   ├── points3D.txt    # 初始化点，没有视觉特征轨迹
│   └── points3D.ply    # 普通彩色初始点，不是训练后的高斯
└── dataset_audit.json
```

离线导出直接使用LIVO更新后位姿，不运行COLMAP Mapper。不把独立HBA位姿或旧map.pcd混入本会话。TXT/PLY是3DGS输入格式，不包含COLMAP feature/matching数据库，不能宣称完成Visual BA。

## 5. RTX 5060 8GB 训练环境（仅第一次安装）

2026-11-08本机检查：NVIDIA RTX 5060约8GB显存，驱动610.88，系统nvcc11.5、ROS Python未安装torch。当前命名环境3dgs已安装Torch2.7.1+cu128和CUDA12.8，三个CUDA扩展已编译安装，并用282张/8万点真实导出数据完成2次GPU训练迭代；完整7000次训练与画质尚未验收。下面安装命令用于新机器首次部署。不要使用官方旧environment.yml中的CUDA11/Python3.7/PyTorch1.12来安装5060。采用PyTorch2.7.1 cu128与CUDA12.8作为明确匹配的基线；是否能训练仍须以扩展编译和一次实际前后向为准。

打开新的WSL终端，不source ROS工作空间。在已有Conda环境中可使用自己的conda；没有时安装官方Miniforge（首次运行，已存在则跳过下载/安装）：

```bash
curl -fL \
  https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh \
  -o /tmp/miniforge_3dgs.sh
bash /tmp/miniforge_3dgs.sh -b -p "$HOME/miniforge3"
source "$HOME/miniforge3/etc/profile.d/conda.sh"
```

独立训练使用命名环境3dgs（~/miniforge3/envs/3dgs），提示符为(3dgs)，不覆盖/usr/bin/nvcc、不更改ROS Python。环境已存在时不重复create：

```bash
conda create -n 3dgs \
  --override-channels -c conda-forge -c nvidia \
  python=3.10 cuda-toolkit=12.8 libxcrypt pip -y
conda activate 3dgs

python -m pip install torch==2.7.1 torchvision==0.22.1 \
  --index-url https://download.pytorch.org/whl/cu128
python -m pip install "numpy==1.26.4" "opencv-python==4.11.0.86" \
  plyfile tqdm pillow joblib ninja setuptools wheel

export CUDA_HOME="$CONDA_PREFIX"
export PATH="$CUDA_HOME/bin:$PATH"
export TORCH_CUDA_ARCH_LIST="12.0"
export MAX_JOBS=2
nvcc --version
python -c 'import torch; print(torch.__version__, torch.version.cuda, torch.cuda.get_device_name(0), torch.cuda.get_device_capability(0)); x=torch.randn(32,32,device="cuda",requires_grad=True); (x@x).sum().backward(); torch.cuda.synchronize(); print("CUDA forward/backward OK")'
```

检查此环境nvcc为12.8，torch使用cu128，设备为5060，前后向成功，再继续。nvidia-smi显示的CUDA版本是驱动支持上限，不是当前nvcc版本。

取官方训练器，仅在目录尚不存在时clone；已存在则检查其版本，不自动覆盖：

```bash
mkdir -p ~/indoor_uav_ws/external
cd ~/indoor_uav_ws/external
git clone --recursive --shallow-submodules \
  https://github.com/graphdeco-inria/gaussian-splatting.git
cd gaussian-splatting
git rev-parse HEAD

python -m pip install --no-build-isolation ./submodules/diff-gaussian-rasterization
python -m pip install --no-build-isolation ./submodules/simple-knn
python -m pip install --no-build-isolation ./submodules/fused-ssim
python -c 'import torch, diff_gaussian_rasterization, simple_knn._C; print("3DGS extensions import OK")'
```

不需要再运行convert.py或COLMAP Mapper重新求位姿；本包已导出所需PINHOLE/TXT/PLY。

### 编译时的两项环境兼容问题

当前命名环境Python3.10.0的Python.h包含crypt.h；Conda独立编译sysroot缺该头文件时，三个扩展均会失败。补齐环境依赖：

```bash
conda install -n 3dgs --override-channels -c conda-forge \
  libxcrypt --freeze-installed -y
```

本机渲染器子模块9c5c2028在GCC14/CUDA12.8下还缺少标准整数头，表现为std::uintptr_t/uint32_t未定义；已只在cuda_rasterizer/rasterizer_impl.h的#pragma once后补入#include <cstdint>。这是编译兼容补丁，不改变渲染算法。补丁和原文件位于~/indoor_uav_ws/logs/3dgs_build_fix_20261108_170749/。若换上游版本，先核对是否已修复，不重复加头文件。

资源紧张时编译使用MAX_JOBS=1。编译完成后需实际CUDA前后向/短训练测试；只import成功不证明内核可执行。


## 6. 首轮训练：小范围、7000次、保守增密

训练前结束飞行，停止不再需要的Gazebo/RViz/SLAM，释放显存与内存。训练终端不加载ROS，重新激活环境后保留CUDA配置。GS_DATASET必须填第4节的实际目录：

```bash
source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate 3dgs
export CUDA_HOME="$CONDA_PREFIX"
export PATH="$CUDA_HOME/bin:$PATH"
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
cd ~/indoor_uav_ws/external/gaussian-splatting

GS_DATASET="$HOME/indoor_uav_ws/datasets/3dgs/请替换为实际capture目录_colmap"
GS_MODEL="${GS_DATASET}_gs7k_$(date +%Y%m%d_%H%M%S)"
python train.py \
  -s "$GS_DATASET" -m "$GS_MODEL" \
  --iterations 7000 \
  --resolution 1 \
  --data_device cpu \
  --densify_until_iter 3000 \
  --densification_interval 200 \
  --test_iterations -1 \
  --save_iterations 7000 \
  --disable_viewer
printf '高斯模型目录：%s\n' "$GS_MODEL"
```

当前仿真照片只有640x360，所以resolution=1；真实4K相机可从resolution=4开始。CPU仅存图片，渲染/优化仍使用CUDA。8GB不能保证任意场景训练成功，必要时先把prepare --max-points降到40000、缩小采集范围，再调整增密预算；不要一次上千万初始化点。首次先确认训练可跑/图片覆盖和渲染正确，再增加迭代和增密质量。

```text
GS_MODEL/point_cloud/iteration_7000/point_cloud.ply
```

这是含scale/rotation/opacity/SH参数的高斯模型，和普通PCD/初始PLY不同。

## 7. 渲染、浏览与后续Global-LVBA

环境/模型变量保持有效时，先导出训练视点图片检查：

```bash
python render.py -m "$GS_MODEL" --iteration 7000 --skip_test
```

结果在 `$GS_MODEL/train/ours_7000/renders/`。这是训练相机视点渲染，不等于自由视角或未见区域质量验收。

自由视角可另行安装官方SIBR Viewer，或用支持3DGS格式的本地查看器打开训练后的point_cloud.ply；本次未安装/验证SIBR。不要把高斯PLY作为普通PCD直接加载后判断“没有模型”。

Global-LVBA作为第二阶段：导出all_image/all_pcd_body及时间对应位姿，接入视觉匹配与联合优化，再将统一优化后的相机位姿与几何导出。当前独立slam_backend的HBA不是Global-LVBA，不能用它替代视觉BA，也不能只更新几何而保留旧相机位姿。

## 8. 验证与限制

软件验证包括4项坐标转换/投影/PointCloud2行填充测试，以及隔离ROS域的真实launch→模拟传感器→COLMAP导出测试（23张、标定错误拒绝、30ms时间差拒绝、时间回退拒绝、不覆盖旧目录、不发布飞控话题）。导出的23相机/6900初始点已由官方3DGS的COLMAP文本读取器成功读取，PLY二进制布局也通过检查。本次282张MB-01A导出数据已完成2次GPU训练迭代（仅运行验证）；完整训练、照片/几何质量与自由视角质量尚待验收；不会因软件测试通过就保证全场景重建成功。直接投影着色仅作初始化，不含完整遮挡推理或曝光优化。

参考：
- [用户提供的完整教程](https://gitee.com/gwmunan/ros2/wikis/pages?sort_id=18107050&doc_id=4855084)
- [官方3DGS](https://github.com/graphdeco-inria/gaussian-splatting)
- [官方Global-LVBA](https://github.com/xuankuzcr/Global-LVBA)
- [PyTorch Blackwell/CUDA12.8支持](https://pytorch.org/blog/pytorch-2-7/)
- [PyTorch固定版本安装](https://pytorch.org/get-started/previous-versions/)
- [Miniforge](https://github.com/conda-forge/miniforge)


2026-11-08训练环境修复与运行验证：`~/indoor_uav_ws/logs/3dgs_build_fix_20261108_170749/runtime_validation.json`；编译日志、cstdint补丁和2迭代模型保存在同目录。2迭代只验证CUDA流程，不作为重建质量结果。


## 9. 从input.ply生成普通彩色Mesh

已增加独立离线脚本scripts/reconstruct_mesh.py。输入是训练目录中的普通input.ply（80k点），不是iteration_7000里的高斯PLY。利用原始采集会话为种子点匹配相机观测、估计并朝相机定向法线，清理孤立点，分别生成Ball Pivoting与经过支持距离/密度裁剪的Poisson网格。原文件不修改。

网格工具放在独立虚拟环境，不改3dgs训练环境。已有环境无需重复安装：

```bash
# 首次创建时使用已有训练Python，也可换为装好venv的系统Python
~/miniforge3/envs/3dgs/bin/python -m venv ~/indoor_uav_ws/.venvs/mesh
source ~/indoor_uav_ws/.venvs/mesh/bin/activate
python -m pip install numpy==1.26.4 open3d==0.19.0 trimesh matplotlib scipy
```

复现本轮（OUT必须是新目录）：

```bash
source ~/indoor_uav_ws/.venvs/mesh/bin/activate
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
MODEL="$HOME/indoor_uav_ws/datasets/3dgs/capture_20261108_165408_colmap_gs7k_20261108_171334"
CAPTURE="$HOME/indoor_uav_ws/datasets/3dgs/capture_20261108_165408"
OUT="$MODEL/mesh_$(date +%Y%m%d_%H%M%S)"
nice -n 10 python ~/indoor_uav_ws/src/uav_3dgs/scripts/reconstruct_mesh.py \
  --input "$MODEL/input.ply" --capture "$CAPTURE" --output "$OUT" --depth 10
```

2026-11-08结果：mesh_20261108_173102/。8万点均匹配到观测相机，清理后77784点。BPA 61695顶点/101859三角面；Poisson裁剪版172159顶点/327966三角面。两种结果均有PLY与GLB，已重新读取验证面数与颜色属性，保存两视角对比PNG和mesh_report.json；原input.ply哈希不变。

GLB使用Blender的glTF2.0导入或其他支持GLB的本地查看器，PLY可用MeshLab；SuperSplat的高斯加载入口不能代替普通Mesh查看器。

这些网格是RGB顶点颜色，尚未做相机照片UV纹理烘焙，不是从高斯表面提取的网格。未观测区域有孔洞，Poisson即使裁剪也可能有局部插补。相对输入点云的距离只表示拟合程度，不代表绝对精度；不能从这份网格直接认定飞行空间可通行。

参考：[Open3D表面重建](https://www.open3d.org/docs/release/tutorial/geometry/surface_reconstruction.html)。


## 10. 直接从FAST-LIVO2原生RGB PCD生成彩色Mesh

使用scripts/rgb_pcd_to_mesh.py，不读取PGO/HBA位姿、patches或另一会话的3DGS采集数据。点云自身估算法线和切平面一致性朝向。颜色来自源PCD的RGB，导出顶点颜色GLB/PLY，不是照片UV纹理。

本机脚本和独立mesh环境已准备好；只做了合成彩色点云测试，以下完整RGB地图重建交由用户执行：

```bash
source ~/indoor_uav_ws/.venvs/mesh/bin/activate
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
MAP_DIR="$HOME/indoor_uav_ws/maps/livo_nognss_20261108_155749"
OUT_DIR="$MAP_DIR/rgb_mesh_$(date +%Y%m%d_%H%M%S)"
nice -n 10 python ~/indoor_uav_ws/src/uav_3dgs/scripts/rgb_pcd_to_mesh.py \
  --input "$MAP_DIR/fastlivo_rgb_raw.pcd" \
  --output "$OUT_DIR" \
  --method poisson \
  --voxel 0.12 \
  --max-points 500000 \
  --depth 10 \
  --max-faces 500000
printf '彩色网格结果：%s\n' "$OUT_DIR"
```

不提前mkdir OUT_DIR。命令内已包含降采样：12cm起步，超过50万点时自动增大体素，再去噪/法线估计/生成网格。输出mesh_rgb_poisson.glb、mesh_rgb_poisson.ply、cloud_rgb_clean_oriented.ply、preview_overview.png、preview_top.png、mesh_report.json。

Blender用glTF2.0导入GLB后切换材质预览显示颜色。PGO的map.pcd只有XYZI时本入口会拒绝，避免把激光强度当RGB。若内存紧张，将max-points降到300000；细节会相应降低。源PCD与之前结果不覆盖。

法线仅靠点云一致性，没有相机观测方向约束，薄壁/相邻平面可能存在朝向不确定性；Poisson的补面不代表缺失区域真实存在表面。
