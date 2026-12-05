# 3DGS / Gaussian Splatting / SLAM 源码与数据集

本仓库集中归档 **3DGS（3D Gaussian Splatting）、动态 3DGS-SLAM、激光/视觉 SLAM** 的源码、合成数据与实测 rosbag。

采集来源：本机 `DESKTOP-VTL78JC`（Legion）+ DGX `spark-a8d2`（100.97.27.19），经 Tailscale 网络传输。
采集日期：2026-12-05。

## 目录结构

| 目录 | 内容 | 体量 |
|---|---|---|
| `01_3dgs_code/` | Dy3DGS-SLAM 验证代码、3DGS 官方实现（含编译好的 aarch64 diff-gaussian-rasterization）、agent_3dgs 语义记忆原型 | 220 MB |
| `02_synthetic_data/` | 本机 Thesis 全量支撑材料中的 3DGS 实验复刻数据（scene_dyn / data_dyn / 高斯 PLY 输出） | 8.5 MB |
| `03_slam_workspace/` | slam_nav_ws（ROS2 Jazzy 建图导航）、slam_nav_pkg、slam_out（建图结果） | 1.1 GB |
| `04_rosbag_datasets/` | 机器人传感器 rosbag（2026-07-23/24，36 个 bag，约 5 GB）——激光/视觉里程计原始数据 | 5.0 GB |
| `05_g3d_slam_runs/` | Gaussian-3D-SLAM 实测运行产物（frames / metrics.csv / spec.json） | 2.3 GB |

## 明细

### 01_3dgs_code
- `dy3dgs_thesis_verify_20261117/`：Dy3DGS-SLAM 论文验证代码，含 `train_3dgs.py`、`scene_dyn.py`、`run_large_dgx.py`、`render_compare.py`、`run_multiseed.py`，以及合成数据 `data_dyn_large/`（rgb/depth/dynmask/gt_clean 的 .npy）。
- `gaussian-splatting/`：3DGS 官方实现（INRIA），含 submodules（diff-gaussian-rasterization / simple-knn）。
- `agent_3dgs/`：VLM 辅助 3DGS 语义建图原型（spatial_memory.py / rsi_gate.py / agent_planner.py / run_pipeline.py / dgx_bridge.py）。

### 04_rosbag_datasets
`bags/2026-07-24/robot_sensors_*.bag`：37 个 ROS bag（约 160-185 MB each），来自真实机器人传感器采集，用于 SLAM 建图/里程计实验。

### 05_g3d_slam_runs
`g3d_slam/frames/`（约 120K 条目）、`metrics.csv`、`spec.json`、`meta.json` 及运行日志。

## Git LFS

大于 100 MB 的二进制文件（.bag / .pth / .ply / .npy / 大图）通过 Git LFS 管理。克隆后需先执行：

```bash
git lfs install
git lfs pull
```

## 使用说明

- 3DGS 训练：进入 `01_3dgs_code/gaussian-splatting/`，按原仓库 README 配置 conda 环境并编译 submodules。
- 合成数据复现：`01_3dgs_code/dy3dgs_thesis_verify_20261117/code/` 下 `python train_3dgs.py`。
- SLAM 工作空间：`03_slam_workspace/slam_nav_ws/` 是 ROS2 Jazzy 包，source `/opt/ros/jazzy/setup.bash` 后 colcon build。
- rosbag 回放：`ros2 bag play 04_rosbag_datasets/bags/2026-07-24/`。

> 注：`slam_nav_ws/install/` 下的 Linux 符号链接在 Windows 上无法创建，属正常现象；源码在 `src/` 中完整保留，在 Linux 上 colcon build 会自动重建 install 空间。
