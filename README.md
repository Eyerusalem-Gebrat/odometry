# RKO-LIO on Leg-KILO `park` Sequence (ROS 2 Humble / WSL2)

Reproducible setup, configuration, run scripts, and evaluation results for running **RKO-LIO** (`ros-humble-rko-lio` `0.4.2-1jammy.20261110.130612`) on the **Leg-KILO `park`** sequence (Unitree Go1 quadruped, Velodyne VLP-16 LiDAR + onboard IMU).

## System & Software
- **Host OS:** Microsoft Windows 10 Pro (`10.0.19045`, Build `19045`, 64-bit)
- **WSL:** WSL 2 (`3.0.5.0`, WSLg `1.0.79`), `Ubuntu-22.04` (`Ubuntu 22.04.5 LTS`)
- **Hardware:** Intel Core i7-8665U (4 cores / 8 threads), Intel UHD Graphics 620, 15.82 GB RAM
- **ROS 2:** Humble Hawksbill (`ros-humble-desktop` `0.10.0-1jammy.20260916.003705`, `ros-humble-rviz2` `11.2.29-1jammy.20260916.003100`)
- **RKO-LIO:** `ros-humble-rko-lio` `0.4.2-1jammy.20261110.130612`
- **Python venv (`~/odom-venv`):** `rosbags` `0.11.11`, `evo` `1.38.0`

## Dataset
- **Source:** [ouguangjun/legkilo-dataset](https://github.com/ouguangjun/legkilo-dataset) (Google Drive link in README: https://drive.google.com/drive/folders/1Egpj7FngTTPCeQDEzlbiK3iesPPZtqiM?usp=drive_link)
- **Sequence:** `park` (`park.bag`, 2.43 GB, ROS 1 `#ROSBAG V2.0`, ~403.74 s)
- **Topics used:**
  - `/points_raw` (`sensor_msgs/PointCloud2`, 3,973 scans, ~9.8 Hz, `frame_id='velodyne'`, per-point relative `time` field `-0.099499` to `0.001297` s)
  - `/imu_raw` (`sensor_msgs/Imu`, 200,879 msgs, ~497.5 Hz, `frame_id='imu_link'`)
- **Ground truth:** `gt/parking_tum.txt` (3,965 poses, timestamps `1684325233.550` to `1684325633.360` s, directly overlapping sensor `header.stamp`) and `gt/parking_original.csv` (original CSV with `time` starting at `5233.55` and `roll,pitch,yaw`). Both ground truth files come from the [ouguangjun/legkilo-dataset](https://github.com/ouguangjun/legkilo-dataset) Google Drive folder linked above.

> **Note:** Bag files (`*.bag`, `*.db3`, `park_ros2/`) and virtual environments (`odom-venv/`) are excluded by `.gitignore`.

## Setup
```bash
# 1. Install ROS 2 packages (if not already installed)
sudo apt update && sudo apt install ros-humble-rko-lio python3.10-venv

# 2. Create Python venv and install rosbags + evo
python3 -m venv ~/odom-venv
~/odom-venv/bin/pip install --default-timeout=120 --retries 10 rosbags evo
```

## Exact Commands to Reproduce
```bash
cd /home/salem/odometry

# 1. Convert park.bag (only /points_raw and /imu_raw) to ROS 2 Humble format
bash scripts/convert_bag.sh /mnt/c/Users/Administrator/Downloads/park.bag ~/odom_work/park_ros2

# 2. Main run (voxel_size=1.0) with RViz2 staying open at the end
bash scripts/run.sh

# 3. Voxel-size experiment (0.5, 1.0, 2.0, headless)
bash scripts/run_voxel_experiment.sh

# 4. Evaluate ATE (SE(3), no scale), RPE (10 m & KITTI 1-100 m), and generate plots
bash scripts/evaluate.sh
```
Both `run.sh` and `evaluate.sh` create new timestamped subfolders inside `results/` so earlier runs are never overwritten.

## Configuration (`config/park_rko_lio.yaml`)
Parameters changed from defaults:
- `imu_topic: /imu_raw`, `lidar_topic: /points_raw` — topic names in `park.bag`
- `imu_frame: imu_link`, `lidar_frame: velodyne` — `header.frame_id` values in `park.bag`
- `base_frame: velodyne` — no `/tf` or `/tf_static` in `park.bag`; matches shipped `rko_lio/config/leg_kilo.yaml`
- `extrinsic_imu2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, 0.05, 0.0, -0.12]` — from `/opt/ros/humble/share/rko_lio/config/leg_kilo.yaml`
- `extrinsic_lidar2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]` — identity (`base_frame = velodyne`)
- `double_downsample: false` — matches `rko_lio/config/leg_kilo.yaml` for sparse Velodyne VLP-16
- `initialization_phase: true` — matches RKO-LIO paper Sec. IV-A and `leg_kilo.yaml`
- `lidar_timestamps.force_relative: true` — verified per-point `time` offsets in seconds
- `publish_local_map: true`, `publish_deskewed_scan: true` — for RViz visualization

*Extrinsic note:* `legkilo-dataset/kalman_go1/config/go1.yaml` lists `extrinsicTrans: [0.05, 0.0, -0.09]`, `Leg-KILO/legkilo/config/legkilo_go1_velodyne.yaml` lists `extrinsic_T: [0.0, 0.0, 0.20]`, and `ros-humble-rko-lio`'s `leg_kilo.yaml` lists `[0.05, 0.0, -0.12]` (all identity rotation).

## Results Summary (`results/eval_20261228_090150/summary_table.md`)

| voxel_size (m) | Matched Poses | ATE RMSE (m) | ATE Mean (m) | ATE Max (m) | RPE 10 m RMSE (m) | RPE 10 m (%) | KITTI RPE 1-100 m (%) | Runtime (s) |
|---|---|---|---|---|---|---|---|---|
| 0.5 | 3966 | 0.1848 | 0.1727 | 0.4093 | 0.1437 | 1.44% | 2.57% | 193.17 |
| 1.0 | 3966 | 0.1794 | 0.1608 | 0.4631 | 0.1478 | 1.48% | 2.96% | 55.44 |
| 2.0 | 3966 | 0.2847 | 0.2366 | 0.8228 | 0.2105 | 2.10% | 3.74% | 38.35 |

RKO-LIO paper reference (`arXiv:2509.06593v2`):
- **Table III (`double_downsample: true`):** ATE `0.23 m`, RPE `1.80 %`
- **Table VII (`no-DD`, `double_downsample: false`):** ATE `0.19 m`, RPE `2.32 %`
- **RPE definition:** KITTI average translational error (%) across segment lengths `[1, 2, 5, 10, 20, 50, 100] m`.

## Repository Contents
- `config/` — `park_rko_lio.yaml`, `park.rviz`
- `scripts/` — `convert_bag.sh`, `run.sh`, `run_voxel_experiment.sh`, `evaluate.sh`
- `gt/` — `parking_tum.txt`, `parking_original.csv`
- `results/` — timestamped trajectory runs (`park_voxel_*`) and evaluation outputs (`eval_*`)

