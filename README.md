# RKO-LIO on the Leg-KILO `park` Sequence (ROS 2 Humble / WSL2)

Configuration, scripts and results for running **RKO-LIO** (`ros-humble-rko-lio` `0.4.2-1jammy.20261110.130612`) on the **Leg-KILO `park`** sequence (Unitree Go1 quadruped, Velodyne VLP-16 LiDAR and IMU).

## System and Software
- **Host OS:** Windows 10 Pro (`10.0.19045`, 64-bit)
- **WSL:** WSL 2 (`3.0.5.0`, WSLg `1.0.79`), Ubuntu 22.04.5 LTS
- **Hardware:** Intel Core i7-8665U (4 cores / 8 threads), Intel UHD Graphics 620, 15.82 GB RAM
- **ROS 2:** Humble (`ros-humble-desktop` `0.10.0-1jammy.20260916.003705`, `ros-humble-rviz2` `11.2.29-1jammy.20260916.003100`)
- **RKO-LIO:** `ros-humble-rko-lio` `0.4.2-1jammy.20261110.130612` ([source](https://github.com/PRBonn/rko_lio))
- **Python (`~/odom-venv`):** `rosbags` `0.11.11`, `evo` `1.38.0`

## Dataset
- **Source:** [ouguangjun/legkilo-dataset](https://github.com/ouguangjun/legkilo-dataset) ([Google Drive](https://drive.google.com/drive/folders/1Egpj7FngTTPCeQDEzlbiK3iesPPZtqiM))
- **Sequence:** `park.bag` (2.43 GB, ROS 1 bag, about 403.7 s)
- **Topics used:**
  - `/points_raw` (`sensor_msgs/PointCloud2`, 3,973 scans, about 9.8 Hz, frame `velodyne`)
  - `/imu_raw` (`sensor_msgs/Imu`, 200,879 messages, about 497.5 Hz, frame `imu_link`)
- **Ground truth:** `gt/parking_tum.txt` (3,965 poses) and `gt/parking_original.csv`, both from the Google Drive folder above.

Bag files and virtual environments are not included in this repository.

## Setup
Requires Ubuntu 22.04 with ROS 2 Humble Desktop already installed.

```bash
# 1. Install RKO-LIO and Python venv support
sudo apt update && sudo apt install ros-humble-rko-lio python3.10-venv

# 2. Create the Python environment with rosbags and evo
python3 -m venv ~/odom-venv
~/odom-venv/bin/pip install rosbags==0.11.11 evo==1.38.0
```

## Commands to Reproduce
```bash
git clone https://github.com/Eyerusalem-Gebrat/odometry.git
cd odometry

# 1. Download park.bag from the Google Drive folder above, then convert it
#    (replace the first path with where you saved it)
bash scripts/convert_bag.sh /path/to/park.bag ~/odom_work/park_ros2

# 2. Main run (voxel_size=1.0) with RViz2
bash scripts/run.sh

# 3. Voxel size experiment (0.5, 1.0, 2.0, without RViz)
bash scripts/run_voxel_experiment.sh

# 4. ATE, RPE and plots
bash scripts/evaluate.sh
```
`run.sh` and `evaluate.sh` write new timestamped folders in `results/`, so earlier runs are not overwritten. `evaluate.sh` uses the latest run for each voxel size.

## Configuration (`config/park_rko_lio.yaml`)
Parameters changed from their defaults:

| Parameter | Value | Reason |
|---|---|---|
| `imu_topic` | `/imu_raw` | Topic in the bag |
| `lidar_topic` | `/points_raw` | Topic in the bag |
| `imu_frame` | `imu_link` | Frame ID in the bag |
| `lidar_frame` | `velodyne` | Frame ID in the bag |
| `base_frame` | `velodyne` | The bag has no TF |
| `extrinsic_imu2base_quat_xyzw_xyz` | `[0,0,0,1, 0.05,0.0,-0.12]` | From RKO-LIO's `leg_kilo.yaml` |
| `extrinsic_lidar2base_quat_xyzw_xyz` | `[0,0,0,1, 0,0,0]` | Base frame is the LiDAR frame |
| `double_downsample` | `false` | As in `leg_kilo.yaml` |
| `initialization_phase` | `true` | As in `leg_kilo.yaml` |
| `lidar_timestamps.force_relative` | `true` | Point times are relative |
| `publish_local_map` | `true` | RViz display |
| `publish_deskewed_scan` | `true` | RViz display |

**Extrinsic note:** sources disagree on the IMU/LiDAR translation: `[0.05, 0.0, -0.09]` in the dataset's `go1.yaml`, `[0.0, 0.0, 0.20]` in Leg-KILO's `legkilo_go1_velodyne.yaml`, and `[0.05, 0.0, -0.12]` in RKO-LIO's `leg_kilo.yaml`, which is used here.

## Results
From `results/eval_20261228_090150/summary_table.md`:

| voxel_size (m) | ATE RMSE (m) | ATE Mean (m) | ATE Max (m) | RPE 10 m RMSE (m) | RPE 10 m (%) | KITTI RPE 1-100 m (%) | Runtime (s) |
|---|---|---|---|---|---|---|---|
| 0.5 | 0.1848 | 0.1727 | 0.4093 | 0.1437 | 1.44 | 2.57 | 193.17 |
| 1.0 | 0.1794 | 0.1608 | 0.4631 | 0.1478 | 1.48 | 2.96 | 55.44 |
| 2.0 | 0.2847 | 0.2366 | 0.8228 | 0.2105 | 2.10 | 3.74 | 38.35 |

ATE uses SE(3) alignment without scale correction (3,965 matched poses in evo). KITTI RPE here is the average of the per-length means for 1, 2, 5, 10, 20, 50 and 100 m, which may differ from the paper's method.

Paper reference for Parking (arXiv:2509.06593v2):
- Table III (`double_downsample: true`): ATE 0.23 m, RPE 1.80 %
- Table VII (`double_downsample: false`): ATE 0.19 m, RPE 2.32 %

## Repository Contents
- `config/`: RKO-LIO and RViz configuration
- `scripts/`: conversion, run, experiment and evaluation scripts
- `gt/`: ground truth
- `results/`: trajectories, runtimes and evaluation output