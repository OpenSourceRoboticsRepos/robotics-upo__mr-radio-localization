# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What this is

Code of "Radio-based Multi-Robot Odometry and Relative Localization" (ICRA 2026,
doi:10.1109/ICRA57385.2026.11696767, arXiv:2509.26558). A ground robot (UGV, "agv" in the code)
with four UWB anchors and a drone (UAV) with two UWB tags; both carry an ARS548 4D radar.
ROS 2 (Humble or Jazzy), C++17, Ceres.

## Architecture

- `uwb_localization/` (C++)
  - `uav_odometry_node`, `agv_odometry_node`: dead reckoning from the DJI and wheel/IMU topics.
  - `global_opt_node_eliko`: 4-DOF UAV-UGV transform from a sliding window of UWB ranges
    (RANSAC on the linear method of Martel et al. as prior, then Ceres). Publishes
    `/eliko_optimization_node/optimized_T`.
  - `pose_optimization_node` (`src/poseOptimization.cpp`): two-robot pose graph with odometry,
    radar GICP (small_gicp) and UWB encounter constraints. On SIGINT it writes
    `agv_pose_graph.csv` and `uav_pose_graph.csv` in the working directory.
  - `config/params_dataset.yaml` (real data, radar) and `config/params_sim.yaml` (SITL, no radar).
- `uwb_simulator/` (Python): basic odometry and range simulator, for debugging.
- `UWBPX4Sim`: git submodule, PX4/Gazebo SITL with the UWB plugin (empty in a plain clone).
- `utils/plot_data.py`: the authors' evaluation; reads a PlotJuggler-style `data.csv` and the two
  pose-graph CSV files. The odometry origins at the top of the file must match the experiment.
- Radar pre-processing is an external package: `4D-Radar-Odom`, branch `arco-drone-integration`.

## Build and run (native)

    colcon build          # needs small_gicp, eliko_ros, 4D-Radar-Odom, Sophus, Ceres, pcl_ros
    ros2 launch uwb_localization localization_dataset.launch.py

The launch file expects `bags/experiment1_gt_v2_0/experiment1_gt_v2_0.mcap`; the published archive
holds `experiment1_gt_v2/experiment1_gt_v2_0.db3`.

## Docker

- `docker/Dockerfile` (upstream): PX4, Gazebo and the workspace, without the radar package.
- `docker/Dockerfile.demo`: headless localization stack on `ros:jazzy-ros-base`, CPU only.
- `docker/demo/`: `fetch_dataset.sh`, `dataset_headless.launch.py`, `run_demo.sh`, `evaluate.py`.

    docker build -f docker/Dockerfile.demo -t mr-radio-localization:demo .
    bash docker/demo/fetch_dataset.sh <data>
    mkdir -p <out> && chmod 777 <out>
    docker run --rm --cpus=3 --shm-size=1g -v <data>:/data:ro -v <out>:/out mr-radio-localization:demo

The demo replays the real-world bag in real time and compares with Table II (Dataset) and Fig. 7;
it ends with `[demo] RESULT: PASS` or `FAIL` (FAIL for the published code: all radar keyframes share
one cloud, see `RADAR_HISTORY_FIX` in the Dockerfile header).
