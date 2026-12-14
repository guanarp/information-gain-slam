# Information Gain SLAM

Active SLAM with information-gain-driven autonomous exploration in ROS 2 Jazzy + Gazebo Harmonic.  
Probabilistic Robotics, Columbia University, Fall 2026 — [`doc/proposal.pdf`](doc/proposal.pdf).

## Overview

Autonomous exploration goal-selection strategies for 2D active SLAM on a simulated TurtleBot3 Waffle Pi (`turtlebot3_house`). Using a reproducible Dockerized ROS 2 Jazzy + Gazebo Harmonic stack (`slam_toolbox` for online SLAM and Nav2 for path planning and control), a shared asynchronous exploration executive runs four goal-selection policies—ranging from local random walk to raycasting-based information gain—under identical localization and navigation constraints while logging trajectories, observed map area, and exploration decisions against simulation ground truth.

- **Final Report**: [`doc/prob_rob_lab_report.pdf`](doc/prob_rob_lab_report.pdf)

## Demonstration

![Information gain exploration (seed 42, 5× speed)](doc/info_gain_demo.gif)

Four RViz replay videos (one per policy from the formal seed-42 benchmark recordings at 2× speed) are available on the [`demo-v1` release](https://github.com/guanarp/information-gain-slam/releases/tag/demo-v1) and in the [Google Drive videos folder](https://drive.google.com/drive/folders/1zJGZ4aOR1K7MzF9QfswPqLVzAXJz4g70).

## Benchmark Results

Nine-trial pooled means per policy across three independent batches (seeds `42, 43, 44`, `36` trials total in `turtlebot3_house`, `300 s` simulation budget per trial, `0.05 m/cell` map resolution):

| Policy | Final Observed Area (m²) | Exploration Efficiency (m²/m) | Policy Latency (ms) | Initial-Aligned ATE RMSE (m) |
|---|---:|---:|---:|---:|
| `random_walk` | 18.17 | 0.292 | 8.05 | 0.0273 |
| `random_frontier` | 33.42 | 1.331 | 6.13 | 0.3280 |
| `nearest_frontier` | 56.83 | 1.656 | 6.75 | 0.2339 |
| `info_gain` | 69.89 | 2.153 | 240.89 | 0.1633 |

- **Exploration efficiency** is net observed area divided by cumulative ground-truth travel distance.
- **Policy latency** measures `candidate_generator` + `select_goal` execution time only, excluding Nav2 planning and navigation.

![Observed area over time across policies](doc/F01_area_time.png)

![Final occupancy grids across policies for seed 42](doc/F10_seed42.png)

## Exploration Policies

Four policies are implemented under `src/ig_slam_exploration/ig_slam_exploration/policies/` (see [`src/ig_slam_exploration/README.md`](src/ig_slam_exploration/README.md) and [`policies/README.md`](src/ig_slam_exploration/ig_slam_exploration/policies/README.md) for details):

- `random_walk`: Uniformly samples non-blacklisted known free cells within `0.75–1.50 m` and `>= 0.25 m` known-obstacle clearance; Nav2 checks reachability afterward.
- `random_frontier`: Uniformly samples among Nav2-reachable frontier representatives.
- `nearest_frontier`: Selects the Nav2-reachable frontier representative with minimum planned path length.
- `info_gain`: Maximizes unique unknown area along `360` rays up to `3.5 m` divided by `path_length + 0.1 m`.

### Implementing a New Exploration Policy

Policies use the function interface in [`policy_interface.py`](src/ig_slam_exploration/ig_slam_exploration/policy_interface.py):

1. Implement `def my_policy(ctx: ExplorationContext) -> Optional[Candidate]:` in a module under `src/ig_slam_exploration/ig_slam_exploration/policies/`.
2. Register it in `POLICIES` inside [`policy_interface.py`](src/ig_slam_exploration/ig_slam_exploration/policy_interface.py).

## Quickstart

```bash
# 1. Build image & workspace
docker compose build
docker compose run --rm dev colcon build --symlink-install

# 2. Run autonomous exploration demo with Gazebo GUI + RViz2 (default: info_gain)
./scripts/run_demo.sh

# Example with custom policy, world, duration, seed, or headless mode
./scripts/run_demo.sh nearest_frontier --world house --duration 60 --seed 101
./scripts/run_demo.sh info_gain --headless --duration 60
```

`run_demo.sh` accepts `[POLICY]` (`random_walk`, `random_frontier`, `nearest_frontier`, `info_gain`) and `--world house|world`, `--duration SEC`, `--seed N`, or `--headless`. Common `base.launch.py` arguments (for manual launches): `experiment_config`, `world:=house|world`, `headless:=true|false`, `use_rviz:=true|false`, `enable_slam:=true|false`, `enable_nav2:=true|false`, `x_pose`, `y_pose`, `yaw`.

### Configuring an Experiment

Shared experimental parameters live in [`src/ig_slam_bringup/config/experiment.yaml`](src/ig_slam_bringup/config/experiment.yaml) (`world`, `initial_pose`, `policy`, `policy_seed`, `experiment_duration_sec`, `goal_timeout_sec`, `blacklist_radius_m`, `blacklist_expiration_sec`).

- Native `slam_toolbox` and Nav2 parameters stay in their existing YAML files; all policies use identical localization and motion constraints.
- `policy_seed` seeds the exploration policy's RNG using numpy's random. Gazebo physics, LiDAR noise, `slam_toolbox`, and Nav2 execution are not deterministic across trials.

### Launching Exploration & Data Collection Manually

```bash
# Terminal 1: base simulation + SLAM + Nav2
docker compose run --rm dev ros2 launch ig_slam_bringup base.launch.py headless:=true use_rviz:=false

# Terminal 2: evaluation logger (writes to runs/<world>_<policy>_seed<seed>_trial<NN>/)
docker compose run --rm dev ros2 launch ig_slam_eval eval.launch.py

# Terminal 3: exploration executive (uses policy from experiment.yaml, or override policy:=...)
docker compose run --rm dev ros2 launch ig_slam_exploration explore.launch.py
```

For full four-terminal recording (`ros2 bag record`) and manual shutdown steps, see [`doc/manual_experiment.md`](doc/manual_experiment.md).

Each trial creates a new non-overwriting directory under `runs/`:
- `config.yaml`: Exact experimental configuration recorded for the trial (automatically updated with `/exploration/run_config` overrides from `explorer_node`).
- `estimated_trajectory.csv`: `/slam/pose` samples (`stamp_sec,x,y,z,qx,qy,qz,qw`) with TF timestamps.
- `ground_truth.csv`: `/ground_truth/pose` samples (`stamp_sec,x,y,z,qx,qy,qz,qw`) in Gazebo `world` frame, logged independently at its native rate.
- `metrics.csv`: Periodic (`1 Hz`) observed map area (`m^2`, `known_cells`) and cumulative ground-truth distance (`m`).
- `decisions.csv`: Timestamped `exploration_started`, `goal_selected` (with `latency_ms`), `nav_outcome`, and `terminated` (`termination_reason`) events.

## Benchmark Dataset, Offline Analysis & RViz Replay

The 12 formal house trials (three seeds `42, 43, 44` per policy) were recorded at [`benchmark-v1`](https://github.com/guanarp/information-gain-slam/tree/benchmark-v1) (`5317be0`) and are listed in [`analysis/benchmark_manifest.yaml`](analysis/benchmark_manifest.yaml).

- **Download**: [`benchmark_raw_data.zip`](https://github.com/guanarp/information-gain-slam/releases/download/benchmark-v1/benchmark_raw_data.zip) from the [benchmark-v1 GitHub Release](https://github.com/guanarp/information-gain-slam/releases/tag/benchmark-v1) (or the [Google Drive backup mirror](https://drive.google.com/file/d/1-fmtWoPDqD0vRLX30ZkiLYv1qqLBNeKE/view?usp=sharing)) into the repository root without existing `runs/` data.

See [`analysis/README.md`](analysis/README.md) for the offline analysis pipeline, output files, and analysis test commands.

### Replaying a Recorded Run in RViz

After extracting a recorded run, replay its `/clock` and recorded topics in RViz using two terminals at the repository root (stop any live simulation first):

```bash
# Terminal 1: start RViz and wait for it to load
xhost +SI:localuser:"$(id -un)"
./scripts/replay_bag.sh runs/house_random_frontier_seed42_trial05 --rviz

# Terminal 2: play the recorded bag (use --rate 0.5 for half speed)
./scripts/replay_bag.sh runs/house_random_frontier_seed42_trial05 --rate 1
```

Stop playback and RViz with `Ctrl+C`, then revoke X11 access with `xhost -SI:localuser:"$(id -un)"`.

## System Architecture

A reproducible Dockerized base stack (`ig_slam_bringup`) for **TurtleBot3 Waffle Pi** (`TURTLEBOT3_MODEL=waffle_pi`):

- **Simulation (`sim.launch.py`)**: Gazebo Harmonic with `turtlebot3_house` (default) and `turtlebot3_world`, bridging `/clock`, `/scan`, `/odom`, `/tf`, `/imu`, `/cmd_vel`, `/joint_states`, `/camera/*`, and `/gazebo/dynamic_poses`.
- **SLAM (`slam.launch.py`)**: `slam_toolbox` (online async) building the 2D occupancy grid `/map` (0.05 m/cell) and publishing `map -> odom`.
- **Navigation (`navigation.launch.py`)**: Nav2 tuned for Waffle Pi (`robot_radius: 0.22 m`) and live SLAM (`allow_unknown: true`, `track_unknown_space: true`).
- **Ground Truth (`ground_truth_pose_node`)**: Republishes Gazebo ground-truth pose (`/ground_truth/pose`, `/ground_truth/odom`), map-aligned path (`/ground_truth/path`), and cumulative travel distance (`/ground_truth/distance_traveled`) using `tf_transformations`.
- **SLAM Trajectory (`slam_pose_node`)**: Samples `map -> base_footprint` TF at 10 Hz and publishes `/slam/pose` and `/slam/path`.
- **Shared Experiment Config (`experiment.yaml`)**: Centralizes world, init pose, policy name, policy seed, duration, goal timeout, and blacklist settings in `src/ig_slam_bringup/config/experiment.yaml`.
- **Exploration Interface (`ig_slam_exploration`)**: Timer-driven async Nav2 orchestrator (`explorer_node`) handling `/map`, TF, `ComputePathToPose` validation, `NavigateToPose`, timeouts, cancellation, blacklisting, and a function-based policy communication.
  - Interface Loop: `Receive map and robot pose → Pass them to the implemented (and selected) exploration policy → Receive policy answer → Validate candidate reachability → If valid send it to Nav2 → Monitor → Repeat.`
- **Evaluation Logger (`ig_slam_eval`)**: Records independent timestamped SLAM/ground-truth trajectories, observed map area, travel distance, and exploration decisions under `runs/`.
- **Environment & Networking**: Shared defaults live in `docker/turtlebot3.env`, with localhost-only CycloneDDS (`docker/cyclonedds.xml`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) and `GZ_IP=127.0.0.1` so no DDS/Gazebo traffic leaves the machine.
- **Verification**: `./scripts/run_smoke_test.sh` runs an end-to-end headless check of sensors, TF, SLAM `/map` and `/slam/{pose,path}`, ground truth, and Nav2 `NavigateToPose`.

## TF Tree

```text
map
 └── odom                                  # slam_toolbox (online async)
      └── base_footprint                   # Gazebo DiffDrive via ros_gz_bridge (/tf)
           └── base_link                   # robot_state_publisher (waffle_pi URDF)
                ├── base_scan              # 360° LiDAR (0.12–3.5 m)
                ├── imu_link               # IMU
                ├── wheel_left_link        # dynamic (/joint_states)
                ├── wheel_right_link       # dynamic (/joint_states)
                ├── caster_back_left_link
                ├── caster_back_right_link
                └── camera_link
                     └── camera_rgb_frame
                          └── camera_rgb_optical_frame
```

> `world` is used as `frame_id` on `/ground_truth/pose` and `/ground_truth/odom` only and is intentionally **not** connected to the TF tree so SLAM and Nav2 remain decoupled from simulation ground truth. `/ground_truth/path` is expressed in `map` relative to the initial spawn pose.

## Key Interfaces (for Exploration & Evaluation)

- **Map**: `/map` (`nav_msgs/msg/OccupancyGrid`, `-1` unknown, `0` free, `100` occupied)
- **SLAM trajectory**: `/slam/pose` (`geometry_msgs/msg/PoseStamped`, 10 Hz TF timestamps), `/slam/path` (`nav_msgs/msg/Path`)
- **Sensors**: `/scan`, `/odom`, `/imu`, `/camera/image_raw`
- **Nav2 actions**: `/navigate_to_pose`, `/compute_path_to_pose`
- **Exploration eval outputs**: `/exploration/goal`, `/exploration/policy_latency_ms`, `/exploration/nav_outcome`, `/exploration/decision`, `/exploration/run_config`, `/exploration/termination_reason`
- **Ground truth for eval**: `/ground_truth/pose`, `/ground_truth/odom`, `/ground_truth/path`, `/ground_truth/distance_traveled`

## Nice-to-Have Backlog

1. Probabilistic raycasting that accounts for possible occlusion by unknown obstacles.
2. Discounted multistep exploration planning inspired by Reinforcement Learning methods.
3. Other policies

## Acknowledgments

AI coding assistance was used to help set up the base project infrastructure (Docker environment, Gazebo/ROS 2 bringup scaffolding, and configuration). The core active localization, frontier detection, and information-gain exploration policies are designed and implemented by the team. -- Winston Chou (`wc2975`)

---
I used AI coding assistance to help implement the shared exploration and evaluation infrastructure **orchestrators** after I defined the scope, architecture, and design requirements, while actively reviewing, modifying, cleaning up, and verifying the changes throughout.

The exploration policies will be designed and implemented by hand under `src/ig_slam_exploration/ig_slam_exploration/policies/` -- Jose Rios (`jcr2237`).

---
I used AI coding assistance to help implement the experimental evaluation scripts after defining the experimental methodology, evaluation metrics, and design requirements, while actively reviewing the changes throughout development.

The random walk and random frontier exploration policies, benchmark execution, comparative performance analysis, and interpretation of the localization and mapping results were done manually, along with preparation of the final report and demonstration materials.
-- Matthew Sutanto (`mas2539`)
