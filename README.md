# Information Gain SLAM

Active SLAM with information-gain-driven autonomous exploration in ROS 2 Jazzy + Gazebo Harmonic.  
Probabilistic Robotics, Columbia University, Fall 2026 — [`doc/proposal.pdf`](doc/proposal.pdf).

## What We Have Right Now

A reproducible Dockerized base stack (`ig_slam_bringup`) for **TurtleBot3 Waffle Pi** (`TURTLEBOT3_MODEL=waffle_pi`):

- **Simulation (`sim.launch.py`)**: Gazebo Harmonic with `turtlebot3_house` (default) and `turtlebot3_world`, bridging `/clock`, `/scan`, `/odom`, `/tf`, `/imu`, `/cmd_vel`, `/joint_states`, `/camera/*`, and `/gazebo/dynamic_poses`.
- **SLAM (`slam.launch.py`)**: `slam_toolbox` (online async) building the 2D occupancy grid `/map` (0.05 m/cell) and publishing `map -> odom`.
- **Navigation (`navigation.launch.py`)**: Nav2 tuned for Waffle Pi (`robot_radius: 0.22 m`) and live SLAM (`allow_unknown: true`, `track_unknown_space: true`).
- **Ground Truth (`ground_truth_pose_node`)**: Republishes Gazebo ground-truth pose (`/ground_truth/pose`, `/ground_truth/odom`), map-aligned path (`/ground_truth/path`), and cumulative travel distance (`/ground_truth/distance_traveled`) using `tf_transformations`.
- **SLAM Trajectory (`slam_pose_node`)**: Samples `map -> base_footprint` TF at 10 Hz and publishes `/slam/pose` and `/slam/path`.
- **Shared Experiment Config (`experiment.yaml`)**: Centralizes world, init pose, policy name, policy seed, duration, goal timeout, and blacklist settings in `src/ig_slam_bringup/config/experiment.yaml`.
- **Exploration Interface (`ig_slam_exploration`)**: Timer-driven async Nav2 orchestrator (`explorer_node`) handling `/map`, TF, `ComputePathToPose` validation, `NavigateToPose`, timeouts, cancellation, blacklisting, and a function-based policy communication.
  - Interface Loop: `Receive map and robot pose → Pass them to the implemented (and selected) exploration policy → Receive policy answer → Validate candidate reachability → If valid send it to Nav2 → Monitor → Repeat.`
  - The idea of it is to make new policies integration as easy as possible.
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

## Quickstart

```bash
# 1. Build image & workspace
docker compose build
docker compose run --rm dev colcon build --symlink-install

# 2. Run headless smoke test (house or world)
./scripts/run_smoke_test.sh house

# 3. Launch full stack with Gazebo GUI + RViz2
xhost +local:docker
docker compose run --rm dev ros2 launch ig_slam_bringup base.launch.py
```

Common `base.launch.py` arguments: `experiment_config`, `world:=house|world`, `headless:=true|false`, `use_rviz:=true|false`, `enable_slam:=true|false`, `enable_nav2:=true|false`, `x_pose`, `y_pose`, `yaw`.

## Configuring an Experiment -- Parameters handling

Shared experimental parameters live in [`src/ig_slam_bringup/config/experiment.yaml`](src/ig_slam_bringup/config/experiment.yaml) (`world`, `initial_pose`, `policy`, `policy_seed`, `experiment_duration_sec`, `goal_timeout_sec`, `blacklist_radius_m`, `blacklist_expiration_sec`).

- Native `slam_toolbox` and Nav2 parameters stay in their existing YAML files; all policies use identical localization and motion constraints.
- `policy_seed` seeds the exploration policy's RNG using numpy's random. Gazebo physics, LiDAR noise, `slam_toolbox`, and Nav2 execution are not deterministic across trials.

## Launching Exploration & Data Collection

```bash
# Terminal 1: base simulation + SLAM + Nav2
docker compose run --rm dev ros2 launch ig_slam_bringup base.launch.py headless:=true use_rviz:=false

# Terminal 2: evaluation logger (writes to runs/<world>_<policy>_seed<seed>_trial<NN>/)
docker compose run --rm dev ros2 launch ig_slam_eval eval.launch.py

# Terminal 3: exploration executive (uses policy from experiment.yaml, or override policy:=...)
docker compose run --rm dev ros2 launch ig_slam_exploration explore.launch.py
```

Each trial creates a new non-overwriting directory under `runs/`:
- `config.yaml`: Exact experimental configuration recorded for the trial (automatically updated with `/exploration/run_config` overrides from `explorer_node`).
- `estimated_trajectory.csv`: `/slam/pose` samples (`stamp_sec,x,y,z,qx,qy,qz,qw`) with TF timestamps.
- `ground_truth.csv`: `/ground_truth/pose` samples (`stamp_sec,x,y,z,qx,qy,qz,qw`) in Gazebo `world` frame, logged independently at its native rate.
- `metrics.csv`: Periodic (`1 Hz`) observed map area (`m^2`, `known_cells`) and cumulative ground-truth distance (`m`).
- `decisions.csv`: Timestamped `exploration_started`, `goal_selected` (with `latency_ms`), `nav_outcome`, and `terminated` (`termination_reason`) events.

## Implementing a New Exploration Policy

Policies live under `src/ig_slam_exploration/ig_slam_exploration/policies/` and use the function interface in [`policy_interface.py`](src/ig_slam_exploration/ig_slam_exploration/policy_interface.py):

1. Implement `def my_policy(ctx: ExplorationContext) -> Optional[Candidate]:` in a module under `src/ig_slam_exploration/ig_slam_exploration/policies/`.
2. Register it in `POLICIES` inside [`policy_interface.py`](src/ig_slam_exploration/ig_slam_exploration/policy_interface.py):

## Remaining Work

- **Exploration**: Frontier detection (`candidate_generator`) and policies (e.g., `random_walk`, `random_frontier`, `nearest_frontier`, `info_gain`).
- **Evaluation contributor**: Batch experiment orchestration, SE(2)/SE(3) trajectory alignment between `estimated_trajectory.csv` and `ground_truth.csv`, metrics, comparison, and benchmark.

### Nice-to-Have Backlog

1. Probabilistic raycasting that accounts for possible occlusion by unknown obstacles.
2. Discounted multistep exploration planning inspired by Reinforcement Learning methods.
3. Other policies

## Acknowledgments

AI coding assistance was used to help set up the base project infrastructure (Docker environment, Gazebo/ROS 2 bringup scaffolding, and configuration). The core active localization, frontier detection, and information-gain exploration policies are designed and implemented by the team.

---
I used AI coding assistance to help implement the shared exploration and evaluation infrastructure **orchestrators** after I defined the scope, architecture, and design requirements, while actively reviewing, modifying, cleaning up, and verifying the changes throughout.

The exploration policies will be designed and implemented by hand under `src/ig_slam_exploration/ig_slam_exploration/policies/` -- Jose Rios (`jcr2237`).
