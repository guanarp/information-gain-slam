# Exploration Policy Design & Integration Notes

> Historical planning notes from the proposal stage. The four policies and evaluation are complete. Use the [submission guide](../README.md) for current commands and the [policy reference](../src/ig_slam_exploration/ig_slam_exploration/policies/README.md) for implemented behavior.

## 1. Status at design time

**Completed (`ig_slam_bringup`, `ig_slam_exploration`, `ig_slam_eval`):**
- Dockerized ROS 2 Jazzy + Gazebo Harmonic environment (`docker/turtlebot3.env`, localhost-only CycloneDDS + `GZ_IP=127.0.0.1`).
- TurtleBot3 Waffle Pi simulation (`sim.launch.py`) on `turtlebot3_house` (`world:=house`) and `turtlebot3_world` (`world:=world`), parameterized by `config/experiment.yaml`.
- Online async `slam_toolbox` (`slam.launch.py`) publishing `/map` (0.05 m/cell) and `map -> odom` TF, plus `slam_pose_node` (`base.launch.py`) publishing 10 Hz TF-timestamped `/slam/pose` and `/slam/path`.
- Trimmed Nav2 stack (`navigation.launch.py`) tuned for Waffle Pi (`robot_radius: 0.22 m`, `allow_unknown: true`, `track_unknown_space: true`).
- Ground-truth evaluation publisher (`ground_truth_pose_node`) providing `/ground_truth/pose`, `/ground_truth/odom`, `/ground_truth/path`, and `/ground_truth/distance_traveled`.
- Shared exploration orchestrator (`ig_slam_exploration` / `explorer_node`).
- Experiment data logger (`ig_slam_eval` / `eval_logger_node`).
- End-to-end headless smoke test (`./scripts/run_smoke_test.sh`).

## 2. Original work plan

1. **Frontier Detection**
   - Implement `candidate_generator(ctx)` using `ctx.map_msg`: detect free cells and unknown cells, cluster connected frontier cells, filter out small/noisy clusters, and compute safe candidate(s) viewpoints considering Waffle Pi's `0.22 m` radius.
2. **Exploration Policies**
   - **Random Walk:** sample collision-free goals directly from `/map` without frontier detection.
   - **Random Frontier:** pick uniformly at random among reachable frontier candidates.
   - **Nearest Frontier:** select the reachable frontier with minimum travel cost $d(f)$.
   - **Information Gain:** estimate expected newly observable unknown area $\widehat{IG}(f)$ from each candidate via 2D raycasting (up to Waffle Pi's `3.5 m` LiDAR range, terminating at occupied cells `100`), and rank candidates via:

     $$U(f) = \frac{\widehat{IG}(f)}{d(f) + \varepsilon}$$

3. **Probabilistic Localization & Mapping Hook (as Scoped by the Team)**
   - Either build on `slam_toolbox` (`/map`, `map -> odom`, `/pose` with covariance) or plug in a custom probabilistic localization/occupancy-grid node by launching `base.launch.py enable_slam:=false` and publishing the same `/map` + `map -> odom` interface.
4. **Evaluation & Benchmarking**
   - Run matched trials of policies on `world:=house` and `world:=world` and implement offline analysis for:
     - **Map coverage:** `observed_area_m2` from `metrics.csv` vs. time and vs. `distance_traveled_m`.
     - **Travel distance:** `distance_traveled_m` (`/ground_truth/distance_traveled`).
     - **Localization accuracy using ATE / RPE:** timestamp-associated `estimated_trajectory.csv` vs. `ground_truth.csv` after trajectory alignment.
     - **Decision latency:** `latency_ms` from `decisions.csv`.
5. **Nice-to-Have Backlog (Outside Current Scope)**
   - Probabilistic raycasting that accounts for possible occlusion by unknown obstacles considering distance.
   - Discounted multistep exploration policy inspired by reinforcement learning.

## 3. Package Architecture & ROS 2 Interfaces

Exploration and evaluation live in dedicated packages alongside `ig_slam_bringup`: `src/ig_slam_exploration/` and `src/ig_slam_eval/`, keeping the base bringup decoupled.

```text
ig_slam_bringup (base.launch.py)                 ig_slam_exploration
┌─────────────────────────────────────┐          ┌──────────────────────────────────┐
│ slam_toolbox                        │──/map───▶│ Frontier Detector                │
│   publishes /map, map -> odom       │──/tf────▶│   (free/unknown clustering)      │
│                                     │          │            │                     │
│ Nav2 planner_server                 │◀─action─▶│ Policy Scorer                    │
│   /compute_path_to_pose (optional)  │  d(f)    │   nearest  OR  IG(f)/(d(f)+eps)  │
│                                     │          │            │                     │
│ Nav2 bt_navigator                   │◀─action──│ Exploration Orchestrator         │
│   /navigate_to_pose                 │  goal    │   dispatch / cancel / blacklist  │
│                                     │          └──────────────────────────────────┘
│ ground_truth_pose_node              │──/ground_truth/{path,distance_traveled}──▶ Eval Logger
└─────────────────────────────────────┘
```

### ROS 2 Interfaces

| Direction | Interface | Type / Notes |
| --- | --- | --- |
| Input | `/map` | `nav_msgs/msg/OccupancyGrid` (`TRANSIENT_LOCAL` + `RELIABLE` QoS; `-1` unknown, `0` free, `100` occupied, `0.05 m/cell`) |
| Input | TF `map -> base_footprint` | Current robot pose in `map` frame via `tf2_ros` |
| Input (optional) | `/global_costmap/costmap` | Reject candidate goals inside inflated obstacles |
| Input (optional) | `/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` from `slam_toolbox` |
| Action | `/compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` — true navigable path length $d(f)$ and reachability check (can be run on top-$K$ candidates) |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` — send/cancel selected frontier goal (use `tf_transformations as tft` for orientation) |
| Output (viz) | `/exploration/frontiers` | `visualization_msgs/msg/MarkerArray` — candidate frontiers & scores in RViz2 |
| Eval Inputs | `/ground_truth/path`, `/ground_truth/distance_traveled` | Map-aligned reference trajectory and cumulative meters traveled |

### Original proposed launch workflow (superseded)

Keep policy selection parameterized so experiments are repeatable with one command:

```bash
# Terminal 1: base simulation + SLAM + Nav2
ros2 launch ig_slam_bringup base.launch.py world:=house

# Terminal 2: run either exploration policy against the same base stack
ros2 launch ig_slam_exploration explore.launch.py policy:=nearest
# or
ros2 launch ig_slam_exploration explore.launch.py policy:=info_gain
```

For automated headless benchmarks, wrap `base.launch.py headless:=true use_rviz:=false`, the explorer node, and an evaluation logger in a single experiment launch file or script.
