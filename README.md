# Information Gain SLAM

Probabilistic Robotics · Columbia University · Fall 2026 · [Project proposal](doc/proposal.pdf)

How much area can a mobile robot observe per metre of travel, and how does localization vary along the resulting routes? We compare four active SLAM goal-selection policies in the same simulated house. The estimator is SLAM Toolbox. The study evaluates exploration choices and implements a raycasting heuristic, without claiming a new estimator or full MAPEX implementation.

## Quick start

Use Ubuntu 24.04 with Git, Docker Engine and the Compose v2 plugin. Follow the [Docker Ubuntu installation guide](https://docs.docker.com/engine/install/ubuntu/) and verify `docker info` works as your user. [Docker group membership](https://docs.docker.com/engine/install/linux-postinstall/) grants root-level access. The container supplies ROS 2 Jazzy and Gazebo Harmonic. No host ROS installation is required.

```bash
sudo apt update
sudo apt install -y git unzip x11-xserver-utils
docker info
docker compose version
git clone --branch submission/final-project https://github.com/guanarp/information-gain-slam.git
cd information-gain-slam
docker compose build dev
docker compose run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp dev colcon build --symlink-install
./scripts/run_experiment.sh --policy random_frontier --seed 101 --duration 60
```

The clone command assumes the submission branch has been published. If the submitted repository has already integrated that branch into main, omit `--branch submission/final-project`. Run all commands from the checkout root. The build installs three packages under `install/`. Each new Compose command sources ROS and the workspace through [entrypoint.sh](docker/entrypoint.sh). The repository is mounted at `/ws`.

The example runs headlessly and prints a new directory under `submission_smoke_runs/`. Wait for recording to finish. Inspect `decisions.csv` for `exploration_started`, navigation outcomes and `terminated`. An early stop is possible. To see Gazebo and RViz together on an X11 desktop, use the following in the same host terminal.

```bash
echo "$DISPLAY"
xhost +SI:localuser:"$(id -un)"
./scripts/run_experiment.sh --policy nearest_frontier --seed 102 --duration 60 --gui
xhost -SI:localuser:"$(id -un)"
```

## Architecture and strategies

- [Bringup](src/ig_slam_bringup/) spawns a TurtleBot3 Waffle Pi in Gazebo Harmonic. ROS-GZ bridges sensors, odometry and simulation time. SLAM Toolbox publishes the occupancy grid and map-to-odom transform. Nav2 plans and executes motion.
- The [exploration executive](src/ig_slam_exploration/README.md) reads the map and robot TF, validates paths, dispatches goals and manages timeouts and blacklisting. Ground truth is reserved for evaluation.
- The [logger](src/ig_slam_eval/) records trajectories, area, travel and decisions. rosbag2 records selected topics in MCAP. [Offline analysis](analysis/README.md) compares exploration, synchronized trajectories and occupancy grids, then produces tables and figures.

| `--policy` | Goal selection |
|---|---|
| `random_walk` | Sample a non-blacklisted free cell uniformly at 0.75–1.50 m with at least 0.25 m known-obstacle clearance. Nav2 checks reachability afterward. |
| `random_frontier` | Sample uniformly among reachable frontier representatives. |
| `nearest_frontier` | Minimize Nav2 path length among reachable representatives. |
| `info_gain` | Maximize unique unknown area along 360 rays up to 3.5 m divided by path length plus 0.1 m. |

The [policy notes](src/ig_slam_exploration/ig_slam_exploration/policies/README.md) describe the shared filtering and scoring. Bare ROS launch uses `temporary_goal` for development. The submission launcher requires an explicit study policy.

## Run and record

Run one command at a time. Each starts a fresh simulator. These examples use new validation seeds.

```bash
./scripts/run_experiment.sh --policy random_walk      --seed 101 --duration 60
./scripts/run_experiment.sh --policy random_frontier  --seed 102 --duration 60
./scripts/run_experiment.sh --policy nearest_frontier --seed 103 --duration 60
./scripts/run_experiment.sh --policy info_gain        --seed 104 --duration 60
```

Use `--world house` or `--world world`. For a different pose, copy [experiment.yaml](src/ig_slam_bringup/config/experiment.yaml) to `custom.yaml` in the checkout, edit `initial_pose.x`, `y` and `yaw` (metres and radians), and pass `--config custom.yaml`. The same file reaches all three launchers. CLI world, seed and duration override their YAML values. `--output-dir` takes a top-level data directory. Keep new experiments separate from the formal `runs/` dataset.

The launcher waits for simulation time, free map cells, active Nav2 servers, logger samples and recorder subscriptions. Once the explorer exits and the logger receives termination, the supervisor closes the recorder, waits for metadata, stops the logger and verifies the outputs. Only after those checks pass does it ask Nav2 to shut down through `/lifecycle_manager_navigation/manage_nodes` (3 s discovery, 10 s response). The base launch stops last, even if Nav2 rejects or times out. Ctrl+C interrupts the explorer first so it can attempt active-goal cancellation. Inspect interrupted trials before use.

### Reading completion status

The final summary separates exploration, CSV checks, MCAP structure and observable cleanup. Capture `echo "$?"` immediately after the launcher in Bash.

| Exit | Meaning |
|---|---|
| 0 | Experiment, recording and observable cleanup checks passed. |
| 1 | Experiment or recording failed, including missing or empty expected topics. Check the logs before using the trial. |
| 2 | Recording checks passed, but cleanup failed or could not be verified. Retain the data and review diagnostics. |
| 130 | Interrupted. Output may be partial. |

These are supervisor codes. Docker may report its own errors before the supervisor starts. Per-process lines show parent status, supervisor escalation, group disappearance, timeout and recognized error output. ROS launch can escalate internally even if the supervisor did not. Child output remains visible. A zero launch-parent status alone cannot certify every descendant.

Each new logger directory is named `<world>_<policy>_seed<N>_trial<NN>`. Expect `config.yaml`, `decisions.csv`, `estimated_trajectory.csv`, `ground_truth.csv`, `metrics.csv` and `bag/{metadata.yaml,bag_0.mcap}`. Trial numbering advances past existing directories. [Manual multi-terminal fallback](doc/manual_experiment.md).

## Benchmark and data availability

The 12 formal experiments ran at [benchmark-v1](https://github.com/guanarp/information-gain-slam/tree/benchmark-v1) (`5317be0`). The final submission adds experiment supervision, replay tools, offline analysis and validation documentation. Use the submission checkout for the commands below and the tag to inspect the implementation that produced the recordings.
 The [manifest](analysis/benchmark_manifest.yaml) selects 12 house trials, one per policy and seed (42, 43, 44). The Waffle Pi starts at (1.0 m, 3.5 m, 0.0 rad). The budget is 300 simulation seconds, navigation timeout 45 s, blacklist radius 0.5 m, expiry 120 s and occupancy resolution 0.05 m/cell.

**Repeat the simulation protocol** with fresh output directories. For example, run the following once per policy and seed, substituting both arguments.

```bash
./scripts/run_experiment.sh --policy info_gain --world house --seed 42 --duration 300 --output-dir submission_smoke_runs
```

The seed controls policy sampling. Asynchronous sensor, simulation, SLAM and navigation behavior can vary. New trial numbers and results may differ. Keep the original manifest unchanged.

**Reproduce the published numbers** using the [benchmark-v1 GitHub Release](https://github.com/guanarp/information-gain-slam/releases/tag/benchmark-v1). Download [`benchmark_raw_data.zip`](https://github.com/guanarp/information-gain-slam/releases/download/benchmark-v1/benchmark_raw_data.zip) into the root of a separate submission checkout without existing `runs/` data. The archive already contains `runs/`. If GitHub is unavailable, use the [Google Drive backup mirror](https://drive.google.com/file/d/1-fmtWoPDqD0vRLX30ZkiLYv1qqLBNeKE/view?usp=sharing).

Verify the archive from either source using the checkout’s `SHA256SUMS.txt`, also available as a [release asset](https://github.com/guanarp/information-gain-slam/releases/download/benchmark-v1/SHA256SUMS.txt). The archive’s SHA-256 is `784b9fdf7d9125770150eb8a71ae3285ffbc7742b777b5f842096f5aabe9dfb2`.

```bash
sha256sum -c SHA256SUMS.txt && unzip -n benchmark_raw_data.zip
```

Proceed only after the checksum passes and extraction succeeds. Regeneration writes under `analysis/results/` in this checkout. The following Bash commands require no live simulation.

```bash
analysis_run() {
  docker compose run --rm -T --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e MPLCONFIGDIR=/tmp/mpl -e PYTHONDONTWRITEBYTECODE=1 \
    dev python3 "$@"
}
analysis_run analysis/analyze_benchmarks.py
analysis_run analysis/analyze_trajectories.py
analysis_run analysis/analyze_maps.py
analysis_run analysis/generate_figures.py
```

Part 1 validates bag structure. Part 2 synchronizes poses. Part 3 decodes MCAP with ROS Jazzy bindings. Part 4 uses processed results and the original `runs/house_nearest_frontier_seed44_trial01/metrics.csv` for exact F11 logger timing. See [methodology](analysis/README.md) and [figure conventions](analysis/results/publication/README.md).

### Fresh-clone reproducibility

A fresh GitHub clone of submission commit [`38ad79e`](https://github.com/guanarp/information-gain-slam/commit/38ad79e) contained all 351 tracked files. After a no-cache Docker image rebuild, all three ROS packages built and all 166 tests passed without the raw dataset.

**Offline reproduction.** We copied the archive from the original workspace, verified its SHA-256 and extracted 84 files across 12 formal trials, including 12 MCAP recordings. This validation did not test anonymous Google Drive access. All four analysis scripts completed, and **all 16 regenerated numerical CSVs matched the published checksums exactly**. We confirmed the presence of 131 occupancy map archives, 43 PNGs, 43 PDFs and 15 publication table files. Figure verification covered file counts only.

**Live simulation.** A new random-frontier run (seed 501) passed exploration, CSV and MCAP structure checks. Stochastic reruns can produce different trajectories and results. Gazebo still required shutdown escalation, but the process group disappeared and no Docker containers remained.

## Results

Three-trial means from the [exploration](analysis/results/policy_summary.csv) and [trajectory](analysis/results/trajectory_policy_summary.csv) summaries. Efficiency is net observed area divided by ground-truth travel. Latency excludes asynchronous planning and execution.

| Policy | Final area (m²) | Efficiency (m²/m) | Policy latency (ms) | Initial ATE RMSE (m) |
|---|---:|---:|---:|---:|
| Random walk | 16.09 | 0.269 | 8.12 | 0.0258 |
| Random frontier | 50.62 | 1.228 | 6.80 | 0.3019 |
| Nearest frontier | 75.30 | 1.595 | 6.69 | 0.3990 |
| Information gain | 65.90 | 2.288 | 279.83 | 0.3084 |

Nearest frontier observed the most area on average. Information gain observed the most additional area per metre and took substantially longer to compute each decision.

[F01 area over time](analysis/results/publication/figures/png/F01_area_time.png) · [F03 performance](analysis/results/publication/figures/png/F03_performance.png) · [F10 seed 42 maps](analysis/results/publication/figures/png/F10_seed42.png) · [Figure index](analysis/results/publication/FIGURE_INDEX.md) · [Exploration table](analysis/results/publication/tables/T02_exploration.md) · [Localization table](analysis/results/publication/tables/T03_localization.md)

## Replay in RViz

Stop live simulation first. After extracting the data, open two host terminals at the repository root. Start RViz in the first and wait for it to load.

```bash
xhost +SI:localuser:"$(id -un)"
./scripts/replay_bag.sh runs/house_random_frontier_seed42_trial05 --rviz
```

In the second terminal play at normal speed, or use `--rate 0.5` for half speed.

```bash
./scripts/replay_bag.sh runs/house_random_frontier_seed42_trial05 --rate 1
```

RViz uses the recorded `/clock` and `map` frame. Playback visualizes recorded messages without reconstructing Gazebo physics. Stop playback and RViz with Ctrl+C, then revoke temporary access with `xhost -SI:localuser:"$(id -un)"`.

### Demonstration Videos

The [demo-v1 release](https://github.com/guanarp/information-gain-slam/releases/tag/demo-v1) contains four RViz videos, one per policy. Each replays an original formal seed-42 benchmark recording at 2× speed, showing how the occupancy grid evolves as the robot navigates, alongside its estimated and ground-truth trajectories. No new simulations were run for these videos.

## Tests and troubleshooting

```bash
docker compose run --rm -T --user "$(id -u):$(id -g)" \
  -e MPLCONFIGDIR=/tmp/mpl -e PYTHONDONTWRITEBYTECODE=1 \
  dev python3 -m pytest -q -p no:cacheprovider \
  src/ig_slam_bringup/test src/ig_slam_eval/test src/ig_slam_exploration/test \
  analysis/tests scripts/tests
```

**Validation results.** All three ROS packages built successfully in a clean Jazzy workspace, and all **166 automated tests** passed without access to the raw benchmark dataset. Six headless smoke experiments covering all four policies completed exploration and passed CSV and MCAP recording checks. Recorded playback in RViz and live GUI execution both succeeded. A separate Ctrl+C interruption test returned exit code 130 and left no Docker containers running.

**Data requirements.** The complete automated suite runs without a dataset download. Replay requires the selected original bag, and full analysis regeneration requires all 12 formal recordings. ROS package tests use the built workspace. Publication tests read the included processed data. The ROS serialization, lifecycle service and launch guard tests skip without their ROS bindings. The separate `./scripts/run_smoke_test.sh house` builds and actively navigates a test goal. Run it alone, outside data collection.

- **Docker or file permissions** — Verify `docker info`, Docker group session and checkout ownership. The launcher runs with the host UID/GID. Use a writable output root.
- **No GUI** — Check `DISPLAY`, local X11/XWayland authorization and the X11 socket. Try `LIBGL_ALWAYS_SOFTWARE=1 ./scripts/run_experiment.sh --policy random_walk --duration 60 --gui`. Compose forwards `DISPLAY` and `LIBGL_ALWAYS_SOFTWARE`.
- **Missing packages** — Rebuild the image after dependency changes, then rerun the workspace build. Host installs do not populate the container.
- **Readiness timeout** — Check the first failed process and inspect clock, map and Nav2 as in the manual workflow. Use `--ready-timeout 300` on slower systems. The explorer watchdog defaults to the larger of 180 wall seconds and ten times the simulation budget. Override with `--wall-timeout 3600`.
- **Discovery or shutdown** — Use one experiment at a time. The wrapper defaults to ROS domain 73 and creates a private Gazebo partition and a random CycloneDDS discovery tag shared only by this run. External shells on the same domain cannot normally see its services. Use `--gui` or the separate manual workflow for inspection. Replay defaults to 74. Override `ROS_DOMAIN_ID` consistently across paired terminals. Allow MCAP finalization after Ctrl+C. Check `docker compose ps -a` before retrying.

### Checking shutdown errors

Gazebo can exceed the five-second SIGINT grace period and require SIGTERM. In the latest headless test (seed 202), Nav2 shut down cleanly and the base process group eventually disappeared. The supervisor still returned exit code 2 because cleanup exceeded the timeout, even though exploration and recording checks passed. During live GUI teardown, `slam_pose_node` also raised a Python exception.

In the earlier seed 201 smoke test Nav2 shut down cleanly. The ROS-GZ parameter bridge then reported `corrupted double-linked list` and aborted during base teardown. Gazebo’s exit triggered a second launch shutdown and a ROS adapter error. The native allocator failure preceded that second shutdown. Its cause remains unresolved. Earlier tests also saw a collision-monitor crash and invalid publisher errors.

Compose now runs an init process to reap orphaned descendants. For a lingering process group the supervisor reports live members, zombies (exited but awaiting reaping), or unverifiable state from Linux `/proc`. Only a disappeared group passes the group check. The Jazzy Gazebo exit guard treats an unexpected server or GUI exit as a launch failure and avoids requesting shutdown again during teardown. This does not extend the Gazebo timeout or repair native bridge errors.

A crash during active exploration invalidates the run for validation. A later cleanup failure requires checking the recording separately. Preserve the console output, wait for shutdown, and replace the example directory with the one printed by the launcher.

```bash
run=submission_smoke_runs/house_random_frontier_seed102_trial01
head -n 3 "$run/decisions.csv"
tail -n 5 "$run/decisions.csv"
wc -l "$run"/*.csv
docker compose run --rm -T dev ros2 bag info "/ws/$run/bag"
docker compose ps -a
```

Confirm start and termination, nonempty trajectories and metrics, and positive counts for all [ten recorded topics](doc/manual_experiment.md). MCAP checks cover metadata counts, files and boundary signatures. They do not deserialize every message. Two termination subscriptions may produce identical rows. Part 1 validates and deduplicates identical events, rejecting conflicting records. Leave original CSVs intact.

### Root-owned build products

An earlier root-run container can leave files unwritable during the switch to host-user builds. In your own checkout, check the paths and ownership first.

```bash
pwd
ls -ld build install log
find build install log -uid 0 -print | head
```

Only if these are your generated directories and contain root-owned artifacts, restore their ownership and rerun the host-user build. Omit missing directories from the ownership command. Never apply it to the whole repository, recordings or results.

```bash
sudo chown -R "$(id -u):$(id -g)" -- build install log
docker compose run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp dev colcon build --symlink-install
```

## Limitations and credits

Three trials per policy support descriptive comparisons. Routes and durations differ. No verified reference occupancy map was available, so observed area cannot measure geometric map accuracy. Frontier exhaustion does not establish complete coverage. Localization discrepancies occurring near map revisions do not identify a causal mechanism.

- **Matthew Sutanto** (`matthewasutanto`) contributed random walk, random frontier, the shared frontier eligibility correction, experiment automation, formal benchmarking, numerical analysis, trajectory and occupancy-map evaluation, publication figures and tables, reproducibility documentation and submission validation.
- **Jose Rios** (`jcr2237`) contributed shared exploration and evaluation infrastructure, frontier generation, nearest frontier and information gain.
- **Winston Chou** (`wc2975`) contributed the simulation and navigation bringup.

The team used instructor-approved AI coding assistance for base infrastructure, shared orchestration, implementation, analysis and submission preparation, with team review and verification.
