# Manual experiment fallback

Use this instead of the [single-run launcher](../README.md) in a built checkout. Run one trial at a time. Open four Bash terminals in the repository root. In **each terminal**, set the same unused ROS domain and define the same command.

```bash
export ROS_DOMAIN_ID=75
dev() {
  docker compose run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp dev "$@"
}
cfg=/ws/src/ig_slam_bringup/config/experiment.yaml
policy=random_frontier
seed=101
```

For custom settings set `cfg=/ws/custom.yaml` everywhere, including the logger. This example uses the house world. Set the initial pose in that file to keep recorded metadata consistent.

## 1. Simulation terminal

```bash
dev ros2 launch ig_slam_bringup base.launch.py experiment_config:="$cfg" \
  world:=house headless:=true use_rviz:=false
```

For the desktop version authorize X11 as in the quick start and switch to `headless:=false use_rviz:=true`.

## 2. Readiness and logger terminal

```bash
dev ros2 topic echo /clock --once
dev ros2 topic echo /clock --once
dev ros2 topic echo /map --once --field info --qos-durability transient_local
dev ros2 lifecycle get /planner_server
dev ros2 lifecycle get /controller_server
dev ros2 lifecycle get /bt_navigator
dev ros2 action list
```

Wait for increasing times, nonzero map dimensions, three active states, `/compute_path_to_pose` and `/navigate_to_pose`. Repeat individual checks if needed. Cancel a blocked check with Ctrl+C and inspect terminal 1. Avoid the separate base smoke test here because it moves the robot.

```bash
dev ros2 launch ig_slam_eval eval.launch.py experiment_config:="$cfg" \
  world:=house policy:="$policy" policy_seed:="$seed" \
  output_dir:=/ws/submission_smoke_runs
```

Copy the full path printed after **Evaluation logger writing run data to**. The logger chooses the next unused number before receiving explorer overrides.

## 3. Recorder terminal

Paste the printed `/ws/...` path at the prompt. The recorder must create a fresh `bag` subdirectory.

```bash
read -r -p 'Logger directory inside container: ' run
dev ros2 bag record -s mcap -o "$run/bag" --topics \
  /clock /tf /tf_static /map /scan /robot_description \
  /ground_truth/path /slam/path /exploration/goal /plan
```

Wait for recording and subscriptions to clock, map and TF. Goal and plan publishers may appear later.

## 4. Explorer terminal

```bash
dev ros2 launch ig_slam_exploration explore.launch.py experiment_config:="$cfg" \
  policy:="$policy" policy_seed:="$seed" experiment_duration_sec:=60.0
```

For a benchmark-length repeat set `experiment_duration_sec:=300.0`. After the explorer exits, check the same directory from terminal 4.

```bash
read -r -p 'Logger directory inside container: ' run
dev tail -n 5 "$run/decisions.csv"
```

## 5. Finalize and shut down

1. Wait for the explorer to exit and confirm `terminated`. Identical duplicates can arise from two termination subscriptions. Part 1 handles those and rejects conflicting records.
2. Stop terminal 3 with Ctrl+C, wait for the recorder to exit and run `dev ros2 bag info "$run/bag"` there. Confirm positive counts for all ten topics listed above. This structural check does not decode every message.
3. Stop terminal 2 with Ctrl+C. Confirm nonempty trajectory and metric CSVs and the run configuration. Keep the original files even if a later step fails.
4. Only for a completed run **on a dedicated manual domain with no other stack**, use the following in terminal 4 while the base is still running. Verify the manager belongs to your own simulation before the shutdown request. Skip the request if ownership is uncertain. The manual workflow does not share the launcher's private discovery tag.

```bash
dev ros2 node list
dev timeout 13s ros2 service call /lifecycle_manager_navigation/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes '{command: 4}'
```

Command 4 is Jazzy's SHUTDOWN request. Check the success response. If unavailable or unsuccessful, retain the diagnostic output and continue stopping terminal 1 with Ctrl+C. Wait for exit and check `docker compose ps -a`. If interrupting during navigation, stop terminal 4 first to allow goal cancellation, then recorder, logger and base. Treat the trial as incomplete.

Manual terminals have independent exit codes. The [supervisor summary and troubleshooting guide](../README.md) explains the automated status codes, root-owned workspace repair and post-recording Gazebo, bridge and Nav2 errors. A failure during exploration requires a new validation trial. A later cleanup error warrants separate inspection of the finalized files.
