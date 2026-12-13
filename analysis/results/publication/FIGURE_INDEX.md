# House benchmark figure index

Each entry links both formats. Sources are relative to analysis/results except for the formal run logger. The publication README defines the common conventions. All comparisons are descriptive.

## F01_area_time · Main text

[F01_area_time.pdf](figures/pdf/F01_area_time.pdf) · [F01_area_time.png](figures/png/F01_area_time.png)

**Suggested caption**  Known area by elapsed second, mean ± one sample SD.

**Interpretation**  Nearest frontier ends with the largest mean observed area.

**Limitations**  Final measurements are held after early stops.

**Sources**  timeseries_per_trial.csv and timeseries_per_policy.csv

## F01b_trials · Supplement

[F01b_trials.pdf](figures/pdf/F01b_trials.pdf) · [F01b_trials.png](figures/png/F01b_trials.png)

**Suggested caption**  Individual observed areas with crosses at early termination.

**Interpretation**  Dotted extensions show held values.

**Limitations**  The extensions contain no new observations.

**Sources**  timeseries_per_trial.csv and trial_summary.csv

## F02_area_distance · Supplement

[F02_area_distance.pdf](figures/pdf/F02_area_distance.pdf) · [F02_area_distance.png](figures/png/F02_area_distance.png)

**Suggested caption**  Area gained since start against cumulative planar ground-truth travel.

**Interpretation**  Vertical changes include map revisions.

**Limitations**  Trials have different distance support and are never averaged by distance.

**Sources**  timeseries_per_trial.csv and trial_summary.csv

## F02b_endpoints · Supplement

[F02b_endpoints.pdf](figures/pdf/F02b_endpoints.pdf) · [F02b_endpoints.png](figures/png/F02b_endpoints.png)

**Suggested caption**  Final observed area against total ground-truth travel by seed.

**Interpretation**  Random walk gains relatively little despite substantial motion.

**Limitations**  Durations differ.

**Sources**  trial_summary.csv

## F03_performance · Main text

[F03_performance.pdf](figures/pdf/F03_performance.pdf) · [F03_performance.png](figures/png/F03_performance.png)

**Suggested caption**  Final known area and net area per metre travelled.

**Interpretation**  Nearest frontier leads on mean area and information gain on mean efficiency.

**Limitations**  Efficiency depends on the route taken.

**Sources**  trial_summary.csv

## F04_rates · Supplement

[F04_rates.pdf](figures/pdf/F04_rates.pdf) · [F04_rates.png](figures/png/F04_rates.png)

**Suggested caption**  Net area divided by active duration and by the common time budget.

**Interpretation**  Early stops reduce fixed-budget rates relative to active rates.

**Limitations**  Neither rate measures map fidelity.

**Sources**  trial_summary.csv

## F05_latency · Supplement

[F05_latency.pdf](figures/pdf/F05_latency.pdf) · [F05_latency.png](figures/png/F05_latency.png)

**Suggested caption**  Trial mean policy computation latency in wall-clock milliseconds on a logarithmic axis.

**Interpretation**  Information gain incurs substantially higher latency.

**Limitations**  Only dispatched decisions contribute. Asynchronous planning and execution are excluded.

**Sources**  trial_summary.csv

## F06_navigation · Supplement

[F06_navigation.pdf](figures/pdf/F06_navigation.pdf) · [F06_navigation.png](figures/png/F06_navigation.png)

**Suggested caption**  Trial success fractions and pooled counts of navigation outcomes.

**Interpretation**  The number of dispatches varies across policies.

**Limitations**  Budget cancellations appear in counts only. Trials receive equal weight for rates.

**Sources**  trial_summary.csv

## F07_ate · Supplement

[F07_ate.pdf](figures/pdf/F07_ate.pdf) · [F07_ate.png](figures/png/F07_ate.png)

**Suggested caption**  Position RMSE after fixed initial and whole-path rigid alignment.

**Interpretation**  Random walk maintains low position error on a restricted route.

**Limitations**  Whole-path fitting uses future poses and can reduce apparent drift.

**Sources**  trajectory_trial_summary.csv

## F08_rpe · Supplement

[F08_rpe.pdf](figures/pdf/F08_rpe.pdf) · [F08_rpe.png](figures/png/F08_rpe.png)

**Suggested caption**  Translation and rotation RMSE of SE(2) relative motion errors over two time intervals.

**Interpretation**  Information gain has the lowest mean translational RPE at both intervals.

**Limitations**  Low local error can coexist with global drift.

**Sources**  trajectory_trial_summary.csv

## F08b_yaw · Supplement

[F08b_yaw.pdf](figures/pdf/F08b_yaw.pdf) · [F08b_yaw.png](figures/png/F08b_yaw.png)

**Suggested caption**  RMSE of wrapped yaw differences after initial alignment.

**Interpretation**  Information gain shows wide variation between seeds.

**Limitations**  RMSE summarizes the entire run and can mask peaks.

**Sources**  trajectory_trial_summary.csv

## F09_all · Supplement

[F09_all.pdf](figures/pdf/F09_all.pdf) · [F09_all.png](figures/png/F09_all.png)

**Suggested caption**  Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_info_gain_42 · Supplement

[F09_info_gain_42.pdf](figures/pdf/F09_info_gain_42.pdf) · [F09_info_gain_42.png](figures/png/F09_info_gain_42.png)

**Suggested caption**  Information gain, seed 42. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_info_gain_43 · Supplement

[F09_info_gain_43.pdf](figures/pdf/F09_info_gain_43.pdf) · [F09_info_gain_43.png](figures/png/F09_info_gain_43.png)

**Suggested caption**  Information gain, seed 43. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_info_gain_44 · Supplement

[F09_info_gain_44.pdf](figures/pdf/F09_info_gain_44.pdf) · [F09_info_gain_44.png](figures/png/F09_info_gain_44.png)

**Suggested caption**  Information gain, seed 44. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_nearest_frontier_42 · Supplement

[F09_nearest_frontier_42.pdf](figures/pdf/F09_nearest_frontier_42.pdf) · [F09_nearest_frontier_42.png](figures/png/F09_nearest_frontier_42.png)

**Suggested caption**  Nearest frontier, seed 42. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_nearest_frontier_43 · Supplement

[F09_nearest_frontier_43.pdf](figures/pdf/F09_nearest_frontier_43.pdf) · [F09_nearest_frontier_43.png](figures/png/F09_nearest_frontier_43.png)

**Suggested caption**  Nearest frontier, seed 43. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_nearest_frontier_44 · Supplement

[F09_nearest_frontier_44.pdf](figures/pdf/F09_nearest_frontier_44.pdf) · [F09_nearest_frontier_44.png](figures/png/F09_nearest_frontier_44.png)

**Suggested caption**  Nearest frontier, seed 44. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_random_frontier_42 · Supplement

[F09_random_frontier_42.pdf](figures/pdf/F09_random_frontier_42.pdf) · [F09_random_frontier_42.png](figures/png/F09_random_frontier_42.png)

**Suggested caption**  Random frontier, seed 42. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_random_frontier_43 · Supplement

[F09_random_frontier_43.pdf](figures/pdf/F09_random_frontier_43.pdf) · [F09_random_frontier_43.png](figures/png/F09_random_frontier_43.png)

**Suggested caption**  Random frontier, seed 43. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_random_frontier_44 · Supplement

[F09_random_frontier_44.pdf](figures/pdf/F09_random_frontier_44.pdf) · [F09_random_frontier_44.png](figures/png/F09_random_frontier_44.png)

**Suggested caption**  Random frontier, seed 44. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_random_walk_42 · Supplement

[F09_random_walk_42.pdf](figures/pdf/F09_random_walk_42.pdf) · [F09_random_walk_42.png](figures/png/F09_random_walk_42.png)

**Suggested caption**  Random walk, seed 42. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_random_walk_43 · Supplement

[F09_random_walk_43.pdf](figures/pdf/F09_random_walk_43.pdf) · [F09_random_walk_43.png](figures/png/F09_random_walk_43.png)

**Suggested caption**  Random walk, seed 43. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F09_random_walk_44 · Supplement

[F09_random_walk_44.pdf](figures/pdf/F09_random_walk_44.pdf) · [F09_random_walk_44.png](figures/png/F09_random_walk_44.png)

**Suggested caption**  Random walk, seed 44. Initially aligned estimated and ground-truth paths in world coordinates. Labels give active duration.

**Interpretation**  Separation shows differences between synchronized paths.

**Limitations**  End markers may overlap. Only synchronized samples are drawn.

**Sources**  synchronized_trajectories.csv and trial_summary.csv

## F10_all · Supplement

[F10_all.pdf](figures/pdf/F10_all.pdf) · [F10_all.png](figures/png/F10_all.png)

**Suggested caption**  Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_info_gain_42 · Supplement

[F10_info_gain_42.pdf](figures/pdf/F10_info_gain_42.pdf) · [F10_info_gain_42.png](figures/png/F10_info_gain_42.png)

**Suggested caption**  Information gain, seed 42. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_info_gain_43 · Supplement

[F10_info_gain_43.pdf](figures/pdf/F10_info_gain_43.pdf) · [F10_info_gain_43.png](figures/png/F10_info_gain_43.png)

**Suggested caption**  Information gain, seed 43. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_info_gain_44 · Supplement

[F10_info_gain_44.pdf](figures/pdf/F10_info_gain_44.pdf) · [F10_info_gain_44.png](figures/png/F10_info_gain_44.png)

**Suggested caption**  Information gain, seed 44. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_nearest_frontier_42 · Supplement

[F10_nearest_frontier_42.pdf](figures/pdf/F10_nearest_frontier_42.pdf) · [F10_nearest_frontier_42.png](figures/png/F10_nearest_frontier_42.png)

**Suggested caption**  Nearest frontier, seed 42. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_nearest_frontier_43 · Supplement

[F10_nearest_frontier_43.pdf](figures/pdf/F10_nearest_frontier_43.pdf) · [F10_nearest_frontier_43.png](figures/png/F10_nearest_frontier_43.png)

**Suggested caption**  Nearest frontier, seed 43. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_nearest_frontier_44 · Supplement

[F10_nearest_frontier_44.pdf](figures/pdf/F10_nearest_frontier_44.pdf) · [F10_nearest_frontier_44.png](figures/png/F10_nearest_frontier_44.png)

**Suggested caption**  Nearest frontier, seed 44. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_random_frontier_42 · Supplement

[F10_random_frontier_42.pdf](figures/pdf/F10_random_frontier_42.pdf) · [F10_random_frontier_42.png](figures/png/F10_random_frontier_42.png)

**Suggested caption**  Random frontier, seed 42. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_random_frontier_43 · Supplement

[F10_random_frontier_43.pdf](figures/pdf/F10_random_frontier_43.pdf) · [F10_random_frontier_43.png](figures/png/F10_random_frontier_43.png)

**Suggested caption**  Random frontier, seed 43. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_random_frontier_44 · Supplement

[F10_random_frontier_44.pdf](figures/pdf/F10_random_frontier_44.pdf) · [F10_random_frontier_44.png](figures/png/F10_random_frontier_44.png)

**Suggested caption**  Random frontier, seed 44. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_random_walk_42 · Supplement

[F10_random_walk_42.pdf](figures/pdf/F10_random_walk_42.pdf) · [F10_random_walk_42.png](figures/png/F10_random_walk_42.png)

**Suggested caption**  Random walk, seed 42. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_random_walk_43 · Supplement

[F10_random_walk_43.pdf](figures/pdf/F10_random_walk_43.pdf) · [F10_random_walk_43.png](figures/png/F10_random_walk_43.png)

**Suggested caption**  Random walk, seed 43. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_random_walk_44 · Supplement

[F10_random_walk_44.pdf](figures/pdf/F10_random_walk_44.pdf) · [F10_random_walk_44.png](figures/png/F10_random_walk_44.png)

**Suggested caption**  Random walk, seed 44. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F10_seed42 · Main text

[F10_seed42.pdf](figures/pdf/F10_seed42.pdf) · [F10_seed42.png](figures/png/F10_seed42.png)

**Suggested caption**  Seed 42 across policies. Last eligible grids in world coordinates with header simulation time and known area.

**Interpretation**  The panels show spatial extent on a common scale.

**Limitations**  Unknown and exterior regions have no occupancy classification. No reference map was established.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, map_trial_summary.csv and synchronized_trajectories.csv

## F11_jump · Main text

[F11_jump.pdf](figures/pdf/F11_jump.pdf) · [F11_jump.png](figures/png/F11_jump.png)

**Suggested caption**  Nearest frontier, seed 44. Map headers bracket a position jump. Lower panels show initial-aligned position error and known area.

**Interpretation**  A large estimated step coincides with reduced known area and little physical movement.

**Limitations**  The logger ticks later than the map header. Temporal proximity does not identify a cause.

**Sources**  map_event_summary.csv, trajectory_error_timeseries.csv and map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv and nearest-frontier seed 44 metrics.csv

## F11b_revision · Supplement

[F11b_revision.pdf](figures/pdf/F11b_revision.pdf) · [F11b_revision.png](figures/png/F11b_revision.png)

**Suggested caption**  Random frontier, seed 44. Context and adjacent grids around the position jump.

**Interpretation**  The area revision precedes the closest pair, which shows no net change.

**Limitations**  Map headers and pose samples are asynchronous.

**Sources**  map_event_summary.csv, trajectory_error_timeseries.csv and map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv

## F12_efficiency_ate · Supplement

[F12_efficiency_ate.pdf](figures/pdf/F12_efficiency_ate.pdf) · [F12_efficiency_ate.png](figures/png/F12_efficiency_ate.png)

**Suggested caption**  Net area per metre against initial-aligned position RMSE. Diamonds show means with marginal sample SD.

**Interpretation**  Efficiency varies even among trials with similar position error.

**Limitations**  No regression or causal inference is warranted.

**Sources**  trial_summary.csv and trajectory_trial_summary.csv

## F13_variability · Supplement

[F13_variability.pdf](figures/pdf/F13_variability.pdf) · [F13_variability.png](figures/png/F13_variability.png)

**Suggested caption**  Information gain by seed. Final maps, observed area, position error and absolute yaw error after initial alignment.

**Interpretation**  Seed 42 explores extensively. Seeds 43 and 44 show large yaw errors.

**Limitations**  Time series stop at available support. The routes and durations differ.

**Sources**  map_snapshot_summary.csv, maps/extracted_maps/*.npz and trajectory_trial_summary.csv, timeseries_per_trial.csv and trajectory_error_timeseries.csv

## F14_duration · Supplement

[F14_duration.pdf](figures/pdf/F14_duration.pdf) · [F14_duration.png](figures/png/F14_duration.png)

**Suggested caption**  Elapsed exploration duration by seed and stop reason. Filled markers indicate budget expiry.

**Interpretation**  Open markers identify frontier exhaustion.

**Limitations**  An empty candidate set does not establish complete coverage. Event timing may slightly exceed budget.

**Sources**  trial_summary.csv
