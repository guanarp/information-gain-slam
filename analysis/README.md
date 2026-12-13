# House exploration benchmark

Run from the repository root with Python 3.10+, NumPy and PyYAML. pytest is only
needed for tests. The script uses paths relative to its own location. It does
not import ROS packages, start a simulator, or read bag messages.

```bash
python3 -m pip install -r analysis/requirements.txt
python3 analysis/analyze_benchmarks.py
python3 -m pytest -p no:cacheprovider -q analysis/tests
```

Use an existing environment or a virtual environment. The raw data under
`runs/` is ignored by Git and must be supplied separately. Keep the exact
directories in [benchmark_manifest.yaml](benchmark_manifest.yaml), including
their bag subdirectories. Only those 12 paths are opened. No directory discovery
or automatic substitution is performed. The manifest records the reference
settings for the house runs at project revision 5317be0.

## Input validation

Each policy must have seeds 42, 43 and 44 exactly once. Directory identity
determines the expected policy and seed. Each config must match the manifest's
world, spawn pose, duration, timeout and blacklist settings. Bag validation checks
metadata duration, start, per-file and per-topic count totals, listed MCAP paths
and binary opening and closing signatures. Bag recorder time is independent of
the simulation clock. These checks do not establish topic completeness or
playback integrity.

CSV headers and values are checked across the whole recording. Numeric fields
must be finite. Timestamps must be ordered. Pose and metric timestamps must be
unique in the window. Repeated timestamps outside it are reported. A maximum
gap over 1.1 s for metrics or 0.25 s for poses is flagged for review. Metric
distance must be cumulative, quaternions approximately unit length, and
nonnegative integer cell counts consistent with the project's 0.05 m grid.
Missing required files, invalid rows, conflicting end events, an interruption,
or an unpaired attempt cause a nonzero exit. Check the exit status before using
outputs. Failed trial validation writes a failure report and leaves prior CSVs
untouched.

## Event and measurement semantics

The [logger](../src/ig_slam_eval/ig_slam_eval/eval_logger_node.py) can run before
and after the [executive](../src/ig_slam_exploration/ig_slam_exploration/explorer_node.py).
Use the single exploration_started and the first terminated event in decisions.csv.
Collapse identical termination rows in memory. The executive reports termination
on both a decision topic and a reason topic, so the logger can receive both.
Times are simulation seconds. Keep the closed interval [start, end], with elapsed
time measured from start. Start and end in trial_summary.csv are absolute.
A time-budget cancellation can delay termination slightly past 300 s. Trial
summaries use the actual interval even then.

- metrics.csv samples the latest map and cumulative ground-truth distance at
  about 1 Hz. Use first and last in-window rows, never outside samples.
  Observed area counts all known cells (occupancy >= 0, including obstacles)
  multiplied by cell area in m². Initial, final and maximum use the measured
  values. Net area is final minus initial. Negative map corrections are retained.
- ground_truth.csv contains Gazebo world poses. estimated_trajectory.csv contains
  map-frame SLAM TF poses. Both store timestamp, XYZ meters and quaternion XYZW.
  Both are validated. Only the world trajectory is used for distance. Sum planar
  Euclidean increments between consecutive in-window samples, excluding Z and
  orientation. No pre-start or post-end segment is added. No alignment or
  localization-error estimation is needed here.
- Logged distance is the difference in distance_traveled_m between the last and
  first in-window metric rows. The validation report compares it with independent
  trajectory distance and with trajectory length over matched metric timestamps.
  See the [distance publisher](../src/ig_slam_bringup/ig_slam_bringup/ground_truth_pose_node.py)
  for the deadband and teleport handling. The independent raw trajectory is
  authoritative for efficiency and the plotted cumulative distance.
- Efficiency is net m² per meter of ground-truth travel. Active rate divides net
  area by actual event duration, including idle time. Fixed rate divides the same
  net area by the configured 300 s. Both rates are in m²/s.
- goal_selected records a dispatch after planning, with map-frame XY meters, yaw
  radians and latency_ms. Count unique exact XY tuples irrespective of yaw.
  nav_outcome records outcome and simulation duration_sec from dispatch through
  resolution. Pair attempts in order using all three pose values and verify
  elapsed time against the four-decimal duration. No goal ID is logged.
- Only a canceled outcome at exactly the time_budget_reached termination stamp
  is treated as a budget cancellation, matching the executive's cancellation
  branch. This is a timestamp-based inference. All other paired outcomes count
  in the denominator, including timeout, aborted, rejected, unknown and ordinary
  canceled. Only succeeded counts in the numerator. Other categories appear in
  other_details. Planning failures before dispatch are absent from these rates.
- Decision latency is wall-clock milliseconds from time.perf_counter for the direct
  selector or the sum of shared frontier generation and final selector calls for
  candidate policies. It excludes asynchronous Nav2 planning, navigation and
  waiting. Only rounds that dispatch a goal have a latency row. Per-trial latency
  statistics describe dispatches, including those later canceled.

## Results

- [trial_summary.csv](results/trial_summary.csv) has one row per trial.
- [policy_summary.csv](results/policy_summary.csv) has one row per policy and
  quantitative metric. Trials have equal weight. Seeds are identifiers. The
  success_rate row also gives pooled successes divided by pooled resolved
  attempts. This weights attempts equally. All success rates are fractions.
  Undefined ratios and standard deviations with fewer than two values are
  blank. The n column counts defined values. All standard deviations use ddof=1.
- [timeseries_per_trial.csv](results/timeseries_per_trial.csv) contains 301 rows
  per trial at elapsed seconds 0 through 300. Area is a step function using the
  most recent in-window observation. Extend the first sample back to zero when
  necessary. exact_metric_sample marks exact metric timestamp matches. Distance
  is linearly interpolated along cumulative trajectory length and clamped at
  both ends. For times strictly beyond termination, hold final measurements and
  mark carried_forward. A run lasting 300.1 s contributes its 300 s value to
  the curve, so its trial summary can differ slightly from that endpoint.
- [timeseries_per_policy.csv](results/timeseries_per_policy.csv) reports means
  and sample deviations across all three trials at each second, including held
  values. carried_trials counts those held beyond termination.
- [validation_report.md](results/validation_report.md) gives duplicate counts,
  timestamps relative to sample boundaries, distance checks and data notes.

Three trials per policy support descriptive comparisons only. Holding early
endpoints assumes no further progress for a common budget. Frontier exhaustion
does not establish complete map coverage. Sampling at 1 Hz can miss short-lived
changes. A shared policy seed does not fix simulation or sensor randomness.

## Part 2 — trajectory accuracy

From the repository root, using the same offline Python environment and manifest:

```bash
python3 analysis/analyze_trajectories.py
python3 -m pytest -p no:cacheprovider -q analysis/tests/test_trajectory_analysis.py
# Optional full test suite in the already built project image
docker compose run --rm dev python3 -m pytest -p no:cacheprovider -q src/ig_slam_bringup/test src/ig_slam_eval/test src/ig_slam_exploration/test analysis/tests scripts/tests
```

Part 2 reads config, decisions and both pose CSVs from each listed run. It uses
Part 1's event/window validation and planar distance helper directly. It never
reads the Part 1 result tables. To check reproducibility, run the script once,
then run the following in Bash:

```bash
files=(analysis/results/trajectory_* analysis/results/synchronized_trajectories.csv)
before=$(sha256sum "${files[@]}")
python3 analysis/analyze_trajectories.py && test "$before" = "$(sha256sum "${files[@]}")" && echo identical
```

### Reference points and clocks

The [SLAM publisher](../src/ig_slam_bringup/ig_slam_bringup/slam_pose_node.py)
samples the latest map → odom → base_footprint TF at a nominal 10 Hz. It uses
the transform stamp and suppresses nonpositive and non-increasing stamps.
The [ground-truth publisher](../src/ig_slam_bringup/ig_slam_bringup/ground_truth_pose_node.py)
uses the Gazebo world dynamic model pose stamped by the bridge, falling back
to the current ROS clock for a zero stamp. It matches the model name or, with
all frame IDs empty, uses the first transform. The evaluation logger writes
the header stamps in simulation seconds, skips zero stamps and records the
pose topics independently. Neither decimated visualization path is used.
CSV fields are stamp_sec, XYZ in meters and quaternion XYZW.

[Simulation launch](../src/ig_slam_bringup/launch/sim.launch.py) selects the
Waffle Pi. In the installed turtlebot3_gazebo package,
models/turtlebot3_waffle_pi/model.sdf has a model-coincident base_footprint.
The base_joint in both the SDF and urdf/turtlebot3_waffle_pi.urdf has zero
planar offset and rotation and 0.010 m vertical offset. The nominal planar
reference is therefore shared. The CSVs cannot independently verify bridge
model selection, fallback timing or effective estimator delay. No sensor
lever arm, clock correction or tilt compensation was fitted. The first poses
are near map (0, 0) and world (0.9994, 3.5) with similar heading. The separate
frames require alignment even though both represent the same robot.

### Synchronization and quality

Restrict each input to the closed exploration event interval before sampling.
Require finite, ordered poses and approximately unit quaternions. Invalid or
duplicate in-window data fails validation. Out-of-window duplicate timestamps
are reported. Normalize quaternions and compute yaw using
atan2(2(wz + xy), 1 − 2(y² + z²)). Unwrap yaw before linear interpolation,
then wrap with atan2(sin θ, cos θ). Use linear interpolation for XY.
Start at the later first pose and take 0.1 s steps through the earlier last
pose, rounded to nanosecond resolution. Never append an unsupported endpoint.
An exact observation is valid on its own. Otherwise both bounding samples
must exist and be at most 0.25 s apart in each stream. Exclude unsupported
ticks, with no extrapolation or carry-forward. Absolute stamp_sec and elapsed_s
relative to exploration_started are both saved. First and last synchronized
samples can differ from the event boundaries.

The [validation report](results/trajectory_validation_report.md) records
per-stream counts and maximum in-window gaps. Effective Hz is (N−1)/span.
Sync coverage is the accepted fraction of overlap ticks, distinct from
span_fraction, the fraction of event duration covered by the synchronized span.
The 0.25 s limit exceeds all measured gaps (100 ms estimated, up to 21 ms
ground truth). It did not require relaxation. Raw and in-window counts refer
to input rows. High-rate GT samples used for interpolation are not rejected ticks.
The observed 10 Hz estimate already coincides with the overlap grid.

Step counts flag adjacent 0.1 s movements over 0.10 m or 10 degrees for
inspection. The report details steps over 0.5 m and counts absolute yaw errors
above 30 degrees. These are descriptive diagnostics only. Large changes,
including possible map corrections, are retained. Regular timestamps cannot
rule out stale transforms, model tracking artifacts or physical sensor delay.
The logged poses alone do not identify the cause of individual changes.

### Rigid alignment and absolute error

For estimated positions x and ground truth y, use a constant map-to-world
transform Rx + t, adding the same rotation angle to estimated yaw.

- Initial alignment uses the first synchronized heading difference and
  t = y₀ − Rx₀. It exposes error relative to the starting pose but inherits
  any initial pose error, especially heading bias.
- Whole alignment centers all positions, computes XᵀY = UΣVᵀ for row-wise
  centered samples and uses R = V diag(1, det(VUᵀ)) Uᵀ, t = mean(y) − R mean(x).
  Each tick has equal weight, including stationary periods. There is no scale,
  reflection, time-varying fit or heading term. This is a retrospective best
  positional fit. It can absorb constant frame error and some drift and may
  increase yaw error. It cannot measure uncorrected global drift.
  Reject RMS spread ≤ 1e−8 m or signed singular-value sum ≤ 1e−8 times the
  product of centered Frobenius norms. A nonstationary line can identify a
  proper planar rotation with time correspondences. Isotropic mirror ambiguity
  cannot. A degenerate trial stops the analysis instead of fabricating a fit.

At each tick the positional ATE is ‖Rxᵢ + t − yᵢ‖₂. RMSE is the square root of
the mean squared norm. Report mean, median, sample SD, maximum, linear 95th
percentile and last synchronized error. Absolute yaw error is the magnitude
of the wrapped aligned heading difference in degrees (RMSE, mean and maximum).

### Relative pose error

Represent each **unaligned** pose by the 3×3 homogeneous matrix [R p; 0 1].
For each sliding 1 s or 5 s pair compute G = GTᵢ⁻¹ GTⱼ, E = Estᵢ⁻¹ Estⱼ,
and D = G⁻¹E. Constant left frame transformations cancel independently.
Report the translation norm of D in meters (RMSE, mean, median and maximum)
and absolute atan2(D₂₁,D₁₁) in degrees (RMSE and mean). Use pairs exactly
10 or 50 grid intervals apart with uninterrupted support. Samples in
overlapping pairs are correlated. Blank values indicate unavailable pairs,
including the initial lag. Pair errors are assigned to the later timestamp.

### Part 2 tables

- [Trial summary](results/trajectory_trial_summary.csv) contains event duration,
  full in-window GT distance, support counts, both transforms (rotation in
  degrees, translation in meters), error metrics, pair counts and step statistics.
- [Policy summary](results/trajectory_policy_summary.csv) gives means and sample
  SD across equally weighted trials, including separate means of trial RMSEs.
  Compare routes, durations and distances alongside errors. These three trials
  per policy do not establish significance or a policy-specific causal effect.
- [Synchronized trajectories](results/synchronized_trajectories.csv) contains raw
  synchronized and both aligned XY poses with yaw in radians.
- [Error series](results/trajectory_error_timeseries.csv) contains both absolute
  error series, both RPE lags and step diagnostics. Join on run_dir and stamp_sec.

## Part 3 — occupancy maps

Run from the repository root with the existing Part 2 outputs in place. Only
the 12 manifest bags and their config-independent event and metric logs are used.
The command writes Part 3 tables, report, numerical archives and diagnostics
under analysis/results. No simulation, playback or live ROS graph is needed.

```bash
docker compose run --rm -T --user "$(id -u):$(id -g)" \
  -e MPLCONFIGDIR=/tmp/mpl -e PYTHONDONTWRITEBYTECODE=1 \
  dev python3 analysis/analyze_maps.py

docker compose run --rm -T --user "$(id -u):$(id -g)" \
  -e MPLCONFIGDIR=/tmp/mpl -e PYTHONDONTWRITEBYTECODE=1 \
  dev python3 -m pytest -q -p no:cacheprovider \
  src/ig_slam_bringup/test src/ig_slam_eval/test src/ig_slam_exploration/test analysis/tests scripts/tests
```

The project image supplies Jazzy rosbag2_py with the MCAP storage plugin,
rclpy serialization, nav_msgs, rosgraph_msgs, NumPy, PyYAML, Matplotlib
(Agg backend) and pytest. Alternatively run `python3 analysis/analyze_maps.py`
in a sourced Jazzy environment with those dependencies. The ROS CDR round-trip
test skips when ROS message bindings are absent. Extraction requires them.
A failed run is listed in the validation report and yields nonzero exit.
Use the current snapshot CSV to identify outputs, since reruns do not delete
old files. The visual notes describe the reviewed formal recordings only.

### Which time is used?

[SLAM launch](../src/ig_slam_bringup/launch/slam.launch.py) starts asynchronous
SLAM Toolbox on simulation time with a configured 1.0 s map update interval.
Read actual nav_msgs/msg/OccupancyGrid messages from /map, not a Nav2 costmap.
The sequential reader filters to /map and /clock, checks topic counts against
the MCAP metadata, and deserializes each map and the last preceding Clock in
storage order. Storage times are epoch-scale nanoseconds, whereas header stamps
and /clock values are simulation seconds. Never subtract an event time from
a storage timestamp. The preceding clock approximates availability to the
recorder. It cannot establish exact generation, transport or logger callback time.

Use Part 1's validated start and termination events. Both the header and the
preceding /clock must lie within the closed event interval. This conservative
rule excludes six headers whose recorded clocks were already past termination.
The audit lists them separately. Save first and last eligible messages and the
nearest header to each interior 30 s target up through 270 s within 2 s of
the target (earlier wins a tie). No map is extrapolated. The signed offset is
header minus target in seconds. Multiple purposes can identify one publication.

For each saved map compare the nearest in-window metrics.csv timestamp.
Separately reconstruct the logger's latest-map behavior by taking the last
eligible publication with associated clock no later than each metric tick.
Skip ticks before the first eligible message in this second comparison.
The evaluation timer samples a cached map without writing its header. A change
after its last tick can therefore be absent from the Part 1 final area.
The map and timer results are both preserved.

### Numerical archives and geometry

[Snapshot CSV](results/map_snapshot_summary.csv) paths are relative to
analysis/results. Each NPZ contains signed int8 data, width, height, resolution,
origin [x,y,z,qx,qy,qz,qw], frame, stamp_ns (original header), load_ns (map
load time), storage_ns and clock_ns. Example from the repository root:

```python
import numpy as np
with np.load("analysis/results/maps/extracted_maps/nearest_frontier_44_final.npz",
             allow_pickle=False) as m:
    print(m["data"].shape, m["origin"], np.unique(m["data"]))
```

ROS index row * width + col maps to data[row, col], starting at the lower left
in grid-local coordinates. Cell centers in map meters are origin_xy +
R(origin_yaw) × resolution × [col + 0.5, row + 0.5]. Invert with the transpose
rotation, divide by resolution, then floor. Origin is the corner, not the cell
center. Planar grids only. Images use lower origin, physical scale, nearest
display interpolation and equal axes. Pale background beyond the grid extent
is outside the raster.

The decoded values across all bags were exactly −1 unknown (blue-gray),
0 free (ivory) and 100 occupied (dark). Values 1–99 would be intermediate
(ochre) and counted as known only. Area is count × stored resolution², using
the original float32 resolution near 0.05 m. The bounding rectangle includes
unknown cells. Neither its area nor observed area measures accuracy.

### Events and overlays

Read synchronized_trajectories.csv, trajectory_trial_summary.csv and
trajectory_error_timeseries.csv. Transform GT world poses into map coordinates
with the inverse of the constant Part 2 initial alignment: Rᵀ(p_world − t),
yaw minus the fitted angle wrapped to ±π. Estimated poses already use map.
Final panels show history through the map header. Event panels show the local
history starting ten seconds before the event through each header. Dots are
the latest supported synchronized samples at or before those headers.
Lines connect samples, so the estimate can cross walls when localization jumps.
Historical TF poses are not retrospectively updated after pose-graph changes.

Use the seed 44 random/nearest frontier estimated steps over 0.5 m and
information gain seeds 43/44 maximum initial yaw errors. Require both clocks
strictly before or strictly after each event. A missing side stays blank.
An extra context pair shows the previous publication when the raster dimensions
already changed just before a jump. Cell transitions use before-grid centers
sampled in the after-grid by containing cell. No bilinear mixing, reflection,
scaling or optimized map registration. Only overlapping centers count in these
diagnostics. Unknown-to-known and reverse transitions are distinct from
occupied/free switches. A moving origin or changed extent can alter global
counts independently of transitions in the overlap. These are comparisons
between two estimates, not scores against truth.

### Reference investigation and limits

The [project house world](../src/ig_slam_bringup/worlds/turtlebot3_house.world)
has a ground plane, lighting and an identity-placed nested static
model://turtlebot3_house. Simulation launch resolves it from the installed
turtlebot3_gazebo models. The inspected house model.sdf SHA-256 was
`d3159d9a357b62fb5794301a641fba40f4f47e302033988115a67df9db82fc33`.
The house contains 100 box, four cylinder and four mesh collisions, versus
94 box, four cylinder and six mesh visuals. The referenced DAE assets for
the mailbox, café table, trash can and marble table are present. Furniture
uses nested translations and rotations. Two mesh files declare inch units
and the marble table has a 0.25 scale. For example, the café tables use
simplified box collisions and rendered mesh visuals.

The Waffle Pi GPU lidar has a horizontal scan, sensor pose (−0.064, 0, 0.121)
m relative to base_scan in the installed SDF, with model height near 0.010 m
at rest. The nominal beam plane is about 0.13 m above the floor. A collision
footprint projected through all heights would incorrectly include objects
above or below the beam. A trustworthy reconstruction would need the
composed model/link/shape transforms and mesh units, a validated rendered
beam-height slice including furniture, ground exclusion, actual doorway
openings and a defensible evaluation boundary including a rule for exterior
space. Neither the rectangular plane nor the changing SLAM bounds defines
that boundary. The bags lack a runtime house geometry snapshot or a reference
raster. The installed turtlebot3_navigation2/map/map.pgm (0.05 m, origin
−10, −10) has no verified correspondence to this house. The current installed
geometry supplies a possible reconstruction starting point, but no validated
equivalence between collision proxies, rendered surfaces and recorded scene.
No reference was fabricated. Precision, recall, F1, IoU, free classification
and observed reference fraction remain unevaluated.

See [trial results](results/map_trial_summary.csv), [event details](results/map_event_summary.csv),
[validation report](results/map_validation_report.md) and [diagnostics](results/maps/diagnostic_images/).

## Part 4 — publication figures and tables

Use the [root Docker workflow](../README.md) for all four stages. For non-ROS work,
install [requirements.txt](requirements.txt) in a virtual environment. Part 3 and
its CDR serialization test require Jazzy message bindings. Extraction additionally
requires rosbag2_py and MCAP storage. The serialization test skips outside ROS.

```bash
python3 analysis/generate_figures.py
python3 -m pytest -q analysis/tests/test_generate_figures.py
```

The generator reads the manifest, processed Parts 1–3 outputs, this document's
benchmark revision and the original
`runs/house_nearest_frontier_seed44_trial01/metrics.csv` for F11 logger timing.
Publication tests use the verified processed data. See the [publication guide](results/publication/README.md)
and [figure index](results/publication/FIGURE_INDEX.md). Regenerate in a separate
checkout to preserve reviewed results.
