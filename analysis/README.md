# Benchmark Analysis

Offline evaluation of the four exploration policies using recorded simulation data.

## Dataset

The benchmark contains 12 experiments in the house environment, with three trials per policy.

The selected runs and benchmark configuration are defined in [`benchmark_manifest.yaml`](benchmark_manifest.yaml).

Download `benchmark_raw_data.zip` from the [benchmark release](https://github.com/guanarp/information-gain-slam/releases/tag/benchmark-v1) and extract it from the repository root:

```bash
sha256sum -c SHA256SUMS.txt
unzip -n benchmark_raw_data.zip
```

## Running the analysis

Execute the following commands from the repository root using the project Docker image:

```bash
docker compose run --rm dev python3 analysis/analyze_benchmarks.py
docker compose run --rm dev python3 analysis/analyze_trajectories.py
docker compose run --rm dev python3 analysis/analyze_maps.py
docker compose run --rm dev python3 analysis/generate_figures.py
```

The scripts must be executed in this order. No running simulation is required.

## Analysis pipeline

### 1. Exploration

`analyze_benchmarks.py` validates the recorded data and computes:

- Observed and net explored area.
- Ground truth travel distance.
- Exploration efficiency in m²/m.
- Navigation outcomes and policy computation latency.
- Exploration progress over time.

For fixed duration comparisons, the final observed area is held constant after early termination. Extended values are identified in the generated time series.

### 2. Localization

`analyze_trajectories.py` synchronizes the estimated and ground truth trajectories at 10 Hz and computes:

- Absolute trajectory error (ATE).
- Relative pose error (RPE) over 1 and 5 second intervals.
- Angular errors and pose discontinuities.

Both initial pose alignment and whole trajectory rigid alignment are evaluated in SE(2).

### 3. Mapping

`analyze_maps.py` extracts occupancy grids from the recorded MCAP bags and generates map snapshots, trajectory overlays and occupancy change diagnostics.

These diagnostics characterize changes in the estimated maps. They do not measure accuracy against a ground truth occupancy grid.

### 4. Visualization

`generate_figures.py` uses the processed results to generate comparison plots, trajectory visualizations, map visualizations and numerical tables.

## Outputs

All generated outputs are stored under `analysis/results/`.

| Output | Contents |
|---|---|
| `trial_summary.csv` | Individual exploration metrics |
| `policy_summary.csv` | Aggregated exploration metrics |
| `timeseries_per_*.csv` | Exploration progress |
| `trajectory_*` | Localization metrics |
| `synchronized_trajectories.csv` | Synchronized and aligned poses |
| `map_*` | Occupancy grid diagnostics |
| `maps/` | Extracted maps and diagnostic images |
| `publication/` | Generated figures and tables |

Generated outputs are excluded from version control.

## Tests

Run the synthetic analysis tests:

```bash
docker compose run --rm dev python3 -m pytest \
  analysis/tests/test_analysis.py \
  analysis/tests/test_trajectory_analysis.py \
  analysis/tests/test_map_analysis.py
```

After generating the benchmark results, run the visualization tests:

```bash
docker compose run --rm dev python3 -m pytest \
  analysis/tests/test_generate_figures.py
```