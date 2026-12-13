# Validation of 12 formal house trials

All configurations matched the manifest. All four CSV schemas, event pairs, pose streams,
bag metadata counts and MCAP signatures passed structural checks. No bag messages were decoded.
There were 411 paired attempts, including
6 cancellations at budget termination.
5 trials ended before 300 s. Exact duplicate
termination rows were collapsed in memory. The original data is unchanged.

| Policy | Seed | Duration s | End reason | Extra ends | Bag messages | First metric lag s | Last metric lag s | GT − logged m | Matched Δ m | Area drops | Notes |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---|
| random_walk | 42 | 300.100 | time_budget_reached | 0 | 1057614 | 0.500 | 0.600 | +0.16203 | +0.01740 | 2 | OK |
| random_walk | 43 | 300.000 | time_budget_reached | 0 | 394156 | 0.200 | 0.800 | +0.12012 | +0.01723 | 0 | OK |
| random_walk | 44 | 300.100 | time_budget_reached | 1 | 368945 | 0.200 | 0.900 | +0.14784 | +0.01524 | 0 | OK |
| random_frontier | 42 | 300.100 | time_budget_reached | 1 | 528644 | 0.000 | 0.100 | +0.01528 | +0.01528 | 2 | OK |
| random_frontier | 43 | 300.100 | time_budget_reached | 1 | 415223 | 0.400 | 0.700 | +0.11581 | +0.02755 | 0 | OK |
| random_frontier | 44 | 297.500 | no_frontiers_remaining | 0 | 385138 | 0.300 | 0.200 | +0.02055 | +0.01565 | 6 | OK |
| nearest_frontier | 42 | 300.100 | time_budget_reached | 1 | 504830 | 0.200 | 0.900 | +0.01806 | +0.01787 | 2 | OK |
| nearest_frontier | 43 | 212.300 | no_frontiers_remaining | 0 | 513646 | 0.200 | 0.100 | +0.01060 | +0.00997 | 1 | OK |
| nearest_frontier | 44 | 291.200 | no_frontiers_remaining | 0 | 754898 | 0.500 | 0.700 | +0.06523 | +0.00673 | 5 | OK |
| info_gain | 42 | 300.100 | time_budget_reached | 1 | 618064 | 0.000 | 0.100 | +0.02938 | +0.00739 | 4 | OK |
| info_gain | 43 | 115.400 | no_frontiers_remaining | 0 | 204399 | 0.200 | 0.200 | +0.00200 | +0.00200 | 1 | OK |
| info_gain | 44 | 189.500 | no_frontiers_remaining | 0 | 281584 | 0.700 | 0.800 | +0.07685 | +0.01389 | 0 | ground_truth.csv has 5 repeated timestamps outside the window (14.103–14.123 s) |

## Distance reconciliation

GT − logged compares the full in-window planar trajectory with the change between
first and last in-window metrics. Matched Δ restricts the same trajectory to those metric
timestamps by linear interpolation of cumulative length, clamped to available samples.
The change between columns measures the contribution of unmatched observation times.
The residual can include asynchronous sampling, four-decimal logging, and the ground-truth
publisher's 0.0001 m motion deadband and 2 m jump rejection. No correction was imposed.
Area drops are counts of negative consecutive changes, all retained. See the [method](../README.md).
