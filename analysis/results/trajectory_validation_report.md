# Trajectory validation

Grid 0.1 s, maximum interpolation gap 0.25 s. All times are simulation seconds.
Raw counts include the entire CSV. Window counts exclude startup and post-termination.
Coverage is accepted ticks / proposed overlap ticks. The summary also reports the
fraction of the experiment spanned by the first and last synchronized samples.

| Policy | Seed | Est raw / window | GT raw / window | GT Hz | Max gaps E / G (ms) | Overlap (absolute s) | Sync | Rejected | Coverage |
|---|---:|---:|---:|---:|---:|---|---:|---:|---:|
| random_walk | 42 | 8970 / 3001 | 98024 / 33352 | 111.14 | 100.0 / 14.0 | 9.580–309.580 | 3001 | 0 | 100.000% |
| random_walk | 43 | 3352 / 3000 | 37407 / 33379 | 111.26 | 100.0 / 14.0 | 9.880–309.780 | 3000 | 0 | 100.000% |
| random_walk | 44 | 3129 / 3001 | 34901 / 33313 | 111.01 | 100.0 / 14.0 | 7.880–307.880 | 3001 | 0 | 100.000% |
| random_frontier | 42 | 4480 / 3001 | 49409 / 33083 | 110.24 | 100.0 / 14.0 | 8.080–308.080 | 3001 | 0 | 100.000% |
| random_frontier | 43 | 3520 / 3001 | 38855 / 33090 | 110.26 | 100.0 / 14.0 | 6.680–306.680 | 3001 | 0 | 100.000% |
| random_frontier | 44 | 3269 / 2975 | 36246 / 32783 | 110.20 | 100.0 / 14.0 | 7.780–305.180 | 2975 | 0 | 100.000% |
| nearest_frontier | 42 | 4278 / 3001 | 47478 / 33305 | 110.98 | 100.0 / 13.0 | 9.880–309.880 | 3001 | 0 | 100.000% |
| nearest_frontier | 43 | 4510 / 2123 | 31289 / 14438 | 68.00 | 100.0 / 20.0 | 5.880–218.080 | 2123 | 0 | 100.000% |
| nearest_frontier | 44 | 6657 / 2912 | 46243 / 20069 | 68.92 | 100.0 / 21.0 | 13.580–304.680 | 2912 | 0 | 100.000% |
| info_gain | 42 | 5449 / 3001 | 37597 / 20904 | 69.66 | 100.0 / 20.0 | 14.080–314.080 | 3001 | 0 | 100.000% |
| info_gain | 43 | 1840 / 1154 | 12870 / 7982 | 69.16 | 100.0 / 19.0 | 10.880–126.180 | 1154 | 0 | 100.000% |
| info_gain | 44 | 2441 / 1895 | 26279 / 20746 | 109.49 | 100.0 / 17.0 | 14.380–203.780 | 1895 | 0 | 100.000% |

## Input notes

- info_gain 44 — ground_truth.csv has 5 repeated timestamps outside the window (14.103–14.123 s)

## Estimated steps above 0.5 m

Steps use adjacent supported ticks. Position errors here use initial alignment.
These comparisons flag changes in the estimate, without identifying a cause.

| Trial | Elapsed end s | Est step m | GT step m | Error before m | Error after m |
|---|---:|---:|---:|---:|---:|
| random_frontier 44 | 282.88 | 2.46976 | 0.00844 | 0.0641 | 2.4401 |
| nearest_frontier 44 | 209.08 | 2.31943 | 0.00065 | 0.0188 | 2.3253 |
| nearest_frontier 44 | 290.78 | 1.48666 | 0.00010 | 1.8402 | 0.3537 |

## Peak and sustained discrepancies

RMSE columns are positional ATE in meters. Peak errors use initial alignment.
Yaw counts use wrapped absolute errors. Step maxima compare adjacent poses in each stream.
Large corrections and yaw errors remain included. No pose is removed based on error.

| Trial | Initial RMSE | Whole RMSE | Peak m | At s | Peak yaw ° | At s | Ticks over 30° | Max est step ° | Max GT step ° |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| random_walk 42 | 0.0267 | 0.0254 | 0.1683 | 36.48 | 28.11 | 126.78 | 0 | 18.21 | 8.65 |
| random_walk 43 | 0.0261 | 0.0248 | 0.1497 | 150.98 | 25.24 | 34.28 | 0 | 15.08 | 8.65 |
| random_walk 44 | 0.0246 | 0.0241 | 0.1860 | 252.18 | 27.14 | 5.78 | 0 | 18.35 | 8.65 |
| random_frontier 42 | 0.0743 | 0.0511 | 0.1907 | 234.98 | 35.23 | 39.08 | 72 | 23.80 | 8.60 |
| random_frontier 43 | 0.2821 | 0.0820 | 0.5049 | 295.88 | 69.65 | 300.08 | 124 | 19.42 | 8.65 |
| random_frontier 44 | 0.5492 | 0.5305 | 2.4983 | 293.08 | 31.94 | 283.58 | 3 | 19.90 | 8.65 |
| nearest_frontier 42 | 0.0861 | 0.0616 | 0.2203 | 86.48 | 28.74 | 235.48 | 0 | 14.28 | 8.65 |
| nearest_frontier 43 | 0.0989 | 0.0697 | 0.3084 | 177.88 | 28.39 | 177.18 | 0 | 16.97 | 8.56 |
| nearest_frontier 44 | 1.0120 | 0.8578 | 2.3455 | 215.48 | 35.11 | 279.38 | 2 | 15.95 | 8.65 |
| info_gain 42 | 0.0278 | 0.0272 | 0.1670 | 195.98 | 31.03 | 195.28 | 9 | 14.90 | 8.61 |
| info_gain 43 | 0.5522 | 0.4946 | 2.4549 | 113.88 | 114.20 | 89.48 | 330 | 21.00 | 8.56 |
| info_gain 44 | 0.3453 | 0.2301 | 0.9959 | 162.08 | 110.36 | 150.08 | 199 | 21.00 | 8.64 |

See the [trajectory methodology](../README.md#part-2--trajectory-accuracy) for frame, sampling and alignment limitations.
