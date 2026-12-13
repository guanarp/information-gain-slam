# House SLAM benchmark publication package

From the repository root with Python 3, NumPy, PyYAML and Matplotlib installed, run

```bash
python3 analysis/generate_figures.py
python3 -m pytest -q analysis/tests/test_generate_figures.py
```

No ROS installation is required. Keep analysis/README.md for the benchmark revision, the
manifest, Parts 1–3 results including the extracted NPZs, and
`runs/house_nearest_frontier_seed44_trial01/metrics.csv` for native logger timestamps in F11.
Only this publication directory is written. [Figure index](FIGURE_INDEX.md) links
43 figures in 300 dpi PNG and PDF with vector text and native raster maps.
The tables directory supplies Markdown, formatted CSV and LaTeX table* fragments
(requires graphicx and booktabs). For precise numerical reuse consult the original CSVs.

## Reading the comparisons

T01 records settings. T02 and T03 summarize exploration and localization with equal
trial weights. T04 gives individual trials. T05 uses synchronized consecutive steps
for position jumps and absolute yaw at the event. A dash means unavailable or
inapplicable. A numeric zero indicates a measured zero. The second nearest-frontier
jump has no eligible subsequent grid and appears only in the event table.

Gray, blue, teal and purple denote random walk, random frontier, nearest frontier
and information gain. Circle, square and triangle identify seeds 42, 43, 44
in trial comparisons. Diamonds and bars represent arithmetic means and one sample SD
(ddof=1). Symmetric SD can extend below zero without implying negative RMSE.
There are only 3 trials per policy in one world. Comparisons are descriptive.
Route, duration and structure encountered can all affect localization.

Known area counts free and occupied cells times cell area. Net area subtracts
the initial area and can decrease. Efficiency divides net area by ground-truth
distance. Active and fixed rates divide by event duration and 300 seconds respectively.
F01 uses every Part 1 second, including constant values after early stops.
F01b marks exact early endpoints. F02 follows each trial in time order up to its
actual endpoint. F13 omits carried observations. Policy latency includes generation
and selection for frontier policies and selection for direct goals. It excludes
asynchronous Nav2 planning, waiting and execution. Of 411 selections,
382 succeeded, 16 timed out, 7 aborted and 6 were canceled at budget.
Trial success divides successes by successes plus timeouts and aborts.

## Frames and time

Initial alignment fixes a proper planar rigid transform at the first synchronized
pose. Whole alignment retrospectively minimizes squared position residuals with
one rigid transform. ATE uses planar residual norms. RPE uses the inverse of ground
truth relative motion composed with estimated relative motion. Errors stop at
the last supported sample. World-coordinate plots use initial alignment only.
Orange dashed paths are ground truth. Map overlays stop at the grid header.
F10_all omits paths to keep walls visible. F10 times are absolute simulation
headers. F11 and F11b subtract exploration start from each header, logger tick
and pose timestamp. The logger step holds the last tick until the next tick.

NPZ row zero is at the bottom. Cell edges undergo resolution scaling, grid
origin rotation and translation, then the fixed initial map-to-world transform.
Equal world scales and categorical rendering preserve unknown (-1), free (0)
and occupied (100). Light gray outside the grid indicates no grid support.
No trustworthy reference occupancy map was established. Observed area cannot
measure geometric accuracy. Random walk seed 44 ends at
11.9300 m² by logger and 12.1575 m²
by last eligible grid. F03 and the performance tables use the logger convention.
