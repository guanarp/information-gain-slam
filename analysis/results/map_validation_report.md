# House occupancy-grid extraction audit

12 completed runs, 9099 decoded maps, 5914 inside both time bounds and 131 snapshot requests saved.
Failures: none.

## Time and area checks

Header and preceding bag /clock must both lie inside the event window. Storage times are epoch-scale nanoseconds. Clock lag is preceding /clock minus header, not network latency. Counts use known cells only, without counting unknown parts of the rectangular grid.

| Run | Decoded / valid | First / last header s | Clock lag min–max ms | Final size | Known m² | Logger final m² | Matching / comparable ticks |
|---|---:|---:|---:|---:|---:|---:|---:|
| random_walk 42 | 1808 / 630 | 9.700 / 309.400 | 35–134 | 152 × 113 | 23.5700 | 23.5700 | 300 / 300 |
| random_walk 43 | 697 / 634 | 10.200 / 309.600 | 35–135 | 123 × 87 | 12.7675 | 12.7675 | 299 / 299 |
| random_walk 44 | 647 / 630 | 7.800 / 307.700 | 33–134 | 119 × 87 | 12.1575 | 11.9300 | 300 / 300 |
| random_frontier 42 | 922 / 623 | 8.300 / 307.500 | 35–135 | 224 × 194 | 46.2875 | 46.2875 | 300 / 300 |
| random_frontier 43 | 724 / 624 | 6.600 / 306.100 | 35–134 | 159 × 214 | 50.9350 | 50.9350 | 300 / 300 |
| random_frontier 44 | 671 / 618 | 7.700 / 304.700 | 35–135 | 202 × 210 | 54.6225 | 54.6225 | 298 / 298 |
| nearest_frontier 42 | 891 / 630 | 10.100 / 309.800 | 34–135 | 298 × 219 | 92.4575 | 92.4575 | 298 / 299 |
| nearest_frontier 43 | 547 / 256 | 6.000 / 217.200 | 35–134 | 153 × 213 | 50.0850 | 50.0850 | 212 / 212 |
| nearest_frontier 44 | 818 / 358 | 13.600 / 303.900 | 35–134 | 296 × 189 | 83.3700 | 83.3700 | 290 / 291 |
| info_gain 42 | 664 / 377 | 14.000 / 313.200 | 35–135 | 299 × 184 | 87.7075 | 87.7075 | 300 / 300 |
| info_gain 43 | 225 / 143 | 11.300 / 125.900 | 35–134 | 198 × 218 | 54.2000 | 54.2000 | 115 / 115 |
| info_gain 44 | 485 / 391 | 14.900 / 203.500 | 35–134 | 185 × 218 | 55.7900 | 55.7900 | 189 / 189 |

Recorded values: ['-1 0 100']. Resolution(s) in meters: ['0.05000000074505806'].
112 of 131 requested snapshots match the nearest in-window logger row by known-cell count. This comparison may use a logger tick before the selected map was available. The timer samples the latest received map, without storing its header.

Using the most recent map by associated /clock instead, 3201 of 3203 supported timer ticks agree. 6 ticks precede the first supported map. At the following mismatches compare the preceding map, since equal simulation times cannot resolve callback order.

- random_walk 44 — final grid differs from last metric by +0.2275 m². See the header and timer times in the snapshot CSV.
- nearest_frontier 42 — 252.000s logger=26078 latest=26395 clock=252.000s preceding=26078
- nearest_frontier 44 — 140.000s logger=24239 latest=24277 clock=140.000s preceding=24239

### Excluded late publications

The following map headers met the event cutoff, but the recorded simulation clock had already advanced past it. Values here document exclusion only.

| Run | Header s | Clock s | End s | Excluded area m² |
|---|---:|---:|---:|---:|
| random_frontier 42 | 308.000 | 308.107 | 308.100 | 46.2875 |
| random_frontier 43 | 306.600 | 306.706 | 306.700 | 50.9350 |
| random_frontier 44 | 305.200 | 305.334 | 305.200 | 54.6225 |
| nearest_frontier 43 | 218.000 | 218.134 | 218.100 | 50.0850 |
| nearest_frontier 44 | 304.700 | 304.735 | 304.700 | 77.2250 |
| info_gain 42 | 314.000 | 314.112 | 314.100 | 87.7075 |

## Localization events

Times below are elapsed for events and absolute simulation times for map headers. Blank sides have no supported observation. See map_event_summary.csv for aligned poses, dimensions, origin changes and sampled cell transitions.

| Run | Event | Elapsed s | Before header s | After header s | Change m² |
|---|---|---:|---:|---:|---:|
| random_frontier 44 | position_jump_1 | 282.88 | 290.4000 | 290.8000 | 0.0000 |
| nearest_frontier 44 | position_jump_1 | 209.08 | 222.1000 | 222.9000 | -9.3800 |
| nearest_frontier 44 | position_jump_2 | 290.78 | 303.9000 | unavailable | unavailable |
| info_gain 43 | peak_yaw | 89.48 | 99.6000 | 100.4000 | 0.0000 |
| info_gain 44 | peak_yaw | 150.08 | 163.8000 | 164.8000 | 0.0000 |

### Visual inspection of the formal recordings

- Random frontier 44 has parallel dark bands in the upper room. The shape and area already changed one publication before the closest pair. See the extra context image.
- Nearest frontier 44 shows a narrower extent and doubled near-vertical bands after the first jump. The last in-window map still shows parallel traces. No valid map follows the second jump, so recovery of map geometry cannot be established.
- Information gain 43 and 44 show oblique traces near the lower room before and after the yaw peaks. The nearest pairs do not show a new wall at either peak.
- Temporal proximity does not identify scan matching, loop closure or doorway effects.

## Reference limitation

No verified reference raster was found. The house visual meshes and collision proxies differ and the bags lack a runtime house-geometry snapshot. The diagnostics measure observed area and changes in SLAM output only. See [methodology](../README.md#part-3--occupancy-maps).
