# `ig_slam_exploration` -- Quickstart

`explorer_node` handles all ROS and Nav2 infrastructure: `/map` subscription, TF (`map -> base_footprint`), Nav2 readiness checks, `ComputePathToPose` path validation, `NavigateToPose` timeouts/cancellation, spatial blacklisting, time budgets, and evaluation logging topics.

**You only write pure Python functions** that pick a goal `(x, y, yaw)`.

## 1. Run It

```bash
# Terminal 1: base simulation + SLAM + Nav2 (headless or GUI)
docker compose run --rm dev ros2 launch ig_slam_bringup base.launch.py headless:=true use_rviz:=false

# Terminal 2: run exploration (reads defaults from ig_slam_bringup/config/experiment.yaml)
docker compose run --rm dev ros2 launch ig_slam_exploration explore.launch.py policy:=temporary_goal
```

Choose `random_walk` for uniform local free cells, `random_frontier` for uniform reachable representatives, `nearest_frontier` for minimum planned length or `info_gain` for estimated unknown area per regularized path length. See [policy details](ig_slam_exploration/policies/README.md).

Optional overrides: `policy_seed:=42`, `experiment_duration_sec:=300.0`, `goal_timeout_sec:=45.0`, `max_goals:=0`, `frontier_diagnostics:=false` (set `true` to log frontier generation and reachability diagnostics; omitting `policy` uses `experiment.yaml`, which defaults to `temporary_goal`).

## 2. Add a New Policy (2 Patterns)

Add your policy module under `ig_slam_exploration/policies/` (with an `__init__.py`) and register it in `POLICIES` in [`ig_slam_exploration/policy_interface.py`](ig_slam_exploration/policy_interface.py).

### Pattern A: Direct goal selection (e.g., `random_walk`)

Use this when your policy picks a goal directly from `ctx.map_msg` without shared frontier detection (`candidate_generator=None`):

```python
def random_walk_policy(ctx: ExplorationContext) -> Optional[Candidate]:
    # Sample from ctx.map_msg using ctx.rng, convert cells via grid_to_map(r, c, ctx.map_msg.info),
    # skip if ctx.is_blacklisted(x, y), and return Candidate(x=x, y=y, yaw=yaw) (or None).
    ...

POLICIES['random_walk'] = PolicySpec(select_goal=random_walk_policy)
```

`ExplorerNode` will validate reachability via `ComputePathToPose` and navigate there.

### Pattern B: Candidate generation + scoring (e.g., `random_frontier`, `nearest_frontier`, `info_gain`)

Use this when multiple policies share frontier detection and want Nav2 path lengths precomputed:

```python
def generate_frontier_candidates(ctx: ExplorationContext) -> List[Candidate]:
    # Detect frontier viewpoints in ctx.map_msg and return List[Candidate(x, y, yaw)].
    ...

def nearest_frontier_policy(ctx: ExplorationContext) -> Optional[Candidate]:
    # ExplorerNode already filtered blacklisted/unreachable candidates and filled c.path_length.
    return min(ctx.candidates, key=lambda c: c.path_length, default=None)

POLICIES['nearest_frontier'] = PolicySpec(
    select_goal=nearest_frontier_policy,
    candidate_generator=generate_frontier_candidates,
)
```

## 3. What You Receive in `ctx: ExplorationContext`

| Field | Meaning |
| --- | --- |
| `ctx.map_msg` | Latest `nav_msgs/OccupancyGrid` (`-1` unknown, `0` free, `100` occupied) |
| `ctx.robot_pose` | `(x, y, yaw)` of `base_footprint` in `map` frame |
| `ctx.rng` | `np.random.Generator` seeded by `policy_seed` (use this, not global `random`) |
| `ctx.is_blacklisted(x, y)` | `True` if `(x, y)` is near a recently failed goal |
| `ctx.candidates` | Reachable `Candidate(x, y, yaw, path_length)` list (when `candidate_generator` is set) |
| `ctx.frontier_stats` | Optional `dict` populated by `candidate_generator` when `frontier_diagnostics:=true` (`None` otherwise) |

Useful helpers in [`grid_utils.py`](ig_slam_exploration/grid_utils.py): `grid_to_map(row, col, map_info)` and `map_to_grid(x, y, map_info)` (both handle cell centers and rotated map origins).

### Input & Return Expectations

- **Guaranteed inputs:** `ctx.map_msg` is non-empty and `ctx.robot_pose` is valid in `map`. When `candidate_generator` is used, `ctx.candidates` passed to `select_goal` is guaranteed non-empty with `c.path_length` (`float`, meters) already populated.
- **Return format:** Return `Candidate(x, y, yaw)` in the **`map` frame** (metres and radians). Direct goals omit path length. Candidate selectors preserve the planned metadata.
- **Blacklist filtering:** In Pattern A (`candidate_generator=None`), check `ctx.is_blacklisted(x, y)` before returning a goal; in Pattern B, `ExplorerNode` filters blacklisted and unreachable candidates before calling `select_goal`.
- **Empty results:** Return `None` (or `[]` from `candidate_generator`) when no valid goal exists; after 5 consecutive empty rounds `ExplorerNode` stops cleanly (termination does not necessarily mean exploration is complete, e.g., remaining areas may be unreachable, blacklisted, or filtered out).

## 4. Good to Know

- Do **not** subscribe to `/ground_truth/*`, create ROS nodes/ActionClients, or sleep inside a policy.
- `latency_ms` in evaluation logs times `candidate_generator` + `select_goal` only, excluding Nav2 planning and navigation (use vectorized NumPy over `ctx.map_msg.data` so policies stay fast).
- Run unit tests anytime with:
  ```bash
  docker compose run --rm dev pytest src/ig_slam_exploration/test -v
  ```
