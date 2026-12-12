"""Function-based policy interface for direct and candidate-evaluated exploration policies"""

from dataclasses import dataclass, field
import math
from typing import Callable, Dict, List, Optional, Tuple

from nav_msgs.msg import OccupancyGrid
import numpy as np

from ig_slam_exploration.frontiers import generate_frontier_candidates
from ig_slam_exploration.grid_utils import grid_to_map
from ig_slam_exploration.policies.random_frontier import random_frontier_policy
from ig_slam_exploration.policies.nearest_frontier import nearest_frontier
from ig_slam_exploration.policies.information_gain import information_gain
from ig_slam_exploration.policies.random_walk import random_walk_policy



@dataclass
class Candidate:
    """Navigation destination in the map frame, optionally annotated with planned path length."""

    x: float
    y: float
    yaw: float = 0.0
    path_length: Optional[float] = None


@dataclass
class ExplorationContext:
    """Inputs provided by ExplorerNode to a policy or frontier candidate generator."""

    map_msg: OccupancyGrid
    robot_pose: Tuple[float, float, float]
    rng: np.random.Generator
    is_blacklisted: Callable[[float, float], bool]
    candidates: List[Candidate] = field(default_factory=list)
    # Optional per-generation counters for the executive's diagnostic log.
    frontier_stats: Optional[Dict[str, int]] = None


PolicyFn = Callable[[ExplorationContext], Optional[Candidate]]
CandidateGeneratorFn = Callable[[ExplorationContext], List[Candidate]]


@dataclass(frozen=True)
class PolicySpec:
    """Associates a policy function with an optional shared frontier candidate generator."""

    select_goal: PolicyFn
    candidate_generator: Optional[CandidateGeneratorFn] = None


def temporary_goal_policy(ctx: ExplorationContext) -> Optional[Candidate]:
    """Select a nearby observed free cell with obstacle clearance (validation baseline)."""
    grid = ctx.map_msg
    w = grid.info.width
    h = grid.info.height
    k = 5
    if w <= 2 * k or h <= 2 * k:
        return None

    data = np.asarray(grid.data, dtype=np.int16).reshape((h, w))
    windows = np.lib.stride_tricks.sliding_window_view(data, (2 * k + 1, 2 * k + 1))
    valid_mask = (
        (data[k : h - k, k : w - k] == 0)
        & np.all(windows <= 0, axis=(2, 3))
        & (np.mean(windows == 0, axis=(2, 3)) >= 0.6)
    )
    valid_rc = np.argwhere(valid_mask)
    if len(valid_rc) == 0:
        return None

    rx, ry, _ = ctx.robot_pose
    min_dist = 0.75
    max_dist = 1.5
    target_dist = 1.1

    best: Optional[Candidate] = None
    best_score = float('inf')

    for r_off, c_off in valid_rc:
        gx, gy = grid_to_map(int(r_off + k), int(c_off + k), grid.info)
        dist = math.hypot(gx - rx, gy - ry)
        if not (min_dist <= dist <= max_dist):
            continue
        if ctx.is_blacklisted(gx, gy):
            continue
        score = abs(dist - target_dist)
        if score < best_score:
            best_score = score
            best = Candidate(x=gx, y=gy, yaw=math.atan2(gy - ry, gx - rx))

    return best



POLICIES: Dict[str, PolicySpec] = {
    'temporary_goal': PolicySpec(
        select_goal=temporary_goal_policy,
    ),
    'random_walk': PolicySpec(
        select_goal=random_walk_policy,
    ),
    'random_frontier': PolicySpec(
        select_goal=random_frontier_policy,
        candidate_generator=generate_frontier_candidates,
    ),
    'nearest_frontier': PolicySpec(
        select_goal=nearest_frontier,
        candidate_generator=generate_frontier_candidates,
    ),
    'info_gain': PolicySpec(
        select_goal=information_gain,
        candidate_generator=generate_frontier_candidates,
    ),
}
