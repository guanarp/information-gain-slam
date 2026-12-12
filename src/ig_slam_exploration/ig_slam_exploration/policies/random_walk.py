"""Local random walk over known free cell centers."""

from __future__ import annotations

import math
from typing import TYPE_CHECKING, Optional

import numpy as np

from ig_slam_exploration.frontiers import get_clearance_map
from ig_slam_exploration.grid_utils import grid_to_map, map_to_grid

if TYPE_CHECKING:
    from ig_slam_exploration.policy_interface import Candidate, ExplorationContext


_MIN_DISTANCE_M = 0.75
_MAX_DISTANCE_M = 1.50
_MIN_CLEARANCE_M = 0.25


def random_walk_policy(ctx: ExplorationContext) -> Optional[Candidate]:
    """Sample uniformly among local free cells, leaving reachability to Nav2."""
    from ig_slam_exploration.policy_interface import Candidate

    info = ctx.map_msg.info
    grid = np.asarray(ctx.map_msg.data).reshape(info.height, info.width)
    rx, ry, _ = ctx.robot_pose
    clearance = get_clearance_map(grid, info.resolution)
    eligible = (grid == 0) & (clearance >= _MIN_CLEARANCE_M)

    # Limit coordinate conversions to a square enclosing the search radius.
    # If the robot is outside the current grid, check the full mask.
    row0 = col0 = 0
    center = map_to_grid(rx, ry, info)
    if center is not None:
        row, col = center
        radius = math.ceil(_MAX_DISTANCE_M / info.resolution)
        row0, col0 = max(0, row - radius), max(0, col - radius)
        eligible = eligible[row0:row + radius + 1, col0:col + radius + 1]

    destinations = []
    for i, j in np.argwhere(eligible):
        x, y = grid_to_map(row0 + int(i), col0 + int(j), info)
        if not _MIN_DISTANCE_M <= math.hypot(x - rx, y - ry) <= _MAX_DISTANCE_M:
            continue
        if not ctx.is_blacklisted(x, y):
            destinations.append((x, y))

    if not destinations:
        return None
    x, y = destinations[ctx.rng.integers(len(destinations))]
    return Candidate(x=x, y=y, yaw=math.atan2(y - ry, x - rx))
