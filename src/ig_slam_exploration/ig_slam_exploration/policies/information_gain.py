from __future__ import annotations
from typing import Optional, TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from ig_slam_exploration.policy_interface import (
        ExplorationContext,
        Candidate,
    )

from ig_slam_exploration.grid_utils import map_to_grid
from ig_slam_exploration.raycasting import estimate_information_gain

def information_gain(
    ctx: ExplorationContext,
    epsilon: float = 0.1,
    max_range: float = 3.5,
    num_rays: int = 360,
) -> Optional[Candidate]:
    map_msg = ctx.map_msg #data
    map_info = map_msg.info #h, w, res, orig
    
    map_array = np.array(map_msg.data)
    map_array = np.reshape(map_array, (map_info.height, map_info.width))

    best_candidate = None
    best_util = -float("inf")

    for candidate in ctx.candidates:
        if candidate.path_length is None or candidate.path_length <= 0:
            continue

        start = map_to_grid(candidate.x, candidate.y, map_info)

        if start is None:
            continue
        
        ig = estimate_information_gain(
            map_array, start, map_info.resolution, max_range, num_rays
        )

        utility = ig / (candidate.path_length + epsilon)

        if utility > best_util:
            best_util = utility
            best_candidate = candidate

    return best_candidate