from __future__ import annotations
from typing import Optional, TYPE_CHECKING

if TYPE_CHECKING:
    from ig_slam_exploration.policy_interface import (
        ExplorationContext,
        Candidate,
    )


def nearest_frontier(ctx: ExplorationContext) -> Optional[Candidate]:
    """Returns the reachable frontier with the shortest navigation path.
        ExplorationContext provides candidates IF they exist.
        They MAY not exist if:
            - The map has been completely explored.
            - All frontiers are ineligible by size, clearance or blacklist
            - Nav2 doesn't have a valid path
        The function checks if there's any eligible candidate,
        if its path is valid (not None) and returns the minimal.
        In theory, there must be at least one since ExplorerNode already handles
        these situations before calling a policy.
    """

    candidates = ctx.candidates

    candidates = [c for c in candidates if c.path_length is not None]

    if not candidates:
        return None

    return min(candidates, key=lambda c: c.path_length)