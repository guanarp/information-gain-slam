"""Uniform random selection among reachable frontier candidates."""

from __future__ import annotations

from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from ig_slam_exploration.policy_interface import Candidate, ExplorationContext


def random_frontier_policy(ctx: ExplorationContext) -> Optional[Candidate]:
    """Choose a reachable frontier uniformly, preserving its planned path metadata."""
    if not ctx.candidates:
        return None
    index = ctx.rng.integers(len(ctx.candidates))
    return ctx.candidates[index]
