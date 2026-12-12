"""Tests for uniform selection from the executive's reachable frontiers."""

import subprocess
import sys

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest

from ig_slam_exploration.frontiers import generate_frontier_candidates
from ig_slam_exploration.policies.random_frontier import random_frontier_policy
from ig_slam_exploration.policy_interface import Candidate, ExplorationContext, POLICIES


def _context(lengths, seed=42):
    return ExplorationContext(
        map_msg=OccupancyGrid(),
        robot_pose=(0.0, 0.0, 0.0),
        rng=np.random.default_rng(seed),
        is_blacklisted=lambda x, y: False,
        candidates=[
            Candidate(float(i), -1.0, yaw=0.25, path_length=length)
            for i, length in enumerate(lengths)
        ],
    )


def test_empty_candidates():
    assert random_frontier_policy(_context([])) is None


def test_single_candidate():
    ctx = _context([2.0])
    for _ in range(20):
        assert random_frontier_policy(ctx) is ctx.candidates[0]


def test_returns_original_objects_and_preserves_metadata():
    ctx = _context([1.0, 3.0, 7.0])
    original = [vars(c).copy() for c in ctx.candidates]
    for _ in range(100):
        selected = random_frontier_policy(ctx)
        assert any(selected is c for c in ctx.candidates)
    assert [vars(c) for c in ctx.candidates] == original


def test_reproducible_sequence():
    first = _context([1.0, 2.0, 3.0], seed=123)
    second = _context([1.0, 2.0, 3.0], seed=123)
    assert [random_frontier_policy(first) for _ in range(100)] == [
        random_frontier_policy(second) for _ in range(100)
    ]


def test_advances_context_rng():
    ctx = _context([1.0, 2.0, 3.0])
    before = ctx.rng.bit_generator.state
    for _ in range(10):
        random_frontier_policy(ctx)
    assert ctx.rng.bit_generator.state != before


def test_approximately_uniform():
    ctx = _context([1.0, 2.0, 5.0, 100.0])
    counts = np.zeros(4, dtype=int)
    for _ in range(10000):
        selected = random_frontier_policy(ctx)
        counts[ctx.candidates.index(selected)] += 1
    # Allow a 10% deviation from the expected 2500 selections per candidate.
    assert np.all(np.abs(counts - 2500) <= 250), counts


def test_path_lengths_do_not_affect_selection():
    first = _context([0.1, 2.0, 100.0])
    second = _context([100.0, 0.1, 2.0])
    for _ in range(100):
        assert random_frontier_policy(first).x == random_frontier_policy(second).x


def test_registry():
    spec = POLICIES['random_frontier']
    assert spec.select_goal is random_frontier_policy
    assert spec.candidate_generator is generate_frontier_candidates


@pytest.mark.parametrize('policy_first', [True, False])
def test_import_order_in_fresh_interpreter(policy_first):
    imports = [
        'from ig_slam_exploration.policies.random_frontier import random_frontier_policy',
        'from ig_slam_exploration.policy_interface import POLICIES',
    ]
    if not policy_first:
        imports.reverse()
    imports.append("assert POLICIES['random_frontier'].select_goal is random_frontier_policy")
    subprocess.run([sys.executable, '-c', '\n'.join(imports)], check=True)
