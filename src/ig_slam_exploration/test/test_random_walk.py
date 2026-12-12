"""Direct-goal random walk on synthetic occupancy grids."""

import math
import subprocess
import sys

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest

from ig_slam_exploration.policies.random_walk import random_walk_policy
from ig_slam_exploration.policy_interface import Candidate, ExplorationContext, POLICIES


def _context(rows, *, resolution=0.25, origin=None, yaw=0.0, robot=(0.0, 0.0), seed=42):
    grid = OccupancyGrid()
    info = grid.info
    info.height, info.width = len(rows), len(rows[0])
    info.resolution = resolution
    if origin is None:
        origin = (-info.resolution / 2, -info.resolution / 2)
    info.origin.position.x, info.origin.position.y = origin
    info.origin.orientation.z = math.sin(yaw / 2)
    info.origin.orientation.w = math.cos(yaw / 2)
    grid.data = [value for row in rows for value in row]
    return ExplorationContext(
        map_msg=grid, robot_pose=(*robot, 0.0), rng=np.random.default_rng(seed),
        is_blacklisted=lambda x, y: False,
    )


@pytest.mark.parametrize('value', [-1, 100, 50])
def test_only_known_free_cells_allowed(value):
    assert random_walk_policy(_context([[value] * 8])) is None


def test_small_initial_map_has_no_fallback():
    assert random_walk_policy(_context([[0] * 3 for _ in range(3)])) is None


@pytest.mark.parametrize('distance', [0.5, 0.749, 1.501, 2.0])
def test_outside_distance_range(distance):
    assert random_walk_policy(_context([[0]], robot=(-distance, 0.0))) is None


@pytest.mark.parametrize('distance', [0.75, 1.0, 1.5])
def test_single_cell_and_inclusive_boundaries(distance):
    ctx = _context([[0]], robot=(-distance, 0.0))
    assert random_walk_policy(ctx) == Candidate(x=0.0, y=0.0, yaw=0.0)


def test_clearance_includes_obstacles_outside_sampling_window():
    # Free cells at 1.375 and 1.50 m, obstacle at 1.625 m.
    ctx = _context([[-1] * 11 + [0, 0, 100]], resolution=0.125)
    for _ in range(20):
        assert random_walk_policy(ctx).x == 1.375


def test_blacklist_partial_and_total():
    ctx = _context([[0] * 7])
    ctx.is_blacklisted = lambda x, y: x != 1.25
    assert random_walk_policy(ctx).x == 1.25
    ctx.is_blacklisted = lambda x, y: True
    assert random_walk_policy(ctx) is None


@pytest.mark.parametrize('resolution, index', [(0.05, 20), (0.125, 8), (0.25, 4)])
def test_resolution_and_translated_origin(resolution, index):
    ctx = _context([[-1] * index + [0]], resolution=resolution,
                   origin=(3.0 - resolution / 2, -2.0 - resolution / 2), robot=(3.0, -2.0))
    goal = random_walk_policy(ctx)
    assert (goal.x, goal.y) == pytest.approx((4.0, -2.0))


def test_rotated_origin_and_yaw():
    ctx = _context([[-1] * 5, [-1] * 4 + [0]], origin=(2.125, -1.125),
                   yaw=math.pi / 2, robot=(2.0, -1.0))
    goal = random_walk_policy(ctx)
    assert (goal.x, goal.y) == pytest.approx((1.75, 0.0))
    assert goal.yaw == pytest.approx(math.atan2(1.0, -0.25))


def test_window_offsets_when_robot_inside_large_map():
    rows = [[-1] * 25 for _ in range(25)]
    rows[10][8] = 0
    ctx = _context(rows, robot=(3.0, 3.0))
    goal = random_walk_policy(ctx)
    assert (goal.x, goal.y) == (2.0, 2.5)
    assert goal.yaw == pytest.approx(math.atan2(-0.5, -1.0))


def test_same_seed_same_sequence():
    a = _context([[0] * 7], seed=123)
    b = _context([[0] * 7], seed=123)
    assert [random_walk_policy(a) for _ in range(50)] == [
        random_walk_policy(b) for _ in range(50)
    ]


def test_advances_supplied_generator():
    ctx = _context([[0] * 7])
    before = ctx.rng.bit_generator.state
    for _ in range(10):
        random_walk_policy(ctx)
    assert ctx.rng.bit_generator.state != before


def test_uniform_over_cells_including_multiple_on_one_heading():
    rows = [[0] * 6] + [[-1] * 6 for _ in range(3)]
    rows[3][0] = 0
    counts = {(0.75, 0.0): 0, (1.0, 0.0): 0, (1.25, 0.0): 0, (0.0, 0.75): 0}
    ctx = _context(rows)
    for _ in range(10000):
        goal = random_walk_policy(ctx)
        counts[goal.x, goal.y] += 1
    assert all(2250 <= count <= 2750 for count in counts.values()), counts


def test_direct_goal_registration():
    spec = POLICIES['random_walk']
    assert spec.select_goal is random_walk_policy
    assert spec.candidate_generator is None
    goal = spec.select_goal(_context([[0] * 7]))
    assert isinstance(goal, Candidate)
    assert goal.path_length is None


@pytest.mark.parametrize('policy_first', [True, False])
def test_import_order(policy_first):
    imports = [
        'from ig_slam_exploration.policies.random_walk import random_walk_policy',
        'from ig_slam_exploration.policy_interface import POLICIES',
    ]
    if not policy_first:
        imports.reverse()
    imports.append("assert POLICIES['random_walk'].select_goal is random_walk_policy")
    subprocess.run([sys.executable, '-c', '\n'.join(imports)], check=True)
