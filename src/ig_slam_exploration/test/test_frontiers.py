"""Shared frontier eligibility on synthetic rows of free cells bordering unknown space."""

import math

from nav_msgs.msg import OccupancyGrid
import numpy as np
import pytest

from ig_slam_exploration.frontiers import generate_frontier_candidates
from ig_slam_exploration.policy_interface import ExplorationContext


def _context(row, robot=(0.0, 0.0), resolution=0.05, origin=None, yaw=0.0):
    grid = OccupancyGrid()
    info = grid.info
    info.width, info.height = len(row), 2
    info.resolution = resolution
    # By default cell (0, 0) is centered at map (0, 0).
    if origin is None:
        origin = (-info.resolution / 2, -info.resolution / 2)
    info.origin.position.x, info.origin.position.y = origin
    info.origin.orientation.z = math.sin(yaw / 2)
    info.origin.orientation.w = math.cos(yaw / 2)
    grid.data = row + [-1] * len(row)
    return ExplorationContext(
        map_msg=grid,
        robot_pose=(*robot, 0.0),
        rng=np.random.default_rng(42),
        is_blacklisted=lambda x, y: False,
    )


def test_all_nearby_cells_excluded():
    ctx = _context([0] * 5)
    assert generate_frontier_candidates(ctx) == []


def test_far_cluster_remains_eligible():
    ctx = _context([0] * 5, robot=(-0.4, 0.0))
    goal, = generate_frontier_candidates(ctx)
    assert (goal.x, goal.y) == pytest.approx((0.1, 0.0))


def test_exact_minimum_distance_is_inclusive():
    # Only the first cell is at 0.30 m. All others are strictly closer.
    ctx = _context([0] * 4, robot=(0.30, 0.0), resolution=0.125)
    goal, = generate_frontier_candidates(ctx)
    assert (goal.x, goal.y) == (0.0, 0.0)


@pytest.mark.parametrize('resolution', [0.05, 0.10, 0.125])
def test_mixed_cluster_reselects_farther_representative(resolution):
    ctx = _context([0] * 9, robot=(4 * resolution, -0.24), resolution=resolution)
    original, = generate_frontier_candidates(ctx, min_robot_distance=0.0)
    assert original.x == pytest.approx(4 * resolution)
    goal, = generate_frontier_candidates(ctx)
    assert math.dist((goal.x, goal.y), ctx.robot_pose[:2]) >= 0.30


def test_other_cluster_and_filter_counts():
    ctx = _context([0] * 4 + [-1] * 4 + [0] * 5)
    ctx.frontier_stats = {}
    goal, = generate_frontier_candidates(ctx)
    assert goal.x == pytest.approx(0.5)
    assert ctx.frontier_stats == dict(frontier_cells=9, clusters=2, too_close=4)


def test_obstacle_clearance_still_applies():
    ctx = _context([100] + [0] * 4, robot=(-1.0, 0.0))
    assert generate_frontier_candidates(ctx) == []
    assert len(generate_frontier_candidates(ctx, min_clearance=0.0)) == 1


def test_blacklist_still_applies():
    ctx = _context([0] * 5, robot=(-1.0, 0.0))
    ctx.is_blacklisted = lambda x, y: x < 0.19
    goal, = generate_frontier_candidates(ctx)
    assert goal.x == pytest.approx(0.2)


def test_rotated_origin_uses_map_frame():
    # With a quarter turn the cell centers run from (2, 1) to (2, 1.5).
    ctx = _context([0] * 5, robot=(2.0, 1.0), resolution=0.125,
                   origin=(2.0625, 0.9375), yaw=math.pi / 2)
    goal, = generate_frontier_candidates(ctx)
    assert goal.x == pytest.approx(2.0)
    assert goal.y >= 1.30


@pytest.mark.parametrize('distance', [-0.01, math.inf, -math.inf, math.nan])
def test_invalid_minimum_distance(distance):
    with pytest.raises(ValueError, match='min_robot_distance'):
        generate_frontier_candidates(_context([0] * 5), min_robot_distance=distance)


def test_zero_allows_representative_at_robot_position():
    ctx = _context([0] * 5, robot=(0.25, 0.0), resolution=0.125)
    goal, = generate_frontier_candidates(ctx, min_robot_distance=0.0)
    assert (goal.x, goal.y) == ctx.robot_pose[:2]


def test_house_repeated_goal_regression():
    robot = (-1.24895898, -0.85637108)
    destination = (-1.33656966, -1.02639647)
    # Center a synthetic five-cell cluster on the measured destination.
    origin = (destination[0] - 0.125, destination[1] - 0.025)
    ctx = _context([0] * 5, robot=robot, origin=origin)
    goal, = generate_frontier_candidates(ctx, min_robot_distance=0.0)
    assert (goal.x, goal.y) == pytest.approx(destination)
    assert math.dist(robot, (goal.x, goal.y)) == pytest.approx(0.19127, abs=1e-5)
    assert generate_frontier_candidates(ctx) == []
