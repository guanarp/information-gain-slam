from __future__ import annotations

import math
from collections import deque, OrderedDict
from typing import TYPE_CHECKING

import numpy as np
from scipy.ndimage import distance_transform_edt

from ig_slam_exploration.grid_utils import grid_to_map

if TYPE_CHECKING:
    from ig_slam_exploration.policy_interface import (
        ExplorationContext,
        Candidate,
    )

def detect_frontiers(grid: np.ndarray) -> np.ndarray:
    """Identify free space bordering unknown space.
        
        SLAM provies grid with values:{
        -1: Unknown,
        0 : free grid,
        100: occupied
        }
        If any neighbour (4 connectivity-wise) of a free cell 
        is unknown we define the free cell as a frontier.

        Returns Boolean mask of frontier cells
    """
    free_mask = grid == 0 
    unknown_mask = grid == -1

    neighbor_mask = np.zeros_like(unknown_mask)

    # Below neighbour
    neighbor_mask[:-1, :] |= unknown_mask[1:, :]

    # Above neigh
    neighbor_mask[1:, :] |= unknown_mask[:-1, :]

    # Right 
    neighbor_mask[:, :-1] |= unknown_mask[:, 1:]

    # left 
    neighbor_mask[:, 1:] |= unknown_mask[:, :-1]

    # frontier = free AND neigh = unknw
    return free_mask & neighbor_mask

def cluster_frontiers_cells(frontier_mask: np.ndarray) -> list[list[tuple[int, int]]]:
    """ Group neighboring (8 connectivity) frontier cells into clusters
        returns list of clusters of (row, col) coordinates
    """
    frontier_coords = np.argwhere(frontier_mask)

    # We are actually using OrderedDict as an "OrderedSet", each value is None
    not_visited = OrderedDict.fromkeys(
        tuple(cell) for cell in frontier_coords
    )

    clusters = []

    neighbors = [
        (-1, -1), (-1, 0), (-1, 1), ( 0, -1), ( 0, 1), 
        ( 1, -1), ( 1, 0), ( 1, 1),
    ]

    # We are actually doing C different BFS here where C is the number of disjoint clusters
    while not_visited:
        start, _ = not_visited.popitem(last=False)
        queue = deque([start])
        curr_cluster = []
        
        while queue:
            i, j = queue.popleft()
            curr_cluster.append((i,j))
            for di,dj in neighbors:
                neigh = (i + di, j + dj)

                if neigh in not_visited:
                    del not_visited[neigh]
                    queue.append(neigh)
        
        clusters.append(curr_cluster)

    return clusters

def get_frontier_center(cluster: list[tuple[int, int]]) -> tuple[int, int]:
    """Return the cluster cell closest to its centroid."""
    
    cells = np.array(cluster)
    centroid = cells.mean(axis=0)

    # Get the smallest distance, its index and return that cell
    distances = np.linalg.norm(cells - centroid, axis=1)

    idx = np.argmin(distances)

    return tuple(cells[idx])

def get_clearance_map(grid: np.ndarray, res: float) -> np.ndarray: 
    """Returns the distance to nearest known obstacle in meters
        distance_transform_edt() computes the distance this rules:
            - If value is 0 this is a cell from which distances are measured
            - If value is 1 this is a cell whose distance we calculate

    """
    if not np.isfinite(res) or res <= 0:
        raise ValueError("Map resolution must be positive and finite.")

    obstacle_mask = grid == 100 # Gives True for obstacles

    if not np.any(obstacle_mask):
            return np.full(grid.shape, np.inf)
    
    obstacle_mask = ~obstacle_mask # Turns to false

    # sampling converts distance into meters
    clearance = distance_transform_edt(obstacle_mask, sampling=res)

    return clearance

def generate_frontier_candidates(
        ctx: ExplorationContext,
        min_cluster_size: int = 4,
        min_clearance: float = 0.25,
        min_robot_distance: float = 0.30,
) -> list[Candidate]:
    """Choose representatives from cells at least min_robot_distance meters away."""
    if not math.isfinite(min_robot_distance) or min_robot_distance < 0.0:
        raise ValueError("min_robot_distance must be finite and nonnegative.")

    from ig_slam_exploration.policy_interface import Candidate

    map_msg = ctx.map_msg #data
    map_info = map_msg.info #h, w, res, orig

    map_array = np.array(map_msg.data)
    map_array = np.reshape(map_array, (map_info.height, map_info.width))

    frontier_mask = detect_frontiers(map_array)
    clusters = cluster_frontiers_cells(frontier_mask)
    
    clearance = get_clearance_map(map_array, map_info.resolution)

    candidates = []

    too_close = 0
    robot_x, robot_y, _ = ctx.robot_pose

    for cluster in clusters:

        # Discard small clusters
        if len(cluster) < min_cluster_size:
            continue    

        cells = np.array(cluster)

        clearances = clearance[cells[:, 0], cells[:, 1]]
        # check for cells that are at least min_clearance away from obstacles
        safe_cells = cells[clearances >= min_clearance]

        if len(safe_cells) == 0:
            continue

        whitelisted_cells = []

        for i,j in safe_cells:
            x, y = grid_to_map(i, j, map_info)

            # Keep farther cells in this cluster eligible for the centroid calculation.
            if math.hypot(x - robot_x, y - robot_y) < min_robot_distance:
                too_close += 1
                continue

            # Blacklist can split a cluster treat the remaining cells as a single cluster.
            # We can consider reclustering after filtering to generate a candidate
            # for each remaining connected component.
            if not ctx.is_blacklisted(x, y):
                whitelisted_cells.append((i,j))

        if not whitelisted_cells:
            continue

        i, j = get_frontier_center(whitelisted_cells)

        x, y = grid_to_map(i, j, map_info)

        yaw = np.arctan2(y - robot_y, x - robot_x)

        candidates.append(Candidate(x=x, y=y, yaw=yaw))

    if ctx.frontier_stats is not None:
        ctx.frontier_stats.update(
            frontier_cells=sum(map(len, clusters)), clusters=len(clusters), too_close=too_close
        )
    return candidates
        


    