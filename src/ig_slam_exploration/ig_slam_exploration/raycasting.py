from skimage.draw import line
import numpy as np

def get_line_cells(start, end):
    rows, cols = line(*start, *end)
    return list(zip(rows, cols))

def cast_ray(grid: np.ndarray, start: tuple[int, int],
    end: tuple[int, int]) -> set[tuple[int, int]]:
    """After getting a line handle obstacles, OOB and Unknown cells"""

    unknown_cells = set()

    h, w = grid.shape

    line_cells = get_line_cells(start, end)

    for row, col in line_cells:
        if not (0 <= row < h and 0 <= col < w):
            break

        if grid[row,col] == 100:
            break
        
        elif grid[row, col] == -1:
            unknown_cells.add((row, col))
    
    return unknown_cells

def estimate_information_gain(
    grid: np.ndarray,
    start: tuple[int, int],
    resolution: float,
    max_range: float = 3.5,
    num_rays: int = 360,
    ) -> float:
    """Calculate newly observable area in sq m"""

    max_cells = max_range / resolution

    angles = np.linspace(0, 2 * np.pi, num_rays, endpoint=False)

    unknown_cells = set()

    r0, c0 = start
    end_rows = np.round(r0 + max_cells * np.sin(angles)).astype(int)
    end_cols = np.round(c0 + max_cells * np.cos(angles)).astype(int)
    endpoints = zip(end_rows, end_cols)

    for endpoint in endpoints:
        unknown_cells_ang = cast_ray(grid, start, endpoint)
        unknown_cells.update(unknown_cells_ang) 

    return len(unknown_cells) * resolution**2