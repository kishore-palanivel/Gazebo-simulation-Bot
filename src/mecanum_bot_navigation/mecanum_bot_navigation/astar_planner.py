"""
astar_planner.py

Grid-based A* path planner used to plan from the drone's current cell to
the chosen frontier cell (or to the exit point once exploration is done).

Works directly on the same numpy occupancy array produced by
grid_utils.occupancy_grid_to_array(). Unknown cells are treated as
non-traversable by default (safer for an indoor GPS-denied maze — you do
not want to plan straight through unexplored space); set
allow_unknown=True if you want to allow the planner to cut through
unexplored cells (e.g. when you already have a strong prior that it's
open).
"""

import heapq
import numpy as np

from .grid_utils import FREE, UNKNOWN, OCCUPIED_THRESHOLD


def _neighbors(r, c, n_rows, n_cols, allow_diagonal=True):
    steps = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    if allow_diagonal:
        steps += [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    for dr, dc in steps:
        nr, nc = r + dr, c + dc
        if 0 <= nr < n_rows and 0 <= nc < n_cols:
            cost = 2.0 ** 0.5 if dr != 0 and dc != 0 else 1.0
            yield nr, nc, cost


def _is_traversable(grid_array, r, c, allow_unknown, inflate_mask=None):
    if inflate_mask is not None and inflate_mask[r, c]:
        return False
    val = grid_array[r, c]
    if val >= OCCUPIED_THRESHOLD:
        return False
    if val == UNKNOWN and not allow_unknown:
        return False
    return True


def inflate_obstacles(grid_array, radius_cells=2):
    """
    Dilate occupied cells outward by radius_cells so the planner keeps the
    drone (which has physical size) away from wall surfaces — important
    given the 1 m corridor width constraint and needing to avoid touching
    walls. Returns a boolean mask, True = "too close to an obstacle,
    treat as blocked".
    """
    occupied = grid_array >= OCCUPIED_THRESHOLD
    inflated = occupied.copy()
    radius_cells = max(0, int(radius_cells))
    for dr in range(-radius_cells, radius_cells + 1):
        for dc in range(-radius_cells, radius_cells + 1):
            if dr*dr + dc*dc > radius_cells*radius_cells:
                continue
            h, w = occupied.shape
            if abs(dr) >= h or abs(dc) >= w:
                continue
            inflated[max(0, dr):min(h, h+dr), max(0, dc):min(w, w+dc)] |= occupied[max(0, -dr):min(h, h-dr), max(0, -dc):min(w, w-dc)]
    return inflated


def compute_blocked_mask(grid_array, start, inflate_radius_cells=2):
    """Never remove physical clearance to make a route appear feasible."""
    return inflate_obstacles(grid_array, inflate_radius_cells)


def astar(grid_array, start, goal, allow_unknown=False, inflate_radius_cells=2,
          traversal_penalty=None):
    """
    start, goal: (row, col) tuples in grid indices.
    Returns a list of (row, col) waypoints from start to goal (inclusive),
    or None if no path exists.
    """
    n_rows, n_cols = grid_array.shape
    if traversal_penalty is not None:
        traversal_penalty = np.asarray(traversal_penalty)
        if (traversal_penalty.shape != grid_array.shape or
                not np.all(np.isfinite(traversal_penalty)) or np.any(traversal_penalty < 0)):
            raise ValueError('Traversal penalties must be finite, nonnegative and match the grid')
    inflate_mask = compute_blocked_mask(grid_array, start, inflate_radius_cells)

    for r, c in (start, goal):
        if not (0 <= r < n_rows and 0 <= c < n_cols):
            return None
        if not _is_traversable(grid_array, r, c, allow_unknown, inflate_mask):
            return None

    def heuristic(a, b):
        return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5

    open_set = []
    heapq.heappush(open_set, (0.0, start))
    came_from = {}
    g_score = {start: 0.0}
    visited = set()

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path

        if current in visited:
            continue
        visited.add(current)

        for nr, nc, step_cost in _neighbors(current[0], current[1], n_rows, n_cols):
            neighbor = (nr, nc)
            if not _is_traversable(grid_array, nr, nc, allow_unknown, inflate_mask):
                continue
            dr, dc = nr-current[0], nc-current[1]
            if dr and dc and (not _is_traversable(grid_array, current[0]+dr, current[1], allow_unknown, inflate_mask) or not _is_traversable(grid_array, current[0], current[1]+dc, allow_unknown, inflate_mask)):
                continue
            penalty = 0. if traversal_penalty is None else (
                traversal_penalty[current]+traversal_penalty[neighbor])/2
            tentative_g = g_score[current] + step_cost*(1.+penalty)
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f_score, neighbor))

    return None  # no path found

def inflate_obstacles_metric(grid_array, radius_m, resolution):
    """Clearance from cell centres to occupied cell rectangles, in metres.

    Avoid converting metres to an integer radius and then adding a second grid
    rounding allowance. Unknown cells may be supplied as occupied by the caller.
    """
    import math
    if resolution <= 0 or radius_m < 0:
        raise ValueError('Resolution must be positive and clearance nonnegative')
    occupied=grid_array>=OCCUPIED_THRESHOLD
    result=occupied.copy();h,w=occupied.shape
    radius_cells=math.ceil(radius_m/resolution+.5)
    for dr in range(-radius_cells,radius_cells+1):
        for dc in range(-radius_cells,radius_cells+1):
            distance=math.hypot(max(abs(dr)-.5,0.),max(abs(dc)-.5,0.))*resolution
            if distance>=radius_m or abs(dr)>=h or abs(dc)>=w:continue
            result[max(0,dr):min(h,h+dr),max(0,dc):min(w,w+dc)] |= occupied[max(0,-dr):min(h,h-dr),max(0,-dc):min(w,w-dc)]
    return result
