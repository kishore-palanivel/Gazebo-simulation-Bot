"""
grid_utils.py

Shared helpers for working with nav_msgs/OccupancyGrid data as numpy
arrays, plus frontier detection + clustering used by the exploration node.

Occupancy grid convention (standard ROS):
    -1  = unknown
     0  = free
   100  = occupied
"""

import math
import numpy as np
from collections import deque

UNKNOWN = -1
FREE = 0
OCCUPIED = 100
OCCUPIED_THRESHOLD = 50  # cells >= this are treated as occupied


def occupancy_grid_to_array(occ_grid_msg):
    """Convert nav_msgs/OccupancyGrid -> 2D numpy array shaped (height, width)."""
    width = occ_grid_msg.info.width
    height = occ_grid_msg.info.height
    data = np.array(occ_grid_msg.data, dtype=np.int16).reshape((height, width))
    return data


def world_to_grid(x, y, info):
    """Convert a world (x, y) coordinate [m] to (row, col) grid indices."""
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    dx, dy = x-info.origin.position.x, y-info.origin.position.y
    return (math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/info.resolution),
            math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/info.resolution))


def grid_to_world(row, col, info):
    q = info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    x, y = (col+.5)*info.resolution, (row+.5)*info.resolution
    return (info.origin.position.x+math.cos(yaw)*x-math.sin(yaw)*y,
            info.origin.position.y+math.sin(yaw)*x+math.cos(yaw)*y)


def world_to_competition_grid(x, y, cell_size=2.0, origin_xy=(0.0, 0.0)):
    """
    Convert a world (x, y) coordinate to the competition's grid-box
    labelling scheme, e.g. cell (0,0), (0,1), ... matching the 2m x 2m
    room grid described in the mission brief. Returns a string label
    like "R2C3" (row 2, column 3) which is what you'd display/tag on the
    Ground Control Station map.
    """
    col = int((x - origin_xy[0]) // cell_size)
    row = int((y - origin_xy[1]) // cell_size)
    return f"R{row}C{col}", (row, col)


def bfs_reachable_free_cells(grid_array, start, blocked_mask=None):
    """
    Return the set of FREE (row, col) cells reachable from `start` via
    4-connected movement through FREE cells only, respecting
    `blocked_mask` if given (e.g. the same inflated-obstacle mask the
    planner uses -- pass astar_planner.compute_blocked_mask(...)'s output
    here so "reachable" means the same thing to the frontier selector as
    it does to A*).

    This exists because a partially-built SLAM map routinely contains
    several disconnected islands of known-free space (pockets seen from
    different vantage points whose connecting corridor hasn't been
    scanned yet). Frontier scoring that only looks at cluster size/
    distance has no way to tell those apart from genuinely reachable
    frontiers, and can pick a large/nearby-looking frontier that A* can
    never actually reach because it's simply not connected to the robot's
    current position in the map yet. Restricting frontier candidates to
    this reachable set fixes that at the source.
    """
    n_rows, n_cols = grid_array.shape
    if not (0 <= start[0] < n_rows and 0 <= start[1] < n_cols):
        return set()

    visited = set()
    queue = deque()

    if grid_array[start] != FREE or (blocked_mask is not None and blocked_mask[start]):
        return set()
    visited.add(start)
    queue.append(start)

    while queue:
        r, c = queue.popleft()
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if not (0 <= nr < n_rows and 0 <= nc < n_cols):
                continue
            if (nr, nc) in visited:
                continue
            if grid_array[nr, nc] != FREE:
                continue
            if blocked_mask is not None and blocked_mask[nr, nc]:
                continue
            visited.add((nr, nc))
            queue.append((nr, nc))

    return visited


def find_frontier_cells(grid_array):
    """
    A frontier cell is a FREE cell that has at least one UNKNOWN neighbor
    (4-connected). Returns a list of (row, col) indices.
    """
    height, width = grid_array.shape
    frontier_mask = np.zeros_like(grid_array, dtype=bool)

    free_mask = grid_array == FREE
    unknown_mask = grid_array == UNKNOWN

    # shift unknown_mask in each of 4 directions and OR together to find
    # free cells that border an unknown cell, without a python double loop
    up = np.zeros_like(unknown_mask)
    up[1:, :] = unknown_mask[:-1, :]
    down = np.zeros_like(unknown_mask)
    down[:-1, :] = unknown_mask[1:, :]
    left = np.zeros_like(unknown_mask)
    left[:, 1:] = unknown_mask[:, :-1]
    right = np.zeros_like(unknown_mask)
    right[:, :-1] = unknown_mask[:, 1:]

    borders_unknown = up | down | left | right
    frontier_mask = free_mask & borders_unknown

    rows, cols = np.where(frontier_mask)
    return list(zip(rows.tolist(), cols.tolist()))


def cluster_frontiers(frontier_cells, max_gap=1):
    """
    Group frontier cells into connected clusters using BFS (4-connected,
    with max_gap allowing small 1-cell gaps to still count as connected —
    keep max_gap=1 for strict 4-connectivity).

    Returns a list of clusters, each a list of (row, col) tuples.
    """
    if not frontier_cells:
        return []

    cell_set = set(frontier_cells)
    visited = set()
    clusters = []

    for cell in frontier_cells:
        if cell in visited:
            continue
        # BFS from this cell
        cluster = []
        queue = deque([cell])
        visited.add(cell)
        while queue:
            r, c = queue.popleft()
            cluster.append((r, c))
            for dr in range(-max_gap, max_gap + 1):
                for dc in range(-max_gap, max_gap + 1):
                    if dr == 0 and dc == 0:
                        continue
                    neighbor = (r + dr, c + dc)
                    if neighbor in cell_set and neighbor not in visited:
                        visited.add(neighbor)
                        queue.append(neighbor)
        clusters.append(cluster)

    return clusters


def score_frontier_cluster(cluster, current_row, current_col, info,
                            w_size=1.0, w_distance=-1.0):
    """
    Score a frontier cluster for goal selection. Higher is better.

    Default heuristic: prefer LARGER clusters (more unexplored area behind
    them -> more information gain) and CLOSER clusters (less travel time),
    combined linearly. Tune w_size / w_distance for your mission time
    budget (e.g. increase |w_distance| to bias toward "nearest frontier"
    behavior if you're short on the 30-minute mission cap).
    """
    centroid_r = sum(r for r, c in cluster) / len(cluster)
    centroid_c = sum(c for r, c in cluster) / len(cluster)
    dist_cells = ((centroid_r - current_row) ** 2 + (centroid_c - current_col) ** 2) ** 0.5
    dist_m = dist_cells * info.resolution

    size_score = len(cluster)
    score = w_size * size_score + w_distance * dist_m
    return score, (centroid_r, centroid_c)


def _closest_member_to_point(cluster, point):
    """
    Return the actual cluster member cell closest to `point` (a possibly
    fractional (row, col), e.g. a centroid). This is important because the
    raw centroid of a non-convex or curved frontier cluster (common once a
    corner or an L-shaped opening is partially explored) can land on a
    cell that isn't even part of the cluster -- sometimes a wall cell or a
    still-unknown cell -- which would hand A* an unreachable, invalid
    goal. Snapping to the nearest real member guarantees the goal is
    always an actual, currently-known FREE frontier cell.
    """
    best_cell = cluster[0]
    best_dist = float("inf")
    for cell in cluster:
        d = (cell[0] - point[0]) ** 2 + (cell[1] - point[1]) ** 2
        if d < best_dist:
            best_dist = d
            best_cell = cell
    return best_cell


def select_best_frontier(grid_array, current_row, current_col, info,
                          min_cluster_size=3, reachable_cells=None):
    """
    Full pipeline: find frontier cells -> (optionally restrict to cells
    reachable from the current position) -> cluster -> score -> pick
    best. Returns (goal_row, goal_col) in grid indices -- guaranteed to be
    an actual member of the winning frontier cluster (see
    _closest_member_to_point) -- or None if no (reachable) frontier
    clusters remain.

    Pass `reachable_cells` (the output of bfs_reachable_free_cells) to
    guarantee the selected goal is actually connected to the robot's
    current position in the known map -- without this, frontier scoring
    can pick a frontier from a disconnected "island" of known-free space
    that A* will never be able to reach, causing it to fail forever on
    the same goal.
    """
    frontier_cells = find_frontier_cells(grid_array)

    if reachable_cells is not None:
        frontier_cells = [cell for cell in frontier_cells if cell in reachable_cells]

    clusters = cluster_frontiers(frontier_cells)
    clusters = [c for c in clusters if len(c) >= min_cluster_size]

    if not clusters:
        return None

    best_score = float("-inf")
    best_cluster = None
    best_centroid = None
    for cluster in clusters:
        score, centroid = score_frontier_cluster(cluster, current_row, current_col, info)
        if score > best_score:
            best_score = score
            best_cluster = cluster
            best_centroid = centroid

    goal_cell = _closest_member_to_point(best_cluster, best_centroid)
    return goal_cell