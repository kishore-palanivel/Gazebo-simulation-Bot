#!/usr/bin/env python3
"""
generate_maze_world.py

Generates a random maze of corridors + rooms matching the NIDAR AirMouse
mission brief (uniform grid, room cells, min. 1 m clear corridor width,
8 ft / 2.44 m vertical clearance, max 15 m x 15 m arena) and writes it
out as a Gazebo SDF world file, including:
  - Static walls (as boxes)
  - A ceiling net/cover (visual only) to represent the GPS-denied cover
  - Entry and exit markers
  - Up to 6 "survivor" actor/box models placed in random open cells

Algorithm: randomized recursive backtracker (a.k.a. randomized DFS) maze
generation on an N x N grid of cells. This guarantees a fully connected,
loop-free (perfect) maze with guaranteed reachability from entry to exit,
which you can later add extra openings to (to create loops/junctions,
which is more realistic for an indoor "building" and gives your frontier
explorer more interesting topology).

Usage:
    python3 generate_maze_world.py --cells 6 --cell-size 2.0 \
        --extra-openings 6 --survivors 6 --seed 42 \
        --out maze_world.world
"""

import argparse
import random
import xml.etree.ElementTree as ET
from xml.dom import minidom


# --------------------------------------------------------------------------
# Maze generation (grid of cells, walls between adjacent cells)
# --------------------------------------------------------------------------
class Maze:
    def __init__(self, n_cols, n_rows, seed=None):
        self.n_cols = n_cols
        self.n_rows = n_rows
        self.rng = random.Random(seed)
        # visited[r][c]
        self.visited = [[False] * n_cols for _ in range(n_rows)]
        # walls: for each cell, which of N/S/E/W walls are present (True = wall present)
        self.walls = {
            (r, c): {"N": True, "S": True, "E": True, "W": True}
            for r in range(n_rows)
            for c in range(n_cols)
        }

    def neighbors(self, r, c):
        candidates = [
            (r - 1, c, "N", "S"),
            (r + 1, c, "S", "N"),
            (r, c - 1, "W", "E"),
            (r, c + 1, "E", "W"),
        ]
        result = []
        for nr, nc, dir_from, dir_to in candidates:
            if 0 <= nr < self.n_rows and 0 <= nc < self.n_cols:
                result.append((nr, nc, dir_from, dir_to))
        return result

    def generate(self, start=(0, 0)):
        """Randomized recursive backtracker."""
        stack = [start]
        self.visited[start[0]][start[1]] = True

        while stack:
            r, c = stack[-1]
            unvisited_neighbors = [
                (nr, nc, d_from, d_to)
                for (nr, nc, d_from, d_to) in self.neighbors(r, c)
                if not self.visited[nr][nc]
            ]
            if not unvisited_neighbors:
                stack.pop()
                continue

            nr, nc, d_from, d_to = self.rng.choice(unvisited_neighbors)
            # knock down wall between (r,c) and (nr,nc)
            self.walls[(r, c)][d_from] = False
            self.walls[(nr, nc)][d_to] = False
            self.visited[nr][nc] = True
            stack.append((nr, nc))

    def add_extra_openings(self, n_extra):
        """Knock down a few extra random walls to create loops/junctions,
        which is more representative of a real damaged building than a
        perfect (loop-free) maze, and gives the frontier explorer some
        genuinely useful path choices."""
        attempts = 0
        added = 0
        while added < n_extra and attempts < n_extra * 20:
            attempts += 1
            r = self.rng.randrange(self.n_rows)
            c = self.rng.randrange(self.n_cols)
            options = self.neighbors(r, c)
            nr, nc, d_from, d_to = self.rng.choice(options)
            if self.walls[(r, c)][d_from]:
                self.walls[(r, c)][d_from] = False
                self.walls[(nr, nc)][d_to] = False
                added += 1

    def open_cells(self):
        return [(r, c) for r in range(self.n_rows) for c in range(self.n_cols)]


# --------------------------------------------------------------------------
# SDF generation helpers
# --------------------------------------------------------------------------
WALL_THICKNESS = 0.1  # m


def add_box_link(parent_model, name, x, y, z, sx, sy, sz, yaw=0.0, color="0.7 0.7 0.7 1"):
    link = ET.SubElement(parent_model, "link", name=name)
    ET.SubElement(link, "pose").text = f"{x} {y} {z} 0 0 {yaw}"

    for tag in ("collision", "visual"):
        el = ET.SubElement(link, tag, name=f"{name}_{tag}")
        geom = ET.SubElement(el, "geometry")
        box = ET.SubElement(geom, "box")
        ET.SubElement(box, "size").text = f"{sx} {sy} {sz}"
        if tag == "visual":
            material = ET.SubElement(el, "material")
            ambient = ET.SubElement(material, "ambient")
            ambient.text = color
            diffuse = ET.SubElement(material, "diffuse")
            diffuse.text = color

    ET.SubElement(link, "static").text = "true" if False else None  # placeholder, staticness set at model level
    # remove the placeholder element (static belongs at model level, not link)
    for child in list(link):
        if child.tag == "static":
            link.remove(child)


def build_world(maze, cell_size, wall_height, entry_cell, exit_cell,
                 survivor_cells, out_path, add_ceiling_net=True):
    sdf = ET.Element("sdf", version="1.7")
    world = ET.SubElement(sdf, "world", name="nidar_airmouse_maze")

    # Basic physics / sun / ground plane (standard Gazebo boilerplate)
    ET.SubElement(world, "physics", name="default_physics", type="ode").append(
        ET.fromstring("<max_step_size>0.004</max_step_size>")
    )
    physics = world.find('physics')
    ET.SubElement(physics, 'real_time_update_rate').text = '250'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'
    ET.SubElement(world, "gravity").text = "0 0 -9.8"

    include_sun = ET.SubElement(world, "include")
    ET.SubElement(include_sun, "uri").text = "model://sun"

    include_ground = ET.SubElement(world, "include")
    ET.SubElement(include_ground, "uri").text = "model://ground_plane"

    # Maze model containing all wall links
    maze_model = ET.SubElement(world, "model", name="nidar_maze")
    ET.SubElement(maze_model, "static").text = "true"

    n_rows, n_cols = maze.n_rows, maze.n_cols
    total_x = n_cols * cell_size
    total_y = n_rows * cell_size

    wall_idx = 0

    def cell_center(r, c):
        # cell (0,0) is the entry cell and sits near the world origin
        # (low x, low y); +x runs along columns, +y runs along rows.
        # (Previously this flipped y via (n_rows-1-r), which placed the
        # "entry" cell far from the drone's actual (1,1) spawn point --
        # fixed here so entry cell (0,0) really is near world (1,1).)
        x = c * cell_size + cell_size / 2.0
        y = r * cell_size + cell_size / 2.0
        return x, y

    for r in range(n_rows):
        for c in range(n_cols):
            cx, cy = cell_center(r, c)
            w = maze.walls[(r, c)]

            # With the new (non-flipped) row->y mapping, increasing row
            # index r now means increasing y, so the "N" neighbor (r-1)
            # sits at LOWER y and the "S" neighbor (r+1) sits at HIGHER y
            # -- the opposite of before. Wall placement offsets below are
            # swapped accordingly so wall geometry stays consistent with
            # the maze's logical adjacency graph.
            if w["N"]:
                add_box_link(
                    maze_model, f"wall_{wall_idx}",
                    cx, cy - cell_size / 2.0, wall_height / 2.0,
                    cell_size + WALL_THICKNESS, WALL_THICKNESS, wall_height,
                )
                wall_idx += 1
            if w["S"] and r == n_rows - 1:
                add_box_link(
                    maze_model, f"wall_{wall_idx}",
                    cx, cy + cell_size / 2.0, wall_height / 2.0,
                    cell_size + WALL_THICKNESS, WALL_THICKNESS, wall_height,
                )
                wall_idx += 1
            if w["W"]:
                add_box_link(
                    maze_model, f"wall_{wall_idx}",
                    cx - cell_size / 2.0, cy, wall_height / 2.0,
                    WALL_THICKNESS, cell_size + WALL_THICKNESS, wall_height,
                )
                wall_idx += 1
            if w["E"] and c == n_cols - 1:
                add_box_link(
                    maze_model, f"wall_{wall_idx}",
                    cx + cell_size / 2.0, cy, wall_height / 2.0,
                    WALL_THICKNESS, cell_size + WALL_THICKNESS, wall_height,
                )
                wall_idx += 1

    # Optional ceiling net (visual-only, thin semi-transparent box) to
    # represent the covered top of the arena required by the brief.
    if add_ceiling_net:
        net_link = ET.SubElement(maze_model, "link", name="ceiling_net")
        ET.SubElement(net_link, "pose").text = (
            f"{total_x/2.0} {total_y/2.0} {wall_height} 0 0 0"
        )
        visual = ET.SubElement(net_link, "visual", name="ceiling_net_visual")
        geom = ET.SubElement(visual, "geometry")
        box = ET.SubElement(geom, "box")
        ET.SubElement(box, "size").text = f"{total_x} {total_y} 0.02"
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = "0.2 0.2 0.2 0.3"
        ET.SubElement(material, "diffuse").text = "0.2 0.2 0.2 0.3"
        # no collision element -> net does not block LiDAR/props physically;
        # remove this block if you want a physical top cover instead.

    # Entry / exit floor markers (flat colored patches, visual only)
    def add_marker(name, cell, color):
        x, y = cell_center(*cell)
        marker_model = ET.SubElement(world, "model", name=name)
        ET.SubElement(marker_model, "static").text = "true"
        link = ET.SubElement(marker_model, "link", name=f"{name}_link")
        ET.SubElement(link, "pose").text = f"{x} {y} 0.01 0 0 0"
        visual = ET.SubElement(link, "visual", name=f"{name}_visual")
        geom = ET.SubElement(visual, "geometry")
        box = ET.SubElement(geom, "box")
        ET.SubElement(box, "size").text = f"{cell_size * 0.9} {cell_size * 0.9} 0.02"
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = color
        ET.SubElement(material, "diffuse").text = color

    # Entry and exit are the SAME cell per the mission brief ("The arena
    # shall include the same designated entry point and exit point"), so
    # draw a single combined marker rather than two overlapping colored
    # patches.
    add_marker("entry_exit_marker", entry_cell, "0.1 0.8 0.1 1")  # green

    # Survivor placeholders. In simulation these are simple standing-capsule
    # "dummy" models; swap the geometry block for a Gazebo <actor> with a
    # walking animation if you want a moving/animated human instead.
    for i, cell in enumerate(survivor_cells):
        x, y = cell_center(*cell)
        surv_model = ET.SubElement(world, "model", name=f"survivor_{i}")
        ET.SubElement(surv_model, "static").text = "true"
        link = ET.SubElement(surv_model, "link", name=f"survivor_{i}_link")
        ET.SubElement(link, "pose").text = f"{x} {y} 0.9 0 0 0"
        for tag in ("collision", "visual"):
            el = ET.SubElement(link, tag, name=f"survivor_{i}_{tag}")
            geom = ET.SubElement(el, "geometry")
            cyl = ET.SubElement(geom, "cylinder")
            ET.SubElement(cyl, "radius").text = "0.2"
            ET.SubElement(cyl, "length").text = "1.8"
            if tag == "visual":
                material = ET.SubElement(el, "material")
                ET.SubElement(material, "ambient").text = "0.9 0.6 0.2 1"
                ET.SubElement(material, "diffuse").text = "0.9 0.6 0.2 1"

    # Pretty-print and write out
    rough_string = ET.tostring(sdf, encoding="unicode")
    pretty = minidom.parseString(rough_string).toprettyxml(indent="  ")
    with open(out_path, "w") as f:
        f.write(pretty)

    return {
        "entry_world_xy": cell_center(*entry_cell),
        "exit_world_xy": cell_center(*exit_cell),
        "survivor_world_xy": [cell_center(*c) for c in survivor_cells],
        "arena_size_xy": (total_x, total_y),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cells", type=int, default=6,
                         help="Grid is cells x cells (e.g. 6 -> 6x6 grid of 2m cells = 12m x 12m)")
    parser.add_argument("--cell-size", type=float, default=2.0,
                         help="Cell size in meters (matches the 2m x 2m room spec)")
    parser.add_argument("--wall-height", type=float, default=2.44,
                         help="Wall height in meters (8 ft = 2.44 m)")
    parser.add_argument("--extra-openings", type=int, default=6,
                         help="Extra random wall removals to create loops/junctions")
    parser.add_argument("--survivors", type=int, default=6)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--out", type=str, default="maze_world.world")
    args = parser.parse_args()

    if args.cells * args.cell_size > 15.0:
        raise SystemExit(
            f"Arena would be {args.cells*args.cell_size} m per side, "
            f"exceeds the 15m x 15m limit. Reduce --cells or --cell-size."
        )

    maze = Maze(args.cells, args.cells, seed=args.seed)
    maze.generate(start=(0, 0))
    maze.add_extra_openings(args.extra_openings)

    rng = random.Random(args.seed)
    # Per the mission brief: "The arena shall include the same designated
    # entry point and exit point" -- not two opposite corners. The drone
    # must explore out from this cell and return to this same cell to
    # complete the mission.
    entry_cell = (0, 0)
    exit_cell = entry_cell

    candidate_cells = [
        c for c in maze.open_cells() if c != entry_cell
    ]
    survivor_cells = rng.sample(
        candidate_cells, k=min(args.survivors, len(candidate_cells))
    )

    info = build_world(
        maze, args.cell_size, args.wall_height,
        entry_cell, exit_cell, survivor_cells, args.out,
    )

    print(f"Wrote {args.out}")
    print(f"Arena size (m): {info['arena_size_xy']}")
    print(f"Entry world xy: {info['entry_world_xy']}")
    print(f"Exit world xy:  {info['exit_world_xy']}")
    print(f"Survivor world xy: {info['survivor_world_xy']}")


if __name__ == "__main__":
    main()
