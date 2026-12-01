# Live Gazebo acceptance campaign

Status: PASS. 20/20 finished runs pass the full report checks; 10 distinct passing layouts. Target: 20 passing runs across 10 layouts.

All listed runs use actual Gazebo, RF2O, SLAM Toolbox and ROS transport. Unit and raycast fixture tests are excluded. HOME and coverage use timestamp-matched initial SE(2) alignment; truth/contact streams are evaluator inputs only.

| Maze | Run | Yaw rad | Coverage % | Mission s | Truth m | HOME m | Contacts | Recovery clear/entry | A* audits | Pass |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| airmouse_deadends | 1 | 0.000 | 100.00 | 281.16 | 67.85 | 0.0260 | 0 | 5/5 | 44 | True |
| airmouse_practice | 1 | 0.000 | 100.00 | 294.85 | 69.82 | 0.0293 | 0 | 3/3 | 41 | True |
| robot_narrow | 1 | 0.000 | 100.00 | 164.99 | 26.47 | 0.0217 | 0 | 10/10 | 29 | True |
| robot_obstacles | 1 | 0.000 | 100.00 | 269.59 | 43.28 | 0.0259 | 0 | 8/8 | 49 | True |
| airmouse_loops | 1 | 0.000 | 100.00 | 496.52 | 120.15 | 0.0235 | 0 | 15/15 | 76 | True |
| acceptance_seed_101 | 1 | 0.000 | 100.00 | 183.42 | 41.45 | 0.0220 | 0 | 9/9 | 30 | True |
| acceptance_seed_303 | 1 | 0.000 | 100.00 | 121.99 | 23.64 | 0.0288 | 0 | 2/2 | 24 | True |
| acceptance_seed_202 | 1 | 0.000 | 100.00 | 281.98 | 55.89 | 0.0345 | 0 | 9/9 | 41 | True |
| acceptance_seed_505 | 1 | 0.000 | 100.00 | 152.38 | 27.89 | 0.0332 | 0 | 4/4 | 27 | True |
| acceptance_seed_404 | 1 | 0.000 | 100.00 | 344.71 | 77.55 | 0.0314 | 0 | 15/15 | 59 | True |
| airmouse_practice | 2 | 1.571 | 100.00 | 360.85 | 85.24 | 0.0262 | 0 | 9/9 | 54 | True |
| airmouse_deadends | 2 | 1.571 | 100.00 | 226.41 | 52.66 | 0.0336 | 0 | 8/8 | 41 | True |
| robot_narrow | 2 | 1.571 | 100.00 | 157.60 | 24.74 | 0.0252 | 0 | 5/5 | 23 | True |
| airmouse_loops | 2 | 1.571 | 100.00 | 514.34 | 115.62 | 0.0262 | 0 | 11/11 | 78 | True |
| robot_obstacles | 2 | 1.571 | 100.00 | 319.13 | 43.69 | 0.0267 | 0 | 21/21 | 70 | True |
| acceptance_seed_101 | 2 | 1.571 | 100.00 | 194.15 | 40.87 | 0.0293 | 0 | 4/4 | 26 | True |
| acceptance_seed_202 | 2 | 1.571 | 100.00 | 248.77 | 47.58 | 0.0280 | 0 | 7/7 | 44 | True |
| acceptance_seed_303 | 2 | 1.571 | 100.00 | 100.57 | 21.19 | 0.0326 | 0 | 0/0 | 16 | True |
| acceptance_seed_505 | 2 | 1.571 | 100.00 | 158.55 | 28.07 | 0.0261 | 0 | 9/9 | 27 | True |
| acceptance_seed_404 | 2 | 1.571 | 100.00 | 360.58 | 77.68 | 0.0260 | 0 | 11/11 | 49 | True |

Full CPU, memory, timing, stuck/recovery, replanning and per-trial paths are in `metrics.csv`; captured planning masks and independent Dijkstra comparisons are retained under each trial. CPU/RAM are measurements on this host, not the Intel UP Squared board. Coverage is sampled over the evaluator's reachable free grid at 0.1 m resolution; it is not a certified continuous-area measure.

A* audit optimality refers to the unsmoothed eight-neighbor grid path on its captured footprint/unknown mask. Tracking routes may use clearance costs, and smoothing may shorten the grid path while retaining collision checks. The simulator validates planar holonomic motion, not real mecanum roller contact or slip.

Runtime-error checks cover execution before intentional launch shutdown. Early campaign runs received duplicate SIGINTs during cleanup; the runner now signals only the launcher, which forwards one signal to each child. These cleanup interruptions are distinct from mission runtime faults.

See `reports/live_development/ROOT_CAUSE.md` for the reproduced failure and correction. Read `docs/HARDWARE.md` before physical commissioning.
