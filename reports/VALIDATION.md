# Validation report

180 tests; 0 failures, 0 errors.

Idealized fixture: 6/6 completed HOME returns. Different layouts/one dynamic trial; this is not a statistical reliability estimate.

| Trial | Coverage % | Mission s | Total m | A* return m | Actual return m | Collisions | Plan calls | HOME error m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| airmouse_deadends | 100.0 | 226.70 | 50.36 | 17.09 | 16.71 | 0 | 44 | 0.1142 |
| airmouse_loops | 100.0 | 378.50 | 87.42 | 8.70 | 8.27 | 0 | 72 | 0.1125 |
| airmouse_practice | 100.0 | 272.45 | 64.84 | 12.64 | 12.23 | 0 | 52 | 0.1142 |
| dynamic_airmouse_practice | 100.0 | 260.45 | 60.38 | 12.47 | 12.09 | 0 | 52 | 0.1142 |
| robot_narrow | 100.0 | 111.20 | 23.79 | 8.33 | 8.12 | 0 | 16 | 0.1115 |
| robot_obstacles | 100.0 | 199.60 | 35.81 | 6.64 | 6.26 | 0 | 44 | 0.1182 |

The fixture uses incremental LiDAR observations; the planner cannot read the full world. Poses are exact, movement is planar and yaw is held zero. Mecanum inverse kinematics, wheel saturation and forward kinematics are in the actuation chain. Separate measured-odometry tests exercise yaw and combined translation/rotation. Fixture collision checks use conservative body clearance against world boxes, rather than Gazebo contact physics.

All quantities above are fixture measurements. Coverage is over the fixture ground-truth reachable free-cell set. Mission/exploration time is kinematic simulated time. CSV includes process CPU time / elapsed wall time and peak process RSS; RSS is a process high-water mark shared across sequential trials. These CPU/RAM readings are from this host, not the UP Squared board. `replans` counts all A* plan calls including initial frontier plans; `route_invalidations` separately counts blocked-route events in newer trials. Paths are grid-optimal before collision-checked smoothing; smoothed actual return distance can be shorter than the discrete grid reference.

The ROS/Gazebo launch was attempted and failed because interface enumeration and sockets are denied. No scan, odometry, SLAM map, live coverage, live collisions, or full live mission result is claimed. Null values in live reports mean unavailable, not zero.

## Installed SLAM component

Synthetic scan component test: 724/830 scans accepted; position RMSE 0.02795 m; final error 0.00374 m. Uses installed Karto matcher/graph and standalone Ceres solver, not the ROS SLAM wrapper or RF2O. Input includes lateral/reverse/diagonal translation and a final yaw sweep.

## Algorithm preservation

Original and adapted A* produced identical paths on all 200 seeded comparison maps. An independent Dijkstra regression covers 50 further seeded maps with identical no-corner-cutting movement rules. Core frontier ranking, observation memory, smoothing, tracking and return logic were copied; ground safety and kinematics surround those algorithms. See `reuse.json` and `planner_comparison.json`.

Physical testing still requires measured chassis/wheel geometry, actual driver integration, encoder availability, braking/slip tests, calibrated LiDAR extrinsics and mitigation of hazards outside the scan plane. Motor output remains disabled.

## Final live ROS/Gazebo acceptance campaign — 2026-12-01

This final-source evidence supersedes the earlier “no live test” status above.
The campaign completed **20/20** live missions over **10 layouts**, with a
90-degree starting orientation in each layout's second run. All bags closed
cleanly; all runs completed exploration and returned HOME. Coverage was 100%
for every run, contact count was zero, maximum truth HOME error was 0.0345 m,
and all 848 independently checked A* plans were safe and optimal. Recovery
activity was 165 entries and 165 clears, with zero motion-progress timeout
events, zero unrecovered stuck events, and zero critical runtime errors.

Filtered scans averaged 14.69 Hz; RF2O odometry averaged 10.07 Hz. Across
timestamp-aligned 5 cm map-to-world wall comparisons, the mean of per-run mean
occupied-cell distances was 0.0153 m and the largest per-run 95th percentile
was 0.10 m. These are simulation raster comparisons, not a guarantee of
continuous map accuracy. The simulation uses planar holonomic actuation and
does not reproduce real mecanum roller contact, slip or the UP Squared board's
performance.

See the [complete campaign table](live_campaign/20261201_152545/REPORT.md),
[machine-readable aggregate](live_campaign/20261201_152545/aggregate.json),
and [root-cause analysis](live_development/ROOT_CAUSE.md). The final regression
suite has 222 passing tests; both ROS packages build. Physical motor output
remains disabled and hardware commissioning remains pending.

An additional, non-counted final-source dynamic-obstruction run is recorded at
`live_robot_obstacles/20261201_161953_final-dynamic-obstacle/`: the temporary
Gazebo obstacle spawned at 117.6 s and was removed at 138.0 s; the mission
completed at 100% reachable coverage, zero contacts and 2.97 cm truth HOME
error. This is an injected Gazebo object, not a dynamic-object sensor
validation.

Historical callback-only and fixture work is documented in
[startup-stall diagnosis](startup_stall/DIAGNOSIS.md); it is distinct from and
superseded as final acceptance evidence by the live ROS/Gazebo campaign above.
