# Implementation status and validation boundaries

## Verified in this workspace

| Area | Evidence |
|---|---|
| ROS 2 / Gazebo runtime | ROS 2 Humble, Gazebo Classic and DDS operated together; all 20 acceptance missions launched successfully. |
| Build and regressions | Both workspace packages build with `colcon build --symlink-install`; 222 project and live-plan tests pass. |
| LiDAR and odometry | Across the 20 closed bags, filtered `/scan` averaged 14.69 Hz (minimum 14.68 Hz), RF2O `/odom` averaged 10.07 Hz (minimum 10.02 Hz), and no simulation-clock reversals occurred. No future scan was published; the receiver delayed scans until ROS time reached their original stamps. |
| Mapping | Timestamp-aligned occupied map-cell centers were compared to rasterized world walls at 5 cm resolution. The mean of per-run mean distances was 1.53 cm; per-run 95th-percentile error was at most 10 cm. This is a simulation wall-alignment measure, not a continuous or real-world accuracy certificate. |
| Exploration and HOME | 20/20 complete missions passed over 10 layouts and two initial headings. Each recorded 100% evaluator-reachable coverage, zero contacts and successful return. Maximum truth HOME error was 3.45 cm; mean was 2.78 cm. |
| A* and routes | 848 saved planning artifacts passed independent Dijkstra optimal-cost comparison and collision checks against their captured footprint/unknown masks. Each mission included a return plan. |
| Recovery | 165 recovery entries and 165 clears; zero motion-progress timeout events, zero unrecovered stuck events, and zero critical runtime errors. Recoveries are counted and reported, not suppressed. |
| Mecanum motion | Live holonomic simulation command streams included forward, reverse, lateral, diagonal, clockwise and counterclockwise motion. The robot model is planar holonomic with a rectangular collision shape; it does not model roller contact or slip. |
| Evaluation separation | Ground truth and contacts are consumed only by evaluation/reporting nodes. Mission planning uses LiDAR, SLAM, odometry and TF. SE(2) alignment uses a stamped estimated HOME pose paired with evaluator truth at that timestamp. |

Full per-run results, logs, bags, source hashes, metrics and plots are in the [acceptance report directory](../reports/live_campaign/20261201_152545/REPORT.md). Confirmed causes and fixes are in the [root-cause report](../reports/live_development/ROOT_CAUSE.md).

## Not hardware-validated

No physical motor was activated, and the Intel UP Squared 6000, LiDAR and motor controller were not available for commissioning. Physical serial/CAN protocol, encoder counts and gearing, motor polarity, braking distance, wheel/roller dimensions, current limits, and LiDAR model/extrinsics remain to be measured. The hardware launch fails closed and its vendor interfaces remain configurable templates. Commission in stages with the wheels lifted, independent E-stop, and low-speed tests only after those specifications are supplied.

The 20-run result applies to the listed simulation layouts and planar motion model. It does not prove reliability in arbitrary buildings, under wheel slip, on uneven surfaces, with moving people, or on the target board's CPU budget. Host CPU/RSS figures are recorded per run in `metrics.csv`; they are not UP Squared measurements.
