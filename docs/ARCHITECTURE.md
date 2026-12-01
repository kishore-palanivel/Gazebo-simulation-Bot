# Architecture, algorithm reuse and safety

The executable ROS package is `src/mecanum_bot_navigation`; the workspace and Python module share that name. Source inspection identified the latest drone implementation in `nidar_airmouse_ws/src/nidar_exploration`. `reports/source_inventory.json` lists parsed definitions/imports and source assets; `reports/original_before.json` fingerprints all 5,612 regular files in that workspace, including simulation/configuration/dependency artifacts. No archive was extracted over the original.

| Responsibility | Canonical Python module |
|---|---|
| Occupancy arrays, map rotations, frontier detection/clustering | `grid_utils.py` |
| Original 8-connected A*, metric inflation, no corner cutting | `astar_planner.py` |
| Frontier selection, reachable projections, observation memory, smoothing, tracking | `navigation.py`, `coverage_priority.py` |
| Live scan overlay and blockage/retry policy | `local_costmap.py`, `planning_policy.py` |
| Exploration/return deadline, bounded recovery | `mission_policy.py`, `recovery_policy.py` |
| Home scan registration | `home_alignment.py` |
| Mission orchestration and map/path/trajectory persistence | `autonomous_mission.py`, `mission_modes.py` |
| Filtered LaserScan and sensor status | `lidar.py`, `lidar_node.py` |
| Mecanum inverse/forward kinematics, saturation, slew limits, PID | `mecanum.py`, `controller_node.py` |
| Mock/disabled physical HAL and serial packet template | `motor_hal.py` |
| Stamped measured encoder integration, pose jump monitor | `wheel_odometry.py`, `localization_health.py` |
| Independent command/sensor/localization stop gate | `command_guard.py` |
| Read-only world-truth evaluation | `evaluation.py` |

Original A*, frontier/grid processing, frontier scoring, observation memory, shortest-tree computation, smoothing, tracking and home-registration implementations were copied into the independent package. The camera survivor node and legacy exploration node were excluded. Mission changes remove flight state names, validate the rectangular body envelope, save ground-project outputs, support mode selection and preserve shortest-path artifacts. The shortest-only mode selects the existing unweighted planner output; complete exploration retains the original independently computed grid-shortest reference and clearance-biased tracking route.

```mermaid
flowchart LR
  Driver[LiDAR driver or simulator] --> Raw[/scan_raw]
  Raw --> Filter[LaserScan interface]
  Filter --> Scan[/scan]
  Scan --> Odom[RF2O or measured wheels + optional IMU]
  Odom --> TF[odom to base_link]
  Scan --> SLAM[SLAM Toolbox]
  TF --> SLAM
  SLAM --> Map[OccupancyGrid and map to odom]
  Map --> Mission[Original exploration and A*]
  Scan --> Guard[Independent safety guard]
  Mission --> Guard
  Manual[Manual commands] --> Guard
  Guard --> Cmd[/cmd_vel]
  Cmd --> Wheels[Mecanum controller / HAL]
  Wheels --> Sim[Holonomic simulation]
```

## TF ownership and localization

Required chain: `map -> odom -> base_link -> laser_frame`.

| Transform | Sole owner |
|---|---|
| `map -> odom` | SLAM Toolbox |
| `odom -> base_link` | RF2O, measured wheel odometry, or optional EKF; choose exactly one |
| `base_link -> laser_frame` | One static calibrated mount publisher |

The simulated planar plugin publishes ground truth only on `/evaluation/ground_truth`, with odometry TF disabled. Evaluation truth never feeds planning, SLAM or measured wheel odometry. `/sim/cmd_vel` is simulator actuation, not sensor odometry. Mock wheel setpoints are never published as measurements.

Encoder input is a stamped `sensor_msgs/JointState` on `/wheel_states`, names `front_left`, `front_right`, `rear_left`, `rear_right`, velocity in rad/s with configured motor polarity. Position ticks must be converted by a hardware adapter using measured gear ratio and counts per wheel revolution. The odometry integrates SE(2) increments for forward/backward/lateral/diagonal/yaw motion. Stale, future, nonfinite or out-of-order feedback does not update TF; gaps are not extrapolated. Nonzero covariance defaults are placeholders requiring calibration.

Without encoders, the bundled [ROS 2 RF2O implementation](https://github.com/MAPIRlab/rf2o_laser_odometry/tree/ros2) estimates full planar pose from scans. It already estimated lateral pose but published zero lateral twist. The independent copy now publishes body-frame lateral speed, initializes the pending-scan flag and identity quaternion, waits for the mount TF, rejects changed scan sizes/non-increasing stamps, and does not publish on a failed solve. A stale solve must lead to a stop, not fresh-looking stale odometry. In the final 20-run Gazebo campaign RF2O published about 10.07 Hz; its accuracy remains limited by weak geometry, slip-like registration errors, repetitive rooms and moving objects. This simulation result does not validate physical odometry.

The scan normal-direction information check rejects clearly unobservable parallel-wall/open-space geometry. TF monitors reject nonfinite poses, non-unit quaternions, stale transforms and implausible odom/map-correction jumps. These are stop heuristics, not proof of localization correctness. Optional `robot_localization` fusion is wired in `localization.launch.py` and the IMU template; it disables source TF publication and makes EKF sole odom TF owner. IMU axes, time, mounting, covariances and bias require measurement. An IMU cannot resolve arbitrary LiDAR ambiguity by itself.

## Sensor and command interfaces

The driver publishes `sensor_msgs/msg/LaserScan` in `laser_frame` on `/scan_raw`. The interface alone publishes filtered `/scan`. Frame, timestamp, sample count, angular coverage, range limits and invalid-sample fraction are checked. `+inf` denotes no return; NaN, negative/infinite-negative and below-minimum samples remain unknown. Values beyond a configured shorter usable maximum become no return at that range. Negative angular increments are rejected; use the actual driver's angle configuration to publish an increasing-angle scan.

SLAM/RF2O use actual mount extrinsics. Navigation primitives expect base-centred polar coordinates, so the mission adapter reprojects/rebins offset/yawed scans into an internal virtual base scan. Unfilled angular bins remain unknown. This is intentionally conservative and can reduce autonomy availability with large sensor offsets; centered mounting is the best-supported fixture. Roll and pitch are restricted to zero for this 2D interface. The guard checks original rays with planar mount offsets directly. Sensor min/max configuration, SLAM limits and driver limits must agree.

`/mission/cmd_vel` is the guarded input for autonomous OR manual commands. `/cmd_vel` contains only `linear.x`, `linear.y`, `angular.z` and feeds the wheel controller. Do not run multiple publishers to the input, or bypass the guard. `/wheels/setpoints` contains FL/FR/RL/RR rad/s; `/wheels/efforts` exposes optional PID outputs for the mock/backend boundary. Measured speed feedback for PID uses `/wheels/measured_rad_s`; a real adapter must timestamp/validate its own measurements and acknowledgments. Motor communication status can be fault-injected via `/motors/connected`.

## Collision safety and motion control

The footprint radius must enclose half the rectangular diagonal. Occupied and unknown cells are inflated by at least this radius, plus configured safety clearance. This conservative orientation-independent envelope supports sideways motion and in-place rotation. It can reject corridors where an orientation-aware rectangular planner would fit; reducing radius below the physical rectangle is prohibited. Existing no-corner-cutting A* and closed-cell supercover collision checks remain active during route simplification and tracking.

The independent guard uses a 360-degree scan and a swept circumscribed footprint along the translational braking segment. It checks side/rear obstacles for reverse, lateral and diagonal movement. Rotation remains inside the envelope. Invalid angular support stops movement; missing/future/stale scans or localization stop output. A minimum observability gate rejects simple scan degeneracy. All-circle monitoring does not imply objects between laser beams or outside its physical scan plane can be detected.

Wheel inverse kinematics assumes an X roller arrangement and REP-103 body axes (x forward, y left, z up):

```text
k = (wheelbase + track_width)/2
[FL, FR, RL, RR] = [vx-vy-k*wz, vx+vy+k*wz,
                    vx+vy-k*wz, vx-vy+k*wz] / wheel_radius
```

Polarity is applied at the driver boundary. Uniform wheel-speed saturation preserves the requested body direction. Individual wheel acceleration/deceleration limits and zero-crossing reversal braking apply to nonzero commands. A zero safety command, emergency stop, expired command, stale closed-loop feedback, or lost communication bypasses ramps and clears PID state immediately. Physical braking behavior still depends on the eventual motor driver. PID has output clamping and integral anti-windup, enabled only with measured feedback.

Emergency-stop services latch at the guard and motor layer separately. Normal command expiry uses a steady clock, so pausing simulation time cannot retain stale actuation. The original mission detects lack of measured progress and bounds recovery, connectivity repair and overall mission duration. A critical simulated process exit shuts down Gazebo. Real hardware must have an independent watchdog and physical stop because ROS cannot guarantee a final command reaches a failed link.

The 2D scan cannot certify low obstacles, overhead protrusions, glass, drop-offs, blind sectors or the sensor's inner blind zone. No physical autonomy is enabled until these hazards are mitigated by environment restrictions and appropriate independent safety measures. This software cannot claim guaranteed collision avoidance where the available sensor cannot observe the hazard.

## SLAM timing and stop diagnostics

SLAM Toolbox intentionally publishes map-to-odom at the scan timestamp plus `transform_timeout` ([Humble source](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)). The guard accepts that configured horizon plus 0.05 seconds of scheduling tolerance; the standard simulation configuration yields 0.25 seconds. Odometry has an independent 0.02-second future tolerance. Future sensor timestamps remain invalid. Excessively future/stale TFs and genuine localization jumps still stop movement.

Repeated TF samples tolerate only submicrometre/submicroradian numerical differences at an identical timestamp. Material same-stamp changes still latch a stop. `/safety/status` reports the exact stop reason, TF ages, scan receipt age and command age; `/motors/status` reports the controller interlock. Both are included in mission JSON. Fatal latched or motor-communication faults terminate the autonomous mission instead of consuming repeated frontier-recovery attempts. Restart is required after a mission ERROR; merely publishing a new goal cannot reset it.

The scan timestamp ordering fix was first checked through production callbacks and saved inputs, then reproduced in live ROS/Gazebo. The final [20-run acceptance report](../reports/live_campaign/20261201_152545/REPORT.md) provides the transport, SLAM, map, navigation and return evidence; the [root-cause report](../reports/live_development/ROOT_CAUSE.md) distinguishes measured live failures from fixture tests. Physical odometry and wheel-ground behavior still require hardware commissioning.

Before accepting frontier exhaustion, the ground adapter now probes for fine nearby observation moves using the existing frontier selector with unchanged collision masks. Ground goal/waypoint tolerances are 0.06/0.04 m. This addresses the captured obstruction-maze callback failure; see the startup-stall report for retained before/after evidence.
