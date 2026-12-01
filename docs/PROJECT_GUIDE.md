# Mecanum Bot Navigation: Project Guide

This guide describes the ROS 2 Humble ground-robot project, how to build and run it, how the autonomy pipeline works, what the live simulation campaign measured, and what remains to be commissioned before using physical hardware.

## What this repository contains

- `src/mecanum_bot_navigation/`: ROS 2 navigation, mapping adapters, exploration, A*, collision checks, mission management, recovery, mecanum controller, safety gate, launch/configuration files, test suite and Gazebo worlds.
- `src/rf2o_laser_odometry/`: independent ROS 2 RF2O laser odometry source and its upstream license.
- `tools/`: one-command launcher, bounded live runner, multi-run campaign runner, offline evaluation and reporting utilities.
- `docs/`: architecture, deployment, hardware, provenance and this guide.
- `reports/`: selected root-cause evidence, fixture data, final campaign report and measured plots.
- `results/`: saved maps, mission metadata, paths, trajectories and events from local runs.
- Top-level responsibility folders such as `navigation/`, `path_planning/`, and `mecanum_controller/`: short module guides; canonical executable code remains under `src/`.

Build outputs (`build/`, `install/`, `log/`) are generated locally by colcon. The local workspace snapshot also contains roughly 7,778 non-build files and 4.92 GB of run artifacts. This GitHub repository currently contains the 239 selected source, setup, result and evidence files (about 3.3 MB), not a byte-for-byte mirror. Most raw ROS bags and intermediate logs remain local; 80 bag files alone account for several gigabytes, and eight individual bags exceed GitHub's 100 MB hard limit for ordinary Git files. The checked-in results and reports provide compact, reviewable evidence. Full raw-telemetry publishing would need Git LFS or external artifact storage with enough quota. Ubuntu/ROS/Gazebo packages are installed on the target machine rather than copied into this source repository.

## System overview

The robot is a planar holonomic mecanum platform simulated with rectangular chassis collision geometry. The simulator does not model roller contact, wheel-ground slip, motor drivers or encoder physics. Mecanum inverse/forward kinematics, wheel saturation and motion limits are implemented at the controller boundary. The 360-degree LiDAR is the mapping and local obstacle sensor. The RealSense camera is not used.

```mermaid
flowchart LR
  L[360 degree LiDAR] --> LI[Scan validation and interface]
  LI --> S[/scan/]
  S --> O[RF2O laser odometry]
  O --> TF[odom to base_link]
  S --> SLAM[SLAM Toolbox]
  TF --> SLAM
  SLAM --> MAP[/map and map to odom/]
  MAP --> F[Reachable frontier detection and scoring]
  F --> A[A* with footprint inflation]
  A --> W[Checked waypoints and holonomic tracker]
  S --> G[Independent command safety gate]
  W --> G
  G --> C[/cmd_vel/]
  C --> M[Mecanum kinematics and wheel limits]
  M --> Z[Gazebo holonomic simulation]
```

Transform ownership is singular: SLAM Toolbox publishes `map -> odom`; one selected odometry source publishes `odom -> base_link`; one static mount publishes `base_link -> laser_frame`. Ground truth is published on an evaluation-only interface and is not consumed by SLAM, exploration, planning, localization or control.

## Mission flow

1. Launch validates configuration and starts Gazebo, robot description, LiDAR interface, odometry, SLAM, controller, safety gate, mission manager and optional RViz2.
2. The mission waits for a valid scan, localization and map before recording HOME.
3. Occupancy data is interpreted using map resolution, origin and orientation. Unknown cells remain distinct from free space.
4. Candidate frontiers are clustered and projected into reachable known-free space. Candidates are evaluated for information gain, path cost, obstacle clearance and retry history.
5. The planner generates an eight-connected A* route. It inflates occupied and unknown cells by a conservative circumscribed footprint, rejects diagonal corner cutting, collision-checks smoothing and waypoint segments, and replans when the active route becomes invalid.
6. The waypoint tracker commands forward, lateral and angular velocity through one guarded command path. The controller applies mecanum kinematics, wheel saturation and acceleration limits.
7. Progress monitoring detects a stopped robot or a target that is not getting closer. Bounded recovery stops, checks scan/localization/path state, replans, tries safe local movement where available, and abandons/blacklists a failed target. Recovery is bounded; unsafe states stop the mission.
8. Frontier exhaustion ends exploration. `complete` mode plans a return to the recorded HOME and reports completion only after reaching its tolerance.

No arbitrary maze coordinates, destination or precomputed route are selected by the autonomy stack. An explicit `/navigation/goal` is used only when the operator supplies a known destination.

## Build and run

Requirements and hardware-neutral setup are in [DEPLOYMENT.md](DEPLOYMENT.md). For Ubuntu 22.04 with ROS 2 Humble, Gazebo Classic, colcon and the listed ROS dependencies:

```bash
git clone https://github.com/kishore-palanivel/Gazebo-simulation-Bot.git
cd Gazebo-simulation-Bot
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
./tools/run_mission.sh
```

The one-command launcher starts the full visible mission (Gazebo and RViz2). To run headless, use `./tools/run_mission.sh gui:=false rviz:=false`. Alternative maze and mission examples:

```bash
ros2 launch mecanum_bot_navigation simulation.launch.py maze:=airmouse_deadends mode:=complete
ros2 launch mecanum_bot_navigation simulation.launch.py maze:=robot_narrow gui:=true rviz:=true
```

Supported fixtures include `airmouse_practice`, `airmouse_deadends`, `airmouse_loops`, `robot_narrow`, `robot_obstacles`, and supplied NIDAR reference mazes. See package launch arguments and world files for exact installed names.

### Mission modes

| Mode | Behavior |
|---|---|
| `manual` | Accepts operator commands on `/mission/cmd_vel` through the same safety gate. |
| `exploration` | Selects frontiers and stops after reachable exploration is complete. |
| `shortest_path` | Navigates to an operator-supplied known map goal using A*. |
| `return_home` | Navigates to the HOME pose recorded after localization becomes ready. |
| `complete` | Explores and then autonomously returns to HOME. |

### Useful ROS interfaces

| Interface | Purpose |
|---|---|
| `/scan_raw` | Driver/simulator LiDAR input. |
| `/scan` | Validated scan consumed by SLAM, odometry and safety. |
| `/map` | SLAM occupancy grid. |
| `/tf`, `/tf_static` | `map -> odom -> base_link -> laser_frame`. |
| `/mission/cmd_vel` | Guarded autonomous or manual velocity input. |
| `/cmd_vel` | Safety-approved planar body velocity to the controller. |
| `/wheels/setpoints` | FL/FR/RL/RR wheel angular speed commands. |
| `/safety/status` | Scan, TF, command freshness and stop reason diagnostics. |
| `/motors/status` | Controller/interlock status. |
| `/mission/state` | Mission phase, target, progress and recovery state. |
| `/navigation/goal` | Optional externally supplied map-frame destination. |
| `/navigation/return_home` | Request return to the recorded HOME pose. |

Do not start multiple autonomous command publishers in the same ROS domain. The hardware launch remains fail-closed and does not energize physical motors.

## Visualization

This RViz2 capture shows the occupancy grid, LiDAR, TF, exploration trace, planned routes, HOME, frontier/target markers and robot footprint. It is a visualization artifact, not a substitute for the numerical validation report.

![RViz2 exploration view showing map, robot, exploration trace and route layers](images/rviz-exploration.png)

The final 20-run live Gazebo campaign plot is generated from the reported measurements:

![Measured performance plot for the final 20-run campaign](../reports/live_campaign/20261201_152545/metrics.png)

## Validation evidence

The published [acceptance report](../reports/live_campaign/20261201_152545/REPORT.md) records 20 completed Gazebo missions across 10 layouts, including varied initial headings. It reports 100% reachable-grid coverage per run, zero contacts, zero unrecovered stuck events, successful return to HOME with a maximum measured error of 3.45 cm, and 848 safe/optimal A* audits. The report describes the test method and evidence limits. These are simulation results, not UP Squared hardware results.

The known safety-interlock root cause and corrective work are documented in [ROOT_CAUSE.md](../reports/live_development/ROOT_CAUSE.md). The startup-stall investigation is in [DIAGNOSIS.md](../reports/startup_stall/DIAGNOSIS.md). The [older validation report](../reports/VALIDATION.md) is explicitly fixture-only and should not be confused with the live campaign.

Re-run checks from the repository root:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src/mecanum_bot_navigation:$PYTHONPATH" \
  python3 -m pytest -q src/mecanum_bot_navigation/test
python3 tools/offline_trials.py
python3 tools/run_live_trial.py --maze airmouse_practice --seconds 1200
python3 tools/live_campaign.py --jobs 2 --seconds 1200
```

Live runs have bounded timeouts and generate per-run map, path, metric and telemetry artifacts under `reports/`. Re-running the full acceptance campaign is computationally expensive; it is not needed for a normal build/run.

## Mecanum and hardware boundary

The body convention is REP-103 (`x` forward, `y` left, `z` up) with an X-roller wheel arrangement. Inverse kinematics, wheel ordering, polarity, saturation and slew limits are implemented in the controller module. Physical wheel radius, wheelbase, track width, gear ratio, encoder counts, motor protocol and LiDAR driver must be measured or identified for the actual robot. Templates in `src/mecanum_bot_navigation/config/` intentionally do not invent those values.

Before real deployment, implement the motor HAL for the selected driver, timestamp/validate encoder feedback, configure the real LiDAR package and scan frame, verify stop behavior with wheels lifted, and commission at low speed with an accessible physical emergency stop. See [HARDWARE.md](HARDWARE.md). Do not launch the hardware backend during simulation validation.

## Licensing and provenance

This is a ground-robot ROS 2 package adapted from the inspected project while keeping the original drone workspace separate. RF2O retains its upstream GPLv3 license; the navigation package metadata declares MIT. Read [PROVENANCE.md](PROVENANCE.md) before redistribution. There is no RealSense, PX4, MAVLink, takeoff, landing or drone control path in this project.
