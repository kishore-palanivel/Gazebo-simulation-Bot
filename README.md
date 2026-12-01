# mecanum_bot_navigation

Live validation is complete on the final source revision: **222 regression tests
pass, both ROS packages build, and 20/20 Gazebo missions pass across 10 maze
layouts** (including 90-degree starting headings). The campaign measured zero
contacts, 100% reachable coverage in every run, maximum HOME error 3.45 cm, 848
safe/optimal A* audits, and zero unrecovered stuck events. See the [measured
campaign report](reports/live_campaign/20261201_152545/REPORT.md), [root-cause
report](reports/live_development/ROOT_CAUSE.md), and
[implementation status](docs/IMPLEMENTATION_STATUS.md).

For a detailed project walkthrough with an architecture diagram, mission flow,
ROS interfaces, RViz2 image, validation evidence and setup instructions, see
the [project guide](docs/PROJECT_GUIDE.md).

Independent ROS 2 Humble ground-robot workspace adapted from the existing NIDAR AirMouse implementation. The original workspace is never needed at runtime. Physical motor output is disabled; every numeric robot/sensor default belongs to an explicitly named simulation fixture, not to your unspecified hardware.

The Gazebo model uses planar holonomic actuation and rectangular collision geometry; it does not model mecanum roller contact, slip or the physical motor driver. No physical motors were enabled and the Intel UP Squared board has not been commissioned. Read [deployment commands](docs/DEPLOYMENT.md), [architecture and safety](docs/ARCHITECTURE.md), [hardware requirements](docs/HARDWARE.md), and the older fixture-only [validation report](reports/VALIDATION.md) for evidence boundaries.

```bash
# Build once, then launch the full visible simulation mission (Gazebo + RViz2).
cd "$(git rev-parse --show-toplevel)"
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
./tools/run_mission.sh
```

`./tools/run_mission.sh` is the documented one-command mission launch. Stop it
with Ctrl+C after reviewing the map and mission result.

Headless: `ros2 launch mecanum_bot_navigation simulation.launch.py`. Select `maze:=airmouse_loops`, `airmouse_deadends`, `robot_narrow`, `robot_obstacles`, `nidar_maze_v2` or a supplied reference maze. The model is a holonomic planar Gazebo plugin with rectangular collision geometry and wheel visuals; it is not a wheel-contact/roller/slip simulator. Mecanum kinematics and wheel saturation drive its velocity input.

Modes: `mode:=manual`, `exploration`, `shortest_path`, `return_home`, `complete`. Manual commands go to `/mission/cmd_vel` through the same safety gate. Exploration stops after frontier completion; complete mode also plans and returns HOME. HOME is recorded only after sensor/localization readiness. Return mode returns to this recorded HOME; use `/navigation/return_home` during an existing mission to request a meaningful return after travelling. HOME is not an arbitrary boot-time map origin.

There is no independent exit detector in the original inspected mission. Completion uses its existing frontier policy and deadline/return reserve. Explicit `/navigation/goal` supplies a known exit or other map goal. Shortest-path mode uses the original unweighted A* route; complete missions preserve the original separate optimal grid reference and clearance-biased tracking route. Unknown or unreachable goals stop safely.

```text
mecanum_bot_navigation/
  src/
    mecanum_bot_navigation/
      mecanum_bot_navigation/  # copied planning core + robot adapters
      config/                 # simulation defaults, SLAM, hardware templates
      launch/                 # simulation, RViz, SLAM, manual, autonomy, hardware
      worlds/                 # reused mazes and new ground trials
      test/                   # inherited regressions and robot-specific tests
    rf2o_laser_odometry/      # independent source + original GPLv3 license
  exploration/ path_planning/ lidar_interface/ localization/ navigation/
  mecanum_controller/ hardware_interface/ mission_manager/  # module guides
  config/ launch/ simulation/ maps/ tests/                  # entry-point guides
  tools/ maze_gen/ docs/ reports/ results/
```

Canonical source is under `src/`; top-level responsibility directories link to its modules rather than maintaining duplicate implementations. Reports include machine-readable JSON, CSV, logs and performance plots. Saved local maps, paths and mission records are in `results/`; fixture trajectories are in `reports/offline/*.json`.

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src/mecanum_bot_navigation:$PYTHONPATH" \
  python3 -m pytest -q src/mecanum_bot_navigation/test --junitxml=reports/tests.xml
python3 tools/offline_trials.py
python3 tools/offline_trials.py --world src/mecanum_bot_navigation/worlds/robot_narrow.world \
  --world src/mecanum_bot_navigation/worlds/robot_obstacles.world
python3 tools/offline_trials.py --world src/mecanum_bot_navigation/worlds/airmouse_practice.world --dynamic-obstacle
python3 tools/slam_component.py
python3 tools/generate_report.py
python3 tools/verify_preservation.py
```

No device access, motor energization, RealSense dependencies, camera sensors, PX4, MAVLink, takeoff, landing or altitude controller are included. Gazebo's GUI overview camera is only a viewer. Existing drone dependencies/configuration remain untouched. RF2O retains GPLv3 licensing; original navigation package metadata declares MIT. See [provenance](docs/PROVENANCE.md).

## Startup-stall correction

The captured desktop run `20261201_101425` stopped after 0.51 m of truth travel. The guard contained a reproduced incompatibility with SLAM Toolbox's intentional `scan_timestamp + transform_timeout` transform lead. It now accepts a bounded, separately configured SLAM TF lead while retaining strict sensor checks, stale-TF stops and jump/E-stop latches. [Debugging report and current trial evidence](reports/startup_stall/DIAGNOSIS.md).

After stopping the previous launch, start the updated graph with retained console diagnostics:

```bash
cd ~/mecanum_bot_navigation
./tools/run_mission.sh
```

`/mission/state` now includes the guard and motor stop reasons. Additional diagnostics:

```bash
ros2 topic echo /safety/status
ros2 topic echo /motors/status
```

RViz follows `base_link` and displays the rectangular chassis. No physical motor output is enabled.

The recorded `slam_same_stamp_changed` failure and its measured 2.52 m / 0.335
rad TF change are documented in the [live root-cause report](reports/live_development/ROOT_CAUSE.md).
The scan/clock delivery defect and a later frontier/clearance selection defect
were corrected and verified in live Gazebo. Historical fixture-only comparisons
remain under `reports/slam_correction/`; they are not used as live-run evidence.
