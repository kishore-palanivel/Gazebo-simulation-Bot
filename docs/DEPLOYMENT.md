# Installation and operation

Inspected host: Ubuntu 22.04.5 LTS, Python 3.10.12, ROS 2 Humble, NumPy 1.21.5, SciPy 1.8.0, Gazebo Classic, SLAM Toolbox, RViz2, colcon. All software needed for the delivered build is already installed here. No system dependency or original underlay was modified. The UP Squared board itself has not been inspected; use Ubuntu 22.04 x86_64 and Humble there if its installed OS and drivers permit it. Gazebo Classic/Humble are used for compatibility with the existing project; migrating simulator versions is separate work.

On a fresh board, install ROS 2 Humble using the [official Ubuntu installation instructions](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html), then run:

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep python3-numpy \
  python3-scipy python3-pytest python3-yaml python3-matplotlib \
  ros-humble-slam-toolbox ros-humble-tf2-ros ros-humble-tf2-geometry-msgs \
  ros-humble-rviz2 ros-humble-gazebo-ros-pkgs ros-humble-eigen3-cmake-module \
  libeigen3-dev libboost-dev libceres-dev libtbb-dev libgoogle-glog-dev
# Initialize rosdep only if /etc/ros/rosdep/sources.list.d/20-default.list is absent:
sudo rosdep init
rosdep update
```

Copy the entire `mecanum_bot_navigation` directory to the board. The independently built RF2O source lives in `src/`; do not source the drone workspace or the old LiDAR workspace. Install the actual vendor LiDAR driver only after the model is known. Optional IMU fusion additionally needs `sudo apt install ros-humble-robot-localization`; a future serial adapter may need `python3-serial` and device-specific user permissions. No Raspberry Pi GPIO API is used.

```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin LANG=C.UTF-8 bash --noprofile --norc
source /opt/ros/humble/setup.bash
cd ~/mecanum_bot_navigation
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select mecanum_bot_navigation
colcon test-result --verbose
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src/mecanum_bot_navigation:$PYTHONPATH" \
  python3 -m pytest -q src/mecanum_bot_navigation/test --junitxml=reports/tests.xml
```

Simulation and visualization:

```bash
# Single command, including ROS setup, Gazebo, RF2O, SLAM, autonomy and RViz:
./tools/run_mission.sh
# Headless equivalent:
./tools/run_mission.sh gui:=false rviz:=false
# Bounded, recorded and objectively evaluated mission:
python3 tools/run_live_trial.py --maze airmouse_practice --seconds 1200 --record
# Full live acceptance campaign (four isolated simulator graphs):
python3 tools/live_campaign.py --jobs 4 --seconds 1200
# Each run retains mission/evaluation JSON, map, paths, rosbag and A*/Dijkstra audit.

ros2 launch mecanum_bot_navigation simulation.launch.py gui:=true rviz:=true
# Alternative maze and mode:
ros2 launch mecanum_bot_navigation simulation.launch.py maze:=airmouse_deadends mode:=complete
ros2 launch mecanum_bot_navigation manual_control.launch.py
ros2 launch mecanum_bot_navigation autonomous_navigation.launch.py
# Standalone visualization; needs an existing graph:
ros2 run rviz2 rviz2 -d src/mecanum_bot_navigation/config/mission.rviz --ros-args -p use_sim_time:=true
# Standalone SLAM; needs filtered scans and odom TF already running:
ros2 launch mecanum_bot_navigation slam.launch.py
```

Run only one simulation/mission publisher per ROS domain. Put each alternative command in a fresh run, not on top of another stack. `platform_file:=/absolute/simulation.yaml` changes fixture geometry and mount extrinsics together; the launch generates the matching SDF. Only planar LiDAR mounting is supported by 2D mapping (roll=pitch=0); yaw, x/y/z are configurable. Numeric defaults are simulation examples.

`run_mission.sh` defaults to local-only ROS domain 71 and Gazebo port 11471;
it honors explicit environment settings. Set `ROS_DOMAIN_ID=71` and
`ROS_LOCALHOST_ONLY=1` in diagnostic terminals for that graph. Direct `ros2 launch`
commands use the caller's environment. The live runner defaults to domain 71
and accepts `--domain-id` for isolated runs; do not run it alongside an existing
mission in the same domain. `spawn_x`, `spawn_y`, `spawn_yaw` launch arguments
(or corresponding runner flags) support different initial poses. HOME is always
recorded from the ready navigation estimate, independent of those test settings.

The LiDAR interface's `clock_wait_timeout` (default 0.2 s) bounds waiting for a
sensor timestamp's independently transported clock update. It never publishes a
future scan. `connectivity_timeout` bounds a stopped HOME-reconnection wait
(default 120 s); ordinary commanded-motion stuck detection remains 12 s.
`/safety/status` retains the first triggering TF sample under `latched_fault`.

Manual control, goal navigation and stopping:

```bash
# In another sourced terminal, manual mode only; repeat commands at 10 Hz.
# The guard still requires valid scans, observable geometry and fresh localization.
ros2 topic pub -r 10 /mission/cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0}, angular: {z: 0.0}}'
# In shortest_path mode, supply a known-free map goal:
ros2 topic pub --once /navigation/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}'
ros2 service call /navigation/return_home std_srvs/srv/Trigger '{}'
ros2 service call /mission/emergency_stop std_srvs/srv/SetBool '{data: true}'
ros2 service call /motors/emergency_stop std_srvs/srv/SetBool '{data: true}'
# Release only after the cause is resolved. A fresh command is required.
ros2 service call /mission/emergency_stop std_srvs/srv/SetBool '{data: false}'
ros2 service call /motors/emergency_stop std_srvs/srv/SetBool '{data: false}'
```

Stop using Ctrl+C. Critical-process failure shuts down the simulator. A real driver must additionally implement its own independent communication watchdog and hardware stop; application shutdown cannot guarantee a last packet reaches a disconnected device.

Reproduce validation:

```bash
# Full visible mission: Gazebo + RViz2, with retained map/path outputs.
./tools/run_mission.sh
# Bounded, recorded one-off live run:
python3 tools/run_live_trial.py --seconds 900 --maze airmouse_practice \
  --gui --rviz --record --domain-id 96 --label manual
# Full 20-run / 10-layout campaign (takes substantially longer):
python3 tools/live_campaign.py --jobs 2 --seconds 1200
# Rebuild report from closed campaign bags:
python3 - <<'PY'
import sys
sys.path.insert(0, 'tools')
import report_live_campaign
report_live_campaign.report('reports/live_campaign/20261201_152545')
PY
python3 tools/offline_trials.py
python3 tools/offline_trials.py --world src/mecanum_bot_navigation/worlds/robot_narrow.world \
  --world src/mecanum_bot_navigation/worlds/robot_obstacles.world
python3 tools/offline_trials.py --world src/mecanum_bot_navigation/worlds/airmouse_practice.world --dynamic-obstacle
python3 tools/slam_component.py
python3 tools/generate_report.py
python3 tools/verify_preservation.py
```

`run_live_trial.py` captures launch logs, mission/evaluation JSON, a closed ROS bag, A* audits, source hash, and host resource use. A trial passes only after mission success, 95%+ reachable coverage, zero contacts, HOME error <=10 cm, complete bag metadata, and safe/optimal path audits. `live_campaign.py` uses separate ROS domains/Gazebo ports and halts scheduling if a run fails. The [2026-12-01 acceptance report](../reports/live_campaign/20261201_152545/REPORT.md) records 20/20 passes across 10 layouts. Direct launches use the caller's ROS domain and Gazebo master; choose unused values when running multiple instances. Stop a direct launch with Ctrl+C.

```bash
ros2 topic hz /scan
ros2 topic echo /lidar/status
ros2 topic echo /mission/state
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic echo /wheels/setpoints
```

Sensor-only deployment configuration (no motors) uses the vendor-neutral driver launcher with the verified package/executable/YAML and actual scan output topic. The driver must set `laser_frame`; publish the calibrated `base_link -> laser_frame` static TF exactly once. Override `lidar_interface` sensing limits to the measured sensor specification rather than leaving fixture defaults.

```bash
ros2 launch mecanum_bot_navigation lidar_driver.launch.py \
  driver_package:=ACTUAL_PACKAGE driver_executable:=ACTUAL_EXECUTABLE \
  driver_params:=/absolute/verified_vendor.yaml driver_scan_topic:=/scan
ros2 launch mecanum_bot_navigation localization.launch.py source:=rf2o
# Encoder alternative, never alongside the RF2O TF publisher:
ros2 launch mecanum_bot_navigation localization.launch.py source:=wheels \
  geometry_file:=/absolute/measured_geometry.yaml
# Optional fusion makes EKF the sole odom TF publisher:
ros2 launch mecanum_bot_navigation localization.launch.py source:=wheels \
  geometry_file:=/absolute/measured_geometry.yaml use_imu:=true
```

`hardware.launch.py` deliberately fails closed and never opens a motor port. Complete the hardware template, implement the model-specific HAL transport, verify feedback/watchdog/safety configuration, and obtain explicit motor approval before changing that gate. A mock controller is not a hardware driver.
