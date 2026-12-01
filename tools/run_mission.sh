#!/usr/bin/env bash
# Independent workspace launch with retained console diagnostics.
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$project_dir/install/setup.bash"
# Keep the default simulator graph local and separate from other robot projects.
# Explicit caller settings remain available for deliberate multi-host setups.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://127.0.0.1:11471}"
mkdir -p "$project_dir/results/console"
trial_stamp="$(date +%Y%m%d_%H%M%S)"
ros2 launch mecanum_bot_navigation simulation.launch.py gui:=true rviz:=true "$@" 2>&1 | tee "$project_dir/results/console/$trial_stamp.log"
