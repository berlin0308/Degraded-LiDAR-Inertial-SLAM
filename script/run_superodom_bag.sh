#!/usr/bin/env bash
# Shortest flow for ROS 2 Humble: build once, then two terminals (live or bag).
# RGB in the bag is fine; super_odometry only needs LiDAR (+ optional IMU) topics in config/*.yaml.
set -euo pipefail

WS="${ROS2_WS:-$HOME/ros2_ws}"
BAG="${1:-}"
SENSOR_LAUNCH="${2:-vlp_16.launch.py}" # or livox_mid360.launch.py / os1_128.launch.py

if [[ ! -d "$WS/install" ]]; then
  echo "No $WS/install — build workspace first."
  echo "  If you share src/super_odometry_msgs with teammates, use:"
  echo "    bash RLM/superodom/scripts/colcon_build_with_shared_super_odometry_msgs.sh"
  exit 1
fi

# shellcheck source=/dev/null
if [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
elif [[ -f "${HOME}/micromamba/envs/ros2_humble/setup.bash" ]]; then
  source "${HOME}/micromamba/envs/ros2_humble/setup.bash"
else
  echo "No ROS 2 Humble: install /opt/ros/humble or Micromamba env ~/micromamba/envs/ros2_humble"
  exit 1
fi
# shellcheck source=/dev/null
source "$WS/install/setup.bash"

if [[ -z "$BAG" ]]; then
  echo "Usage: $0 <path-to-ros2-bag-dir-or-db3> [sensor_launch_file]"
  echo "Terminal A (already running): ros2 launch super_odometry $SENSOR_LAUNCH use_sim_time:=true"
  echo "This script (Terminal B):     $0 <bag> $SENSOR_LAUNCH"
  exit 0
fi

echo "Playing: $BAG  (with /clock — use use_sim_time:=true on launch)"
ros2 bag play "$BAG" --clock
