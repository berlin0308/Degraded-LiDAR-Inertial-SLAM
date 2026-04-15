#!/usr/bin/env bash
# Run ROS2 -> Rerun bridge with web viewer (no desktop GUI on the server).
# Requires (typical RoboStack env, install if missing):
#   pip install rerun-sdk torch
#   Camera uses in-process sensor_msgs/Image decode (no cv_bridge) so NumPy 2 + rerun-sdk is OK.
#
# Usage:
#   bash run_rerun_web_viewer.sh
# Optional env:
#   WS_ROOT=~/ros2_ws
#   RERUN_HIDE_RGB_PANEL=1   # hide the 2D RGB tile (default: RGB panel is shown; subscription uses RERUN_CAMERA_TOPIC)
#   For headless .rrd recording use start_superloc_cave01_record_rrd_background.sh (sets RERUN_SAVE_RRD, not this script).
#   RERUN_GRPC_PORT=9876 RERUN_WEB_PORT=9090
#   RERUN_OPEN_BROWSER=1   # set on a machine with a display if you want auto-open
#   RERUN_WEB_VIEWER_URL=http://YOUR_SERVER_IP  # optional; default http://127.0.0.1 for printed open URL
#   RERUN_USE_SIM_TIME=1  # when playing ros2 bag --clock (required for time sync with super_odometry)
#
# Remote browsing: the page is on 9090 but the browser also fetches gRPC on 9876 (RERUN_GRPC_PORT).
# Forward BOTH or you get "Failed to fetch" / rerun+http://127.0.0.1:9876/proxy errors:
#   ssh -L 9090:127.0.0.1:9090 -L 9876:127.0.0.1:9876 user@server
# In VS Code / Cursor Ports, add 9090 and 9876 (not only 9090).
# Copy the full URL printed by the script (includes ?url=...). Opening http://127.0.0.1:9090/ alone
# shows an empty welcome page because open_browser=0 does not pass the gRPC link to the viewer.
# Do not use `set -u`: ROS / Micromamba setup.bash references unset vars (e.g. AMENT_TRACE_SETUP_FILES).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}"

export RERUN_WEB_VIEWER=1
export RERUN_OPEN_BROWSER="${RERUN_OPEN_BROWSER:-0}"

ROS2_EP="${ROS2_EP:-${CONDA_PREFIX:-${HOME}/micromamba/envs/ros2_humble}}"
WS_ROOT="${WS_ROOT:-${ROS2_WS:-${HOME}/ros2_ws}}"

# Prefer Micromamba libstdc++ so Pillow/rerun native wheels load (fixes GLIBCXX_3.4.29 vs system lib).
if [[ -d "${ROS2_EP}/lib" ]]; then
  export LD_LIBRARY_PATH="${ROS2_EP}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
fi

if [[ -f "${ROS2_EP}/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${ROS2_EP}/setup.bash"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
fi
if [[ -f "${WS_ROOT}/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${WS_ROOT}/install/setup.bash"
fi

# -u: unbuffered logs; helps when piping or timing out during startup.
SIM_ARGS=()
case "${RERUN_USE_SIM_TIME:-}" in
  1|true|True|yes|on|ON) SIM_ARGS=(--ros-args -p use_sim_time:=true) ;;
esac
exec python3 -u rerun_visualizer.py "${SIM_ARGS[@]}" "$@"
