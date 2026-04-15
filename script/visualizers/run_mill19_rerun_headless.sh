#!/usr/bin/env bash
# Headless Rerun web viewer for MILL19 + Super Odometry default topics.
#
# Before this terminal, start (else no data in Rerun):
#   - super_odometry + velodyne_transform + bag (e.g. RLM/scripts/run_mill19_superodom_bag.sh)
#
# Browsing:
#   1) SSH from your laptop (forward BOTH ports — gRPC is not optional):
#        ssh -L 9090:127.0.0.1:9090 -L 9876:127.0.0.1:9876 user@headless-host
#   2) Open the full URL printed below (includes ?url=...). Plain http://127.0.0.1:9090/ is empty.
#
# Optional env:
#   RERUN_WEB_PORT / RERUN_GRPC_PORT — change ports if 9090/9876 are taken
#   RERUN_WEB_VIEWER_URL — default http://127.0.0.1 (correct after SSH -L to laptop)
#   If you must open via server hostname without SSH, set BOTH:
#     RERUN_WEB_VIEWER_URL=http://YOUR_SERVER_IP
#     (and ensure firewall allows TCP to RERUN_WEB_PORT and RERUN_GRPC_PORT from your client)
#
# Do not use `set -u` before sourcing ROS setup.bash.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export RERUN_POINTCLOUD_TOPIC="${RERUN_POINTCLOUD_TOPIC:-/registered_scan}"
export RERUN_ODOMETRY_TOPIC="${RERUN_ODOMETRY_TOPIC:-/laser_odometry}"
export RERUN_CAMERA_TOPIC="${RERUN_CAMERA_TOPIC:-/cmu_rc3/camera_1/image_raw}"
# Bag + super_odometry use /clock; node must use sim time or callbacks stall / show nothing.
export RERUN_USE_SIM_TIME="${RERUN_USE_SIM_TIME:-1}"
# Optional: path to write the open-in-browser URL (one line) for scripts / Cursor port-forward.
export RERUN_OPEN_URL_FILE="${RERUN_OPEN_URL_FILE:-/tmp/rerun_mill19_open_url.txt}"

exec bash "${SCRIPT_DIR}/run_rerun_web_viewer.sh" "$@"
