#!/usr/bin/env bash
# SuperLoc Cave01: ROS2 Super Odometry + ros2 bag + Rerun (Humble + ~/ros2_ws).
# Prereqs: Cave01_inner_ros1.bag extracted; Cave01_ros2 converted (see help text).

set +u
set -eo pipefail

ROS2_EP="${ROS2_EP:-${HOME}/micromamba/envs/ros2_humble}"
WS_ROOT="${WS_ROOT:-${HOME}/ros2_ws}"
DATA_DIR="/home/nas/polin/cmu-berlin/RLM/datasets/superloc_cave01_04"
BAG_ZIP="${DATA_DIR}/Cave01.bag"
BAG_ROS1="${DATA_DIR}/Cave01_inner_ros1.bag"
BAG_ROS2="${DATA_DIR}/Cave01_ros2"
VIZ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/visualizers" && pwd)"

# Cave01 IMU header stamps do not match LiDAR in this dataset; omit /imu/data for LiDAR-only odometry.
BAG_TOPICS=(/velodyne_points /camera_1/image_raw)

if [[ ! -f "${ROS2_EP}/setup.bash" ]]; then
  echo "Missing ${ROS2_EP}/setup.bash"; exit 1
fi
export AMENT_TRACE_SETUP_FILES="${AMENT_TRACE_SETUP_FILES:-}"
# shellcheck source=/dev/null
source "${ROS2_EP}/setup.bash"
# shellcheck source=/dev/null
source "${WS_ROOT}/install/setup.bash"

if [[ ! -d "${BAG_ROS2}" ]]; then
  echo "Missing ROS2 bag dir: ${BAG_ROS2}"
  echo "Extract ROS1 bag from zip if needed:"
  echo "  unzip -DD -o ${BAG_ZIP} cave01.bag && mv cave01.bag ${BAG_ROS1}"
  echo "Convert (long one-time step):"
  echo "  python3 -m rosbags.convert --src ${BAG_ROS1} --dst ${BAG_ROS2} --dst-storage sqlite3 \\"
  echo "    --src-typestore ros1_noetic --dst-typestore ros2_humble"
  exit 1
fi

MODE="${1:-help}"
case "${MODE}" in
  super)
    exec ros2 launch super_odometry vlp_16.launch.py use_sim_time:=true
    ;;
  bag)
    exec ros2 bag play "${BAG_ROS2}" --clock --read-ahead-queue-size 8000 --topics "${BAG_TOPICS[@]}"
    ;;
  rerun)
    export RERUN_USE_SIM_TIME=1
    export RERUN_CAMERA_TOPIC=/camera_1/image_raw
    export RERUN_WEB_VIEWER="${RERUN_WEB_VIEWER:-1}"
    export RERUN_OPEN_BROWSER="${RERUN_OPEN_BROWSER:-0}"
    export RERUN_WEB_PORT="${RERUN_WEB_PORT:-9190}"
    export RERUN_GRPC_PORT="${RERUN_GRPC_PORT:-9976}"
    export LD_LIBRARY_PATH="${ROS2_EP}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
    cd "${VIZ_DIR}"
    exec python3 -u rerun_visualizer.py --ros-args -p use_sim_time:=true
    ;;
  help|*)
    cat <<EOF
Cave01.bag is a ZIP wrapping ROS1 cave01.bag. Super Odometry in this repo is ROS2.

IMU issue: /imu/data header.stamp is not aligned with /velodyne_points in this bag,
so this script plays only LiDAR + camera (LiDAR-only odometry).

Three terminals (order: super -> bag -> rerun):

  bash $0 super
  bash $0 bag
  bash $0 rerun

Optional: RERUN_WEB_PORT / RERUN_GRPC_PORT if defaults are in use.
EOF
    ;;
esac
