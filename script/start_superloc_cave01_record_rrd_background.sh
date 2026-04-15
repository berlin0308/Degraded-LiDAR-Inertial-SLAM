#!/usr/bin/env bash
# Background: SuperOdometry + Cave01_ros2 bag + rerun_visualizer writing a single .rrd (no web UI).
# Later: rerun /path/to/file.rrd   or   rerun --web-viewer file.rrd
#
# Optional: RERUN_SAVE_RRD=/path/name.rrd  (default: timestamp under RERUN_RECORD_DIR)
#           BAG=/path/to/ros2_bag_dir
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VIS_DIR="${SCRIPT_DIR}/visualizers"
RECORD_DIR="${RERUN_RECORD_DIR:-/home/nas/polin/cmu-berlin/RLM/rerun_recordings}"
mkdir -p "${RECORD_DIR}"
TS="$(date +%Y%m%d_%H%M%S)"
OUT="${RERUN_SAVE_RRD:-${RECORD_DIR}/superloc_cave01_${TS}.rrd}"
BAG="${BAG:-/home/nas/polin/cmu-berlin/RLM/datasets/superloc_cave01_04/Cave01_ros2}"
RUNDIR="${RUNDIR:-/tmp/cave01_rrd_record_run}"
mkdir -p "$RUNDIR"

pkill -9 -f "rerun_visualizer.py" 2>/dev/null || true
pkill -9 -f "ros2 bag play.*Cave01_ros2" 2>/dev/null || true
pkill -9 -f "ros2 bag play.*Cave03_ros2" 2>/dev/null || true
pkill -9 -f "ros2 launch super_odometry vlp_16.launch.py" 2>/dev/null || true
pkill -9 -f "velodyne_transform_node" 2>/dev/null || true
pkill -9 -f "feature_extraction_node" 2>/dev/null || true
pkill -9 -f "laser_mapping_node" 2>/dev/null || true
pkill -9 -f "imu_preintegration_node" 2>/dev/null || true
sleep 2

source "${HOME}/micromamba/envs/ros2_humble/setup.bash"
source "${HOME}/ros2_ws/install/setup.bash"

CFG="$(ros2 pkg prefix super_odometry)/share/super_odometry/config/vlp_16.yaml"
nohup ros2 launch super_odometry vlp_16.launch.py use_sim_time:=true "config_file:=${CFG}" \
  >"${RUNDIR}/superodom.log" 2>&1 &
echo $! >"${RUNDIR}/superodom.pid"
sleep 6

export RERUN_USE_SIM_TIME=1
unset RERUN_WEB_VIEWER
export RERUN_SAVE_RRD="${OUT}"
export RERUN_CAMERA_TOPIC="${RERUN_CAMERA_TOPIC:-/camera_1/image_raw}"

ROS2_EP="${HOME}/micromamba/envs/ros2_humble"
if [[ -d "${ROS2_EP}/lib" ]]; then export LD_LIBRARY_PATH="${ROS2_EP}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"; fi
cd "${VIS_DIR}"
# shellcheck source=/dev/null
source "${ROS2_EP}/setup.bash"
# shellcheck source=/dev/null
source "${HOME}/ros2_ws/install/setup.bash"

nohup python3 -u rerun_visualizer.py --ros-args -p use_sim_time:=true \
  >"${RUNDIR}/rerun_record.log" 2>&1 &
echo $! >"${RUNDIR}/rerun.pid"
sleep 4

nohup ros2 bag play "${BAG}" --clock >"${RUNDIR}/bag_play.log" 2>&1 &
echo $! >"${RUNDIR}/bag_play.pid"

echo "Recording .rrd (background) -> ${OUT}"
echo "Logs: ${RUNDIR}  PIDs:" && cat "${RUNDIR}"/*.pid
echo "Wrote path -> ${RUNDIR}/rrd_path.txt"
echo "${OUT}" > "${RUNDIR}/rrd_path.txt"
