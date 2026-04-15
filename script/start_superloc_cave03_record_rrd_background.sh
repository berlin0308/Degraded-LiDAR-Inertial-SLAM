#!/usr/bin/env bash
# Background: Velodyne packets->cloud + SuperOdometry (Cave03 config) + Cave03_ros2 bag +
# rerun_visualizer writing a single .rrd (no web UI).
#
# RGB: Laurel Cavern (Cave03) release has no camera in the bags. Verified: (1) every ROS1 shard
# under datasets/.../Laurel_Cavern_Rosbag/raw_data_core_*.bag lists only /cmu_rc7/velodyne_packets
# and /cmu_rc7/imu/data; (2) Cave03_ros2 and Cave03_ros2_test metadata.yaml match that (no Image).
# Cave01_ros2 includes /camera_1/image_raw — different sequence. Not a rosbags convert bug.
# Optional: RERUN_SAVE_RRD=/path/name.rrd  (default: timestamp under RERUN_RECORD_DIR)
#           BAG=/path/to/Cave03_ros2_dir
#           RERUN_CAMERA_TOPIC=/your/image_raw  RERUN_HIDE_RGB_PANEL=0  (only if your bag has Image)
# Do not use `set -u`: ROS / Micromamba setup.bash references unset vars.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VIS_DIR="${SCRIPT_DIR}/visualizers"
CMF_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
RLM_SCRIPTS="${WORKSPACE_ROOT}/scripts"
if [[ ! -f "${RLM_SCRIPTS}/run_velodyne_mill19_packets_to_cloud.sh" ]]; then
  RLM_SCRIPTS="${WORKSPACE_ROOT}/RLM/scripts"
fi

RECORD_DIR="${RERUN_RECORD_DIR:-/home/nas/polin/cmu-berlin/RLM/rerun_recordings}"
mkdir -p "${RECORD_DIR}"
TS="$(date +%Y%m%d_%H%M%S)"
OUT="${RERUN_SAVE_RRD:-${RECORD_DIR}/superloc_cave03_${TS}.rrd}"
BAG="${BAG:-/home/nas/polin/cmu-berlin/RLM/datasets/superloc_cave01_04/Cave03_ros2}"
RUNDIR="${RUNDIR:-/tmp/cave03_rrd_record_run}"
mkdir -p "$RUNDIR"
CONFIG="${CMF_ROOT}/super_odometry/config/vlp_16_superloc_cave03_rc7.yaml"

pkill -9 -f "micromamba/envs/ros2_humble/bin/rerun" 2>/dev/null || true
pkill -9 -f "rerun_visualizer.py" 2>/dev/null || true
pkill -9 -f "ros2 bag play" 2>/dev/null || true
pkill -9 -f "ros2 launch super_odometry vlp_16.launch.py" 2>/dev/null || true
pkill -9 -f "velodyne_transform_node" 2>/dev/null || true
pkill -9 -f "run_velodyne_mill19_packets_to_cloud.sh" 2>/dev/null || true
pkill -9 -f "feature_extraction_node" 2>/dev/null || true
pkill -9 -f "laser_mapping_node" 2>/dev/null || true
pkill -9 -f "imu_preintegration_node" 2>/dev/null || true
sleep 2

if [[ ! -d "${BAG}" ]]; then
  echo "Missing ROS2 bag dir: ${BAG}"
  echo "If needed, run: bash ${SCRIPT_DIR}/run_superloc_cave03_superodom_rerun.sh prepare"
  exit 1
fi
if [[ ! -f "${CONFIG}" ]]; then
  echo "Missing config: ${CONFIG}"
  exit 1
fi

source "${HOME}/micromamba/envs/ros2_humble/setup.bash"
source "${HOME}/ros2_ws/install/setup.bash"

export VELODYNE_PACKETS_TOPIC="${VELODYNE_PACKETS_TOPIC:-/cmu_rc7/velodyne_packets}"
nohup bash "${RLM_SCRIPTS}/run_velodyne_mill19_packets_to_cloud.sh" \
  >"${RUNDIR}/velodyne.log" 2>&1 &
echo $! >"${RUNDIR}/velodyne.pid"
sleep 4

nohup ros2 launch super_odometry vlp_16.launch.py use_sim_time:=true "config_file:=${CONFIG}" \
  >"${RUNDIR}/superodom.log" 2>&1 &
echo $! >"${RUNDIR}/superodom.pid"
sleep 6

export RERUN_USE_SIM_TIME=1
unset RERUN_WEB_VIEWER
export RERUN_SAVE_RRD="${OUT}"
export RERUN_CAMERA_TOPIC="${RERUN_CAMERA_TOPIC:-off}"
# LiDAR-only bag: hide the empty 2D RGB tile in the viewer blueprint.
export RERUN_HIDE_RGB_PANEL="${RERUN_HIDE_RGB_PANEL:-1}"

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
echo "${OUT}" >"${RUNDIR}/rrd_path.txt"
