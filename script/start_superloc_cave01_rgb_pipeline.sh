#!/usr/bin/env bash
# SuperLoc Cave01 (ROS2 bag): LiDAR + IMU + RGB — SuperOdometry + Rerun with camera.
# Cave03 has no Image topics in the bag; use this script when you need RGB in Rerun.
set -eo pipefail

RUNDIR=/tmp/cave01_rgb_pipeline_run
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

BAG="${1:-/home/nas/polin/cmu-berlin/RLM/datasets/superloc_cave01_04/Cave01_ros2}"
CFG="$(ros2 pkg prefix super_odometry)/share/super_odometry/config/vlp_16.yaml"

nohup ros2 launch super_odometry vlp_16.launch.py use_sim_time:=true "config_file:=${CFG}" \
  >"${RUNDIR}/superodom.log" 2>&1 &
echo $! >"${RUNDIR}/superodom.pid"
sleep 6

export RERUN_USE_SIM_TIME=1 RERUN_WEB_VIEWER=1 RERUN_OPEN_BROWSER=0
export RERUN_CAMERA_TOPIC="${RERUN_CAMERA_TOPIC:-/camera_1/image_raw}"
export RERUN_GRPC_PORT="${RERUN_GRPC_PORT:-9876}" RERUN_WEB_PORT="${RERUN_WEB_PORT:-9090}"
ROS2_EP="${HOME}/micromamba/envs/ros2_humble"
if [[ -d "${ROS2_EP}/lib" ]]; then export LD_LIBRARY_PATH="${ROS2_EP}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"; fi
cd /home/nas/polin/cmu-berlin/RLM/Cross-Modal-Filtering-SLAM/script/visualizers
nohup bash ./run_rerun_web_viewer.sh >"${RUNDIR}/rerun.log" 2>&1 &
echo $! >"${RUNDIR}/rerun.pid"
sleep 4

nohup ros2 bag play "${BAG}" --clock >"${RUNDIR}/bag_play.log" 2>&1 &
echo $! >"${RUNDIR}/bag_play.pid"

echo "Started Cave01 RGB pipeline. Logs: ${RUNDIR}"
echo "Bag: ${BAG}"
echo "Rerun camera topic: ${RERUN_CAMERA_TOPIC}"
cat "${RUNDIR}"/*.pid
