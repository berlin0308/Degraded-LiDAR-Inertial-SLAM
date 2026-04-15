#!/usr/bin/env bash
# SuperLoc Cave03: ROS1 zip-of-bags -> ROS2 sqlite -> SuperOdometry + Rerun (ROS 2 Humble).
#
# One-time prep (merge shards, fix metadata for ros2 bag info/play):
#   bash run_superloc_cave03_superodom_rerun.sh prepare
#
# Then four processes (each in its own terminal, after sourcing ROS2 + ~/ros2_ws):
#   bash run_superloc_cave03_superodom_rerun.sh velodyne
#   bash run_superloc_cave03_superodom_rerun.sh superodom
#   bash run_superloc_cave03_superodom_rerun.sh rerun
#   bash run_superloc_cave03_superodom_rerun.sh play
#
# Rerun defaults match super_odometry (/registered_scan, /laser_odometry). With bag --clock:
#   export RERUN_USE_SIM_TIME=1
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# Workspace root (parent of Cross-Modal-Filtering-SLAM)
WORKSPACE_ROOT="$(cd "${HERE}/../.." && pwd)"
CMF_ROOT="$(cd "${HERE}/.." && pwd)"
RLM_SCRIPTS="${WORKSPACE_ROOT}/scripts"
if [[ ! -f "${RLM_SCRIPTS}/run_velodyne_mill19_packets_to_cloud.sh" ]]; then
  RLM_SCRIPTS="${WORKSPACE_ROOT}/RLM/scripts"
fi

DATA="/home/nas/polin/cmu-berlin/RLM/datasets/superloc_cave01_04"
ZIP_BAG="${DATA}/Cave03.bag"
EXTRACT_DIR="${DATA}/Laurel_Cavern_Rosbag"
ROS2_BAG="${DATA}/Cave03_ros2"
CONFIG="${CMF_ROOT}/super_odometry/config/vlp_16_superloc_cave03_rc7.yaml"

patch_metadata() {
  local meta="${1:?}"
  python3 <<PY
import pathlib, re
p = pathlib.Path("${meta}")
t = p.read_text()
t = t.replace("offered_qos_profiles: []", "offered_qos_profiles: ''")
t = re.sub(
    r"type_description_hash:\s*\n\s+(RIHS01_[0-9a-f]+)",
    "type_description_hash: \\1",
    t,
)
p.write_text(t)
print("Patched", p)
PY
}

cmd="${1:-}"

if [[ "${cmd}" == "prepare" ]]; then
  if [[ ! -f "${ZIP_BAG}" ]]; then
    echo "Missing ${ZIP_BAG}"
    exit 1
  fi
  unzip -o -q "${ZIP_BAG}" -d "${DATA}"
  rm -rf "${ROS2_BAG}"
  shopt -s nullglob
  shards=("${EXTRACT_DIR}"/raw_data_core_*.bag)
  shopt -u nullglob
  if [[ ${#shards[@]} -eq 0 ]]; then
    echo "No shards under ${EXTRACT_DIR}"
    exit 1
  fi
  python3 -m rosbags.convert --src "${shards[@]}" --dst "${ROS2_BAG}"
  patch_metadata "${ROS2_BAG}/metadata.yaml"
  if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
  elif [[ -f "${HOME}/micromamba/envs/ros2_humble/setup.bash" ]]; then
    # shellcheck source=/dev/null
    source "${HOME}/micromamba/envs/ros2_humble/setup.bash"
  fi
  ros2 bag info "${ROS2_BAG}"
  exit 0
fi

if [[ "${cmd}" == "velodyne" ]]; then
  export VELODYNE_PACKETS_TOPIC=/cmu_rc7/velodyne_packets
  exec bash "${RLM_SCRIPTS}/run_velodyne_mill19_packets_to_cloud.sh"
fi

if [[ "${cmd}" == "superodom" ]]; then
  WS="${ROS2_WS:-${HOME}/ros2_ws}"
  if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
  elif [[ -f "${HOME}/micromamba/envs/ros2_humble/setup.bash" ]]; then
    # shellcheck source=/dev/null
    source "${HOME}/micromamba/envs/ros2_humble/setup.bash"
  elif [[ -n "${CONDA_PREFIX:-}" && -f "${CONDA_PREFIX}/setup.bash" ]]; then
    # shellcheck source=/dev/null
    source "${CONDA_PREFIX}/setup.bash"
  else
    echo "ROS 2 Humble not found"
    exit 1
  fi
  # shellcheck source=/dev/null
  source "${WS}/install/setup.bash"
  exec ros2 launch super_odometry vlp_16.launch.py \
    use_sim_time:=true \
    "config_file:=${CONFIG}"
fi

if [[ "${cmd}" == "rerun" ]]; then
  export RERUN_USE_SIM_TIME="${RERUN_USE_SIM_TIME:-1}"
  # Laurel Cavern shards + Cave03_ros2 have no Image topics (see start_superloc_cave03_record_rrd_background.sh header).
  export RERUN_HIDE_RGB_PANEL="${RERUN_HIDE_RGB_PANEL:-1}"
  exec bash "${HERE}/visualizers/run_rerun_web_viewer.sh"
fi

if [[ "${cmd}" == "play" ]]; then
  WS="${ROS2_WS:-${HOME}/ros2_ws}"
  if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
  elif [[ -f "${HOME}/micromamba/envs/ros2_humble/setup.bash" ]]; then
    # shellcheck source=/dev/null
    source "${HOME}/micromamba/envs/ros2_humble/setup.bash"
  elif [[ -n "${CONDA_PREFIX:-}" && -f "${CONDA_PREFIX}/setup.bash" ]]; then
    # shellcheck source=/dev/null
    source "${CONDA_PREFIX}/setup.bash"
  else
    echo "ROS 2 Humble not found"
    exit 1
  fi
  # shellcheck source=/dev/null
  source "${WS}/install/setup.bash"
  if [[ ! -d "${ROS2_BAG}" ]]; then
    echo "Missing ${ROS2_BAG}; run: $0 prepare"
    exit 1
  fi
  exec ros2 bag play "${ROS2_BAG}" --clock
fi

echo "Usage: $0 prepare | velodyne | superodom | rerun | play"
echo "Paths: ROS2 bag -> ${ROS2_BAG}"
echo "Config: ${CONFIG}"
exit 1
