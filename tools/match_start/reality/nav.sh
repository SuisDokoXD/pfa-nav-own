#!/usr/bin/env bash
set -Eeuo pipefail

# Real-robot localization and navigation entry point. Resolve every path from
# this repository so an older pfa-nav workspace can never be sourced silently.
WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
SETUP_FILE="${SETUP_FILE:-$WORKSPACE/install/setup.bash}"
WORLD="${WORLD:-game}"
MAP_FILE="${MAP_FILE:-$WORKSPACE/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/${WORLD}.yaml}"
PCD_FILE="${PCD_FILE:-$WORKSPACE/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality/${WORLD}.pcd}"
NAMESPACE="${NAMESPACE:-}"
ROBOT_MODEL="${ROBOT_MODEL:-pfa_sentry_robot}"
SLAM_MODE="${SLAM_MODE:-False}"
USE_RVIZ="${USE_RVIZ:-False}"
USE_ROBOT_STATE_PUB="${USE_ROBOT_STATE_PUB:-True}"
USE_LIVOX_DRIVER="${USE_LIVOX_DRIVER:-True}"
USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-False}"
USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-False}"
TUNNEL_MODE="${TUNNEL_MODE:-controller}"
USE_GIMBAL_BRIDGE="${USE_GIMBAL_BRIDGE:-False}"
if [[ -z "${GIMBAL_PORT:-}" ]]; then
  if [[ -e /dev/gimbal ]]; then
    GIMBAL_PORT="/dev/gimbal"
  else
    GIMBAL_PORT="/dev/ttyACM0"
  fi
fi
AUTO_SAVE_MAP="${AUTO_SAVE_MAP:-False}"
if [[ "${SLAM_MODE,,}" == "true" ]]; then
  AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-True}"
else
  AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-False}"
fi
ROS_LOG_DIR="${ROS_LOG_DIR:-$WORKSPACE/log/ros}"
NAV_CPU_AFFINITY="${NAV_CPU_AFFINITY:-}"

# Keep Python bytecode caches out of the repository tree.
export PYTHONPYCACHEPREFIX="${PYTHONPYCACHEPREFIX:-${HOME:-/home/pfa}/.cache/pfa-pycache}"
# Eliminate OpenMP busy-wait spinning on single-host NUC.
# NOTE: Do NOT force ROS_LOCALHOST_ONLY=1 under ROS 2 Humble FastDDS — it disables SHM
# transport and forces >212 KB BEST_EFFORT LiDAR clouds onto UDP loopback (causing silent drops).
export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-PASSIVE}"
export GOMP_SPINCOUNT="${GOMP_SPINCOUNT:-0}"

if [[ ! -f "$SETUP_FILE" || ! -s "$SETUP_FILE" ]]; then
  echo "ERROR: required workspace setup file is missing or empty: $SETUP_FILE" >&2
  exit 1
fi

if [[ "${SLAM_MODE,,}" != "true" ]]; then
  for required in "$MAP_FILE" "$PCD_FILE"; do
    if [[ ! -f "$required" || ! -s "$required" ]]; then
      echo "ERROR: required navigation file is missing or empty: $required" >&2
      echo "After SLAM, install the matching grid/PCD set with: bash tools/map/prepare_reality_map.sh $WORLD --copy" >&2
      exit 1
    fi
  done
fi

mkdir -p "$ROS_LOG_DIR"
export ROS_LOG_DIR

# Sanitize interactive shell environment before sourcing ROS 2:
# Robot mini-PC shells may export Hikrobot MVS library paths (conflicting libusb/PCL)
# and Qt5 plugin paths (causing Qt5/Qt6 crashes in RViz2). Strip them cleanly.
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  _clean_ld_parts=()
  IFS=':' read -r -a _raw_ld_parts <<< "$LD_LIBRARY_PATH"
  for _p in "${_raw_ld_parts[@]}"; do
    case "$_p" in
      ""|/opt/MVS/lib|/opt/MVS/lib/*)
        ;;
      *)
        _clean_ld_parts+=("$_p")
        ;;
    esac
  done
  if (( ${#_clean_ld_parts[@]} > 0 )); then
    LD_LIBRARY_PATH="$(IFS=':'; echo "${_clean_ld_parts[*]}")"
    export LD_LIBRARY_PATH
  else
    unset LD_LIBRARY_PATH
  fi
  unset _clean_ld_parts _raw_ld_parts _p
fi
unset QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM

set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
# shellcheck source=/dev/null
source "$SETUP_FILE"
set -u

cd "$WORKSPACE"
echo "[pfa_navigation] workspace: $WORKSPACE"
echo "[pfa_navigation] robot_model: $ROBOT_MODEL (slam=$SLAM_MODE, voxel_clearance=$USE_VOXEL_CLEARANCE, tunnel_align=$USE_TUNNEL_ALIGN[$TUNNEL_MODE], gimbal_bridge=$USE_GIMBAL_BRIDGE[$GIMBAL_PORT])"
echo "[pfa_navigation] map: $MAP_FILE"
echo "[pfa_navigation] point cloud: $PCD_FILE"
echo "[pfa_navigation] namespace: ${NAMESPACE:-<empty>}"
echo "[pfa_navigation] RViz: $USE_RVIZ"

launch_args=(
  world:="$WORLD" \
  robot_model:="$ROBOT_MODEL" \
  map:="$MAP_FILE" \
  prior_pcd_file:="$PCD_FILE" \
  slam:="$SLAM_MODE" \
  use_sim_time:=False \
  use_robot_state_pub:="$USE_ROBOT_STATE_PUB" \
  use_livox_driver:="$USE_LIVOX_DRIVER" \
  use_voxel_clearance:="$USE_VOXEL_CLEARANCE" \
  use_tunnel_align:="$USE_TUNNEL_ALIGN" \
  tunnel_mode:="$TUNNEL_MODE" \
  use_gimbal_bridge:="$USE_GIMBAL_BRIDGE" \
  gimbal_port:="$GIMBAL_PORT" \
  use_rviz:="$USE_RVIZ" \
  auto_save_map:="$AUTO_SAVE_MAP" \
  auto_save_pcd:="$AUTO_SAVE_PCD"
)

# ROS 2 rejects an empty CLI value (namespace:=). The launch defaults to "".
if [[ -n "$NAMESPACE" ]]; then
  launch_args+=("namespace:=$NAMESPACE")
fi

if [[ -n "$NAV_CPU_AFFINITY" ]]; then
  echo "[pfa_navigation] CPU affinity: $NAV_CPU_AFFINITY (OMP_WAIT_POLICY=$OMP_WAIT_POLICY)"
  exec taskset -c "$NAV_CPU_AFFINITY" ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py "${launch_args[@]}" "$@"
fi
echo "[pfa_navigation] OMP_WAIT_POLICY=$OMP_WAIT_POLICY GOMP_SPINCOUNT=$GOMP_SPINCOUNT"
exec ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py "${launch_args[@]}" "$@"
