#!/usr/bin/env bash
set -Eeuo pipefail

# Isolated launcher for the RMUL2027 6m x 1m slalom racing profile (Scheme A).
# Uses dedicated config/reality/nav2_params_new_sentry_slalom.yaml with:
#   - local_costmap static_layer.enabled=false (preloads liblayers.so without slowing 6m straights)
#   - global_costmap static_layer enabled (strictly enforces painted S-curve barriers)
#   - tunnel_align disabled (no low beam in slalom course)
#   - prior 3D .pcd untouched for full small_gicp_relocalization convergence
#
# Usage:
#   bash tools/dev/robot/launch_slalom_reality.sh --world slalom --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/slalom_painted.yaml
#   bash tools/dev/robot/launch_slalom_reality.sh --world slalom --map /path/to/slalom_painted.yaml --pcd /path/to/slalom.pcd
#   bash tools/dev/robot/launch_slalom_reality.sh --world corridor_test --replay --no-rviz

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"

WORLD="slalom"
MAP_OVERRIDE=""
PCD_OVERRIDE=""
GIMBAL_PORT="/dev/ttyACM0"
USE_GIMBAL="True"
USE_RVIZ="True"
REPLAY_MODE="False"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --world)
      WORLD="${2:?--world requires a map stem name}"
      shift 2
      ;;
    --map)
      MAP_OVERRIDE="${2:?--map requires a YAML file path}"
      shift 2
      ;;
    --pcd)
      PCD_OVERRIDE="${2:?--pcd requires a PCD file path}"
      shift 2
      ;;
    --port)
      GIMBAL_PORT="${2:?--port requires a serial device path}"
      shift 2
      ;;
    --no-gimbal)
      USE_GIMBAL="False"
      shift
      ;;
    --no-rviz)
      USE_RVIZ="False"
      shift
      ;;
    --replay)
      REPLAY_MODE="True"
      shift
      ;;
    -h|--help)
      sed -n '4,16p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

# Strip Hikvision MVS bundled Qt/libusb paths that crash RViz/PCL if present in shell env.
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  LD_LIBRARY_PATH="$(python3 -c 'import os; p=[x for x in os.environ.get("LD_LIBRARY_PATH","").split(":") if x and "/opt/MVS/" not in x]; print(":".join(p))')"
  export LD_LIBRARY_PATH
fi
unset QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM

set +u
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
set -u

PARAMS_FILE="$WORKSPACE/install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/reality/nav2_params_new_sentry_slalom.yaml"
if [[ ! -f "$PARAMS_FILE" ]]; then
  echo "ERROR: Slalom params file not found: $PARAMS_FILE" >&2
  echo "Rebuild first: colcon build --packages-select pb2025_nav_bringup --symlink-install" >&2
  exit 1
fi

GIMBAL_PARAMS_FILE="$WORKSPACE/install/gimbal_bridge/share/gimbal_bridge/config/gimbal_bridge_slalom.yaml"
if [[ ! -f "$GIMBAL_PARAMS_FILE" ]]; then
  echo "ERROR: Slalom gimbal_bridge params file not found: $GIMBAL_PARAMS_FILE" >&2
  echo "Rebuild first: colcon build --packages-select gimbal_bridge --symlink-install" >&2
  exit 1
fi

MAP_DIR="$WORKSPACE/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality"
PCD_DIR="$WORKSPACE/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality"
MAP_FILE="${MAP_OVERRIDE:-$MAP_DIR/${WORLD}.yaml}"
PCD_FILE="${PCD_OVERRIDE:-$PCD_DIR/${WORLD}.pcd}"

USE_SIM_TIME="False"
USE_LIVOX="True"
if [[ "$REPLAY_MODE" == "True" ]]; then
  USE_SIM_TIME="True"
  USE_LIVOX="False"
  USE_GIMBAL="False"
fi

echo "[slalom] world=$WORLD"
echo "[slalom] params=$PARAMS_FILE"
echo "[slalom] gimbal_params=$GIMBAL_PARAMS_FILE"
echo "[slalom] map=$MAP_FILE"
echo "[slalom] pcd=$PCD_FILE"
echo "[slalom] replay=$REPLAY_MODE sim_time=$USE_SIM_TIME livox=$USE_LIVOX gimbal=$USE_GIMBAL($GIMBAL_PORT) rviz=$USE_RVIZ"

exec ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:="$WORLD" \
  robot_model:=new_sentry_robot \
  params_file:="$PARAMS_FILE" \
  map:="$MAP_FILE" \
  prior_pcd_file:="$PCD_FILE" \
  slam:=False \
  use_sim_time:="$USE_SIM_TIME" \
  use_robot_state_pub:=True \
  use_livox_driver:="$USE_LIVOX" \
  use_gimbal_bridge:="$USE_GIMBAL" \
  gimbal_port:="$GIMBAL_PORT" \
  gimbal_params_file:="$GIMBAL_PARAMS_FILE" \
  use_voxel_clearance:=True \
  use_tunnel_align:=False \
  use_rviz:="$USE_RVIZ" \
  auto_save_map:=False \
  auto_save_pcd:=False
