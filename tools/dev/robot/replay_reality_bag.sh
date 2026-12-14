#!/usr/bin/env bash
set -Eeuo pipefail

# Offline replay of a real-robot rosbag on host 1 using real-robot configs
# (hardware drivers disabled, use_sim_time:=True + ros2 bag play --clock).
#
# Usage:
#   bash tools/dev/robot/replay_reality_bag.sh ~/bags/20261214_191500_tunnel
#   bash tools/dev/robot/replay_reality_bag.sh ~/bags/20261214_191500_tunnel --slam --rate 1.0
#   bash tools/dev/robot/replay_reality_bag.sh ~/bags/20261214_191500_tunnel --no-rviz --world game

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"

if [[ $# -lt 1 || "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  sed -n '3,11p' "$0"
  exit 0
fi

BAG_DIR="$1"
shift

WORLD="${WORLD:-game}"
SLAM_MODE="False"
USE_RVIZ="True"
TUNNEL_MODE="${TUNNEL_MODE:-controller}"
PLAY_RATE="1.0"
STARTUP_DELAY_SEC="3"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --slam)
      SLAM_MODE="True"
      shift
      ;;
    --no-rviz)
      USE_RVIZ="False"
      shift
      ;;
    --world)
      WORLD="${2:?--world requires a map stem name}"
      shift 2
      ;;
    --tunnel-mode)
      TUNNEL_MODE="${2:?--tunnel-mode requires controller or supervisor}"
      shift 2
      ;;
    --rate)
      PLAY_RATE="${2:?--rate requires a positive number}"
      shift 2
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

if [[ ! -d "$BAG_DIR" ]]; then
  echo "ERROR: Bag directory does not exist: $BAG_DIR" >&2
  exit 1
fi

MAP_FILE="${MAP_FILE:-$WORKSPACE/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/${WORLD}.yaml}"
PCD_FILE="${PCD_FILE:-$WORKSPACE/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality/${WORLD}.pcd}"

set +u
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
set -u

export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-PASSIVE}"
export GOMP_SPINCOUNT="${GOMP_SPINCOUNT:-0}"

LAUNCH_PID=""
PLAY_PID=""
cleanup() {
  echo ""
  echo "[replay] Shutting down replay stack..."
  if [[ -n "$PLAY_PID" ]] && kill -0 "$PLAY_PID" 2>/dev/null; then
    kill -INT "$PLAY_PID" 2>/dev/null || true
    wait "$PLAY_PID" 2>/dev/null || true
  fi
  if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    kill -INT -- -"$LAUNCH_PID" 2>/dev/null || kill -INT "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "[replay] Launching reality navigation stack offline on host 1 (slam=$SLAM_MODE, tunnel_mode=$TUNNEL_MODE, rviz=$USE_RVIZ)..."
setsid ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:="$WORLD" \
  robot_model:=new_sentry_robot \
  map:="$MAP_FILE" \
  prior_pcd_file:="$PCD_FILE" \
  slam:="$SLAM_MODE" \
  use_sim_time:=True \
  use_robot_state_pub:=True \
  use_livox_driver:=False \
  use_gimbal_bridge:=False \
  use_voxel_clearance:=True \
  use_tunnel_align:=True \
  tunnel_mode:="$TUNNEL_MODE" \
  use_rviz:="$USE_RVIZ" \
  auto_save_map:=False \
  auto_save_pcd:=False &
LAUNCH_PID=$!

echo "[replay] Waiting ${STARTUP_DELAY_SEC}s for nodes to initialize..."
sleep "$STARTUP_DELAY_SEC"

# Replay ONLY raw sensor & C-board feedback topics so Point-LIO, small_gicp_relocalization,
# voxel_clearance, and Nav2 recompute everything cleanly from recorded real hardware data.
echo "[replay] Playing raw sensor topics from: $BAG_DIR (rate=${PLAY_RATE}x)"
ros2 bag play "$BAG_DIR" \
  --clock \
  --rate "$PLAY_RATE" \
  --topics /livox/lidar /livox/imu /livox/lidar/pointcloud /gimbal_state /lifter_state &
PLAY_PID=$!

wait "$PLAY_PID"
echo "[replay] Bag playback finished. Press Ctrl+C to close RViz/stack."
wait "$LAUNCH_PID"
