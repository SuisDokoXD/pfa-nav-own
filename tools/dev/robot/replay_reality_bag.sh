#!/usr/bin/env bash
set -Eeuo pipefail

# Offline replay of a real-robot rosbag on host 1 using real-robot configs
# (hardware drivers disabled, use_sim_time:=True + ros2 bag play --clock).
#
# Usage:
#   bash tools/dev/robot/replay_reality_bag.sh ~/bags/20261214_204041_nav_debug
#   bash tools/dev/robot/replay_reality_bag.sh ~/bags/20261214_204041_nav_debug --slam --rate 1.0
#   bash tools/dev/robot/replay_reality_bag.sh ~/bags/20261214_204041_nav_debug \
#     --slam --no-rviz --extra-tag-mask 63 --save-map /tmp/map_mask63 --auto-exit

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
EXTRA_TAG_MASK=""
SAVE_MAP_PREFIX=""
AUTO_EXIT="False"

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
    --extra-tag-mask)
      EXTRA_TAG_MASK="${2:?--extra-tag-mask requires an integer 0..255}"
      shift 2
      ;;
    --save-map)
      SAVE_MAP_PREFIX="${2:?--save-map requires an output path prefix (without .yaml/.pgm)}"
      shift 2
      ;;
    --auto-exit)
      AUTO_EXIT="True"
      shift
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

if [[ -n "$EXTRA_TAG_MASK" ]] && ! [[ "$EXTRA_TAG_MASK" =~ ^[0-9]+$ && "$EXTRA_TAG_MASK" -le 255 ]]; then
  echo "ERROR: --extra-tag-mask must be an integer in 0..255 (got '$EXTRA_TAG_MASK')" >&2
  exit 2
fi

# Strip Hikvision MVS bundled Qt/libusb paths that crash RViz/PCL if present in shell env.
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  LD_LIBRARY_PATH="$(python3 -c 'import os; p=[x for x in os.environ.get("LD_LIBRARY_PATH","").split(":") if x and "/opt/MVS/" not in x]; print(":".join(p))')"
  export LD_LIBRARY_PATH
fi
unset QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM

# Intersect desired raw hardware topics with topics actually present in metadata.yaml
# so both older bags (without 91B extended MCU topics) and newer bags replay cleanly.
DESIRED_TOPICS=(
  /livox/lidar
  /livox/imu
  /livox/lidar/pointcloud
  /gimbal_state
  /lifter_state
  /gimbal_rel_yaw
  /lifter_joint_rad
  /chassis_odom_twist
  /mcu_feedback_flags
)

mapfile -t PLAY_TOPICS < <(python3 - "$BAG_DIR/metadata.yaml" "${DESIRED_TOPICS[@]}" <<'PY'
import os, sys, yaml
meta_path = sys.argv[1]
desired = sys.argv[2:]
if not os.path.isfile(meta_path):
    for t in desired:
        print(t)
    sys.exit(0)
data = yaml.safe_load(open(meta_path)) or {}
info = data.get("rosbag2_bagfile_information", {})
present = set()
for entry in info.get("topics_with_message_count", []):
    name = (entry.get("topic_metadata") or {}).get("name", "")
    if name:
        present.add(name)
matched = [t for t in desired if t in present]
for t in (matched if matched else desired):
    print(t)
PY
)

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

if [[ -n "$EXTRA_TAG_MASK" ]]; then
  echo "[replay] Applying /voxel_clearance extra_cloud_tag_filter_mask=${EXTRA_TAG_MASK}..."
  mask_ok=false
  for _ in $(seq 1 16); do
    if ros2 param set /voxel_clearance extra_cloud_tag_filter_mask "$EXTRA_TAG_MASK" >/dev/null 2>&1; then
      mask_ok=true
      break
    fi
    sleep 0.5
  done
  if [[ "$mask_ok" == true ]]; then
    echo "[replay] Set /voxel_clearance extra_cloud_tag_filter_mask=${EXTRA_TAG_MASK} OK."
  else
    echo "[replay] WARN: Could not set /voxel_clearance extra_cloud_tag_filter_mask within 8s!" >&2
  fi
fi

# Replay ONLY raw sensor & C-board feedback topics so Point-LIO, small_gicp_relocalization,
# voxel_clearance, and Nav2 recompute everything cleanly from recorded real hardware data.
echo "[replay] Playing ${#PLAY_TOPICS[@]} raw topics from: $BAG_DIR (rate=${PLAY_RATE}x)"
echo "[replay] Topics: ${PLAY_TOPICS[*]}"
ros2 bag play "$BAG_DIR" \
  --clock \
  --rate "$PLAY_RATE" \
  --topics "${PLAY_TOPICS[@]}" &
PLAY_PID=$!

wait "$PLAY_PID"
echo "[replay] Bag playback finished."

if [[ -n "$SAVE_MAP_PREFIX" ]]; then
  mkdir -p "$(dirname -- "$SAVE_MAP_PREFIX")"
  echo "[replay] Saving /map to ${SAVE_MAP_PREFIX}.{yaml,pgm}..."
  if ros2 run nav2_map_server map_saver_cli -f "$SAVE_MAP_PREFIX" --ros-args -p save_map_timeout:=8.0; then
    echo "[replay] Map saved: ${SAVE_MAP_PREFIX}.yaml"
    if [[ -f "$SCRIPT_DIR/eval_map_noise.py" ]]; then
      python3 "$SCRIPT_DIR/eval_map_noise.py" "${SAVE_MAP_PREFIX}.yaml" || true
    fi
  else
    echo "[replay] WARN: map_saver_cli failed (is --slam enabled and /map active?)" >&2
  fi
fi

if [[ "$AUTO_EXIT" == "True" ]]; then
  echo "[replay] --auto-exit requested; stopping replay stack."
  exit 0
fi

echo "[replay] Press Ctrl+C to close RViz/stack."
wait "$LAUNCH_PID"
