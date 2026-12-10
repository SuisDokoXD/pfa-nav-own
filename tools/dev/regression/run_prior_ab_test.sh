#!/usr/bin/env bash
set -eo pipefail

# Automated 8-leg RMUC 2027 prior-map (slam:=False + tunnel_mask_map) regression test
# with 3-metric voxel_clearance perception health audit.
# NOTE: Launches Ignition Gazebo GUI window and cleans up ROS/Gazebo processes + /dev/shm on exit.

REG_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd -- "$REG_DIR/../../.." && pwd)"
BRINGUP_DIR="$WS_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup"

TAG="prior_8leg"
OUT_DIR="${OUT_DIR:-$WS_ROOT/log/regression}"
MAP_YAML="${MAP_YAML:-$BRINGUP_DIR/map/simulation/game.yaml}"
PRIOR_PCD="${PRIOR_PCD:-$BRINGUP_DIR/pcd/simulation/game.pcd}"
USE_RVIZ="${USE_RVIZ:-False}"
HEADLESS="${HEADLESS:-True}"
ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
PARAMS_FILE="${PARAMS_FILE:-}"
TUNNEL_MODE="${TUNNEL_MODE:-supervisor}"

usage() {
  cat <<EOF
Usage: $(basename "$0") [tag] [options]

Run the 8-leg all-4-tunnels RMUC 2027 prior-map navigation benchmark in Gazebo.

Options:
      --tag NAME       Output file prefix (default: $TAG)
      --map YAML       Prior 2D map YAML with sibling <stem>_tunnel_mask.yaml
                       (default: $MAP_YAML)
      --pcd FILE       Prior 3D PCD file for small_gicp_relocalization
                       (default: $PRIOR_PCD)
      --out-dir DIR    Directory for logs and JSON report (default: $OUT_DIR)
      --params YAML    Optional override params_file for A/B localization comparisons
      --tunnel-mode M  Tunnel backend: supervisor (default) or controller
      --rviz           Launch RViz during the test
  -h, --help           Show this help

Examples:
  bash tools/regression/run_prior_ab_test.sh demo_watch \\
    --map /path/to/rmuc_2027_full.yaml --pcd /path/to/rmuc_2027_full.pcd
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tag)
      TAG="${2:?--tag requires a value}"
      shift 2
      ;;
    --map)
      MAP_YAML="${2:?--map requires a value}"
      shift 2
      ;;
    --pcd)
      PRIOR_PCD="${2:?--pcd requires a value}"
      shift 2
      ;;
    --out-dir)
      OUT_DIR="${2:?--out-dir requires a value}"
      shift 2
      ;;
    --params)
      PARAMS_FILE="${2:?--params requires a value}"
      shift 2
      ;;
    --tunnel-mode)
      TUNNEL_MODE="${2:?--tunnel-mode requires a value}"
      shift 2
      ;;
    --rviz)
      USE_RVIZ="True"
      shift
      ;;
    --gui)
      HEADLESS="False"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    -*)
      echo "ERROR: Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      TAG="$1"
      shift
      ;;
  esac
done

if [[ ! -f "$MAP_YAML" ]]; then
  echo "ERROR: Prior map YAML not found: $MAP_YAML (pass --map <path>)" >&2
  exit 1
fi
if [[ ! -f "$PRIOR_PCD" ]]; then
  echo "ERROR: Prior PCD not found: $PRIOR_PCD (pass --pcd <path>)" >&2
  exit 1
fi

mkdir -p "$OUT_DIR"

set +u
source /opt/ros/humble/setup.bash
source "$WS_ROOT/install/setup.bash"
cd "$WS_ROOT"

GZ_PID=""
NAV_PID=""
cleanup() {
  set +e
  for pid in "$NAV_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] && kill -TERM -"$pid" 2>/dev/null || true
  done
  sleep 2
  bash "$WS_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh" --include-sim --force >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
trap cleanup EXIT INT TERM

bash "$WS_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh" --include-sim --force >/dev/null 2>&1 || true
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
sleep 1

echo "[$TAG] Launching Gazebo (rmuc_2027, $ROBOT_MODEL, headless=$HEADLESS)..."
setsid ros2 launch rmu_gazebo_simulator bringup_sim.launch.py \
  world:=rmuc_2027 robot_model:="$ROBOT_MODEL" headless:="$HEADLESS" \
  > "$OUT_DIR/${TAG}_gz.log" 2>&1 &
GZ_PID=$!

for _ in $(seq 1 25); do
  if grep -q "OK creation of entity" "$OUT_DIR/${TAG}_gz.log" 2>/dev/null; then
    sleep 4
    break
  fi
  sleep 1
done

echo "[$TAG] Launching Nav2 PRIOR-MAP + TUNNEL MASK (slam:=False, tunnel_mode:=$TUNNEL_MODE)..."
nav_extra_args=()
if [[ -n "$PARAMS_FILE" ]]; then
  nav_extra_args+=(params_file:="$PARAMS_FILE")
fi
setsid ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2027 robot_model:="$ROBOT_MODEL" slam:=False \
  map:="$MAP_YAML" \
  prior_pcd_file:="$PRIOR_PCD" \
  use_voxel_clearance:=True use_tunnel_align:=True tunnel_mode:="$TUNNEL_MODE" use_rviz:="$USE_RVIZ" \
  "${nav_extra_args[@]}" \
  > "$OUT_DIR/${TAG}_nav.log" 2>&1 &
NAV_PID=$!

for _ in $(seq 1 25); do
  if ros2 param set /red_standard_robot1/voxel_clearance log_classify_stats true >/dev/null 2>&1; then
    echo "[$TAG] log_classify_stats enabled"
    break
  fi
  sleep 1
done

python3 -u "$REG_DIR/ab_prior_tunnel_test.py" "$TAG" "$OUT_DIR/${TAG}_results.json" \
  --ros-args -r /tf:=/red_standard_robot1/tf -r /tf_static:=/red_standard_robot1/tf_static

echo "=== STATS SUMMARY ($TAG) ==="
python3 "$REG_DIR/voxel_health_audit.py" \
  --log "$OUT_DIR/${TAG}_nav.log" \
  --json "$OUT_DIR/${TAG}_results.json" \
  --tag "$TAG" \
  --profile prior \
  --show-table
