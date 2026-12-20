#!/usr/bin/env bash
set -eo pipefail

# Automated Ignition Gazebo benchmark runner for the RMUL2027 6m x 1m slalom course.
#
# Usage:
#   bash tools/dev/robot/run_slalom_sim_bench.sh --tag iter1_base
#   bash tools/dev/robot/run_slalom_sim_bench.sh --tag iter2_fast --params /tmp/cand.yaml
#   bash tools/dev/robot/run_slalom_sim_bench.sh --tag watch --gui --rviz

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"
BRINGUP_DIR="$WS_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup"

TAG="slalom_run"
OUT_DIR="/tmp/slalom_bench"
PARAMS_FILE="$BRINGUP_DIR/config/simulation/nav2_params_new_sentry_slalom.yaml"
MAP_YAML="$BRINGUP_DIR/map/simulation/rmul2027_slalom_painted.yaml"
PRIOR_PCD="$BRINGUP_DIR/pcd/simulation/rmul2027_slalom.pcd"
HEADLESS="True"
USE_RVIZ="False"
TIMEOUT_SEC="55"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tag)
      TAG="${2:?--tag requires a value}"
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
    --timeout)
      TIMEOUT_SEC="${2:?--timeout requires a value}"
      shift 2
      ;;
    --gui)
      HEADLESS="False"
      shift
      ;;
    --rviz)
      USE_RVIZ="True"
      shift
      ;;
    -h|--help)
      sed -n '4,9p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

if [[ ! -f "$MAP_YAML" || ! -f "$PRIOR_PCD" ]]; then
  echo "[$TAG] Generating missing slalom simulation map/PCD assets..."
  python3 "$SCRIPT_DIR/gen_slalom_sim_assets.py"
fi

mkdir -p "$OUT_DIR"

set +u
source /opt/ros/humble/setup.bash
source "$WS_ROOT/install/setup.bash"
set -u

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

echo "[$TAG] Launching Gazebo (rmul2027_slalom, new_sentry_robot, headless=$HEADLESS)..."
setsid ros2 launch rmu_gazebo_simulator bringup_sim.launch.py \
  world:=rmul2027_slalom robot_model:=new_sentry_robot headless:="$HEADLESS" \
  > "$OUT_DIR/${TAG}_gz.log" 2>&1 &
GZ_PID=$!

for _ in $(seq 1 30); do
  if grep -q "OK creation of entity" "$OUT_DIR/${TAG}_gz.log" 2>/dev/null; then
    sleep 4
    break
  fi
  sleep 1
done

echo "[$TAG] Launching Nav2 (params=$PARAMS_FILE, rviz=$USE_RVIZ)..."
setsid ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmul2027_slalom robot_model:=new_sentry_robot slam:=False \
  map:="$MAP_YAML" \
  prior_pcd_file:="$PRIOR_PCD" \
  params_file:="$PARAMS_FILE" \
  use_voxel_clearance:=True use_tunnel_align:=False use_rviz:="$USE_RVIZ" \
  > "$OUT_DIR/${TAG}_nav.log" 2>&1 &
NAV_PID=$!

set +e
python3 -u "$SCRIPT_DIR/bench_slalom_sim.py" \
  --tag "$TAG" \
  --map "$MAP_YAML" \
  --json "$OUT_DIR/${TAG}.json" \
  --plot "$OUT_DIR/${TAG}.png" \
  --timeout "$TIMEOUT_SEC"
BENCH_RC=$?
set -e

echo "=== NAV LOG AUDIT ($TAG) ==="
python3 - "$OUT_DIR/${TAG}_nav.log" <<'PY'
import sys
txt = open(sys.argv[1], errors="ignore").read()
print(f"collision_stops={txt.count('Collision detected')} | planner_failed={txt.count('Failed to create plan')} | sgr_kidnap={txt.count('Kidnap recovered')}")
for line in txt.splitlines():
    if "SGR_DIAG" in line:
        last_sgr = line
else:
    if "SGR_DIAG" in txt:
        print("last_sgr:", [l for l in txt.splitlines() if "SGR_DIAG" in l][-1])
PY
exit "$BENCH_RC"
