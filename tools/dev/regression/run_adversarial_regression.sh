#!/usr/bin/env bash
set -euo pipefail

# Combat-grade adversarial regression suite on RMUC 2027 (Prior-Map + Controller Tunnel):
#   Scenario C: +1.0 m / +90 deg kidnap recovery via small_gicp CoarseRelocalizer
#   Scenario A: Continuous 1.0 m/s oncoming enemy avoidance (min dist > 0.65 m)
#   Scenario B: Enemy blocking Red North Tunnel -> blocked_tunnel_obstacles -> south detour
#
# Usage:
#   bash tools/dev/regression/run_adversarial_regression.sh [--tag NAME] [--rviz] [--gui]

unset ROS_LOCALHOST_ONLY

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
OUT_DIR="$WS_ROOT/log/regression"
mkdir -p "$OUT_DIR"

TAG="tier3_adv"
HEADLESS="True"
USE_RVIZ="False"
ROBOT_MODEL="new_sentry_robot"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tag) TAG="$2"; shift 2 ;;
    --rviz) USE_RVIZ="True"; shift ;;
    --gui) HEADLESS="False"; shift ;;
    -h|--help)
      echo "Usage: $0 [--tag NAME] [--rviz] [--gui]"
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

MAP_YAML="$WS_ROOT/log/regression/prior_test_assets/rmuc_2027_full.yaml"
PRIOR_PCD="$WS_ROOT/log/regression/prior_test_assets/rmuc_2027_full.pcd"
TMP_PARAMS="/tmp/${TAG}_params.yaml"

set +u
source /opt/ros/humble/setup.bash
source "$WS_ROOT/install/setup.bash"
set -u

python3 - "$WS_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params_new_sentry.yaml" "$TMP_PARAMS" <<'PY'
import re, sys
src, dst = sys.argv[1], sys.argv[2]
txt = open(src).read()
txt = re.sub(r'old_lidar_pose:\s*\[[^\]]*\]', 'old_lidar_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', txt)
txt = re.sub(r'init_pose:\s*\[[^\]]*\]', 'init_pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]', txt)
open(dst, 'w').write(txt)
PY

GZ_PID=""
NAV_PID=""
BRIDGE_PID=""
cleanup() {
  set +e
  for pid in "$BRIDGE_PID" "$NAV_PID" "$GZ_PID"; do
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

echo "[$TAG] Launching ROS-GZ bridge for adversary models (adv_oncoming, adv_blocker)..."
setsid ros2 run ros_gz_bridge parameter_bridge \
  /model/adv_oncoming/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
  /model/adv_oncoming/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry \
  /model/adv_blocker/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
  /model/adv_blocker/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry \
  > "$OUT_DIR/${TAG}_bridge.log" 2>&1 &
BRIDGE_PID=$!

echo "[$TAG] Launching Nav2 PRIOR-MAP + TUNNEL MASK (slam:=False, tunnel_mode:=controller)..."
setsid ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2027 robot_model:="$ROBOT_MODEL" slam:=False \
  map:="$MAP_YAML" \
  prior_pcd_file:="$PRIOR_PCD" \
  params_file:="$TMP_PARAMS" \
  use_voxel_clearance:=True use_tunnel_align:=True tunnel_mode:=controller use_rviz:="$USE_RVIZ" \
  > "$OUT_DIR/${TAG}_nav.log" 2>&1 &
NAV_PID=$!

python3 -u "$SCRIPT_DIR/adversarial_enemy_test.py" "$TAG" "$OUT_DIR/${TAG}_results.json" \
  --ros-args -r /tf:=/red_standard_robot1/tf -r /tf_static:=/red_standard_robot1/tf_static
TEST_RC=$?

echo "=== COARSE RELOC & BLOCKED TUNNEL LOGS ($TAG) ==="
grep -E "SGR_COARSE|marked tunnel blocked|PLIO_WATCHDOG" "$OUT_DIR/${TAG}_nav.log" | tail -n 15 || true
exit "$TEST_RC"
