#!/usr/bin/env bash
set -Eeuo pipefail

# Standalone C-board STM32 serial link diagnostic using gimbal_bridge (no auto-aim camera or Nav2 needed).
# Runs either remotely from host 1 onto host 2 (default) or directly on the machine attached to C-board (--local).
#
# Usage:
#   bash tools/dev/robot/test_gimbal_serial.sh
#   bash tools/dev/robot/test_gimbal_serial.sh --local
#   bash tools/dev/robot/test_gimbal_serial.sh --local --port /dev/gimbal --duration 6
#   bash tools/dev/robot/test_gimbal_serial.sh --vx 0.15 --duration 3   # gentle bench drive pulse

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common.sh"

RUN_LOCAL=false
PORT=""
DURATION=5
TEST_VX=""
TEST_VY=""
TEST_VW=""
ALLOW_UNSAFE=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --local)
      RUN_LOCAL=true
      shift
      ;;
    --host)
      ROBOT_HOST="${2:?--host requires an IP or hostname}"
      shift 2
      ;;
    --port)
      PORT="${2:?--port requires a serial device path}"
      shift 2
      ;;
    --duration)
      DURATION="${2:?--duration requires seconds}"
      shift 2
      ;;
    --vx)
      TEST_VX="${2:?--vx requires m/s}"
      shift 2
      ;;
    --vy)
      TEST_VY="${2:?--vy requires m/s}"
      shift 2
      ;;
    --vw)
      TEST_VW="${2:?--vw requires rad/s}"
      shift 2
      ;;
    --unsafe)
      ALLOW_UNSAFE=true
      shift
      ;;
    -h|--help)
      sed -n '3,11p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

# Safety clamp for bench drive tests unless --unsafe is explicitly passed.
if [[ -n "$TEST_VX$TEST_VY$TEST_VW" && "$ALLOW_UNSAFE" == false ]]; then
  python3 - "${TEST_VX:-0}" "${TEST_VY:-0}" "${TEST_VW:-0}" <<'PY'
import sys
vx, vy, vw = (float(x) for x in sys.argv[1:4])
if abs(vx) > 0.35 or abs(vy) > 0.35 or abs(vw) > 1.0:
    sys.stderr.write(
        f"ERROR: Safety clamp exceeded (|vx|,|vy|<=0.35 m/s, |vw|<=1.0 rad/s; got {vx},{vy},{vw}). "
        "Pass --unsafe to override.\n"
    )
    sys.exit(2)
PY
fi

TEST_SCRIPT='
set -euo pipefail
WS="$1"
PORT_ARG="$2"
DURATION="$3"
VX="$4"
VY="$5"
VW="$6"

if [[ -z "$PORT_ARG" ]]; then
  if [[ -e /dev/gimbal ]]; then
    PORT_ARG="/dev/gimbal"
  else
    PORT_ARG="/dev/ttyACM0"
  fi
fi

echo "=== Standalone C-Board Serial Self-Test ==="
echo "  Workspace : $WS"
echo "  Port      : $PORT_ARG"
echo "  Duration  : ${DURATION}s"

if [[ ! -e "$PORT_ARG" ]]; then
  echo "  [WARN] Serial device $PORT_ARG does not exist yet (will verify gimbal_bridge auto-wait)."
else
  real_dev="$(readlink -f "$PORT_ARG")"
  echo "  Resolved  : $real_dev"
  if [[ ! -r "$real_dev" || ! -w "$real_dev" ]]; then
    echo "  [FAIL] Missing R/W permissions on $real_dev (check dialout group / udev rules)." >&2
    exit 1
  fi
  if pgrep -x "gimbal_bridge_n" >/dev/null 2>&1; then
    echo "  [FAIL] Another gimbal_bridge_node is already running! Stop navigation first." >&2
    pgrep -ax "gimbal_bridge_n" >&2
    exit 1
  fi
fi

unset LD_LIBRARY_PATH QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM
set +u
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
set -u

BRIDGE_PID=""
CMD_PID=""
stop_group() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  if kill -0 "$pid" 2>/dev/null; then
    kill -INT -- -"$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
    for _ in $(seq 1 15); do
      kill -0 "$pid" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM -- -"$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
    fi
    wait "$pid" 2>/dev/null || true
  fi
}
cleanup() {
  stop_group "$CMD_PID"
  stop_group "$BRIDGE_PID"
}
trap cleanup EXIT INT TERM

setsid ros2 run gimbal_bridge gimbal_bridge_node --ros-args \
  -p "port:=${PORT_ARG}" \
  -p "print_tx:=true" &
BRIDGE_PID=$!

if [[ -n "$VX$VY$VW" ]]; then
  echo "  [TEST] Publishing bench /cmd_vel (vx=${VX:-0}, vy=${VY:-0}, vw=${VW:-0}) at 20 Hz..."
  setsid ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: ${VX:-0}, y: ${VY:-0}, z: 0.0}, angular: {x: 0.0, y: 0.0, z: ${VW:-0}}}" \
    >/dev/null 2>&1 &
  CMD_PID=$!
fi

python3 - "$DURATION" <<'"'"'PY'"'"'
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, Int32MultiArray, UInt8

duration = float(sys.argv[1])
rclpy.init()
node = Node("gimbal_serial_selftest")

stats = {
    "connected": None,
    "rx_hz": None,
    "imu_count": 0,
    "lifter": None,
    "rel_yaw": None,
    "hip_rad": None,
    "twist": None,
    "flags": None,
}

latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(Bool, "/gimbal_connected", lambda m: stats.__setitem__("connected", m.data), latched_qos)
node.create_subscription(Float32, "/gimbal_rx_hz", lambda m: stats.__setitem__("rx_hz", m.data), 10)
node.create_subscription(Imu, "/gimbal_state", lambda m: stats.__setitem__("imu_count", stats["imu_count"] + 1), 10)
node.create_subscription(Int32MultiArray, "/lifter_state", lambda m: stats.__setitem__("lifter", list(m.data)), 10)
node.create_subscription(Float32, "/gimbal_rel_yaw", lambda m: stats.__setitem__("rel_yaw", m.data), 10)
node.create_subscription(Float32, "/lifter_joint_rad", lambda m: stats.__setitem__("hip_rad", m.data), 10)
node.create_subscription(
    TwistStamped,
    "/chassis_odom_twist",
    lambda m: stats.__setitem__("twist", (m.twist.linear.x, m.twist.linear.y, m.twist.angular.z)),
    10,
)
node.create_subscription(UInt8, "/mcu_feedback_flags", lambda m: stats.__setitem__("flags", m.data), 10)

t_end = time.monotonic() + duration
while time.monotonic() < t_end:
    rclpy.spin_once(node, timeout_sec=0.1)

node.destroy_node()
rclpy.shutdown()

print("\n=== Serial Telemetry Summary ===")
connected = stats["connected"]
rx_hz = stats["rx_hz"]
imu_count = stats["imu_count"]
lifter = stats["lifter"]
rel_yaw = stats["rel_yaw"]
hip_rad = stats["hip_rad"]
twist = stats["twist"]
flags = stats["flags"]
print(f"  Connected       : {connected}")
print(f"  MCU RX Rate     : {rx_hz:.1f} Hz" if rx_hz is not None else "  MCU RX Rate     : <none>")
print(f"  /gimbal_state   : {imu_count} msgs received")
print(f"  /lifter_state   : {lifter}")
if rel_yaw is not None:
    print(f"  /gimbal_rel_yaw : {rel_yaw:.4f} rad ({math.degrees(rel_yaw):.1f} deg)")
else:
    print("  /gimbal_rel_yaw : <none>")
if hip_rad is not None:
    print(f"  /lifter_joint   : {hip_rad:.4f} rad")
if twist is not None:
    vx, vy, wz = twist
    print(f"  /chassis_twist  : vx={vx:.3f} m/s, vy={vy:.3f} m/s, wz={wz:.3f} rad/s")
if flags is not None:
    print(f"  /mcu_flags      : 0x{flags:02X} (link_ok={bool(flags & 1)})")

if not connected or imu_count == 0:
    print("  [FAIL] No valid 91B C-board feedback frames received!")
    sys.exit(1)
print("  [PASS] Standalone gimbal_bridge <-> C-board handshake OK.")
PY
'

if [[ "$RUN_LOCAL" == true ]]; then
  bash -c "$TEST_SCRIPT" -- "$WORKSPACE" "$PORT" "$DURATION" "$TEST_VX" "$TEST_VY" "$TEST_VW"
else
  resolve_robot_host
  echo "[gimbal] Running standalone serial test on ${ROBOT_USER}@${ROBOT_HOST} (${ROBOT_LINK})..."
  robot_ssh bash -s -- "$ROBOT_WORKSPACE" "$PORT" "$DURATION" "$TEST_VX" "$TEST_VY" "$TEST_VW" <<< "$TEST_SCRIPT"
fi
