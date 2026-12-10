#!/usr/bin/env bash
set -euo pipefail

# Real-robot dual-Mid360 & C-board bench / dry-run pre-flight check for new_sentry_robot.
# Usage:
#   bash tools/dev/setup/check_real_robot_bench.sh [--live] [--ns /namespace] [--port /dev/ttyACM0]
#
# Checks:
#   1. Host static IP (192.168.2.50) and reachability of both Mid-360 LiDARs (.113 primary, .114 tilted)
#   2. PTPv2/gPTP (ptp4l) clock synchronization status for dual-LiDAR time alignment
#   3. C-board serial device (/dev/ttyACM0) existence and dialout permissions
#   4. NUC CPU/RAM headroom check for co-running vision auto-aim + navigation
#   5. (--live) Live ROS 2 topic rates & message presence for LiDAR/IMU/C-board/tunnel_align_status

WS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
DUAL_CFG="$WS_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/mid360_new_sentry_dual.json"
LIVE_MODE=0
NS=""
GIMBAL_PORT="${GIMBAL_PORT:-/dev/ttyACM0}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --live) LIVE_MODE=1; shift ;;
    --ns) NS="${2:?--ns requires value}"; shift 2 ;;
    --port) GIMBAL_PORT="${2:?--port requires value}"; shift 2 ;;
    -h|--help)
      sed -n '4,14p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

PASS=0
WARN=0
FAIL=0
ok()   { echo "  [PASS] $*"; PASS=$((PASS + 1)); }
warn() { echo "  [WARN] $*"; WARN=$((WARN + 1)); }
fail() { echo "  [FAIL] $*"; FAIL=$((FAIL + 1)); }

echo "=== 1. Dual Mid-360 Network & IP Config ==="
read -r HOST_IP LIDAR0_IP LIDAR1_IP < <(python3 - "$DUAL_CFG" <<'PY'
import json, sys
d = json.load(open(sys.argv[1]))
host = d["MID360"]["host_net_info"]["cmd_data_ip"]
l0 = d["lidar_configs"][0]["ip"]
l1 = d["lidar_configs"][1]["ip"] if len(d["lidar_configs"]) > 1 else ""
print(host, l0, l1)
PY
)
echo "  Config: $DUAL_CFG (host=$HOST_IP, primary=$LIDAR0_IP, tilted=$LIDAR1_IP)"

if ip -4 addr show | grep -qF "$HOST_IP/"; then
  ok "Host static IP $HOST_IP is configured on an active NIC."
else
  fail "Host static IP $HOST_IP not found! Configure wired NIC to $HOST_IP/24 before connecting Mid-360 switch."
fi

for pair in "Primary(horiz):$LIDAR0_IP" "Secondary(tilted):$LIDAR1_IP"; do
  label="${pair%%:*}"
  ipaddr="${pair##*:}"
  [[ -z "$ipaddr" ]] && continue
  if ping -c 2 -W 1 "$ipaddr" >/dev/null 2>&1; then
    rtt="$(ping -c 2 -W 1 "$ipaddr" 2>/dev/null | awk -F'/' 'END{print $5}')"
    ok "$label Mid-360 ($ipaddr) reachable (avg RTT=${rtt:-?} ms)."
  else
    fail "$label Mid-360 ($ipaddr) unreachable (check power 12V/24V regulator, switch link, and Livox Viewer 2 IP)."
  fi
done

echo ""
echo "=== 2. Dual-LiDAR Time Sync (PTPv2 / gPTP) ==="
if command -v ptp4l >/dev/null 2>&1; then
  if pgrep -x ptp4l >/dev/null 2>&1; then
    ok "ptp4l daemon is running (hardware/software PTP master active for dual Mid-360)."
  else
    warn "ptp4l installed but not running. Recommended for dual Mid-360: sudo ptp4l -i <eth_iface> -2 -S -m"
  fi
else
  warn "linuxptp (ptp4l) not installed. Recommended on NUC for sub-ms dual Mid-360 sync: sudo apt install linuxptp"
fi

echo ""
echo "=== 3. C-Board Serial Interface ($GIMBAL_PORT) ==="
if [[ -e "$GIMBAL_PORT" ]]; then
  if [[ -r "$GIMBAL_PORT" && -w "$GIMBAL_PORT" ]]; then
    ok "$GIMBAL_PORT exists and is readable/writable by $(whoami)."
  else
    fail "$GIMBAL_PORT exists but lacks R/W permission (run: sudo usermod -aG dialout $(whoami) && re-login)."
  fi
else
  warn "$GIMBAL_PORT not connected right now (OK for LiDAR-only bench test with USE_GIMBAL_BRIDGE=False)."
fi

echo ""
echo "=== 4. NUC Compute Headroom (Nav + Vision Co-existence) ==="
CORES="$(nproc)"
MEM_GB="$(free -g | awk '/^Mem:/{print $2}')"
echo "  CPU logical cores: $CORES | Total RAM: ${MEM_GB} GiB"
if [[ "$CORES" -ge 8 ]]; then
  ok "CPU cores ($CORES) sufficient for co-running nav (small_gicp num_threads=4) + vision auto-aim."
else
  warn "CPU cores ($CORES < 8): consider lowering small_gicp_relocalization.num_threads from 4 to 2 on NUC."
fi

if [[ "$LIVE_MODE" -eq 1 ]]; then
  echo ""
  echo "=== 5. Live ROS 2 Dry-Run Topic Audit (ns='${NS:-/}') ==="
  set +u
  source /opt/ros/humble/setup.bash
  [[ -f "$WS_ROOT/install/setup.bash" ]] && source "$WS_ROOT/install/setup.bash"
  set -u
  python3 - "$NS" <<'PY'
import sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Int32MultiArray, String
from nav_msgs.msg import Odometry

ns = sys.argv[1].rstrip("/")
def tp(name): return f"{ns}/{name}" if ns else f"/{name}"

rclpy.init()
node = Node("real_robot_bench_audit")
counts = {"pc2": 0, "imu": 0, "odom": 0, "lifter": 0, "status": 0}
last_status = [""]
last_lifter = [None]
node.create_subscription(PointCloud2, tp("livox/lidar/pointcloud"), lambda m: counts.__setitem__("pc2", counts["pc2"] + 1), qos_profile_sensor_data)
node.create_subscription(Imu, tp("livox/imu"), lambda m: counts.__setitem__("imu", counts["imu"] + 1), qos_profile_sensor_data)
node.create_subscription(Odometry, tp("lidar_odometry"), lambda m: counts.__setitem__("odom", counts["odom"] + 1), 10)
node.create_subscription(Int32MultiArray, tp("lifter_state"), lambda m: (counts.__setitem__("lifter", counts["lifter"] + 1), last_lifter.__setitem__(0, list(m.data))), 10)
node.create_subscription(String, tp("tunnel_align_status"), lambda m: (counts.__setitem__("status", counts["status"] + 1), last_status.__setitem__(0, m.data)), 10)

t0 = time.time()
while time.time() - t0 < 3.0:
    rclpy.spin_once(node, timeout_sec=0.05)
dt = max(time.time() - t0, 0.1)
print(f"  livox/lidar/pointcloud : {counts['pc2']/dt:5.1f} Hz (target ~10 Hz)")
print(f"  livox/imu              : {counts['imu']/dt:5.1f} Hz (target ~200 Hz, primary Mid-360 only)")
print(f"  lidar_odometry         : {counts['odom']/dt:5.1f} Hz (target ~10 Hz)")
print(f"  lifter_state           : {counts['lifter']/dt:5.1f} Hz (last={last_lifter[0]})")
print(f"  tunnel_align_status    : {counts['status']/dt:5.1f} Hz (last='{last_status[0]}')")
node.destroy_node()
rclpy.shutdown()
PY
fi

echo ""
echo "=== Summary: PASS=$PASS WARN=$WARN FAIL=$FAIL ==="
echo "Next bench steps after wiring both Mid-360s:"
echo "  1. Dry-run without C-board: USE_GIMBAL_BRIDGE=False USE_RVIZ=True bash tools/match_start/reality/nav_new_sentry.sh"
echo "  2. In RViz -> Debug (Toggle) -> Sensor Scan: verify dual-LiDAR walls overlap cleanly with zero double-wall ghosting."
echo "  3. Record a 2-min handheld walk bag: bash tools/dev/recording/ros2_record_safe.sh"
echo "  4. Attach C-board & verify /tunnel_align yaw sign + /lifter_cmd (0=TOP, 1=BOTTOM, 2=MIDDLE) feedback before driving."
exit $(( FAIL > 0 ? 1 : 0 ))
