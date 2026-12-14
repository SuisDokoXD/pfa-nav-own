#!/usr/bin/env bash
set -Eeuo pipefail

# One-click hardware, desktop, Sunshine, dual Mid-360, gimbal serial, process & map health check.
# Runs either remotely from host 1 (auto-detecting Ethernet 10.42.0.151 or Wi-Fi AP 10.42.1.151)
# or directly on host 2 with --local.
#
# Usage:
#   bash tools/dev/robot/check_robot_health.sh
#   bash tools/dev/robot/check_robot_health.sh --world game
#   bash tools/dev/robot/check_robot_health.sh --host 10.42.1.151
#   bash tools/dev/robot/check_robot_health.sh --local

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common.sh"

RUN_LOCAL=false
WORLD="${WORLD:-game}"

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
    --world)
      WORLD="${2:?--world requires a map stem name}"
      shift 2
      ;;
    -h|--help)
      sed -n '3,12p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

LOCAL_HEAD=""
if git -C "$WORKSPACE" rev-parse --short HEAD >/dev/null 2>&1; then
  LOCAL_HEAD="$(git -C "$WORKSPACE" rev-parse --short HEAD)"
fi

REMOTE_SCRIPT='
set -u
WORLD="$1"
EXPECTED_HEAD="$2"
WS="$3"

pass=0; warn=0; fail=0
ok()   { printf "  [PASS] %s\n" "$1"; pass=$((pass+1)); }
wrn()  { printf "  [WARN] %s\n" "$1"; warn=$((warn+1)); }
err()  { printf "  [FAIL] %s\n" "$1"; fail=$((fail+1)); }

echo "=== Host 2 System & Desktop ==="
printf "  Host: %s | Uptime: %s\n" "$(hostname)" "$(uptime -p)"
if pgrep -x gnome-shell >/dev/null 2>&1; then
  ok "GNOME desktop is logged in (gnome-shell running)"
else
  wrn "gnome-shell not detected yet (desktop may still be booting)"
fi
sun_state="$(systemctl --user is-active sunshine.service 2>/dev/null || echo inactive)"
if [[ "$sun_state" == "active" ]]; then
  ok "Sunshine remote desktop service is active (Moonlight ready)"
else
  wrn "Sunshine service state: $sun_state"
fi

echo "=== Network & Dual Mid-360 LiDARs ==="
br_ip="$(ip -4 -o addr show dev br-lidar 2>/dev/null | awk "{print \$4}" | head -n1)"
if [[ "$br_ip" == "192.168.2.50/24" ]]; then
  ok "br-lidar bridge IP: $br_ip"
else
  err "br-lidar IP unexpected: ${br_ip:-<missing>} (expected 192.168.2.50/24)"
fi
for entry in "192.168.2.114:Horizontal Primary Mid-360" "192.168.2.113:Tilted Secondary Mid-360"; do
  ip="${entry%%:*}"
  label="${entry#*:}"
  if rtt=$(ping -c 1 -W 1 "$ip" 2>/dev/null | awk -F"time=" "/time=/{print \$2}"); then
    ok "${label} (${ip}) reachable (${rtt})"
  else
    err "${label} (${ip}) UNREACHABLE (check power / Ethernet cable / br-lidar)"
  fi
done

echo "=== C-Board Gimbal Serial ==="
if [[ -e /dev/gimbal ]]; then
  target="$(readlink -f /dev/gimbal)"
  if [[ -r "$target" && -w "$target" ]]; then
    ok "/dev/gimbal -> $target (read/write OK)"
  else
    err "/dev/gimbal -> $target exists but lacks R/W permission"
  fi
elif ls /dev/ttyACM* >/dev/null 2>&1; then
  wrn "/dev/gimbal symlink missing, fallback ports present: $(echo /dev/ttyACM*)"
else
  wrn "No /dev/gimbal or /dev/ttyACM* attached (OK for bench test with USE_GIMBAL_BRIDGE=False)"
fi

echo "=== Running ROS 2 / Recorder Processes ==="
procs="$(pgrep -af "livox_ros_driver2_node|pointlio_mapping|small_gicp_relocalization|controller_server|gimbal_bridge|ros2 bag record" 2>/dev/null || true)"
if [[ -z "$procs" ]]; then
  ok "No stale navigation/driver/bag processes running"
else
  wrn "Active ROS processes detected:"
  echo "$procs" | sed "s/^/         /"
fi

echo "=== Disk & Workspace (${WS}) ==="
avail_gb="$(df -BG --output=avail / | tail -n1 | tr -dc "0-9")"
if (( avail_gb >= 15 )); then
  ok "Root SSD free space: ${avail_gb} GB"
elif (( avail_gb >= 5 )); then
  wrn "Root SSD free space getting low: ${avail_gb} GB"
else
  err "Root SSD critically low: ${avail_gb} GB"
fi

if [[ -d "$WS/.git" ]]; then
  rhead="$(git -C "$WS" rev-parse --short HEAD 2>/dev/null || echo unknown)"
  rdirty="$(git -C "$WS" status --porcelain --untracked-files=no 2>/dev/null | wc -l)"
  if [[ -n "$EXPECTED_HEAD" && "$rhead" != "$EXPECTED_HEAD" ]]; then
    wrn "Host 2 HEAD ($rhead) != Host 1 HEAD ($EXPECTED_HEAD) — run sync_to_robot.sh"
  else
    ok "Workspace git HEAD: $rhead (clean tracked files: $((rdirty == 0)))"
  fi
  if (( rdirty > 0 )); then
    wrn "Host 2 has $rdirty modified tracked file(s)"
  fi
else
  err "Workspace not found: $WS"
fi

if [[ -s "$WS/install/setup.bash" ]]; then
  ok "Workspace install/setup.bash present"
else
  err "Missing $WS/install/setup.bash (needs colcon build)"
fi

map_yaml="$WS/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/${WORLD}.yaml"
pcd_file="$WS/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality/${WORLD}.pcd"
if [[ -s "$map_yaml" && -s "$pcd_file" ]]; then
  ok "Prior map set for WORLD=${WORLD} ready (.yaml + .pcd)"
else
  wrn "Prior map set for WORLD=${WORLD} incomplete (OK if running SLAM_MODE=True)"
fi

echo "=== SUMMARY: ${pass} PASS, ${warn} WARN, ${fail} FAIL ==="
(( fail == 0 ))
'

if [[ "$RUN_LOCAL" == "true" ]]; then
  bash -c "$REMOTE_SCRIPT" _ "$WORLD" "" "$WORKSPACE"
else
  resolve_robot_host
  rtt="$(ping -c 1 -W 1 "$ROBOT_HOST" 2>/dev/null | awk -F'time=' '/time=/{print $2}' || echo 'n/a')"
  echo "=== Host 1 -> Host 2 Link ==="
  echo "  [PASS] Connected via ${ROBOT_LINK}: ${ROBOT_USER}@${ROBOT_HOST} (ping ${rtt})"
  robot_ssh bash -s -- "$WORLD" "$LOCAL_HEAD" "$ROBOT_WORKSPACE" <<< "$REMOTE_SCRIPT"
fi
