#!/usr/bin/env bash
set -Eeuo pipefail

# Host 1 <-> Host 2 direct 5 GHz wireless link manager.
#   Host 2 (robot, Realtek Wi-Fi 6) broadcasts 5 GHz AP 'PFA-ROBOT-5G' at fixed 10.42.1.151/24.
#   Host 1 (dev laptop) connects via profile 'pfa-robot-5g' at fixed 10.42.1.1/24 with
#   ipv4.never-default=yes (preserving USB phone tethering or other internet uplinks).
#   Direct Gigabit Ethernet remains completely separate on 10.42.0.1 <-> 10.42.0.151.
#
# Usage:
#   bash tools/dev/robot/hotspot.sh on [--wait]      # connect host 1 to robot's 5 GHz AP
#   bash tools/dev/robot/hotspot.sh off              # disconnect and restore previous Wi-Fi
#   bash tools/dev/robot/hotspot.sh status           # inspect links, 5 GHz signal & reachability
#   bash tools/dev/robot/hotspot.sh wait [sec]       # wait until host 2 desktop + Sunshine ready
#   bash tools/dev/robot/hotspot.sh robot-wifi-off   # disable robot Wi-Fi (for match inspection)
#   bash tools/dev/robot/hotspot.sh robot-wifi-on    # re-enable robot Wi-Fi & 5 GHz AP

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common.sh"

PREV_WIFI_CACHE="${HOME}/.cache/pfa-robot-prev-wifi"

wait_for_robot() {
  local timeout="${1:-60}"
  local start_ts
  start_ts="$(date +%s)"
  echo "[wifi-5g] Waiting up to ${timeout}s for host 2 (${ROBOT_WIFI_IP} or ${ROBOT_ETH_IP}) + desktop + Sunshine..."
  while true; do
    local target=""
    if robot_ping_ok "$ROBOT_WIFI_IP"; then
      target="$ROBOT_WIFI_IP"
    elif robot_ping_ok "$ROBOT_ETH_IP"; then
      target="$ROBOT_ETH_IP"
    fi
    if [[ -n "$target" ]]; then
      if state=$(ssh "${ROBOT_SSH_OPTS[@]}" "${ROBOT_USER}@${target}" '
        gnome=$(pgrep -x gnome-shell >/dev/null 2>&1 && echo "ok" || echo "wait")
        sun=$(systemctl --user is-active sunshine.service 2>/dev/null || echo "inactive")
        echo "gnome=${gnome} sunshine=${sun}"
      ' 2>/dev/null); then
        echo "[wifi-5g] Host 2 reachable at ${target} (${state})"
        if [[ "$state" == *"gnome=ok"* && "$state" == *"sunshine=active"* ]]; then
          echo "[wifi-5g] READY! Run: bash tools/dev/robot/remote_desktop.sh"
          return 0
        fi
      fi
    fi
    if (( $(date +%s) - start_ts >= timeout )); then
      echo "[wifi-5g] Timed out after ${timeout}s waiting for host 2 desktop/Sunshine." >&2
      return 1
    fi
    sleep 2
  done
}

cmd="${1:-status}"
shift || true

case "$cmd" in
  on|connect)
    wait_after=false
    if [[ "${1:-}" == "--wait" ]]; then
      wait_after=true
    fi
    if ! nmcli -t -f NAME connection show | grep -qx "$ROBOT_WIFI_CON"; then
      echo "ERROR: NetworkManager profile '${ROBOT_WIFI_CON}' not found on host 1." >&2
      echo "Run: bash .agents/skills/robot-5g-wireless-remote/scripts/setup_dev_client.sh --ssid ${ROBOT_WIFI_SSID} --psk <passphrase> --con-name ${ROBOT_WIFI_CON} --robot-user ${ROBOT_USER}" >&2
      exit 1
    fi
    cur_wifi="$(nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status | awk -F: -v dev="$ROBOT_WIFI_IFACE" '$1==dev && $3=="connected"{print $4; exit}')"
    if [[ -n "$cur_wifi" && "$cur_wifi" != "$ROBOT_WIFI_CON" ]]; then
      mkdir -p "$(dirname "$PREV_WIFI_CACHE")"
      printf '%s\n' "$cur_wifi" > "$PREV_WIFI_CACHE"
      echo "[wifi-5g] Saved previous Wi-Fi '${cur_wifi}' (will restore on 'hotspot.sh off')."
    fi
    echo "[wifi-5g] Scanning for ${ROBOT_WIFI_SSID} on ${ROBOT_WIFI_IFACE}..."
    nmcli device wifi rescan ifname "$ROBOT_WIFI_IFACE" 2>/dev/null || true
    for _ in 1 2 3 4 5; do
      if nmcli -t -f SSID device wifi list ifname "$ROBOT_WIFI_IFACE" 2>/dev/null | grep -qx "$ROBOT_WIFI_SSID"; then
        break
      fi
      sleep 1
    done
    nmcli connection up "$ROBOT_WIFI_CON"
    echo "[wifi-5g] Connected: SSID=${ROBOT_WIFI_SSID}  Host1=${ROBOT_WIFI_DEV_IP%/*}  Host2(fixed)=${ROBOT_WIFI_IP}"
    nmcli -f IN-USE,SSID,CHAN,SIGNAL,FREQ,RATE dev wifi list ifname "$ROBOT_WIFI_IFACE" 2>/dev/null | grep -E "SSID|^\*" || true
    if [[ "$wait_after" == "true" ]]; then
      wait_for_robot 60
    fi
    ;;

  off|disconnect)
    if nmcli -t -f NAME connection show --active | grep -qx "$ROBOT_WIFI_CON"; then
      nmcli connection down "$ROBOT_WIFI_CON"
      echo "[wifi-5g] Disconnected '${ROBOT_WIFI_CON}'."
    else
      echo "[wifi-5g] '${ROBOT_WIFI_CON}' is already disconnected."
    fi
    if [[ -f "$PREV_WIFI_CACHE" ]]; then
      prev_wifi="$(head -n1 "$PREV_WIFI_CACHE")"
      if [[ -n "$prev_wifi" ]] && nmcli -t -f NAME connection show | grep -qx "$prev_wifi"; then
        echo "[wifi-5g] Reconnecting previous Wi-Fi '${prev_wifi}'..."
        nmcli connection up "$prev_wifi" || echo "[wifi-5g] WARN: Could not auto-reconnect '${prev_wifi}'." >&2
      fi
    fi
    ;;

  wait)
    wait_for_robot "${1:-60}"
    ;;

  robot-wifi-off)
    resolve_robot_host
    echo "[wifi-5g] Disabling Wi-Fi radio on host 2 (${ROBOT_HOST}) for match compliance..."
    robot_ssh -t "sudo nmcli radio wifi off"
    ;;

  robot-wifi-on)
    resolve_robot_host
    echo "[wifi-5g] Re-enabling Wi-Fi radio and '${ROBOT_WIFI_SSID}' on host 2 (${ROBOT_HOST})..."
    robot_ssh -t "sudo nmcli radio wifi on && sleep 2 && sudo nmcli connection up '${ROBOT_WIFI_SSID}'"
    ;;

  status)
    echo "=== Host 1 Network Interfaces ==="
    nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status | grep -E "ethernet|wifi" || true
    echo "=== Active Wi-Fi Link ==="
    nmcli -f IN-USE,SSID,CHAN,SIGNAL,FREQ,RATE dev wifi list ifname "$ROBOT_WIFI_IFACE" 2>/dev/null | grep -E "SSID|^\*" || true
    echo "=== Robot Reachability ==="
    if robot_ping_ok "$ROBOT_ETH_IP"; then
      rtt="$(ping -c 1 -W 1 "$ROBOT_ETH_IP" 2>/dev/null | awk -F'time=' '/time=/{print $2}' || echo 'n/a')"
      echo "  [ONLINE ] Ethernet : $ROBOT_ETH_IP (ping $rtt, ssh robot-eth)"
    else
      echo "  [OFFLINE] Ethernet : $ROBOT_ETH_IP"
    fi
    if robot_ping_ok "$ROBOT_WIFI_IP"; then
      rtt="$(ping -c 1 -W 1 "$ROBOT_WIFI_IP" 2>/dev/null | awk -F'time=' '/time=/{print $2}' || echo 'n/a')"
      echo "  [ONLINE ] 5 GHz AP : $ROBOT_WIFI_IP (ping $rtt, ssh robot-wifi)"
    else
      echo "  [OFFLINE] 5 GHz AP : $ROBOT_WIFI_IP"
    fi
    ;;

  *)
    echo "Usage: $0 {on [--wait]|off|status|wait [timeout_sec]|robot-wifi-off|robot-wifi-on}" >&2
    exit 2
    ;;
esac
