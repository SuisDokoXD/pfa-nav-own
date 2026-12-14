#!/usr/bin/env bash
# Shared helper library for host 1 <-> host 2 (robot mini-PC) tooling.
# Supports automatic failover: Gigabit Ethernet (10.42.0.151) -> Robot 5 GHz AP (10.42.1.151) -> mDNS.

ROBOT_USER="${ROBOT_USER:-pfa}"
ROBOT_ETH_IP="${ROBOT_ETH_IP:-10.42.0.151}"
ROBOT_WIFI_IP="${ROBOT_WIFI_IP:-10.42.1.151}"
ROBOT_MDNS_HOST="${ROBOT_MDNS_HOST:-pfa-mini-pc.local}"
ROBOT_HOST="${ROBOT_HOST:-}"
ROBOT_LINK="${ROBOT_LINK:-unknown}"
ROBOT_WORKSPACE="${ROBOT_WORKSPACE:-/home/pfa/sight/active/pfa-nav-own}"

# Host 2 broadcasts 5 GHz AP 'PFA-ROBOT-5G' (10.42.1.151/24, ch 149);
# Host 1 connects via NetworkManager client profile 'pfa-robot-5g' (10.42.1.1/24, never-default=yes).
ROBOT_WIFI_CON="${ROBOT_WIFI_CON:-pfa-robot-5g}"
ROBOT_WIFI_IFACE="${ROBOT_WIFI_IFACE:-wlp0s20f3}"
ROBOT_WIFI_SSID="${ROBOT_WIFI_SSID:-PFA-ROBOT-5G}"
ROBOT_WIFI_DEV_IP="${ROBOT_WIFI_DEV_IP:-10.42.1.1/24}"

ROBOT_SSH_OPTS=(
  -o BatchMode=yes
  -o ConnectTimeout=5
  -o StrictHostKeyChecking=accept-new
)

robot_ping_ok() {
  local target="$1"
  ping -c 1 -W 1 "$target" >/dev/null 2>&1
}

resolve_robot_host() {
  if [[ -n "${ROBOT_HOST:-}" ]]; then
    ROBOT_LINK="manual"
    return 0
  fi
  if robot_ping_ok "$ROBOT_ETH_IP"; then
    ROBOT_HOST="$ROBOT_ETH_IP"
    ROBOT_LINK="ethernet"
    return 0
  fi
  if robot_ping_ok "$ROBOT_WIFI_IP"; then
    ROBOT_HOST="$ROBOT_WIFI_IP"
    ROBOT_LINK="wifi-5g"
    return 0
  fi
  if robot_ping_ok "$ROBOT_MDNS_HOST"; then
    ROBOT_HOST="$ROBOT_MDNS_HOST"
    ROBOT_LINK="mdns"
    return 0
  fi

  echo "ERROR: Cannot reach robot host 2 on any channel:" >&2
  echo "  - Ethernet  : $ROBOT_ETH_IP (unreachable)" >&2
  echo "  - 5 GHz AP  : $ROBOT_WIFI_IP (unreachable)" >&2
  echo "  - mDNS      : $ROBOT_MDNS_HOST (unreachable)" >&2
  echo "Hint: Plug in Ethernet cable, or connect to 5 GHz AP: bash tools/dev/robot/hotspot.sh on --wait" >&2
  return 1
}

robot_ssh() {
  ssh "${ROBOT_SSH_OPTS[@]}" "${ROBOT_USER}@${ROBOT_HOST}" "$@"
}

robot_rsync() {
  rsync -az --info=progress2 -e "ssh ${ROBOT_SSH_OPTS[*]}" "$@"
}
