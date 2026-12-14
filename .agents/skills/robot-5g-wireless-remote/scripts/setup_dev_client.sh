#!/usr/bin/env bash
set -Eeuo pipefail

# Configure an Ubuntu dev laptop to connect to the robot's 5 GHz AP with a fixed IP,
# ipv4.never-default=yes (preserving USB/other internet uplinks), and SSH aliases.
#
# Usage:
#   bash setup_dev_client.sh --ssid ROBOT-5G --psk 'MyPass1234' \
#     [--dev-ip 10.42.1.1/24] [--robot-ip 10.42.1.151] [--robot-eth-ip 10.42.0.151] \
#     [--robot-user robot] [--iface wlp0s20f3] [--con-name robot-5g] [--connect]

SSID=""
PSK=""
DEV_IP="10.42.1.1/24"
ROBOT_WIFI_IP="10.42.1.151"
ROBOT_ETH_IP="10.42.0.151"
ROBOT_USER="${USER}"
WIFI_IFACE=""
CON_NAME="robot-5g"
DO_CONNECT=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --ssid)         SSID="${2:?--ssid requires a value}"; shift 2 ;;
    --psk)          PSK="${2:?--psk requires a value}"; shift 2 ;;
    --dev-ip)       DEV_IP="${2:?--dev-ip requires CIDR, e.g. 10.42.1.1/24}"; shift 2 ;;
    --robot-ip)     ROBOT_WIFI_IP="${2:?--robot-ip requires an IP}"; shift 2 ;;
    --robot-eth-ip) ROBOT_ETH_IP="${2:?--robot-eth-ip requires an IP}"; shift 2 ;;
    --robot-user)   ROBOT_USER="${2:?--robot-user requires a username}"; shift 2 ;;
    --iface)        WIFI_IFACE="${2:?--iface requires a wireless interface name}"; shift 2 ;;
    --con-name)     CON_NAME="${2:?--con-name requires a name}"; shift 2 ;;
    --connect)      DO_CONNECT=true; shift ;;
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

if [[ -z "$SSID" || -z "$PSK" ]]; then
  echo "ERROR: --ssid and --psk are required." >&2
  exit 2
fi

if [[ -z "$WIFI_IFACE" ]]; then
  WIFI_IFACE="$(nmcli -t -f DEVICE,TYPE device status | awk -F: '$2=="wifi"{print $1; exit}')"
fi
if [[ -z "$WIFI_IFACE" ]]; then
  echo "ERROR: No Wi-Fi interface detected via nmcli." >&2
  exit 1
fi

if nmcli -t -f NAME connection show | grep -qx "$CON_NAME"; then
  echo "[dev-client] Replacing existing NetworkManager profile '${CON_NAME}'..."
  nmcli connection delete "$CON_NAME" >/dev/null
fi

echo "[dev-client] Creating client profile '${CON_NAME}' on ${WIFI_IFACE} (SSID=${SSID}, static=${DEV_IP}, never-default=yes)..."
nmcli connection add \
  type wifi \
  ifname "$WIFI_IFACE" \
  con-name "$CON_NAME" \
  autoconnect no \
  ssid "$SSID" \
  802-11-wireless.powersave 2 \
  802-11-wireless-security.key-mgmt wpa-psk \
  802-11-wireless-security.psk "$PSK" \
  ipv4.method manual \
  ipv4.addresses "$DEV_IP" \
  ipv4.never-default yes \
  ipv6.method ignore >/dev/null

mkdir -p "${HOME}/.ssh"
chmod 700 "${HOME}/.ssh"
SSH_CFG="${HOME}/.ssh/config"
touch "$SSH_CFG"
chmod 600 "$SSH_CFG"

add_ssh_alias() {
  local alias_name="$1"
  local host_ip="$2"
  if ! grep -q "^Host ${alias_name}$" "$SSH_CFG" 2>/dev/null; then
    cat >> "$SSH_CFG" <<EOF

Host ${alias_name}
    HostName ${host_ip}
    User ${ROBOT_USER}
    StrictHostKeyChecking accept-new
    ConnectTimeout 5
EOF
    echo "[dev-client] Added SSH alias '${alias_name}' -> ${ROBOT_USER}@${host_ip}"
  else
    echo "[dev-client] SSH alias '${alias_name}' already exists in ${SSH_CFG}; leaving unchanged."
  fi
}

add_ssh_alias "robot-eth" "$ROBOT_ETH_IP"
add_ssh_alias "robot-wifi" "$ROBOT_WIFI_IP"

if [[ "$DO_CONNECT" == "true" ]]; then
  echo "[dev-client] Connecting '${CON_NAME}'..."
  nmcli device wifi rescan ifname "$WIFI_IFACE" || true
  sleep 2
  nmcli connection up "$CON_NAME"
  ping -c 5 -i 0.2 "$ROBOT_WIFI_IP" || true
else
  echo "[dev-client] Profile '${CON_NAME}' saved (not activated so current Wi-Fi is untouched)."
  echo "[dev-client] Connect anytime with: nmcli connection up ${CON_NAME}"
  echo "[dev-client] Then test: ping -c 5 ${ROBOT_WIFI_IP}  &&  ssh robot-wifi"
fi
