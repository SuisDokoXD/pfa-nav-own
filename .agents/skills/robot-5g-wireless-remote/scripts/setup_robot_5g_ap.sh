#!/usr/bin/env bash
set -Eeuo pipefail

# Configure an Ubuntu robot mini-PC as a persistent, fixed-IP 5 GHz Wi-Fi AP
# for ultra-low-latency SSH + Sunshine/Moonlight remote desktop (zero external router).
#
# Usage:
#   sudo bash setup_robot_5g_ap.sh --ssid ROBOT-5G --psk 'MyPass1234' \
#     [--ip 10.42.1.151/24] [--channel 149] [--regdom CN] [--iface wlp4s0] \
#     [--con-name ROBOT-5G] [--no-activate]

SSID=""
PSK=""
AP_IP="10.42.1.151/24"
CHANNEL="149"
REGDOM="CN"
WIFI_IFACE=""
CON_NAME=""
ACTIVATE=true
PRIORITY="100"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --ssid)        SSID="${2:?--ssid requires a value}"; shift 2 ;;
    --psk)         PSK="${2:?--psk requires a value}"; shift 2 ;;
    --ip)          AP_IP="${2:?--ip requires CIDR, e.g. 10.42.1.151/24}"; shift 2 ;;
    --channel)     CHANNEL="${2:?--channel requires a 5GHz channel number}"; shift 2 ;;
    --regdom)      REGDOM="${2:?--regdom requires a 2-letter country code}"; shift 2 ;;
    --iface)       WIFI_IFACE="${2:?--iface requires a wireless interface name}"; shift 2 ;;
    --con-name)    CON_NAME="${2:?--con-name requires a name}"; shift 2 ;;
    --priority)    PRIORITY="${2:?--priority requires an integer}"; shift 2 ;;
    --no-activate) ACTIVATE=false; shift ;;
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

if [[ $EUID -ne 0 ]]; then
  echo "ERROR: Please run as root (sudo bash $0 ...)." >&2
  exit 1
fi

if [[ -z "$SSID" || -z "$PSK" ]]; then
  echo "ERROR: --ssid and --psk are required (WPA2 PSK must be 8-63 chars)." >&2
  exit 2
fi
if (( ${#PSK} < 8 || ${#PSK} > 63 )); then
  echo "ERROR: --psk length must be between 8 and 63 characters." >&2
  exit 2
fi
CON_NAME="${CON_NAME:-$SSID}"

if [[ -z "$WIFI_IFACE" ]]; then
  WIFI_IFACE="$(nmcli -t -f DEVICE,TYPE device status | awk -F: '$2=="wifi"{print $1; exit}')"
fi
if [[ -z "$WIFI_IFACE" ]]; then
  echo "ERROR: No Wi-Fi interface detected via nmcli." >&2
  exit 1
fi

DRIVER="$(nmcli -t -f GENERAL.DRIVER device show "$WIFI_IFACE" 2>/dev/null | awk -F: '{print $2}' | head -n1 || true)"
echo "[robot-5g-ap] Interface: ${WIFI_IFACE} (driver=${DRIVER:-unknown})"

# 1. Persist regulatory domain so 5 GHz AP channels unlock immediately on boot.
echo "[robot-5g-ap] Setting regulatory domain: ${REGDOM}"
cat > /etc/modprobe.d/cfg80211-regdom.conf <<EOF
options cfg80211 ieee80211_regdom=${REGDOM}
EOF
if command -v iw >/dev/null 2>&1; then
  iw reg set "$REGDOM" || true
elif [[ -x /usr/sbin/iw ]]; then
  /usr/sbin/iw reg set "$REGDOM" || true
fi

# 2. Disable Realtek rtw89 deep firmware/PCIe power-save to stop 100-150 ms latency spikes.
if [[ "${DRIVER:-}" == rtw89* ]]; then
  echo "[robot-5g-ap] Realtek rtw89 detected — persisting low-latency module options (/etc/modprobe.d/rtw89.conf)"
  cat > /etc/modprobe.d/rtw89.conf <<'EOF'
options rtw89_core disable_ps_mode=Y
options rtw89_pci disable_aspm_l1=Y disable_aspm_l1ss=Y
EOF
fi

# 3. Create (or replace) the 5 GHz NetworkManager AP profile.
if nmcli -t -f NAME connection show | grep -qx "$CON_NAME"; then
  echo "[robot-5g-ap] Replacing existing NetworkManager profile '${CON_NAME}'..."
  nmcli connection delete "$CON_NAME" >/dev/null
fi

echo "[robot-5g-ap] Creating 5 GHz AP profile '${CON_NAME}' (SSID=${SSID}, ch=${CHANNEL}, IP=${AP_IP})..."
nmcli connection add \
  type wifi \
  ifname "$WIFI_IFACE" \
  con-name "$CON_NAME" \
  autoconnect yes \
  connection.autoconnect-priority "$PRIORITY" \
  ssid "$SSID" \
  802-11-wireless.mode ap \
  802-11-wireless.band a \
  802-11-wireless.channel "$CHANNEL" \
  802-11-wireless.powersave 2 \
  802-11-wireless-security.key-mgmt wpa-psk \
  802-11-wireless-security.proto rsn \
  802-11-wireless-security.pairwise ccmp \
  802-11-wireless-security.group ccmp \
  802-11-wireless-security.psk "$PSK" \
  ipv4.method shared \
  ipv4.addresses "$AP_IP" \
  ipv6.method ignore >/dev/null

if [[ "$ACTIVATE" == "true" ]]; then
  echo "[robot-5g-ap] Activating '${CON_NAME}'..."
  nmcli connection up "$CON_NAME"
  if command -v iw >/dev/null 2>&1; then
    iw dev "$WIFI_IFACE" set power_save off 2>/dev/null || true
    iw dev "$WIFI_IFACE" info
  elif [[ -x /usr/sbin/iw ]]; then
    /usr/sbin/iw dev "$WIFI_IFACE" set power_save off 2>/dev/null || true
    /usr/sbin/iw dev "$WIFI_IFACE" info
  fi
fi

# 4. Headless remote-desktop readiness summary (read-only checks).
echo "=== Headless Desktop & Sunshine Readiness Check ==="
if grep -Eq '^\s*AutomaticLoginEnable\s*=\s*true' /etc/gdm3/custom.conf 2>/dev/null; then
  echo "  [OK  ] GDM3 AutomaticLoginEnable=true"
else
  echo "  [WARN] GDM3 auto-login not enabled in /etc/gdm3/custom.conf (headless boot may pause at login screen)"
fi
if pgrep -x sunshine >/dev/null 2>&1; then
  echo "  [OK  ] Sunshine is running"
else
  echo "  [WARN] Sunshine not currently running (install Sunshine & enable systemd user service with linger)"
fi
echo "[robot-5g-ap] DONE! Robot fixed wireless IP: ${AP_IP%/*} (SSID=${SSID}, 5 GHz ch=${CHANNEL})"
echo "[robot-5g-ap] Note: Reboot once after first run so /etc/modprobe.d/*.conf takes effect on boot."
