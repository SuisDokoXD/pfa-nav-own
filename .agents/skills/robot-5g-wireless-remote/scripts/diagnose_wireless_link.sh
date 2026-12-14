#!/usr/bin/env bash
set -Eeuo pipefail

# Read-only wireless capability, regulatory domain, driver power-save, channel occupancy,
# and optional peer latency / Sunshine port diagnostic script.
#
# Usage:
#   bash diagnose_wireless_link.sh [--peer 10.42.1.151]

PEER_IP=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --peer) PEER_IP="${2:?--peer requires an IP}"; shift 2 ;;
    -h|--help) sed -n '3,7p' "$0"; exit 0 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

IW_BIN="$(command -v iw || echo /usr/sbin/iw)"

echo "=== 1. Network Devices & Default Routes ==="
nmcli -t -f DEVICE,TYPE,STATE,CONNECTION device status
echo "--- default routes ---"
ip route | grep '^default' || echo "(no default route)"

WIFI_IFACE="$(nmcli -t -f DEVICE,TYPE device status | awk -F: '$2=="wifi"{print $1; exit}')"
if [[ -z "$WIFI_IFACE" ]]; then
  echo "No Wi-Fi interface found."
  exit 0
fi

echo "=== 2. Wi-Fi Hardware & Driver (${WIFI_IFACE}) ==="
nmcli -f GENERAL.HWADDR,GENERAL.DRIVER,WIFI-PROPERTIES.AP,WIFI-PROPERTIES.5GHZ device show "$WIFI_IFACE"

echo "=== 3. Regulatory Domain & 5 GHz AP Channels ==="
if [[ -x "$IW_BIN" ]]; then
  "$IW_BIN" reg get | head -n 12
  echo "--- non-disabled 5 GHz channels ---"
  "$IW_BIN" phy | grep -E '5[0-9]{3}(\.0)? MHz' | grep -v '(disabled)' | head -n 20 || true
  echo "--- current link / AP info ---"
  "$IW_BIN" dev "$WIFI_IFACE" info
  "$IW_BIN" dev "$WIFI_IFACE" link 2>/dev/null || true
  "$IW_BIN" dev "$WIFI_IFACE" get power_save 2>/dev/null || true
else
  echo "(iw not installed; install with: sudo apt install iw)"
fi

echo "=== 4. Realtek rtw89 Power-Save Parameters (if loaded) ==="
if [[ -d /sys/module/rtw89_core/parameters ]]; then
  for f in /sys/module/rtw89_core/parameters/disable_ps_mode /sys/module/rtw89_pci/parameters/disable_aspm_l1 /sys/module/rtw89_pci/parameters/disable_aspm_l1ss; do
    [[ -r "$f" ]] && echo "  $(basename "$f")=$(cat "$f")"
  done
else
  echo "  (rtw89 module not loaded)"
fi

echo "=== 5. Nearby Wi-Fi Channel Occupancy (top 15) ==="
nmcli -t -f CHAN,SIGNAL,FREQ,SSID dev wifi list ifname "$WIFI_IFACE" 2>/dev/null | head -n 15 || true

if [[ -n "$PEER_IP" ]]; then
  echo "=== 6. Peer Latency & Sunshine Port Check (${PEER_IP}) ==="
  ping -c 10 -i 0.1 "$PEER_IP" | tail -n 3 || true
  if timeout 2 bash -c "cat < /dev/null > /dev/tcp/${PEER_IP}/47989" 2>/dev/null; then
    echo "  [OK  ] Sunshine TCP 47989 reachable at ${PEER_IP}"
  else
    echo "  [WARN] Sunshine TCP 47989 unreachable at ${PEER_IP}"
  fi
fi
