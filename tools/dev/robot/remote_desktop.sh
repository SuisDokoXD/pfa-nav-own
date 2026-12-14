#!/usr/bin/env bash
set -Eeuo pipefail

# One-click Moonlight remote desktop launcher for host 2 (Sunshine).
# Automatically selects Gigabit Ethernet (10.42.0.151 @ 25 Mbps) when plugged in,
# or direct 5 GHz Wi-Fi AP (10.42.1.151 @ 15 Mbps) when untethered.
#
# Usage:
#   bash tools/dev/robot/remote_desktop.sh                  # auto-detect wired or 5 GHz wireless
#   bash tools/dev/robot/remote_desktop.sh --wireless       # force 5 GHz wireless (10.42.1.151)
#   bash tools/dev/robot/remote_desktop.sh --wired          # force Ethernet (10.42.0.151)
#   bash tools/dev/robot/remote_desktop.sh --host 10.42.1.151 --bitrate 12000 --fps 60

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common.sh"

FPS="${FPS:-60}"
BITRATE="${BITRATE:-}"
DISPLAY_MODE="${DISPLAY_MODE:-windowed}"
APP_NAME="${APP_NAME:-Desktop}"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --wireless|--wifi)
      ROBOT_HOST="$ROBOT_WIFI_IP"
      ROBOT_LINK="wifi-5g"
      shift
      ;;
    --wired|--eth)
      ROBOT_HOST="$ROBOT_ETH_IP"
      ROBOT_LINK="ethernet"
      shift
      ;;
    --host)
      ROBOT_HOST="${2:?--host requires an IP}"
      shift 2
      ;;
    --bitrate)
      BITRATE="${2:?--bitrate requires Kbps, e.g. 15000}"
      shift 2
      ;;
    --fps)
      FPS="${2:?--fps requires an integer, e.g. 60}"
      shift 2
      ;;
    --fullscreen)
      DISPLAY_MODE="fullscreen"
      shift
      ;;
    --app)
      APP_NAME="${2:?--app requires a Sunshine app name}"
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

find_moonlight() {
  if [[ -n "${MOONLIGHT_BIN:-}" && -x "${MOONLIGHT_BIN}" ]]; then
    echo "$MOONLIGHT_BIN"
    return 0
  fi
  if command -v moonlight-qt >/dev/null 2>&1; then
    command -v moonlight-qt
    return 0
  fi
  if command -v moonlight >/dev/null 2>&1; then
    command -v moonlight
    return 0
  fi
  local candidate
  candidate="$(ls -1t "${HOME}/.local/bin"/Moonlight*.AppImage 2>/dev/null | head -n1 || true)"
  if [[ -n "$candidate" && -x "$candidate" ]]; then
    echo "$candidate"
    return 0
  fi
  echo "ERROR: Moonlight executable not found (checked moonlight-qt, moonlight, ~/.local/bin/Moonlight*.AppImage)." >&2
  return 1
}

MOONLIGHT_EXE="$(find_moonlight)"
resolve_robot_host

if [[ -z "$BITRATE" ]]; then
  if [[ "$ROBOT_LINK" == "ethernet" || "$ROBOT_HOST" == "$ROBOT_ETH_IP" ]]; then
    BITRATE="25000"
  else
    BITRATE="15000"
  fi
fi

if ! timeout 2 bash -c "cat < /dev/null > /dev/tcp/${ROBOT_HOST}/47989" 2>/dev/null; then
  echo "WARN: Sunshine port 47989 on ${ROBOT_HOST} did not respond immediately; attempting stream anyway..." >&2
fi

echo "[moonlight] Target : ${ROBOT_HOST} (${ROBOT_LINK})"
echo "[moonlight] Stream : 1080p @ ${FPS}fps, $((BITRATE / 1000)) Mbps, mode=${DISPLAY_MODE}, app='${APP_NAME}'"
exec "$MOONLIGHT_EXE" \
  --1080 \
  --fps "$FPS" \
  --bitrate "$BITRATE" \
  --display-mode "$DISPLAY_MODE" \
  --absolute-mouse \
  stream "$ROBOT_HOST" "$APP_NAME"
