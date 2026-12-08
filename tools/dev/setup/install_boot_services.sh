#!/usr/bin/env bash
set -Eeuo pipefail

WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
START_NOW="${START_NOW:-0}"

START_NOW="$START_NOW" "$WORKSPACE/tools/dev/autostart/mid360_record/install_service.sh"
START_NOW="$START_NOW" "$WORKSPACE/tools/dev/autostart/navigation/install_service.sh"

echo "[install_boot_services] both services now point to: $WORKSPACE"
