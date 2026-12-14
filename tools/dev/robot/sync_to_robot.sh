#!/usr/bin/env bash
set -Eeuo pipefail

# Push host 1 code directly to robot host 2 (no internet/GitHub required!) over
# Ethernet (10.42.0.151) or Host-1 Wi-Fi AP (10.42.1.151), then incrementally build
# only the ROS 2 packages whose files changed.
#
# Usage:
#   bash tools/dev/robot/sync_to_robot.sh
#   bash tools/dev/robot/sync_to_robot.sh --no-build
#   bash tools/dev/robot/sync_to_robot.sh --packages point_lio,tunnel_align
#   bash tools/dev/robot/sync_to_robot.sh --force-reset   # discard dirty working tree on host 2
#   bash tools/dev/robot/sync_to_robot.sh --host 10.42.1.151

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE="$(cd -- "$SCRIPT_DIR/../../.." && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common.sh"

NO_BUILD=false
FORCE_RESET=false
EXPLICIT_PKGS=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host)
      ROBOT_HOST="${2:?--host requires an IP or hostname}"
      shift 2
      ;;
    --no-build)
      NO_BUILD=true
      shift
      ;;
    --force-reset)
      FORCE_RESET=true
      shift
      ;;
    --packages)
      EXPLICIT_PKGS="${2:?--packages requires comma-separated package names}"
      shift 2
      ;;
    -h|--help)
      sed -n '3,16p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

cd "$WORKSPACE"

# Warn if host 1 has uncommitted tracked edits (git push sends HEAD).
if ! git diff --quiet || ! git diff --cached --quiet; then
  echo "[sync] WARN: Host 1 has uncommitted tracked changes (only committed HEAD $(git rev-parse --short HEAD) will be pushed)." >&2
fi

resolve_robot_host
LOCAL_HEAD="$(git rev-parse HEAD)"
LOCAL_SHORT="$(git rev-parse --short HEAD)"
echo "[sync] Target: ${ROBOT_USER}@${ROBOT_HOST} (${ROBOT_LINK})  Local HEAD: ${LOCAL_SHORT}"

# 1. Check host 2 clean state and record previous HEAD.
REMOTE_STATE="$(robot_ssh "
  set -eo pipefail
  cd '${ROBOT_WORKSPACE}'
  old_head=\$(git rev-parse HEAD)
  dirty=\$(git status --porcelain --untracked-files=no)
  echo \"OLD_HEAD=\$old_head\"
  if [[ -n \"\$dirty\" ]]; then
    echo 'DIRTY=1'
  else
    echo 'DIRTY=0'
  fi
")"
OLD_HEAD="$(echo "$REMOTE_STATE" | awk -F= '/^OLD_HEAD=/{print $2}')"
REMOTE_DIRTY="$(echo "$REMOTE_STATE" | awk -F= '/^DIRTY=/{print $2}')"

if [[ "$REMOTE_DIRTY" == "1" && "$FORCE_RESET" != "true" ]]; then
  echo "[sync] ERROR: Host 2 has uncommitted tracked changes in ${ROBOT_WORKSPACE}:" >&2
  robot_ssh "git -C '${ROBOT_WORKSPACE}' status -s" >&2
  echo "[sync] Re-run with --force-reset if you want to overwrite them with ${LOCAL_SHORT}." >&2
  exit 1
fi

# 2. Push git objects directly over LAN (zero internet required).
echo "[sync] Pushing commit objects directly over ${ROBOT_LINK}..."
GIT_SSH_COMMAND="ssh ${ROBOT_SSH_OPTS[*]}" \
  git push -f "ssh://${ROBOT_USER}@${ROBOT_HOST}${ROBOT_WORKSPACE}" "HEAD:refs/remotes/host1/main"

# 3. Checkout / fast-forward host 2 cleanly to host1/main.
robot_ssh "
  set -eo pipefail
  cd '${ROBOT_WORKSPACE}'
  git reset --hard host1/main
  echo '[sync] Host 2 now at:' \$(git log -1 --oneline)
"

if [[ "$NO_BUILD" == "true" ]]; then
  echo "[sync] --no-build set; skipping colcon build."
  exit 0
fi

# 4. Determine packages to build.
PKGS_TO_BUILD=()
if [[ -n "$EXPLICIT_PKGS" ]]; then
  IFS=',' read -r -a PKGS_TO_BUILD <<< "$EXPLICIT_PKGS"
elif [[ "$OLD_HEAD" != "$LOCAL_HEAD" ]]; then
  mapfile -t PKGS_TO_BUILD < <(python3 - "$WORKSPACE" "$OLD_HEAD" "$LOCAL_HEAD" <<'PY'
import os, subprocess, sys, xml.etree.ElementTree as ET

ws, old_rev, new_rev = sys.argv[1:4]
changed = subprocess.check_output(
    ["git", "-C", ws, "diff", "--name-only", old_rev, new_rev],
    text=True,
).splitlines()

pkgs = set()
for rel in changed:
    if not rel.startswith("src/"):
        continue
    cur = os.path.dirname(os.path.join(ws, rel))
    while cur.startswith(os.path.join(ws, "src")):
        pkg_xml = os.path.join(cur, "package.xml")
        if os.path.isfile(pkg_xml):
            try:
                name = ET.parse(pkg_xml).getroot().findtext("name")
                if name:
                    pkgs.add(name.strip())
            except Exception:
                pass
            break
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent

for p in sorted(pkgs):
    print(p)
PY
)
fi

if (( ${#PKGS_TO_BUILD[@]} == 0 )); then
  echo "[sync] No ROS 2 packages under src/ changed (${OLD_HEAD:0:7} -> ${LOCAL_SHORT}); skipping colcon build."
  exit 0
fi

echo "[sync] Incrementally building on host 2: ${PKGS_TO_BUILD[*]}"
robot_ssh "
  set -eo pipefail
  cd '${ROBOT_WORKSPACE}'
  unset LD_LIBRARY_PATH QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install \
    --packages-select ${PKGS_TO_BUILD[*]} \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
"
echo "[sync] DONE! Host 2 synced to ${LOCAL_SHORT} and built (${PKGS_TO_BUILD[*]})."
