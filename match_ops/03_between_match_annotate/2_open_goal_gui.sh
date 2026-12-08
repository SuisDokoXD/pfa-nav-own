#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 3.2（赛间离线标点 - 打开 map 帧标点 GUI）：
#   - 配合 1_launch_map_preview.sh 使用（RViz Fixed Frame 选 map，点击 Publish Point 录点）
#   - 录出的点位与路线绑定最终版地图的 map_id，保存在 online_slam_goals/reality/
#
# 用法：
#   ./match_ops/03_between_match_annotate/2_open_goal_gui.sh

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
GOAL_GUI="$REPO_ROOT/auto_nav/online_slam_goal_gui.py"
GOAL_DIR="${GOAL_DIR:-$REPO_ROOT/online_slam_goals/reality}"
NAMESPACE="${NAMESPACE:-}"
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
用法: 2_open_goal_gui.sh [选项]

阶段 3.2（赛间离线标点）：打开 map 帧标点与路线管理 GUI。
需先在另一终端运行：
  ./match_ops/03_between_match_annotate/1_launch_map_preview.sh

选项:
  --goal-dir DIR   点位/路线保存目录（默认 online_slam_goals/reality）
  --namespace NS   ROS 命名空间（实车默认为空）
  --dry-run        仅打印命令，不打开窗口
  -h, --help       显示帮助
EOF
}

while (($# > 0)); do
  case "$1" in
    --goal-dir)  GOAL_DIR="${2:?}"; shift 2 ;;
    --namespace) NAMESPACE="${2:?}"; shift 2 ;;
    --dry-run)   DRY_RUN=1; shift ;;
    -h|--help)   usage; exit 0 ;;
    *)           EXTRA_ARGS+=("$1"); shift ;;
  esac
done

cmd=(
  python3 "$GOAL_GUI"
  --environment reality
  --record-frame map
  --goal-dir "$GOAL_DIR"
  --use-sim-time false
)
if [[ -n "$NAMESPACE" ]]; then
  cmd+=(--namespace "$NAMESPACE")
fi
cmd+=("${EXTRA_ARGS[@]}")

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' "${cmd[@]}"
  printf '\n'
  exit 0
fi

set +u
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
if [[ -f "$REPO_ROOT/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "$REPO_ROOT/install/setup.bash"
fi
set -u

exec "${cmd[@]}"
