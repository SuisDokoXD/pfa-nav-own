#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 3.1（赛间离线标点 - 启动地图预览，不需要接车）：
#   - 启动 map_server + 静态 TF + RViz
#   - 自动叠加显示同目录 <world>_tunnel_mask.yaml，方便肉眼核对隧道区域
#   - 配合另一终端的 2_open_goal_gui.sh 在 RViz 中用 Publish Point 点选战术目标点
#
# 用法：
#   ./match_ops/03_between_match_annotate/1_launch_map_preview.sh

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
ANNOTATE_SCRIPT="$REPO_ROOT/tools/map/annotate_map.sh"
WORLD="${WORLD:-game}"
MAP_YAML=""
GOAL_DIR="${GOAL_DIR:-$REPO_ROOT/online_slam_goals/reality}"
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
用法: 1_launch_map_preview.sh [选项]

阶段 3.1（赛间离线标点）：无需接车，直接加载最终版地图 + RViz + 叠加隧道掩码。
启动后在另一终端运行：
  ./match_ops/03_between_match_annotate/2_open_goal_gui.sh

选项:
  --world NAME     目标地图名（默认 game）
  --map FILE       显式指定任意 .yaml 地图路径
  --goal-dir DIR   标点保存目录（默认 online_slam_goals/reality）
  --dry-run        仅打印命令，不启动
  -h, --help       显示帮助
EOF
}

while (($# > 0)); do
  case "$1" in
    --world)    WORLD="${2:?}"; shift 2 ;;
    --map)      MAP_YAML="${2:?}"; shift 2 ;;
    --goal-dir) GOAL_DIR="${2:?}"; shift 2 ;;
    --dry-run)  DRY_RUN=1; shift ;;
    -h|--help)  usage; exit 0 ;;
    *)          EXTRA_ARGS+=("$1"); shift ;;
  esac
done

if [[ -z "$MAP_YAML" ]]; then
  MAP_YAML="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/${WORLD}.yaml"
fi

cmd=(
  bash "$ANNOTATE_SCRIPT"
  --map "$MAP_YAML"
  --rviz
  --goal-dir "$GOAL_DIR"
  "${EXTRA_ARGS[@]}"
)

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' "${cmd[@]}"
  printf '\n'
  exit 0
fi

if [[ ! -s "$MAP_YAML" ]]; then
  echo "错误：找不到最终版地图 $MAP_YAML" >&2
  echo "请先完成阶段 2（归位与修图）：./match_ops/02_between_match_edit_map/1_install_map.sh" >&2
  exit 1
fi

MASK_YAML="${MAP_YAML%.yaml}_tunnel_mask.yaml"
if [[ ! -s "$MASK_YAML" ]]; then
  echo "[提示] 尚未检测到隧道掩码 $MASK_YAML（如还没涂洞，建议先运行阶段 2.2）"
fi

exec "${cmd[@]}"
