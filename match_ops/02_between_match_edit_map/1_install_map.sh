#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 2.1（赛间地图与点云一键归位）：
#   - 不传参数时自动扫描：
#       1) pb2025_nav_bringup/map/reality/ 下最新的 auto_map_*.yaml（且存在同名非空 .pgm）
#       2) point_lio/PCD/ 下最新的 scans.pcd 或 scans_*.pcd
#   - 调用 tools/map/prepare_reality_map.sh game --copy --force 归位并自动备份旧图与旧掩码
#
# 用法：
#   ./match_ops/02_between_match_edit_map/1_install_map.sh
#   ./match_ops/02_between_match_edit_map/1_install_map.sh --map-name auto_map_20260501_143000
#   ./match_ops/02_between_match_edit_map/1_install_map.sh --dry-run

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
PREPARE_SCRIPT="$REPO_ROOT/tools/map/prepare_reality_map.sh"
REALITY_MAP_DIR="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality"
PCD_DIR="$REPO_ROOT/src/pb2025_sentry_nav/point_lio/PCD"

WORLD="${WORLD:-game}"
MAP_DIR=""
MAP_NAME=""
PCD_FILE=""
KEEP_MASK=0
DRY_RUN=0

usage() {
  cat <<'EOF'
用法: 1_install_map.sh [选项]

阶段 2.1（赛间）：将第 1 场建图产出的最新 2D 地图与 3D PCD 归位为 reality/<world>.{yaml,pgm,pcd}。
默认自动查找 map/reality/ 下最新 auto_map_*.yaml 和 point_lio/PCD/ 下最新 scans*.pcd。

选项:
  --world NAME         目标地图名（默认 game）
  --map-dir DIR        指定建图输出 2D 地图目录（默认自动扫描 map/reality/）
  --map-name NAME      指定 2D 地图基名，不含 .yaml（默认自动选最新 auto_map_*）
  --pcd FILE           指定 3D 点云文件路径（默认自动选最新 scans.pcd / scans_*.pcd）
  --keep-tunnel-mask   保留已有的 <world>_tunnel_mask.{yaml,pgm}（不备份清空）
  --dry-run            仅打印检测结果与将执行命令，不改动任何文件
  -h, --help           显示帮助
EOF
}

while (($# > 0)); do
  case "$1" in
    --world)            WORLD="${2:?}"; shift 2 ;;
    --map-dir)          MAP_DIR="${2:?}"; shift 2 ;;
    --map-name)         MAP_NAME="${2:?}"; shift 2 ;;
    --pcd)              PCD_FILE="${2:?}"; shift 2 ;;
    --keep-tunnel-mask) KEEP_MASK=1; shift ;;
    --dry-run)          DRY_RUN=1; shift ;;
    -h|--help)          usage; exit 0 ;;
    *)                  echo "未知参数: $1" >&2; usage; exit 2 ;;
  esac
done

find_latest_map() {
  local search_dir="$1"
  [[ -d "$search_dir" ]] || return 1
  local latest=""
  local latest_mtime=0
  local f base pgm mtime
  shopt -s nullglob
  for f in "$search_dir"/auto_map_*.yaml; do
    base="${f%.yaml}"
    pgm="${base}.pgm"
    if [[ -s "$f" && -s "$pgm" ]]; then
      mtime="$(stat -c %Y "$f")"
      if (( mtime >= latest_mtime )); then
        latest_mtime="$mtime"
        latest="$base"
      fi
    fi
  done
  shopt -u nullglob
  [[ -n "$latest" ]] || return 1
  basename "$latest"
}

find_latest_pcd() {
  local search_dir="$1"
  [[ -d "$search_dir" ]] || return 1
  local latest=""
  local latest_mtime=0
  local f mtime
  shopt -s nullglob
  for f in "$search_dir"/scans.pcd "$search_dir"/scan.pcd "$search_dir"/scans_*.pcd; do
    if [[ -s "$f" ]]; then
      mtime="$(stat -c %Y "$f")"
      if (( mtime >= latest_mtime )); then
        latest_mtime="$mtime"
        latest="$f"
      fi
    fi
  done
  shopt -u nullglob
  [[ -n "$latest" ]] || return 1
  echo "$latest"
}

if [[ -z "$MAP_DIR" ]]; then
  MAP_DIR="$REALITY_MAP_DIR"
fi

if [[ -z "$MAP_NAME" ]]; then
  if ! MAP_NAME="$(find_latest_map "$MAP_DIR")"; then
    echo "错误：在 $MAP_DIR 下未找到自动保存的 auto_map_*.yaml/.pgm。" >&2
    echo "请手动指定：--map-dir <目录> --map-name <地图基名>" >&2
    exit 1
  fi
fi

if [[ -z "$PCD_FILE" ]]; then
  if ! PCD_FILE="$(find_latest_pcd "$PCD_DIR")"; then
    echo "错误：在 $PCD_DIR 下未找到非空的 scans.pcd 或 scans_*.pcd。" >&2
    echo "请手动指定：--pcd /path/to/scans.pcd（或先用第 1 场 mcap 离线重跑建图）" >&2
    exit 1
  fi
fi

cmd=(
  bash "$PREPARE_SCRIPT" "$WORLD"
  --copy --force
  --map-dir "$MAP_DIR"
  --map-name "$MAP_NAME"
  --pcd "$PCD_FILE"
)
if [[ "$KEEP_MASK" -eq 1 ]]; then
  cmd+=(--keep-tunnel-mask)
fi

echo "================================================================"
echo "[阶段 2.1] 赛间归位地图与点云 -> reality/${WORLD}.{yaml,pgm,pcd}"
echo "  选中 2D 地图: $MAP_DIR/${MAP_NAME}.{yaml,pgm}"
echo "  选中 3D 点云: $PCD_FILE"
echo "================================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' "${cmd[@]}"
  printf '\n'
  exit 0
fi

"${cmd[@]}"
echo
echo "下一步（阶段 2.2 P 图 + 涂洞）："
echo "  ./match_ops/02_between_match_edit_map/2_paint_map_and_tunnels.sh"
