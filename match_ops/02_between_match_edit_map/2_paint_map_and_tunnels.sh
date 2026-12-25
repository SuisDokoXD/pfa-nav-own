#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 2.2（赛间 P 图 + 涂 4 个隧道口，1~2 分钟，免 GIMP）：
#   - 擦除第 1 场留下的敌车黑点/飞点噪点（涂白 254）
#   - 补全未扫到的场边/禁区虚拟墙（涂黑 0）
#   - 涂抹 4 个矮梁隧道区域（自动保存为 <world>_tunnel_mask.{pgm,yaml}，切记不要旋转地图！）
#
# 用法：
#   ./match_ops/02_between_match_edit_map/2_paint_map_and_tunnels.sh
#   WORLD=game ./match_ops/02_between_match_edit_map/2_paint_map_and_tunnels.sh
#   ./match_ops/02_between_match_edit_map/2_paint_map_and_tunnels.sh --auto-mask [--auto-dilate 1] [--merge]

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
PAINTER="$REPO_ROOT/tools/map/paint_tunnel_mask.py"
WORLD="${WORLD:-game}"
MAP_YAML=""
PCD_FILE=""
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
用法: 2_paint_map_and_tunnels.sh [选项]

阶段 2.2（赛间）：打开免 GIMP 一站式修底图 + 涂隧道掩码工具。
  - 修底图：擦除动态车残影（白 254）、补画虚拟墙（黑 0）
  - 涂隧道：涂抹 4 个隧道区域，保存为 <world>_tunnel_mask.{yaml,pgm}
  - 3D参考：自动叠加同名 <world>.pcd 的墙体/悬空矮梁投影（仅显示，不改底图）
  - 切记：修改底图完毕保存后，再进入阶段 3 离线标点（改底图会刷新 map_id）

选项:
  --world NAME   目标地图名（默认 game）
  --map FILE     显式指定任意 .yaml 地图路径
  --pcd FILE     显式指定参考 3D .pcd 文件路径
  --dry-run      仅打印命令，不打开窗口
  -h, --help     显示帮助
EOF
}

while (($# > 0)); do
  case "$1" in
    --world)   WORLD="${2:?}"; shift 2 ;;
    --map)     MAP_YAML="${2:?}"; shift 2 ;;
    --pcd)     PCD_FILE="${2:?}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *)         EXTRA_ARGS+=("$1"); shift ;;
  esac
done

if [[ -z "$MAP_YAML" ]]; then
  MAP_YAML="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/${WORLD}.yaml"
fi

if [[ -z "$PCD_FILE" ]]; then
  DEFAULT_PCD="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality/${WORLD}.pcd"
  if [[ -s "$DEFAULT_PCD" ]]; then
    PCD_FILE="$DEFAULT_PCD"
  fi
fi

cmd=(python3 "$PAINTER" --map "$MAP_YAML")
if [[ -n "$PCD_FILE" ]]; then
  cmd+=(--pcd "$PCD_FILE")
fi
cmd+=("${EXTRA_ARGS[@]}")

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' "${cmd[@]}"
  printf '\n'
  exit 0
fi

if [[ ! -s "$MAP_YAML" ]]; then
  echo "错误：找不到地图文件 $MAP_YAML" >&2
  echo "请先运行阶段 2.1：./match_ops/02_between_match_edit_map/1_install_map.sh" >&2
  exit 1
fi

echo "[阶段 2.2] 打开 P 图 + 涂洞工具: $MAP_YAML"
if [[ -n "$PCD_FILE" ]]; then
  echo "[阶段 2.2] 3D 点云参考投影: $PCD_FILE"
fi
exec "${cmd[@]}"
