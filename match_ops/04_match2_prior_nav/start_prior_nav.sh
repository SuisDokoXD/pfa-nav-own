#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 4（第 2 场起：有图全功能比赛导航）：
#   - 启动前自动防呆自检：校验 reality/<world>.{yaml,pgm,pcd} 齐全且非空，并检查 <world>_tunnel_mask.yaml 状态
#   - 调用 tools/match_start/reality/nav_new_sentry.sh（SLAM_MODE=False，开启 voxel_clearance + tunnel_align + gimbal_bridge）
#   - 默认同步保存完整终端日志到 log/match_logs/
#
# 用法：
#   ./match_ops/04_match2_prior_nav/start_prior_nav.sh
#   USE_RVIZ=True ./match_ops/04_match2_prior_nav/start_prior_nav.sh
#   ./match_ops/04_match2_prior_nav/start_prior_nav.sh --dry-run

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
NAV_SCRIPT="$REPO_ROOT/tools/match_start/reality/nav_new_sentry.sh"
LOG_DIR="${MATCH_LOG_DIR:-$REPO_ROOT/log/match_logs}"
WORLD="${WORLD:-game}"
SAVE_LOG="${SAVE_LOG:-1}"
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
用法: start_prior_nav.sh [选项] [-- 额外 launch 参数]

阶段 4（第 2 场起）：有图全功能比赛导航（new_sentry_robot，SLAM_MODE=False）。
启动前自动校验 reality/<world>.{yaml,pgm,pcd} 与 <world>_tunnel_mask.yaml 状态。

选项:
  --world NAME   目标地图名（默认 game）
  --no-log       不额外保存终端 tee 日志到 log/match_logs/
  --dry-run      仅执行资产自检并打印命令，不实际启动
  -h, --help     显示帮助

常用环境变量:
  USE_RVIZ=True|False            是否打开 RViz（默认 False）
  USE_GIMBAL_BRIDGE=True|False   是否连下位机串口（默认 True）
  GIMBAL_PORT=/dev/ttyACM0       下位机串口路径
EOF
}

while (($# > 0)); do
  case "$1" in
    --world)   WORLD="${2:?}"; shift 2 ;;
    --no-log)  SAVE_LOG=0; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    --)        shift; EXTRA_ARGS+=("$@"); break ;;
    *)         EXTRA_ARGS+=("$1"); shift ;;
  esac
done

MAP_DIR="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality"
PCD_DIR="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality"
MAP_YAML="$MAP_DIR/${WORLD}.yaml"
MAP_IMG="$MAP_DIR/${WORLD}.pgm"
if [[ -s "$MAP_YAML" ]]; then
  img_field="$(awk -F: '/^[[:space:]]*image[[:space:]]*:/{sub(/^[^:]*:[[:space:]]*/, ""); sub(/[[:space:]]+#.*$/, ""); sub(/[[:space:]]*$/, ""); gsub(/^["'\'']|["'\'']$/, ""); print; exit}' "$MAP_YAML")"
  if [[ -n "$img_field" ]]; then
    if [[ "$img_field" = /* ]]; then
      MAP_IMG="$img_field"
    else
      MAP_IMG="$MAP_DIR/$img_field"
    fi
  fi
fi
MAP_PCD="$PCD_DIR/${WORLD}.pcd"
MASK_YAML="$MAP_DIR/${WORLD}_tunnel_mask.yaml"

echo "================================================================"
echo "[阶段 4] 第 2 场起：有图全功能比赛导航 (world=${WORLD})"
missing=0
for item in "$MAP_YAML" "$MAP_IMG" "$MAP_PCD"; do
  if [[ -s "$item" ]]; then
    echo "  [OK]   $item"
  else
    echo "  [MISS] $item"
    missing=1
  fi
done
if [[ -s "$MASK_YAML" ]]; then
  echo "  [OK]   $MASK_YAML（隧道掩码已就绪）"
else
  echo "  [WARN] $MASK_YAML 缺失（未涂隧道掩码，建议先跑阶段 2.2）"
fi
echo "================================================================"

export WORLD
export SLAM_MODE="False"
export AUTO_SAVE_MAP="False"
export AUTO_SAVE_PCD="False"

cmd=("$NAV_SCRIPT" "${EXTRA_ARGS[@]}")

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' "${cmd[@]}"
  printf '\n'
  exit 0
fi

if [[ "$missing" -ne 0 ]]; then
  echo "错误：有图导航必需文件缺失！请先完成阶段 2.1（1_install_map.sh）后再启动。" >&2
  exit 1
fi

if [[ "$SAVE_LOG" == "1" ]]; then
  mkdir -p "$LOG_DIR"
  LOG_FILE="$LOG_DIR/match2_prior_$(date +%Y%m%d_%H%M%S).log"
  echo "[阶段 4] 终端日志同步写入: $LOG_FILE"
  exec > >(tee -i -a "$LOG_FILE") 2>&1
fi

exec "${cmd[@]}"
