#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 1（第 1 场无图边打边建图）：
#   - 启动新四轮抬升双 Mid-360 哨兵（new_sentry_robot）无图 SLAM 导航
#   - 默认关闭过洞接管（USE_TUNNEL_ALIGN=False）：低矮洞口自动标为障碍绕行，0 误触且建图更稳更直
#   - 自动每 30~60 s 定时保存 2D 地图到 pb2025_nav_bringup/map/reality/auto_map_*.{yaml,pgm}
#   - 自动周期性保存 Point-LIO 3D 静态点云到 point_lio/PCD/scans*.pcd
#   - 默认同步将完整终端日志写入 log/match_logs/ 便于赛后排错
#
# 用法：
#   ./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh
#   USE_TUNNEL_ALIGN=True ./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh
#   USE_RVIZ=True ./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh
#   ./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh --dry-run

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
NAV_SCRIPT="$REPO_ROOT/tools/match_start/reality/nav_new_sentry.sh"
LOG_DIR="${MATCH_LOG_DIR:-$REPO_ROOT/log/match_logs}"
SAVE_LOG="${SAVE_LOG:-1}"
DRY_RUN=0
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
用法: 1_start_slam_and_map.sh [选项] [-- 额外 launch 参数]

阶段 1（第 1 场）：无图边打边建图（new_sentry_robot）。
自动开启 SLAM_MODE=True、AUTO_SAVE_MAP=True、AUTO_SAVE_PCD=True，并覆盖完整 7 分钟比赛定时存图。
默认关闭过洞状态机（USE_TUNNEL_ALIGN=False），低矮洞口自动绕行、专注开阔区稳健作战与高质建图。

选项:
  --no-log    不额外保存终端 tee 日志到 log/match_logs/
  --dry-run   仅打印将要执行的命令与环境变量，不实际启动
  -h, --help  显示帮助

常用环境变量:
  USE_TUNNEL_ALIGN=False|True    是否在第 1 场无图模式开启实时过洞（默认 False，求稳防误触）
  USE_RVIZ=True|False            是否打开 RViz（默认 False）
  USE_GIMBAL_BRIDGE=True|False   是否连下位机串口（默认 True）
  GIMBAL_PORT=/dev/ttyACM0       下位机串口路径
  AUTO_SAVE_MAP_INTERVALS=...    定时存图秒数列表（默认覆盖 30~420s）
EOF
}

while (($# > 0)); do
  case "$1" in
    --no-log)  SAVE_LOG=0; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    --)        shift; EXTRA_ARGS+=("$@"); break ;;
    *)         EXTRA_ARGS+=("$1"); shift ;;
  esac
done

export SLAM_MODE="True"
export USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-False}"
export AUTO_SAVE_MAP="${AUTO_SAVE_MAP:-True}"
export AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-True}"
MAP_INTERVALS="${AUTO_SAVE_MAP_INTERVALS:-30,60,90,120,150,180,210,240,270,300,360,420}"

cmd=(
  "$NAV_SCRIPT"
  "auto_save_map_intervals:=$MAP_INTERVALS"
  "${EXTRA_ARGS[@]}"
)

echo "================================================================"
echo "[阶段 1] 第 1 场：无图边打边建图 (new_sentry_robot)"
echo "  SLAM_MODE=$SLAM_MODE  USE_TUNNEL_ALIGN=$USE_TUNNEL_ALIGN  AUTO_SAVE_MAP=$AUTO_SAVE_MAP  AUTO_SAVE_PCD=$AUTO_SAVE_PCD"
echo "  定时存图节点: ${MAP_INTERVALS} s"
echo "  建议同时在另一终端运行: ./match_ops/01_match1_slam_nav/2_record_backup_bag.sh"
echo "================================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' "${cmd[@]}"
  printf '\n'
  exit 0
fi

if [[ "$SAVE_LOG" == "1" ]]; then
  mkdir -p "$LOG_DIR"
  LOG_FILE="$LOG_DIR/match1_slam_$(date +%Y%m%d_%H%M%S).log"
  echo "[阶段 1] 终端日志同步写入: $LOG_FILE"
  exec > >(tee -i -a "$LOG_FILE") 2>&1
fi

exec "${cmd[@]}"
