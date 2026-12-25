#!/usr/bin/env bash
set -Eeuo pipefail

# 阶段 1 兜底（第 1 场后台静默录轻量 mcap 包）：
#   - 基于 tools/dev/recording/ros2_record_safe.sh（5s 分片 + 每秒 sync，断电不坏包）
#   - 默认只录双 Mid-360 雷达 + IMU + 里程计 + 升降/云台状态 + TF（一场 7 分钟约 1.5~3 GB）
#   - 即使赛后直接断电丢了 scans.pcd，也能在笔记本上离线回放重炼完美 2D/3D 地图
#
# 用法：
#   ./match_ops/01_match1_slam_nav/2_record_backup_bag.sh
#   ./match_ops/01_match1_slam_nav/2_record_backup_bag.sh --debug
#   NAMESPACE=red_standard_robot1 ./match_ops/01_match1_slam_nav/2_record_backup_bag.sh --dry-run

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
SAFE_RECORDER="$REPO_ROOT/tools/dev/recording/ros2_record_safe.sh"
NAMESPACE="${NAMESPACE:-}"
DEBUG_TOPICS=0
DRY_RUN=0

usage() {
  cat <<'EOF'
用法: 2_record_backup_bag.sh [选项]

阶段 1 兜底：第 1 场后台掉电安全录包（mcap 5s 分片）。

选项:
  --debug     额外录制导航调试话题（/plan、/terrain_map、/clearance_wall_cloud、/low_clearance_map、/tunnel_align_status、/cmd_vel_override）
  --dry-run   仅打印将要录制的话题与输出路径，不实际启动
  -h, --help  显示帮助

常用环境变量:
  NAMESPACE=...                  ROS 命名空间（实车默认为空）
  BAG_ROOT=~/sight/rosbag/match  录包保存根目录
EOF
}

while (($# > 0)); do
  case "$1" in
    --debug)   DEBUG_TOPICS=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *)         echo "未知参数: $1" >&2; usage; exit 2 ;;
  esac
done

ns_prefix=""
if [[ -n "$NAMESPACE" ]]; then
  ns_prefix="/${NAMESPACE#/}"
  ns_prefix="${ns_prefix%/}"
fi

topics=(
  "${ns_prefix}/tf"
  "${ns_prefix}/tf_static"
  "${ns_prefix}/livox/lidar"
  "${ns_prefix}/livox/lidar/pointcloud"
  "${ns_prefix}/livox_tilted/lidar"
  "${ns_prefix}/livox/imu"
  "${ns_prefix}/odometry"
  "${ns_prefix}/lidar_odometry"
  "${ns_prefix}/lifter_state"
  "${ns_prefix}/gimbal_state"
  "${ns_prefix}/joint_states"
)

if [[ "$DEBUG_TOPICS" -eq 1 ]]; then
  topics+=(
    "${ns_prefix}/plan"
    "${ns_prefix}/terrain_map"
    "${ns_prefix}/clearance_wall_cloud"
    "${ns_prefix}/low_clearance_map"
    "${ns_prefix}/tunnel_align_status"
    "${ns_prefix}/cmd_vel_override"
  )
fi

export BAG_ROOT="${BAG_ROOT:-${HOME:-/home/pfa}/sight/rosbag/match_backup}"
export BAG_NAME="${BAG_NAME:-match1_$(date +%Y%m%d_%H%M%S)}"

echo "================================================================"
echo "[阶段 1 兜底] 掉电安全 mcap 录包"
echo "  输出目录: $BAG_ROOT/$BAG_NAME"
echo "  录制话题 (${#topics[@]} 个): ${topics[*]}"
echo "================================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf '[dry-run] Command:'
  printf ' %q' bash "$SAFE_RECORDER" "${topics[@]}"
  printf '\n'
  exit 0
fi

exec bash "$SAFE_RECORDER" "${topics[@]}"
