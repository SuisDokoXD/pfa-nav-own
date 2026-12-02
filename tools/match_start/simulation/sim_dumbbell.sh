#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"

# 哑铃形升降过洞测试场地（适配新型四轮抬升双雷达哨兵 new_sentry_robot）：
# 两个 8x8 m 房间由 3.2 m 通道连接，洞口净宽 0.886 m（车宽 0.786 m + 单侧 50 mm，小于陀螺外接圆 0.96 m），
# 净高 0.350 m（低于 TOP 总高 0.468 m，高于 BOTTOM 总高 0.276 m 留有 74 mm 余量）。
# 默认加载 new_sentry_robot + voxel_clearance + tunnel_align（自适应升降过洞），
# 可通过环境变量 ROBOT_MODEL=simulation_robot / USE_VOXEL_CLEARANCE=False / USE_TUNNEL_ALIGN=False 覆盖。
export GAZEBO_WORLD="${GAZEBO_WORLD:-dumbbell}"
export NAV_WORLD="${NAV_WORLD:-dumbbell}"
export ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
export SLAM_MODE="${SLAM_MODE:-True}"
USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-False}"

exec "$SCRIPT_DIR/tools/match_start/simulation/sim_prior_nav_game.sh" \
  use_voxel_clearance:="$USE_VOXEL_CLEARANCE" \
  use_tunnel_align:="$USE_TUNNEL_ALIGN" \
  auto_save_pcd:="$AUTO_SAVE_PCD" "$@"
