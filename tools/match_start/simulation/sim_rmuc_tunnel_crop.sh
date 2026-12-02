#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"

# RMUC 2027 真实双洞口局部截取场地（从 rmuc_2027 原版网格精确裁剪，快速启动；
# 洞口已临时加宽至 0.962 m 以模拟新底盘双侧各 88 mm 余量，原版 rmuc_2027 保持未改）：
# - 内侧低区洞口：临时净宽 0.962 m，净高 0.259 m，两侧 0.32~0.36 m 护栏，东口紧接 11.8° 上坡
# - 外侧高台洞口：临时净宽 0.962 m，净高 0.242 m，两侧 0.12~0.16 m 矮护栏，横梁宽 0.35 m
# 机器人出生在西侧低地 (-2.30, -0.02, z=0.23)，按正式比赛方向从西向东过洞上高地。
export GAZEBO_WORLD="${GAZEBO_WORLD:-rmuc_tunnel_crop}"
export NAV_WORLD="${NAV_WORLD:-rmuc_tunnel_crop}"
export ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
export SLAM_MODE="${SLAM_MODE:-True}"
export GAZEBO_STARTUP_SECONDS="${GAZEBO_STARTUP_SECONDS:-4}"
USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-False}"

exec "$SCRIPT_DIR/tools/match_start/simulation/sim_prior_nav_game.sh" \
  use_voxel_clearance:="$USE_VOXEL_CLEARANCE" \
  use_tunnel_align:="$USE_TUNNEL_ALIGN" \
  auto_save_pcd:="$AUTO_SAVE_PCD" "$@"
