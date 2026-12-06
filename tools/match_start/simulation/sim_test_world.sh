#!/usr/bin/env bash
set -Eeuo pipefail

# Unified launcher for synthetic / cropped Gazebo test scenarios.
# Replaces the 5 legacy thin wrapper scripts (sim_corner_corridor.sh, sim_dumbbell.sh,
# sim_narrow_maze.sh, sim_rmuc_tunnel_crop.sh, sim_switchback_ramps.sh).
#
# Usage:
#   tools/match_start/simulation/sim_test_world.sh --list
#   tools/match_start/simulation/sim_test_world.sh <scenario> [key:=value ...]
#
# Examples:
#   tools/match_start/simulation/sim_test_world.sh dumbbell
#   tools/match_start/simulation/sim_test_world.sh rmuc_tunnel_crop use_rviz:=True
#   ROBOT_MODEL=simulation_robot tools/match_start/simulation/sim_test_world.sh narrow_maze

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
LAUNCHER="$SCRIPT_DIR/tools/match_start/simulation/sim_prior_nav_game.sh"

usage() {
  cat <<'EOF'
Usage: sim_test_world.sh <scenario> [ros2_launch_args...]
       sim_test_world.sh --list

Available test scenarios (all default to SLAM_MODE=True):
  dumbbell           哑铃形升降过洞测试场（双 8x8 m 房间 + 低矮通道，默认 new_sentry_robot + 过洞全栈）
  rmuc_tunnel_crop   RMUC 2027 双洞口局部裁剪测试场（快速启动，默认 new_sentry_robot + 过洞全栈）
  switchback_ramps   多角度斜坡（6°/11°/14°/23°）+ 180° 发卡弯迂回上坡（默认启用 voxel_clearance）
  narrow_maze        狭窄多拐角迷宫（14 个连续 90° 拐角，净宽 1.40 -> 1.00 m）
  corner_corridor    基础直角拐角走廊测试场

Environment overrides:
  ROBOT_MODEL             default: new_sentry_robot (or simulation_robot for legacy model)
  SLAM_MODE               default: True
  USE_VOXEL_CLEARANCE     True / False (auto-set per scenario)
  USE_TUNNEL_ALIGN        True / False (auto-set per scenario)
  AUTO_SAVE_PCD           default: False for tunnel scenarios
  GAZEBO_STARTUP_SECONDS  default: 8 (4 for rmuc_tunnel_crop)

Extra key:=value arguments are forwarded to rm_navigation_simulation_launch.py.
EOF
}

if [[ $# -eq 0 ]]; then
  usage >&2
  exit 2
fi

case "$1" in
  -h|--help|--list|-l)
    usage
    exit 0
    ;;
esac

SCENARIO="$1"
shift

extra_args=()
case "$SCENARIO" in
  dumbbell)
    export GAZEBO_WORLD="${GAZEBO_WORLD:-dumbbell}"
    export NAV_WORLD="${NAV_WORLD:-dumbbell}"
    export ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
    export SLAM_MODE="${SLAM_MODE:-True}"
    export USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
    export USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
    extra_args+=(auto_save_pcd:="${AUTO_SAVE_PCD:-False}")
    ;;
  rmuc_tunnel_crop)
    export GAZEBO_WORLD="${GAZEBO_WORLD:-rmuc_tunnel_crop}"
    export NAV_WORLD="${NAV_WORLD:-rmuc_tunnel_crop}"
    export ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
    export SLAM_MODE="${SLAM_MODE:-True}"
    export GAZEBO_STARTUP_SECONDS="${GAZEBO_STARTUP_SECONDS:-4}"
    export USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
    export USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
    extra_args+=(auto_save_pcd:="${AUTO_SAVE_PCD:-False}")
    ;;
  switchback_ramps)
    export GAZEBO_WORLD="${GAZEBO_WORLD:-switchback_ramps}"
    export NAV_WORLD="${NAV_WORLD:-switchback_ramps}"
    export SLAM_MODE="${SLAM_MODE:-True}"
    export USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
    ;;
  narrow_maze)
    export GAZEBO_WORLD="${GAZEBO_WORLD:-narrow_maze}"
    export NAV_WORLD="${NAV_WORLD:-narrow_maze}"
    export SLAM_MODE="${SLAM_MODE:-True}"
    ;;
  corner_corridor)
    export GAZEBO_WORLD="${GAZEBO_WORLD:-corner_corridor}"
    export NAV_WORLD="${NAV_WORLD:-corner_corridor}"
    export SLAM_MODE="${SLAM_MODE:-True}"
    ;;
  *)
    echo "[sim_test_world] ERROR: Unknown scenario '$SCENARIO'" >&2
    echo "Run '$(basename "$0") --list' to see available scenarios." >&2
    exit 2
    ;;
esac

exec "$LAUNCHER" "${extra_args[@]}" "$@"
