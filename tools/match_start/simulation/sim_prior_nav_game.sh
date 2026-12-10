#!/usr/bin/env bash
set -Eeuo pipefail

# One-key Gazebo + simulation prior-navigation helper.
# Starts a Gazebo competition world, then starts pb2025 simulation navigation
# using the installed prior map, defaulting to world:=game and robot_model:=new_sentry_robot.
# Override ROBOT_MODEL=simulation_robot to launch the legacy sentry model.

usage() {
  cat <<'EOF'
Usage: sim_prior_nav_game.sh [gazebo_world] [key:=value ...]

Defaults:
  GAZEBO_WORLD            rmuc_2027
  NAV_WORLD               game
  ROBOT_MODEL             new_sentry_robot (enables voxel_clearance & tunnel_align by default)
  SLAM_MODE               False
  HEADLESS                False (set True to disable Gazebo 3D GUI and free iGPU for RViz)
  TUNNEL_MODE             supervisor (or controller)
  NAMESPACE               red_standard_robot1
  GAZEBO_STARTUP_SECONDS  8

Examples:
  ./tools/match_start/simulation/sim_prior_nav_game.sh
  NAV_WORLD=rmuc_2027 ./tools/match_start/simulation/sim_prior_nav_game.sh rmuc_2027
  ROBOT_MODEL=simulation_robot ./tools/match_start/simulation/sim_prior_nav_game.sh
EOF
}

if [[ $# -gt 0 && ( "$1" == "-h" || "$1" == "--help" ) ]]; then
  usage
  exit 0
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"

GAZEBO_WORLD="${GAZEBO_WORLD:-rmuc_2027}"
NAV_WORLD="${NAV_WORLD:-game}"
NAMESPACE="${NAMESPACE:-red_standard_robot1}"
ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
SLAM_MODE="${SLAM_MODE:-False}"
HEADLESS="${HEADLESS:-False}"
TUNNEL_MODE="${TUNNEL_MODE:-supervisor}"
GAZEBO_STARTUP_SECONDS="${GAZEBO_STARTUP_SECONDS:-8}"
ROS_LOG_DIR="${ROS_LOG_DIR:-$SCRIPT_DIR/log/ros}"

if [[ "$ROBOT_MODEL" == "new_sentry_robot" ]]; then
  USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
  USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
else
  USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-False}"
  USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-False}"
fi

if [[ $# -gt 0 && "$1" != *":="* ]]; then
  GAZEBO_WORLD="$1"
  shift
fi

nav_args=("$@")

has_launch_arg() {
  local key="$1"
  local item
  for item in "${nav_args[@]}"; do
    [[ "$item" == "${key}:="* ]] && return 0
  done
  return 1
}

log() {
  echo "[sim_prior_nav] $*"
}

die() {
  echo "[sim_prior_nav] ERROR: $*" >&2
  exit 1
}

stop_process_group() {
  local label="$1"
  local leader_pid="$2"
  local signal attempt

  [[ -n "$leader_pid" ]] || return 0
  kill -0 -- "-$leader_pid" 2>/dev/null || return 0

  for signal in INT TERM KILL; do
    log "Stopping $label with SIG$signal..."
    kill -"$signal" -- "-$leader_pid" 2>/dev/null || true
    for attempt in {1..20}; do
      kill -0 -- "-$leader_pid" 2>/dev/null || break 2
      sleep 0.25
    done
  done

  wait "$leader_pid" 2>/dev/null || true
}

source_ros() {
  if [[ -f "$SCRIPT_DIR/install/setup.bash" ]]; then
    set +u
    # shellcheck source=/dev/null
    source "$SCRIPT_DIR/install/setup.bash"
    set -u
  elif [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
    set +u
    # shellcheck source=/dev/null
    source "/opt/ros/$ROS_DISTRO/setup.bash"
    set -u
  elif [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
    set -u
  fi

  command -v ros2 >/dev/null 2>&1 || die "ros2 not found. Build/source the workspace first."
}

cleanup() {
  trap - INT TERM EXIT
  stop_process_group "prior navigation launch" "${nav_pid:-}"
  stop_process_group "Gazebo launch" "${gazebo_pid:-}"
}

source_ros
mkdir -p "$ROS_LOG_DIR"
export ROS_LOG_DIR

gazebo_cmd=(
  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
  world:="$GAZEBO_WORLD"
  robot_model:="$ROBOT_MODEL"
  headless:="$HEADLESS"
)

nav_cmd=(
  ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py
  world:="$NAV_WORLD"
  robot_model:="$ROBOT_MODEL"
  slam:="$SLAM_MODE"
  namespace:="$NAMESPACE"
)
if ! has_launch_arg "use_voxel_clearance"; then
  nav_cmd+=(use_voxel_clearance:="$USE_VOXEL_CLEARANCE")
fi
if ! has_launch_arg "use_tunnel_align"; then
  nav_cmd+=(use_tunnel_align:="$USE_TUNNEL_ALIGN")
fi
if ! has_launch_arg "tunnel_mode"; then
  nav_cmd+=(tunnel_mode:="$TUNNEL_MODE")
fi
nav_cmd+=("${nav_args[@]}")

log "Starting Gazebo world: $GAZEBO_WORLD"
printf '[sim_prior_nav] gazebo command:'
printf ' %q' "${gazebo_cmd[@]}"
printf '\n'

trap cleanup INT TERM

setsid "${gazebo_cmd[@]}" &
gazebo_pid=$!

log "Waiting ${GAZEBO_STARTUP_SECONDS}s for Gazebo startup..."
sleep "$GAZEBO_STARTUP_SECONDS"

log "Starting simulation prior navigation with map world: $NAV_WORLD"
printf '[sim_prior_nav] nav command:'
printf ' %q' "${nav_cmd[@]}"
printf '\n'

setsid "${nav_cmd[@]}" &
nav_pid=$!

set +e
wait "$nav_pid"
nav_status=$?
set -e
cleanup
exit "$nav_status"
