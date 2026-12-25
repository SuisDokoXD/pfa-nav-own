#!/usr/bin/env bash
set -Eeuo pipefail

# One-key Gazebo + simulation SLAM helper.
# Start Gazebo and simulation SLAM, then press Ctrl+C after mapping. The script saves the
# final grid map and installs the newest PCD into simulation prior-navigation paths.
# Defaults to robot_model:=new_sentry_robot (override with ROBOT_MODEL=simulation_robot).

usage() {
  cat <<'EOF'
Usage: sim_slam_install_map.sh [gazebo_world] [key:=value ...]

Defaults:
  WORLD                   rmuc_2027
  INSTALL_NAME            game
  ROBOT_MODEL             new_sentry_robot (enables voxel_clearance & tunnel_align by default)
  USE_ISAM2_LOOP_CLOSURE  False (set True to run background iSAM2 3D loop closure & prefer scans_isam2.pcd)
  ISAM2_PUBLISH_TF        False (Stage 3: set True with USE_ISAM2_LOOP_CLOSURE=True for live TF + 2D /map)
  NAMESPACE               red_standard_robot1
  GAZEBO_STARTUP_SECONDS  8
  SAVE_TIMEOUT            20s

Examples:
  ./tools/match_start/simulation/sim_slam_install_map.sh
  INSTALL_NAME=rmuc_2027 ./tools/match_start/simulation/sim_slam_install_map.sh rmuc_2027
  ROBOT_MODEL=simulation_robot ./tools/match_start/simulation/sim_slam_install_map.sh
EOF
}

if [[ $# -gt 0 && ( "$1" == "-h" || "$1" == "--help" ) ]]; then
  usage
  exit 0
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
BRINGUP_DIR="$SCRIPT_DIR/src/pb2025_sentry_nav/pb2025_nav_bringup"
POINT_LIO_PCD_DIR="$SCRIPT_DIR/src/pb2025_sentry_nav/point_lio/PCD"
SIM_MAP_DIR="$BRINGUP_DIR/map/simulation"
SIM_PCD_DIR="$BRINGUP_DIR/pcd/simulation"

NAMESPACE="${NAMESPACE:-red_standard_robot1}"
WORLD="${WORLD:-rmuc_2027}"
ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
USE_ISAM2_LOOP_CLOSURE="${USE_ISAM2_LOOP_CLOSURE:-False}"
ISAM2_PUBLISH_TF="${ISAM2_PUBLISH_TF:-False}"
INSTALL_NAME="${INSTALL_NAME:-game}"
MAP_NAME="${MAP_NAME:-}"
SAVE_TIMEOUT="${SAVE_TIMEOUT:-20s}"
ROS_LOG_DIR="${ROS_LOG_DIR:-$SCRIPT_DIR/log/ros}"
GAZEBO_STARTUP_SECONDS="${GAZEBO_STARTUP_SECONDS:-8}"
SESSION_ID="$(date +%Y%m%d_%H%M%S)"
WORK_DIR="${WORK_DIR:-$SCRIPT_DIR/build/sim_slam_install/$SESSION_ID}"
BACKUP_DIR="${PFA_BACKUP_DIR:-${HOME:-/home/pfa}/.cache/pfa-nav-backups}"

if [[ "$ROBOT_MODEL" == "new_sentry_robot" ]]; then
  USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
  USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
else
  USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-False}"
  USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-False}"
fi

if [[ $# -gt 0 && "$1" != *":="* ]]; then
  WORLD="$1"
  shift
fi

if [[ -z "$MAP_NAME" ]]; then
  MAP_NAME="$INSTALL_NAME"
fi

MAP_BASE="$WORK_DIR/$MAP_NAME"
SESSION_MARKER="$WORK_DIR/.session_start"
ISAM2_PCD_SAVED=0

launch_args=("$@")

has_launch_arg() {
  local key="$1"
  local item
  for item in "${launch_args[@]}"; do
    [[ "$item" == "${key}:="* ]] && return 0
  done
  return 1
}

log() {
  echo "[sim_slam_install] $*"
}

die() {
  echo "[sim_slam_install] ERROR: $*" >&2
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

backup_if_exists() {
  local path="$1"
  if [[ -e "$path" ]]; then
    mkdir -p "$BACKUP_DIR"
    local backup="$BACKUP_DIR/$(basename -- "$path").bak_${SESSION_ID}"
    mv "$path" "$backup"
    log "Backed up $path -> $backup"
  fi
}

install_file() {
  local src="$1"
  local dst="$2"
  [[ -f "$src" ]] || die "source file not found: $src"
  mkdir -p "$(dirname "$dst")"
  backup_if_exists "$dst"
  cp "$src" "$dst"
  log "Installed $src -> $dst"
}

rewrite_yaml_image() {
  local yaml_file="$1"
  local image_name="$2"

  if grep -Eq '^[[:space:]]*image[[:space:]]*:' "$yaml_file"; then
    sed -i -E "s#^([[:space:]]*image[[:space:]]*:).*#\1 $image_name#" "$yaml_file"
  else
    printf '\nimage: %s\n' "$image_name" >> "$yaml_file"
  fi
  log "Updated YAML image field: $yaml_file -> $image_name"
}

call_save_map() {
  local service="/${NAMESPACE}/map_saver/save_map"
  local map_topic="/${NAMESPACE}/map"

  if [[ -z "$NAMESPACE" ]]; then
    service="/map_saver/save_map"
    map_topic="/map"
  fi

  mkdir -p "$WORK_DIR"
  log "Saving grid map via $service -> ${MAP_BASE}.pgm/.yaml"
  timeout "$SAVE_TIMEOUT" ros2 service call "$service" nav2_msgs/srv/SaveMap \
    "{map_topic: '$map_topic', map_url: '$MAP_BASE', image_format: 'pgm', map_mode: 'trinary', free_thresh: 0.196, occupied_thresh: 0.65}"
}

call_save_isam2_pcd() {
  local service="/${NAMESPACE}/loop_closure_3d/save_optimized_pcd"
  if [[ -z "$NAMESPACE" ]]; then
    service="/loop_closure_3d/save_optimized_pcd"
  fi

  if ! timeout 3s ros2 service list 2>/dev/null | grep -Fxq "$service"; then
    return 1
  fi

  log "Saving iSAM2 closed-loop 3D PCD via $service..."
  if timeout "$SAVE_TIMEOUT" ros2 service call "$service" std_srvs/srv/Trigger "{}"; then
    ISAM2_PCD_SAVED=1
    return 0
  fi
  return 1
}

find_latest_pcd() {
  local isam2_pcd="$POINT_LIO_PCD_DIR/scans_isam2.pcd"
  if [[ -f "$isam2_pcd" ]] && { [[ "$ISAM2_PCD_SAVED" -eq 1 ]] || { [[ -f "$SESSION_MARKER" ]] && [[ "$isam2_pcd" -nt "$SESSION_MARKER" ]]; }; }; then
    printf '%s\n' "$isam2_pcd"
    return
  fi

  if [[ -f "$POINT_LIO_PCD_DIR/scans.pcd" ]]; then
    printf '%s\n' "$POINT_LIO_PCD_DIR/scans.pcd"
    return
  fi

  find "$POINT_LIO_PCD_DIR" -maxdepth 1 -type f -name '*.pcd' -printf '%T@ %p\n' \
    | sort -nr \
    | head -n 1 \
    | cut -d' ' -f2-
}

install_outputs() {
  local src_yaml="$MAP_BASE.yaml"
  local src_pgm="$MAP_BASE.pgm"
  local src_pcd
  src_pcd="$(find_latest_pcd)"

  [[ -f "$src_yaml" ]] || die "saved map yaml not found: $src_yaml"
  [[ -f "$src_pgm" ]] || die "saved map pgm not found: $src_pgm"
  [[ -n "$src_pcd" && -f "$src_pcd" ]] || die "no PCD found in $POINT_LIO_PCD_DIR"

  install_file "$src_yaml" "$SIM_MAP_DIR/$INSTALL_NAME.yaml"
  install_file "$src_pgm" "$SIM_MAP_DIR/$INSTALL_NAME.pgm"
  rewrite_yaml_image "$SIM_MAP_DIR/$INSTALL_NAME.yaml" "$INSTALL_NAME.pgm"

  local stale_mask_yaml="$SIM_MAP_DIR/${INSTALL_NAME}_tunnel_mask.yaml"
  local stale_mask_pgm="$SIM_MAP_DIR/${INSTALL_NAME}_tunnel_mask.pgm"
  if [[ -e "$stale_mask_yaml" || -e "$stale_mask_pgm" ]]; then
    backup_if_exists "$stale_mask_yaml"
    backup_if_exists "$stale_mask_pgm"
    log "Moved stale tunnel mask for '$INSTALL_NAME' to $BACKUP_DIR to prevent misalignment with the new map."
    log "Re-paint tunnel zones on the new map with: python3 tools/map/paint_tunnel_mask.py --map $SIM_MAP_DIR/$INSTALL_NAME.yaml"
  fi

  # rm_navigation_simulation_launch.py defaults prior_pcd_file to pcd/simulation/scans.pcd.
  install_file "$src_pcd" "$SIM_PCD_DIR/scans.pcd"
  install_file "$src_pcd" "$SIM_PCD_DIR/$INSTALL_NAME.pcd"
}

cleanup() {
  trap - INT TERM EXIT

  log "Finishing simulation SLAM session..."
  call_save_map || log "Map save failed; will still try to stop launch and install existing outputs."
  call_save_isam2_pcd || log "iSAM2 loop closure service not active or save skipped; will check shutdown output / scans.pcd."

  stop_process_group "simulation SLAM launch" "${slam_pid:-}"
  stop_process_group "Gazebo launch" "${gazebo_pid:-}"

  install_outputs

  cat <<EOF

Done.

Simulation prior navigation can now be started with:
  NAV_WORLD=$INSTALL_NAME ROBOT_MODEL=$ROBOT_MODEL ./tools/match_start/simulation/sim_prior_nav_game.sh $WORLD
  # or directly:
  ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=$INSTALL_NAME robot_model:=$ROBOT_MODEL slam:=False use_voxel_clearance:=$USE_VOXEL_CLEARANCE use_tunnel_align:=$USE_TUNNEL_ALIGN

Installed:
  $SIM_MAP_DIR/$INSTALL_NAME.yaml
  $SIM_MAP_DIR/$INSTALL_NAME.pgm
  $SIM_PCD_DIR/scans.pcd
  $SIM_PCD_DIR/$INSTALL_NAME.pcd

Next (optional offline map edit & tunnel mask before waypoint annotation):
  python3 tools/map/paint_tunnel_mask.py --map $SIM_MAP_DIR/$INSTALL_NAME.yaml
  tools/map/annotate_map.sh --map $SIM_MAP_DIR/$INSTALL_NAME.yaml --rviz
EOF
}

source_ros
mkdir -p "$WORK_DIR" "$SIM_MAP_DIR" "$SIM_PCD_DIR" "$ROS_LOG_DIR"
touch "$SESSION_MARKER"
export ROS_LOG_DIR

gazebo_cmd=(
  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
  world:="$WORLD"
  robot_model:="$ROBOT_MODEL"
)

slam_cmd=(
  ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py
  world:="$WORLD"
  robot_model:="$ROBOT_MODEL"
  slam:=True
  namespace:="$NAMESPACE"
  auto_save_map:=False
  auto_save_pcd:=True
)
if ! has_launch_arg "use_voxel_clearance"; then
  slam_cmd+=(use_voxel_clearance:="$USE_VOXEL_CLEARANCE")
fi
if ! has_launch_arg "use_tunnel_align"; then
  slam_cmd+=(use_tunnel_align:="$USE_TUNNEL_ALIGN")
fi
if ! has_launch_arg "use_isam2_loop_closure"; then
  slam_cmd+=(use_isam2_loop_closure:="$USE_ISAM2_LOOP_CLOSURE")
fi
if ! has_launch_arg "isam2_publish_tf"; then
  slam_cmd+=(isam2_publish_tf:="$ISAM2_PUBLISH_TF")
fi
slam_cmd+=("${launch_args[@]}")

log "Starting Gazebo world: $WORLD (robot_model=$ROBOT_MODEL)"
printf '[sim_slam_install] gazebo command:'
printf ' %q' "${gazebo_cmd[@]}"
printf '\n'

trap cleanup INT TERM

setsid "${gazebo_cmd[@]}" &
gazebo_pid=$!

log "Waiting ${GAZEBO_STARTUP_SECONDS}s for Gazebo startup..."
sleep "$GAZEBO_STARTUP_SECONDS"

log "Starting simulation SLAM. Press Ctrl+C after mapping is complete."
printf '[sim_slam_install] slam command:'
printf ' %q' "${slam_cmd[@]}"
printf '\n'

setsid "${slam_cmd[@]}" &
slam_pid=$!

set +e
wait "$slam_pid"
launch_status=$?
set -e
cleanup
exit "$launch_status"
