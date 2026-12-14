#!/usr/bin/env bash
set -Eeuo pipefail

# Real-robot one-key launcher for the new 4-wheel lifting dual-Mid360 sentry (new_sentry_robot):
#   - Dual Mid-360 hardware fusion -> livox/lidar (CustomMsg) + livox/lidar/pointcloud (PointCloud2)
#     and clean primary horizontal IMU -> livox/imu
#   - voxel_clearance (3D dual-height clearance + dynamic lifter_pose_tf_node)
#   - controller-integrated tunnel assist inside OmniPidPursuitController (default TUNNEL_MODE=controller;
#     legacy BT supervisor still available via TUNNEL_MODE=supervisor)
#   - gimbal_bridge serial interface to C-board (/cmd_vel, /lifter_cmd, /tunnel_align <-> /gimbal_state, /lifter_state)
#
# Usage:
#   Prior-map match navigation (default): ./tools/match_start/reality/nav_new_sentry.sh
#   Real-robot online SLAM mapping      : SLAM_MODE=True AUTO_SAVE_MAP=True ./tools/match_start/reality/nav_new_sentry.sh
#                                         (auto-enables AUTO_SAVE_PCD=True unless explicitly overridden)
#   Without C-board serial attached     : USE_GIMBAL_BRIDGE=False ./tools/match_start/reality/nav_new_sentry.sh
#   Legacy BT supervisor tunnel mode    : TUNNEL_MODE=supervisor ./tools/match_start/reality/nav_new_sentry.sh
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

export ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
export SLAM_MODE="${SLAM_MODE:-False}"
export USE_VOXEL_CLEARANCE="${USE_VOXEL_CLEARANCE:-True}"
export USE_TUNNEL_ALIGN="${USE_TUNNEL_ALIGN:-True}"
export TUNNEL_MODE="${TUNNEL_MODE:-controller}"
export USE_GIMBAL_BRIDGE="${USE_GIMBAL_BRIDGE:-True}"
if [[ -z "${GIMBAL_PORT:-}" ]]; then
  if [[ -e /dev/gimbal ]]; then
    export GIMBAL_PORT="/dev/gimbal"
  else
    export GIMBAL_PORT="/dev/ttyACM0"
  fi
fi
export USE_ROBOT_STATE_PUB="${USE_ROBOT_STATE_PUB:-True}"
if [[ "${SLAM_MODE,,}" == "true" ]]; then
  export AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-True}"
else
  export AUTO_SAVE_PCD="${AUTO_SAVE_PCD:-False}"
fi

exec "$SCRIPT_DIR/nav.sh" "$@"
