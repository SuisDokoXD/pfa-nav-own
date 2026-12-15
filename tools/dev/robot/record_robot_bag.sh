#!/usr/bin/env bash
set -Eeuo pipefail

# Detached real-robot rosbag2 recorder on host 2 (survives Wi-Fi / SSH drops!) + fast pull to host 1.
# Bags are stored outside git in ~/bags/ on both host 2 and host 1.
#
# Usage:
#   bash tools/dev/robot/record_robot_bag.sh start [label]
#   bash tools/dev/robot/record_robot_bag.sh stop
#   bash tools/dev/robot/record_robot_bag.sh status
#   bash tools/dev/robot/record_robot_bag.sh list
#   bash tools/dev/robot/record_robot_bag.sh pull [bag_name|latest]

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$SCRIPT_DIR/common.sh"

REMOTE_BAG_ROOT="${REMOTE_BAG_ROOT:-/home/${ROBOT_USER}/bags}"
LOCAL_BAG_ROOT="${LOCAL_BAG_ROOT:-${HOME}/bags}"
REMOTE_PID_FILE="/home/${ROBOT_USER}/.cache/pfa_bag_record.pid"
REMOTE_CUR_FILE="/home/${ROBOT_USER}/.cache/pfa_bag_record.current"

# Compact yet complete topic set: raw dual-Mid360 + full 91B C-board kinematics/states for
# exact offline replay (including dynamic gimbal_rel_yaw & 4-bar lifter TF), plus runtime telemetry.
RECORD_TOPICS=(
  /livox/lidar
  /livox/imu
  /livox/lidar/pointcloud
  /gimbal_state
  /lifter_state
  /gimbal_rel_yaw
  /lifter_joint_rad
  /chassis_odom_twist
  /mcu_feedback_flags
  /lifter_cmd
  /cmd_vel
  /cmd_spin
  /tunnel_align
  /tunnel_align_status
  /odometry
  /tf_static
)

if [[ "${1:-}" == "--host" ]]; then
  ROBOT_HOST="${2:?--host requires an IP or hostname}"
  shift 2
fi

cmd="${1:-status}"
shift || true

resolve_robot_host
echo "[bag] Host 2: ${ROBOT_USER}@${ROBOT_HOST} (${ROBOT_LINK})"

case "$cmd" in
  start)
    raw_label="${1:-run}"
    label="$(echo "$raw_label" | tr -cd '[:alnum:]_-')"
    [[ -n "$label" ]] || label="run"
    bag_name="$(date +%Y%m%d_%H%M%S)_${label}"
    topics_str="${RECORD_TOPICS[*]}"

    robot_ssh "
      set -eo pipefail
      mkdir -p '${REMOTE_BAG_ROOT}' \"\$(dirname '${REMOTE_PID_FILE}')\"
      if [[ -f '${REMOTE_PID_FILE}' ]]; then
        old_pid=\$(cat '${REMOTE_PID_FILE}' 2>/dev/null || true)
        if [[ -n \"\$old_pid\" ]] && kill -0 \"\$old_pid\" 2>/dev/null; then
          echo '[bag] ERROR: Recorder already running (PID='\"\$old_pid\"', bag='\"\$(cat '${REMOTE_CUR_FILE}' 2>/dev/null || true)\"')' >&2
          exit 1
        fi
      fi
      bag_dir='${REMOTE_BAG_ROOT}/${bag_name}'
      log_file='${REMOTE_BAG_ROOT}/${bag_name}.log'
      setsid bash -c '
        unset LD_LIBRARY_PATH QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM
        source /opt/ros/humble/setup.bash
        source ${ROBOT_WORKSPACE}/install/setup.bash
        exec ros2 bag record -o \"'\"\$bag_dir\"'\" ${topics_str}
      ' </dev/null >\"\$log_file\" 2>&1 &
      rec_pid=\$!
      echo \"\$rec_pid\" > '${REMOTE_PID_FILE}'
      echo \"${bag_name}\" > '${REMOTE_CUR_FILE}'
      sleep 1
      if ! kill -0 \"\$rec_pid\" 2>/dev/null; then
        echo '[bag] ERROR: Recorder exited immediately! Log:' >&2
        cat \"\$log_file\" >&2
        exit 1
      fi
      echo \"[bag] Recording started (detached PID=\$rec_pid, safe across Wi-Fi drops)\"
      echo \"[bag] Remote bag: \$bag_dir\"
    "
    ;;

  stop)
    robot_ssh "
      set -eo pipefail
      if [[ ! -f '${REMOTE_PID_FILE}' ]]; then
        echo '[bag] No active recorder PID file found.'
        exit 0
      fi
      rec_pid=\$(cat '${REMOTE_PID_FILE}' 2>/dev/null || true)
      cur_name=\$(cat '${REMOTE_CUR_FILE}' 2>/dev/null || true)
      if [[ -n \"\$rec_pid\" ]] && kill -0 \"\$rec_pid\" 2>/dev/null; then
        # Send SIGINT to the whole process group so ros2 bag flushes metadata.yaml cleanly.
        kill -INT -- -\"\$rec_pid\" 2>/dev/null || kill -INT \"\$rec_pid\" 2>/dev/null || true
        for _ in \$(seq 1 20); do
          kill -0 \"\$rec_pid\" 2>/dev/null || break
          sleep 0.5
        done
        if kill -0 \"\$rec_pid\" 2>/dev/null; then
          kill -TERM -- -\"\$rec_pid\" 2>/dev/null || kill -TERM \"\$rec_pid\" 2>/dev/null || true
        fi
        echo '[bag] Stopped recorder cleanly.'
      else
        echo '[bag] Recorder was not running.'
      fi
      rm -f '${REMOTE_PID_FILE}'
      if [[ -n \"\$cur_name\" && -d '${REMOTE_BAG_ROOT}/'\"\$cur_name\" ]]; then
        du -sh '${REMOTE_BAG_ROOT}/'\"\$cur_name\"
      fi
    "
    ;;

  status)
    robot_ssh "
      if [[ -f '${REMOTE_PID_FILE}' ]]; then
        rec_pid=\$(cat '${REMOTE_PID_FILE}' 2>/dev/null || true)
        cur_name=\$(cat '${REMOTE_CUR_FILE}' 2>/dev/null || true)
        if [[ -n \"\$rec_pid\" ]] && kill -0 \"\$rec_pid\" 2>/dev/null; then
          echo \"[bag] ACTIVE: PID=\$rec_pid  bag=${REMOTE_BAG_ROOT}/\$cur_name\"
          du -sh \"${REMOTE_BAG_ROOT}/\$cur_name\" 2>/dev/null || true
          exit 0
        fi
      fi
      echo '[bag] IDLE (not recording).'
    "
    ;;

  list)
    robot_ssh "ls -1dt '${REMOTE_BAG_ROOT}'/*/ 2>/dev/null | head -n 15 || echo '(no bags yet)'"
    ;;

  pull)
    target="${1:-latest}"
    if [[ "$target" == "latest" ]]; then
      target="$(robot_ssh "ls -1dt '${REMOTE_BAG_ROOT}'/*/ 2>/dev/null | head -n1 | xargs -r basename")"
      if [[ -z "$target" ]]; then
        echo "[bag] ERROR: No bags found in ${REMOTE_BAG_ROOT} on host 2." >&2
        exit 1
      fi
    fi
    mkdir -p "$LOCAL_BAG_ROOT"
    echo "[bag] Pulling ${target} -> ${LOCAL_BAG_ROOT}/${target}/"
    robot_rsync "${ROBOT_USER}@${ROBOT_HOST}:${REMOTE_BAG_ROOT}/${target}/" "${LOCAL_BAG_ROOT}/${target}/"
    echo "[bag] Pulled to: ${LOCAL_BAG_ROOT}/${target}"
    echo "[bag] Offline replay on host 1:"
    echo "      bash tools/dev/robot/replay_reality_bag.sh \"${LOCAL_BAG_ROOT}/${target}\""
    ;;

  *)
    echo "Usage: $0 [--host IP] {start [label]|stop|status|list|pull [bag_name|latest]}" >&2
    exit 2
    ;;
esac
