#!/usr/bin/env bash
set -Eeuo pipefail

# 白盒实车 RMUL2027 绕桩竞速启动器（封装 tools/dev/robot/launch_slalom_reality.sh）。
# 启动前打印完整参数清单、Git 版本、资产存在性及实际执行命令，杜绝黑箱。

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
INNER_LAUNCHER="$REPO_ROOT/tools/dev/robot/launch_slalom_reality.sh"
LOG_DIR="${MATCH_LOG_DIR:-$REPO_ROOT/log/match_logs}"

WORLD="slalom"
MAP_OVERRIDE=""
PCD_OVERRIDE=""
GIMBAL_PORT=""
USE_GIMBAL="True"
USE_RVIZ="True"
REPLAY_MODE="False"
SAVE_LOG=1
DRY_RUN=0

usage() {
  cat <<'EOF'
用法: 1_start_slalom_reality.sh [选项]

实车 RMUL2027 绕桩竞速启动器（new_sentry_robot，Scheme A 隔离配置）。
启动前会打印完整「白盒启动清单」（分支/commit、所有 YAML 路径、实时读取的关键参数、资产自检与底层命令）。

选项:
  --world NAME    目标地图名（默认 slalom，对应 map/pcd/reality/<NAME>.*）
  --map PATH      显式指定 2D 地图 YAML（如 *_painted.yaml）
  --pcd PATH      显式指定 3D 先验 PCD
  --port DEV      指定串口设备（默认自动优先 /dev/gimbal，否则 /dev/ttyACM0）
  --no-gimbal     不启动 gimbal_bridge（不连 C 板）
  --no-rviz       不启动 RViz2
  --replay        离线回放模式（自动启用 use_sim_time，关闭雷达驱动与串口）
  --no-log        不额外保存终端 tee 日志到 log/match_logs/
  --dry-run       仅打印白盒启动清单与底层命令，不实际启动
  -h, --help      显示帮助
EOF
}

while (($# > 0)); do
  case "$1" in
    --world)     WORLD="${2:?--world 需要地图名}"; shift 2 ;;
    --map)       MAP_OVERRIDE="${2:?--map 需要 YAML 路径}"; shift 2 ;;
    --pcd)       PCD_OVERRIDE="${2:?--pcd 需要 PCD 路径}"; shift 2 ;;
    --port)      GIMBAL_PORT="${2:?--port 需要串口路径}"; shift 2 ;;
    --no-gimbal) USE_GIMBAL="False"; shift ;;
    --no-rviz)   USE_RVIZ="False"; shift ;;
    --replay)    REPLAY_MODE="True"; shift ;;
    --no-log)    SAVE_LOG=0; shift ;;
    --dry-run)   DRY_RUN=1; shift ;;
    -h|--help)   usage; exit 0 ;;
    *)           echo "未知参数: $1（使用 --help 查看用法）" >&2; exit 2 ;;
  esac
done

if [[ -z "$GIMBAL_PORT" ]]; then
  if [[ -e /dev/gimbal ]]; then
    GIMBAL_PORT="/dev/gimbal"
  else
    GIMBAL_PORT="/dev/ttyACM0"
  fi
fi

SRC_PARAMS_FILE="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params_new_sentry_slalom.yaml"
INST_PARAMS_FILE="$REPO_ROOT/install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/reality/nav2_params_new_sentry_slalom.yaml"
SRC_GIMBAL_FILE="$REPO_ROOT/src/pb2025_sentry_nav/gimbal_bridge/config/gimbal_bridge_slalom.yaml"
INST_GIMBAL_FILE="$REPO_ROOT/install/gimbal_bridge/share/gimbal_bridge/config/gimbal_bridge_slalom.yaml"

MAP_DIR="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality"
PCD_DIR="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality"
MAP_FILE="${MAP_OVERRIDE:-$MAP_DIR/${WORLD}.yaml}"
PCD_FILE="${PCD_OVERRIDE:-$PCD_DIR/${WORLD}.pcd}"

PGM_FILE="$(python3 - "$MAP_FILE" <<'PY'
import os, sys, yaml
map_yaml = sys.argv[1]
if os.path.isfile(map_yaml):
    try:
        data = yaml.safe_load(open(map_yaml, encoding="utf-8")) or {}
        img = data.get("image")
        if isinstance(img, str) and img.strip():
            print(img if os.path.isabs(img) else os.path.normpath(os.path.join(os.path.dirname(map_yaml), img)))
            sys.exit(0)
    except Exception:
        pass
stem = os.path.splitext(map_yaml)[0]
print(stem + ".pgm")
PY
)"

BRANCH="$(git -C "$REPO_ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
COMMIT="$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"

EFFECTIVE_GIMBAL="$USE_GIMBAL"
if [[ "$REPLAY_MODE" == "True" ]]; then
  EFFECTIVE_GIMBAL="False"
fi

echo "================================================================"
echo "[白盒启动清单] 实车 RMUL2027 绕桩竞速 (world=${WORLD})"
echo "  Git 版本: ${BRANCH} @ ${COMMIT}"
echo "  运行模式: replay=${REPLAY_MODE}  gimbal=${EFFECTIVE_GIMBAL}(${GIMBAL_PORT})  rviz=${USE_RVIZ}"
echo "----------------------------------------------------------------"
echo "  配置文件与资产自检:"

missing=0
check_req() {
  local label="$1" path="$2"
  if [[ -s "$path" ]]; then
    echo "    [OK]   ${label}: ${path}"
  else
    echo "    [MISS] ${label}: ${path}"
    missing=1
  fi
}

check_req "Nav2 参数 (install)" "$INST_PARAMS_FILE"
check_req "Gimbal 参数 (install)" "$INST_GIMBAL_FILE"
check_req "2D 地图 YAML" "$MAP_FILE"
check_req "2D 地图 PGM" "$PGM_FILE"
check_req "3D 先验 PCD" "$PCD_FILE"

if [[ "$EFFECTIVE_GIMBAL" == "True" ]]; then
  if [[ -e "$GIMBAL_PORT" ]]; then
    echo "    [OK]   串口设备: ${GIMBAL_PORT}"
  else
    echo "    [WARN] 串口设备未检测到: ${GIMBAL_PORT}（gimbal_bridge 启动后会等待重连）"
  fi
fi

PARAMS_READ="$INST_PARAMS_FILE"
[[ -s "$PARAMS_READ" ]] || PARAMS_READ="$SRC_PARAMS_FILE"
GIMBAL_READ="$INST_GIMBAL_FILE"
[[ -s "$GIMBAL_READ" ]] || GIMBAL_READ="$SRC_GIMBAL_FILE"

echo "----------------------------------------------------------------"
echo "  实时读取关键参数:"
python3 - "$PARAMS_READ" "$GIMBAL_READ" <<'PY'
import os, sys, yaml

def load(p):
    if not os.path.isfile(p):
        return {}
    try:
        return yaml.safe_load(open(p, encoding="utf-8")) or {}
    except Exception as exc:
        print(f"    [WARN] 读取 {p} 失败: {exc}")
        return {}

nav = load(sys.argv[1])
gb = load(sys.argv[2])

cs = nav.get("controller_server", {}).get("ros__parameters", {})
fp = cs.get("FollowPath", {})
gc = cs.get("general_goal_checker", {})
vs = nav.get("velocity_smoother", {}).get("ros__parameters", {})
pl = nav.get("point_lio", {}).get("ros__parameters", {}).get("odometry", {})
fv = nav.get("fake_vel_transform", {}).get("ros__parameters", {})
gp = gb.get("gimbal_bridge", {}).get("ros__parameters", {})

print(f"    Nav2 速度与刹车 : v_linear_max={fp.get('v_linear_max')}  lat_accel={fp.get('profile_max_lat_accel')}  decel={fp.get('profile_max_decel')}")
print(f"    终点稳停控制    : approach_dist={fp.get('approach_velocity_scaling_dist')}m  min_approach_v={fp.get('min_approach_linear_velocity')}  xy_tol={gc.get('xy_goal_tolerance')}m")
print(f"    刷新率与补偿    : controller={cs.get('controller_frequency')}Hz  smoother={vs.get('smoothing_frequency')}Hz  fast_odom={pl.get('fast_odom_rate_hz')}Hz  spin_lead={fv.get('spin_latency_lead_sec')}s")
print(f"    Gimbal 通讯     : tx_on_cmd_vel={gp.get('tx_on_cmd_vel')}  min_tx_ms={gp.get('min_tx_interval_ms')}  keepalive={gp.get('tx_rate_hz')}Hz  ros_pub={gp.get('ros_pub_rate_hz')}Hz")
PY

cmd=(bash "$INNER_LAUNCHER" --world "$WORLD" --map "$MAP_FILE" --pcd "$PCD_FILE" --port "$GIMBAL_PORT")
[[ "$USE_GIMBAL" == "False" ]] && cmd+=(--no-gimbal)
[[ "$USE_RVIZ" == "False" ]] && cmd+=(--no-rviz)
[[ "$REPLAY_MODE" == "True" ]] && cmd+=(--replay)

echo "----------------------------------------------------------------"
printf '  底层执行命令:'
printf ' %q' "${cmd[@]}"
printf '\n'
echo "================================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] 自检结束，未实际启动。"
  exit 0
fi

if [[ "$missing" -ne 0 ]]; then
  echo "错误：以上 [MISS] 文件缺失，请先补齐地图/PCD 或编译（colcon build --packages-select gimbal_bridge pb2025_nav_bringup --symlink-install）。" >&2
  exit 1
fi

if [[ "$SAVE_LOG" -eq 1 ]]; then
  mkdir -p "$LOG_DIR"
  LOG_FILE="$LOG_DIR/slalom_reality_$(date +%Y%m%d_%H%M%S).log"
  echo "[绕桩实车] 终端日志同步写入: $LOG_FILE"
  exec > >(tee -a "$LOG_FILE") 2>&1
fi

exec "${cmd[@]}"
