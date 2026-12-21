#!/usr/bin/env bash
set -Eeuo pipefail

# 白盒 RMUL2027 绕桩仿真启动器（纯交互 Gazebo + Nav2 + RViz2，无后台自动发 /initialpose 干扰）。
# 传入 --bench 时转调 run_slalom_sim_bench.sh 做无界面自动计圈速。

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
BRINGUP_DIR="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup"
PARAMS_FILE="$BRINGUP_DIR/config/simulation/nav2_params_new_sentry_slalom.yaml"
MAP_YAML="$BRINGUP_DIR/map/simulation/rmul2027_slalom_painted.yaml"
MAP_PGM="$BRINGUP_DIR/map/simulation/rmul2027_slalom_painted.pgm"
PRIOR_PCD="$BRINGUP_DIR/pcd/simulation/rmul2027_slalom.pcd"
GEN_ASSETS="$REPO_ROOT/tools/dev/robot/gen_slalom_sim_assets.py"
BENCH_SCRIPT="$REPO_ROOT/tools/dev/robot/run_slalom_sim_bench.sh"
LOG_DIR="${MATCH_LOG_DIR:-$REPO_ROOT/log/match_logs}"

HEADLESS="False"
USE_RVIZ="True"
BENCH_MODE=0
BENCH_TAG="slalom_bench_$(date +%Y%m%d_%H%M%S)"
DRY_RUN=0

usage() {
  cat <<'EOF'
用法: 2_start_slalom_sim.sh [选项]

RMUL2027 绕桩仿真启动器（new_sentry_robot，rmul2027_slalom 世界）。
默认启动「纯交互 Gazebo + Nav2 + RViz2」，不会挂后台自动测速脚本，可在 RViz2 里随意点 Nav2 Goal。

选项:
  --headless      Gazebo 无界面运行（仍保留 RViz2，省显卡）
  --no-rviz       不启动 RViz2
  --bench         转为无界面自动计圈速模式（调用 run_slalom_sim_bench.sh）
  --tag NAME      配合 --bench 指定输出标签名
  --dry-run       仅打印白盒启动清单与底层命令，不实际启动
  -h, --help      显示帮助
EOF
}

while (($# > 0)); do
  case "$1" in
    --headless) HEADLESS="True"; shift ;;
    --no-rviz)  USE_RVIZ="False"; shift ;;
    --bench)    BENCH_MODE=1; shift ;;
    --tag)      BENCH_TAG="${2:?--tag 需要名称}"; shift 2 ;;
    --dry-run)  DRY_RUN=1; shift ;;
    -h|--help)  usage; exit 0 ;;
    *)          echo "未知参数: $1（使用 --help 查看用法）" >&2; exit 2 ;;
  esac
done

BRANCH="$(git -C "$REPO_ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
COMMIT="$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"

MODE_DESC="纯交互仿真（Gazebo + Nav2 + RViz2，无自动发点脚本）"
if [[ "$BENCH_MODE" -eq 1 ]]; then
  HEADLESS="True"
  USE_RVIZ="False"
  MODE_DESC="无界面自动计圈速基准（tag=${BENCH_TAG}）"
fi

echo "================================================================"
echo "[白盒启动清单] ${MODE_DESC}"
echo "  Git 版本: ${BRANCH} @ ${COMMIT}"
echo "  仿真世界: rmul2027_slalom  |  机器人模型: new_sentry_robot"
echo "  显示选项: headless=${HEADLESS}  rviz=${USE_RVIZ}"
echo "----------------------------------------------------------------"
echo "  文件与资产自检:"
for item in \
  "Nav2 仿真参数|$PARAMS_FILE" \
  "2D 地图 YAML|$MAP_YAML" \
  "2D 地图 PGM|$MAP_PGM" \
  "3D 先验 PCD|$PRIOR_PCD"; do
  label="${item%%|*}"
  path="${item#*|}"
  if [[ -s "$path" ]]; then
    echo "    [OK]   ${label}: ${path}"
  else
    echo "    [WARN] ${label} 缺失（启动时会自动生成）: ${path}"
  fi
done

echo "----------------------------------------------------------------"
echo "  实时读取关键参数:"
python3 - "$PARAMS_FILE" <<'PY'
import os, sys, yaml
p = sys.argv[1]
if not os.path.isfile(p):
    print(f"    [MISS] 找不到 {p}")
    sys.exit(0)
nav = yaml.safe_load(open(p, encoding="utf-8")) or {}
cs = nav.get("controller_server", {}).get("ros__parameters", {})
fp = cs.get("FollowPath", {})
gc = cs.get("general_goal_checker", {})
vs = nav.get("velocity_smoother", {}).get("ros__parameters", {})
pl = nav.get("point_lio", {}).get("ros__parameters", {}).get("odometry", {})
print(f"    Nav2 速度与刹车 : v_linear_max={fp.get('v_linear_max')}  lat_accel={fp.get('profile_max_lat_accel')}  decel={fp.get('profile_max_decel')}")
print(f"    终点稳停控制    : approach_dist={fp.get('approach_velocity_scaling_dist')}m  min_approach_v={fp.get('min_approach_linear_velocity')}  xy_tol={gc.get('xy_goal_tolerance')}m")
print(f"    刷新率          : controller={cs.get('controller_frequency')}Hz  smoother={vs.get('smoothing_frequency')}Hz  fast_odom={pl.get('fast_odom_rate_hz')}Hz")
print(f"    局部代价图      : static_layer.enabled={nav.get('local_costmap',{}).get('local_costmap',{}).get('ros__parameters',{}).get('static_layer',{}).get('enabled')}")
PY

gz_cmd=(
  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
  world:=rmul2027_slalom robot_model:=new_sentry_robot headless:="$HEADLESS"
)
nav_cmd=(
  ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py
  world:=rmul2027_slalom robot_model:=new_sentry_robot slam:=False
  map:="$MAP_YAML" prior_pcd_file:="$PRIOR_PCD" params_file:="$PARAMS_FILE"
  use_voxel_clearance:=True use_tunnel_align:=False use_rviz:="$USE_RVIZ"
)

echo "----------------------------------------------------------------"
if [[ "$BENCH_MODE" -eq 1 ]]; then
  bench_cmd=(bash "$BENCH_SCRIPT" --tag "$BENCH_TAG" --params "$PARAMS_FILE")
  printf '  底层执行命令:'
  printf ' %q' "${bench_cmd[@]}"
  printf '\n'
else
  printf '  Gazebo 命令:'
  printf ' %q' "${gz_cmd[@]}"
  printf '\n'
  printf '  Nav2   命令:'
  printf ' %q' "${nav_cmd[@]}"
  printf '\n'
fi
echo "================================================================"

if [[ "$DRY_RUN" -eq 1 ]]; then
  echo "[dry-run] 自检结束，未实际启动。"
  exit 0
fi

if [[ "$BENCH_MODE" -eq 1 ]]; then
  exec "${bench_cmd[@]}"
fi

if [[ ! -s "$MAP_YAML" || ! -s "$MAP_PGM" || ! -s "$PRIOR_PCD" ]]; then
  echo "[绕桩仿真] 自动生成缺失的仿真地图/PCD 资产..."
  python3 "$GEN_ASSETS"
fi

# 剥离海康 MVS 自带 Qt/libusb，防止 Gazebo/RViz2 崩溃。
if [[ -n "${LD_LIBRARY_PATH:-}" ]]; then
  LD_LIBRARY_PATH="$(python3 -c 'import os; p=[x for x in os.environ.get("LD_LIBRARY_PATH","").split(":") if x and "/opt/MVS/" not in x]; print(":".join(p))')"
  export LD_LIBRARY_PATH
fi
unset QT_QPA_PLATFORM_PLUGIN_PATH QT_QPA_PLATFORM

export DISPLAY="${DISPLAY:-:0}"
if [[ -z "${WAYLAND_DISPLAY:-}" && -e "/run/user/$(id -u)/wayland-0" ]]; then
  export WAYLAND_DISPLAY="wayland-0"
fi

set +u
source /opt/ros/humble/setup.bash
source "$REPO_ROOT/install/setup.bash"
set -u

mkdir -p "$LOG_DIR"
GZ_LOG="$LOG_DIR/slalom_sim_gz_$(date +%Y%m%d_%H%M%S).log"
NAV_LOG="$LOG_DIR/slalom_sim_nav_$(date +%Y%m%d_%H%M%S).log"

GZ_PID=""
NAV_PID=""
cleanup() {
  trap - INT TERM EXIT
  set +e
  echo ""
  echo "[绕桩仿真] 正在清理 Gazebo / Nav2 进程..."
  for pid in "$NAV_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] && kill -TERM -"$pid" 2>/dev/null || true
  done
  sleep 1.5
  bash "$REPO_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh" --include-sim --force >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  echo "[绕桩仿真] 已全部退出并清理 SHM。"
}
trap cleanup INT TERM EXIT

bash "$REPO_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh" --include-sim --force >/dev/null 2>&1 || true
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

echo "[绕桩仿真] 启动 Gazebo（日志: $GZ_LOG）..."
setsid "${gz_cmd[@]}" > "$GZ_LOG" 2>&1 &
GZ_PID=$!

for i in $(seq 1 30); do
  if grep -q "OK creation of entity" "$GZ_LOG" 2>/dev/null; then
    echo "[绕桩仿真] 机器人已生成（${i}s），等待 3s 稳定..."
    sleep 3
    break
  fi
  sleep 1
done

echo "[绕桩仿真] 启动 Nav2 + RViz2（日志: $NAV_LOG）..."
setsid "${nav_cmd[@]}" > "$NAV_LOG" 2>&1 &
NAV_PID=$!

echo "[绕桩仿真] 已启动！等 RViz2 界面出现后直接点 Nav2 Goal 即可；按 Ctrl+C 全部干净退出。"
set +e
wait "$NAV_PID"
RC=$?
set -e
cleanup
exit "$RC"
