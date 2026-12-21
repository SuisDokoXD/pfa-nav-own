#!/usr/bin/env bash
set -Eeuo pipefail

# 统一白盒导航入口：把所有常用启动模式收口到这一个命令，避免在多层目录里翻脚本。
# 支持直接传子命令，或在交互式终端里不带参数打开数字菜单。

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

SLAM_SCRIPT="$REPO_ROOT/match_ops/01_match1_slam_nav/1_start_slam_and_map.sh"
PRIOR_SCRIPT="$REPO_ROOT/match_ops/04_match2_prior_nav/start_prior_nav.sh"
SLALOM_REAL_SCRIPT="$REPO_ROOT/match_ops/05_rmul2027_slalom/1_start_slalom_reality.sh"
SLALOM_SIM_SCRIPT="$REPO_ROOT/match_ops/05_rmul2027_slalom/2_start_slalom_sim.sh"
KILL_SCRIPT="$REPO_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh"

usage() {
  cat <<'EOF'
用法: ./start_nav.sh [子命令] [附加参数...]

统一白盒导航总入口（直接运行不带参数会弹出数字菜单）:

  slam          实车无图边打边建图        -> config/reality/nav2_params_new_sentry.yaml (SLAM_MODE=True)
  prior         实车有图全功能比赛导航    -> config/reality/nav2_params_new_sentry.yaml (含过洞)
  slalom        实车 RMUL2027 绕桩竞速    -> nav2_params_new_sentry_slalom.yaml + gimbal_bridge_slalom.yaml
  slalom-sim    纯交互绕桩仿真(Gazebo+RViz) -> simulation/nav2_params_new_sentry_slalom.yaml（无自动脚本干扰）
  slalom-bench  无界面自动绕桩计圈速      -> run_slalom_sim_bench.sh
  status        白盒自检：分支/进程/串口/地图/5种模式对应YAML总表
  stop          一键清理所有 ROS 2 / Gazebo / RViz2 残留与 /dev/shm

示例:
  ./start_nav.sh status
  ./start_nav.sh slalom --dry-run
  ./start_nav.sh slalom-sim
  ./start_nav.sh slalom-bench --tag check1
  ./start_nav.sh prior --world game
  ./start_nav.sh stop
EOF
}

show_status() {
  local branch commit
  branch="$(git -C "$REPO_ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
  commit="$(git -C "$REPO_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"

  echo "================================================================"
  echo "[导航白盒总览] 仓库: $REPO_ROOT"
  echo "  Git 分支 / 提交 : ${branch} @ ${commit}"
  echo "----------------------------------------------------------------"
  echo "  1) 当前运行中的 ROS 2 / Gazebo / RViz2 / 串口进程:"
  local procs
  procs="$(pgrep -af "ign gazebo|rviz2|component_container|pointlio_mapping|voxel_clearance|gimbal_bridge_node|ros2 launch" 2>/dev/null | grep -v "pgrep -af" | grep -v "start_nav.sh" || true)"
  if [[ -n "$procs" ]]; then
    echo "$procs" | sed 's/^/     /'
  else
    echo "     无运行中进程"
  fi
  echo "----------------------------------------------------------------"
  echo "  2) 串口设备 (/dev/gimbal, /dev/ttyACM*, /dev/ttyUSB*):"
  local devs=()
  shopt -s nullglob
  for d in /dev/gimbal /dev/ttyACM* /dev/ttyUSB*; do
    [[ -e "$d" ]] && devs+=("$d")
  done
  shopt -u nullglob
  if ((${#devs[@]} > 0)); then
    ls -la "${devs[@]}" | sed 's/^/     /'
  else
    echo "     未检测到串口设备"
  fi
  echo "----------------------------------------------------------------"
  echo "  3) 可用地图资产:"
  local rmap_dir="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality"
  local rpcd_dir="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/reality"
  local smap_dir="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation"
  local spcd_dir="$REPO_ROOT/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation"
  echo "     实车 2D YAML:"
  ls "$rmap_dir"/*.yaml 2>/dev/null | sed "s|$REPO_ROOT/|       |" || echo "       （暂无）"
  echo "     实车 3D PCD :"
  ls "$rpcd_dir"/*.pcd 2>/dev/null | sed "s|$REPO_ROOT/|       |" || echo "       （暂无）"
  echo "     仿真绕桩资产:"
  ls "$smap_dir"/rmul2027_slalom* "$spcd_dir"/rmul2027_slalom* 2>/dev/null | sed "s|$REPO_ROOT/|       |" || echo "       （暂无，启动 slalom-sim 时自动生成）"
  echo "----------------------------------------------------------------"
  echo "  4) 5 种模式 -> 实际加载的配置文件对照表（零黑箱）:"
  echo "     slam         -> config/reality/nav2_params_new_sentry.yaml + gimbal_bridge.yaml (SLAM_MODE=True)"
  echo "     prior        -> config/reality/nav2_params_new_sentry.yaml + gimbal_bridge.yaml (含 tunnel_align)"
  echo "     slalom       -> config/reality/nav2_params_new_sentry_slalom.yaml + gimbal_bridge_slalom.yaml"
  echo "     slalom-sim   -> config/simulation/nav2_params_new_sentry_slalom.yaml (纯交互, 无自动脚本)"
  echo "     slalom-bench -> config/simulation/nav2_params_new_sentry_slalom.yaml (无界面自动计圈速)"
  echo "================================================================"
}

stop_all() {
  echo "[start_nav] 正在停止所有 ROS 2 / Gazebo / RViz2 残留进程并清理 /dev/shm..."
  bash "$KILL_SCRIPT" --include-sim --force >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  local left
  left="$(pgrep -af "ign gazebo|rviz2|component_container|pointlio_mapping|voxel_clearance|gimbal_bridge_node|ros2 launch" 2>/dev/null | grep -v "pgrep -af" | grep -v "start_nav.sh" || true)"
  if [[ -n "$left" ]]; then
    echo "[start_nav] 仍有残留进程:"
    echo "$left"
    exit 1
  fi
  echo "[start_nav] 已全部清理干净（无残留进程，SHM 已清空）。"
}

run_subcommand() {
  local sub="$1"
  shift
  case "$sub" in
    slam)         exec bash "$SLAM_SCRIPT" "$@" ;;
    prior)        exec bash "$PRIOR_SCRIPT" "$@" ;;
    slalom)       exec bash "$SLALOM_REAL_SCRIPT" "$@" ;;
    slalom-sim)   exec bash "$SLALOM_SIM_SCRIPT" "$@" ;;
    slalom-bench) exec bash "$SLALOM_SIM_SCRIPT" --bench "$@" ;;
    status)       show_status ;;
    stop)         stop_all ;;
    -h|--help|help) usage ;;
    *)
      echo "未知子命令: $sub" >&2
      usage >&2
      exit 2
      ;;
  esac
}

if (($# > 0)); then
  run_subcommand "$@"
  exit 0
fi

if [[ ! -t 0 ]]; then
  usage
  exit 0
fi

echo "========================================="
echo "  PFA 哨兵导航白盒启动菜单"
echo "========================================="
echo "  1) slam          实车无图边打边建图"
echo "  2) prior         实车有图全功能导航（含过洞）"
echo "  3) slalom        实车 RMUL2027 绕桩竞速"
echo "  4) slalom-sim    纯交互绕桩仿真（Gazebo + RViz2）"
echo "  5) slalom-bench  无界面自动绕桩计圈速"
echo "  6) status        查看分支 / 进程 / 串口 / 地图 / 配置映射"
echo "  7) stop          一键停掉所有进程并清理 SHM"
echo "  q) 退出"
echo "========================================="
read -rp "请选择 [1-7/q]: " choice
case "$choice" in
  1) run_subcommand slam ;;
  2) run_subcommand prior ;;
  3) run_subcommand slalom ;;
  4) run_subcommand slalom-sim ;;
  5) run_subcommand slalom-bench ;;
  6) run_subcommand status ;;
  7) run_subcommand stop ;;
  q|Q) exit 0 ;;
  *) echo "无效选择: $choice" >&2; exit 2 ;;
esac
