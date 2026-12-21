# RMUL2027 6m × 1m 绕桩白盒启动说明

推荐直接使用仓库根目录的 **`./start_nav.sh`**（支持菜单、`status`、`stop`）。本目录是绕桩模式对应的两个白盒启动脚本：

| 脚本 | 作用 | 默认核心参数（自动从 YAML 实时读取） |
| --- | --- | --- |
| `1_start_slalom_reality.sh` | 实车绕桩（自动挂载 `gimbal_bridge_slalom.yaml` + `config/reality/nav2_params_new_sentry_slalom.yaml`） | `v_linear_max=4.0`、`lat_accel=3.0`、`decel=2.8`、`approach_dist=2.0`、`xy_tol=0.18`、`smoother=200Hz`、`fast_odom=100Hz`、`tx_on_cmd_vel=true` |
| `2_start_slalom_sim.sh` | 纯交互 Gazebo + Nav2 + RViz2（**无后台自动脚本抢点**）；加 `--bench` 可无界面自动计圈速 | 与实车一致（`config/simulation/nav2_params_new_sentry_slalom.yaml`） |

## 常用命令
```bash
# 先看当前模式映射、参数文件和进程状态（完全白盒，不启动任何东西）
./start_nav.sh status

# 预检将要加载的文件与关键参数（不实际启动）
./start_nav.sh slalom --dry-run
./start_nav.sh slalom-sim --dry-run

# 启动纯交互绕桩仿真（RViz2 里随意点 Nav2 Goal，Ctrl+C 干净退出）
./start_nav.sh slalom-sim

# 启动无界面自动计圈速基准
./start_nav.sh slalom-bench --tag my_check

# 实车启动（2 机器上，先确保已拉取 rmul2027 并编译 gimbal_bridge 与 pb2025_nav_bringup）
./start_nav.sh slalom --world slalom --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/slalom_painted.yaml

# 一键彻底停掉所有 ROS 2 / Gazebo / RViz2 进程并清 SHM
./start_nav.sh stop
```

> **实车安全提示**：车上有两个轮子状态偏弱，首次实车测试建议先把 `config/reality/nav2_params_new_sentry_slalom.yaml` 里的 `v_linear_max` 和 `velocity_smoother.max_velocity` 临时调到 `2.8`，确认稳停无甩尾再逐步拉到 `3.4 -> 4.0`。
