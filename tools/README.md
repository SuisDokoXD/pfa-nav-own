# tools/ — 工作区运维、地图、启动与仿真回归工具索引

本目录集中存放除核心 ROS 2 C++ 功能包之外的辅助脚本。实车相关脚本已显式标注 **`[实车]`**，修改前请确认上车影响。

## 目录总览

| 目录 | 作用 |
|---|---|
| `match_start/reality/` | **`[实车]`** 一键定位导航启动入口 |
| `match_start/simulation/` | Gazebo 仿真一键建图装图、先验导航与测试场景启动 |
| `map/` | 离线修底图、涂抹隧道掩码、标点、会话点转换与实车地图归位 |
| `regression/` | `rmuc_2027` + `new_sentry_robot` 仿真闭环回归与 3 项体素健康审计 |
| `maintenance/` | 清理残留 ROS 2/Gazebo 进程与安全清理 gitignored 运行垃圾 |
| `audit/` | 离线只读工作区静态审计（XML / Python / Shell / 资产检查） |
| `recording/` | 掉电友好型 ROS 2 `mcap` 录包脚本 |
| `setup/` | Ubuntu 22.04 依赖安装与 systemd 开机服务安装 |
| `sim/` | 官方场地 STEP CAD 转 Gazebo STL 网格脚本 |

---

## 逐项清单

### 1. 启动入口 (`match_start/`)
- **`[实车]`** `match_start/reality/nav.sh` — 实车先验/SLAM 导航主入口（默认 `ROBOT_MODEL=pfa_sentry_robot`，供开机自启动服务调用）。
- **`[实车]`** `match_start/reality/nav_new_sentry.sh` — 新型四轮抬升双 Mid-360 哨兵（`new_sentry_robot`）实车一键启动入口（自动开启 `voxel_clearance` / `tunnel_align` / `gimbal_bridge`）。
- `match_start/simulation/sim_prior_nav_game.sh` — 仿真一键启动 Gazebo + 导航（默认 `rmuc_2027` + `world:=game` + `ROBOT_MODEL=new_sentry_robot`；旧车传 `ROBOT_MODEL=simulation_robot`）。
- `match_start/simulation/sim_slam_install_map.sh` — 仿真一键建图并在 `Ctrl+C` 后自动保存安装 `game.{yaml,pgm,pcd}` 与备份旧 `*_tunnel_mask`（默认 `ROBOT_MODEL=new_sentry_robot`）。
- `match_start/simulation/sim_test_world.sh` — 统一测试场景启动器（替代旧的 5 个单场景脚本），运行 `--list` 查看可用场景：`dumbbell`、`rmuc_tunnel_crop`、`switchback_ramps`、`narrow_maze`、`corner_corridor`。

### 2. 地图与标点工具链 (`map/`)（详见 `map/README.md`）
- 推荐流程：`建图保存` → `paint_tunnel_mask.py`（修底图 / 涂隧道掩码）→ `annotate_map.sh`（离线标点预览掩码）→ `slam:=False` 先验导航。
- `map/paint_tunnel_mask.py` — 交互式修底图（擦障碍/补墙）+ 隧道掩码涂抹 GUI。
- `map/annotate_map.sh` — 仅启动 `map_server` + 静态 TF（并自动叠加同目录 `*_tunnel_mask.yaml`）用于离线标点。
- `map/convert_session_points.py` — 将在线建图会话中的 `odom` 临时点转换为绑定最终地图的 `map` 点。
- **`[实车]`** `map/prepare_reality_map.sh` — 将建图产出的 `.yaml`/`.pgm`/`.pcd` 校验归位至 `pb2025_nav_bringup/{map,pcd}/reality/`；替换底图时自动备份旧 `<world>_tunnel_mask.{yaml,pgm}`（传 `--keep-tunnel-mask` 可保留）。

### 3. 仿真自动回归 (`regression/`)（详见 `regression/README.md`）
- `regression/run_prior_ab_test.sh` — 先验地图 8 段全 4 洞回归（调用 `ab_prior_tunnel_test.py`）。
- `regression/run_slam_regression.sh` — 无图 SLAM 实时过洞与建图回归（`--route left_tunnel|outpost`）。
- `regression/voxel_health_audit.py` — 3 项体素感知健康审计与 2D 地图孤立噪点统计（支持离线单独运行）。

### 4. 运维与审计 (`maintenance/` & `audit/`)
- `maintenance/clean_workspace.sh` — 安全清理未跟踪/gitignored 大文件（默认 `--dry-run`，传 `--apply` 执行）。
- `maintenance/kill_ros2_leftovers.sh` — 清理当前用户残留的 ROS 2 / Gazebo 进程（支持 `--dry-run`、`--include-sim --force`）。
- `audit/workspace_audit.py` — 离线只读工作区审计（配套单测 `audit/test_workspace_audit.py`，详见 `audit/README.md`）。

### 5. 录包、装机与 CAD (`recording/` & `setup/` & `sim/`)
- `recording/ros2_record_safe.sh` — 分片、高频落盘 `mcap` 安全录包（默认存至 `$HOME/sight/rosbag/general`）。
- `setup/install_pfa_nav_deps.sh` — Ubuntu 22.04 (ROS 2 Humble) 系统依赖一键安装。
- `setup/install_boot_services.sh` — 安装录包与导航 systemd 开机服务（指向当前工作区）。
- `sim/cad_to_field_mesh.py` — 将官方 STEP 场地 CAD 转换为 Gazebo 可用的 STL 网格。
