# PFA Sentry Navigation Workspace（RMUC 2027）

基于 ROS 2 Humble + Nav2 的哨兵机器人导航工作区，主力适配 **双 Livox Mid-360 + 四连杆抬升全向哨兵（`new_sentry_robot`）**，同时保留旧款单雷达哨兵（`pfa_sentry_robot`）兼容入口。

- **定位与建图**：双 Mid-360 硬件融合 → `Point-LIO`（含 NHC-Z 垂向约束与 3D 动态车过滤）；第 1 场无图模式由 `slam_toolbox` 实时投影 2D `/map` 并定时落盘（可选 `loop_closure_3d` iSAM2 3D 闭环），第 2 场起有图模式由 `small_gicp_relocalization`（含 iSAM2 滑窗与动态残差剔除）定位。
- **感知与过洞**：`voxel_clearance` 3D 柱体体素坡度/双高度净空感知 → 开阔区由 Nav2（`SmacPlanner2D` + `OmniPidPursuitController`）运行，进入窄洞/低梁时由 `tunnel_align` 自动接管居中对齐、四连杆升降与防托底脱困。

---

## 目录结构速览

| 目录 / 文件 | 用途 |
|---|---|
| [`match_ops/`](match_ops/README.md) | **赛场唯一操作入口**，按 `01 → 02 → 03 → 04` 四个比赛阶段编号 |
| `src/` | ROS 2 源码包（核心导航包在 `src/pb2025_sentry_nav/`，机器人模型在 `src/pb2025_robot_description/`，仿真环境在 `src/rmu_gazebo_simulator/`） |
| [`tools/`](tools/README.md) | 底层脚本与开发运维工具：`match_start/`（实车/仿真启动）、`map/`（地图归位/P 图/涂洞/离线标点）、`dev/`（审计、回归、录包、清理、开机自启模板） |
| `auto_nav/` | 现役标点与路线工具（`online_slam_goal_gui.py` 等；上赛季旧脚本已归档至 `auto_nav/legacy/`） |
| `online_slam_goals/` | 按环境分目录保存的目标点与路线 JSON（`reality/`、`simulation/`） |
| `docs/` | 调参/建图/部署文档（原 `guide/` 已并入 `docs/guide/`） |

---

## 编译与环境准备

首次装机依赖见 `tools/dev/setup/install_pfa_nav_deps.sh`。在工作区根目录编译：

```bash
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

每次新开终端运行 ROS 2 命令前，先在工作区根目录加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

> 若遇到海康 MVS 自带旧版 `libusb` 导致 `point_lio` / PCL 启动异常，launch 已自动处理库路径；单独运行节点若仍报 `libusb` 冲突，可在命令前加 `LD_PRELOAD=/lib/x86_64-linux-gnu/libusb-1.0.so.0`。

---

## 实车比赛操作（`new_sentry_robot`，推荐直接用 `match_ops/`）

详细说明与参数选项见 [**`match_ops/README.md`**](match_ops/README.md)（所有脚本均支持 `--dry-run` 与 `--help`）：

```bash
# 阶段 1（第 1 场：无图边打边建图，默认 USE_TUNNEL_ALIGN=False 不过洞求稳、每 30~60 s 自动存图与 PCD）
./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh
# 另开终端（强烈建议）：掉电安全 5 s 分片轻量 mcap 录包兜底
./match_ops/01_match1_slam_nav/2_record_backup_bag.sh

# 阶段 2（赛间 1~2 分钟：自动抓取最新 auto_map_* 和 scans*.pcd 归位为 reality/game.*，免重编）
./match_ops/02_between_match_edit_map/1_install_map.sh
# 一站式 P 2D 底图（擦敌车黑点 / 补虚拟墙）+ 涂 4 个隧道口掩码（game_tunnel_mask）
./match_ops/02_between_match_edit_map/2_paint_map_and_tunnels.sh
# （可选）若想清理 3D 点云中的敌车拖影/场外杂点，可用 CloudCompare 裁剪 pcd/reality/game.pcd（切勿平移或旋转坐标系）

# 阶段 3（赛间离线标点，无需接车；务必在阶段 2 底图定稿后执行）
./match_ops/03_between_match_annotate/1_launch_map_preview.sh
# 另开终端打开 map 帧标点 GUI
./match_ops/03_between_match_annotate/2_open_goal_gui.sh

# 阶段 4（第 2 场起：有图全功能导航，自动检查 game.{yaml,pgm,pcd} 与隧道掩码）
./match_ops/04_match2_prior_nav/start_prior_nav.sh
```

### 实车关键配置与离线重跑建图
- **双 Mid-360 网络与外参配置**：`src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/mid360_new_sentry_dual.json`（`lidar_configs[0]` 为水平主雷达并提供唯一 IMU，`lidar_configs[1]` 为斜置副雷达；老款单雷达配置为 `mid360_user_config.json`）。
- **实车核心参数文件**：
  - `src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params_new_sentry.yaml`
  - `src/pb2025_sentry_nav/voxel_clearance/config/voxel_clearance_params_new_sentry_reality.yaml`
  - `src/pb2025_sentry_nav/tunnel_align/config/tunnel_align_params_new_sentry_reality.yaml`
- **用录好的 mcap 包离线重跑建图**（关闭真实雷达驱动与串口，启用仿真时钟；加 `use_isam2_loop_closure:=True` 可离线验证 3D 闭环）：

```bash
# 终端 1：离线启动 SLAM 建图链
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  robot_model:=new_sentry_robot slam:=True \
  use_voxel_clearance:=True use_tunnel_align:=False \
  use_robot_state_pub:=True use_livox_driver:=False \
  use_gimbal_bridge:=False use_sim_time:=True

# 终端 2：倍速或原速回放录包
ros2 bag play <BAG_DIR> --clock
```

> 单独运行导航工作区时务必保持 `use_robot_state_pub:=True`；只有完整机器人系统已在同一命名空间发布 `base_footprint` / `gimbal_yaw` / 雷达 TF 时才设为 `False`。

---

## 仿真开发、建图与回归

### 1. 手动启动 RMUC 2027 新哨兵仿真

```bash
# 终端 1：启动 Gazebo 仿真世界
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py world:=rmuc_2027 robot_model:=new_sentry_robot

# 终端 2（二选一）：无图 SLAM + 实时过洞
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2027 robot_model:=new_sentry_robot slam:=True \
  use_voxel_clearance:=True use_tunnel_align:=True

# 终端 2（二选一）：先验地图 + 隧道掩码过洞（自动加载同目录 <map>_tunnel_mask.yaml）
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2027 robot_model:=new_sentry_robot slam:=False \
  map:=<MAP_YAML> prior_pcd_file:=<PRIOR_PCD> \
  use_voxel_clearance:=True use_tunnel_align:=True
```

### 2. 一键仿真脚本与修图工具

```bash
# 一键仿真建图并覆盖安装到 map/pcd/simulation/game.*（按场地名存档可设 INSTALL_NAME=rmuc_2027）
./tools/match_start/simulation/sim_slam_install_map.sh

# 一键启动 Gazebo + 仿真先验导航（默认加载 simulation/game.*）
./tools/match_start/simulation/sim_prior_nav_game.sh

# 交互式修 2D 底图 / 涂抹隧道掩码
python3 tools/map/paint_tunnel_mask.py --map <MAP_YAML>

# 启动合成/裁剪专项测试场景（--list 查看全部场景）
bash tools/match_start/simulation/sim_test_world.sh --list
```

### 3. 回归测试与工作区维护

```bash
# 工作区只读静态审计（包依赖、.py/.sh 语法、资产检查）
python3 tools/dev/audit/workspace_audit.py --root .

# 仿真无图 SLAM / 先验 8 段自动回归（详见 tools/dev/regression/README.md）
bash tools/dev/regression/run_slam_regression.sh

# 预览 / 清理未跟踪运行缓存与临时大文件
bash tools/dev/maintenance/clean_workspace.sh
bash tools/dev/maintenance/clean_workspace.sh --apply

# 清理残留 ROS 2 / Gazebo 进程与 /dev/shm
bash tools/dev/maintenance/kill_ros2_leftovers.sh --include-sim --force
```

---

## 常用调试与遗留参考

- **可视化机器人模型**：
  ```bash
  ros2 launch pb2025_robot_description robot_description_launch.py robot_name:=new_sentry_robot
  ```
- **仿真下查看 TF 树**（带命名空间）：
  ```bash
  ros2 run rqt_tf_tree rqt_tf_tree --ros-args -r /tf:=tf -r /tf_static:=tf_static -r __ns:=/red_standard_robot1
  ```
- **仿真下手动发底盘速度测试**：
  ```bash
  ros2 run rmoss_gz_base test_chassis_cmd.py --ros-args -r __ns:=/red_standard_robot1/robot_base -p v:=1.0 -p w:=0.3
  ```
- **手动保存当前 `/map`**：
  ```bash
  ros2 run nav2_map_server map_saver_cli -t /map -f "$PWD/game" --fmt pgm --mode trinary \
    --ros-args -p save_map_timeout:=15.0 -p map_subscribe_transient_local:=true
  ```
- **开机自启服务与桌面快捷方式**：已统一归档至 `tools/dev/autostart/`（含 `navigation/`、`mid360_record/`、`desktop/`）及一键安装脚本 `tools/dev/setup/install_boot_services.sh`。
- **上赛季遗留入口**：旧款单雷达哨兵可用 `tools/match_start/reality/nav.sh`（默认 `ROBOT_MODEL=pfa_sentry_robot`），旧版 `auto_nav` 脚本已归档在 `auto_nav/legacy/`，离线标点细节见 [`tools/map/README.md`](tools/map/README.md)。
