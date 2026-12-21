# 比赛现场按阶段操作总表（`new_sentry_robot`）

> **不想翻目录？直接用仓库根目录的一键白盒总入口：[`./start_nav.sh`](../start_nav.sh)**（支持交互菜单、`status` 查看所有模式与 YAML 对照、`stop` 一键清理）。
> 比赛按阶段操作请按本目录下 `01 → 02 → 03 → 04`（常规比赛）或 `05`（RMUL2027 绕桩）顺序照敲。
> 所有脚本均支持 `--dry-run`（只打印清单/命令和自检，不启动）与 `--help`。

---

## 目录结构

```text
match_ops/
├── 01_match1_slam_nav/
│   ├── 1_start_slam_and_map.sh          # 第 1 场：无图边打边建图（自动定时存 2D 图 + 3D PCD + 终端日志）
│   └── 2_record_backup_bag.sh           # 第 1 场兜底：掉电安全 5s 分片 mcap 录包
├── 02_between_match_edit_map/
│   ├── 1_install_map.sh                 # 赛间 2.1：自动选最新 auto_map_* 和 scans*.pcd 归位为 reality/game.*
│   └── 2_paint_map_and_tunnels.sh       # 赛间 2.2：一站式 P 图（擦敌车黑点/补虚拟墙）+ 涂 4 个隧道口
├── 03_between_match_annotate/
│   ├── 1_launch_map_preview.sh          # 赛间 3.1：离线加载最终地图 + RViz + 叠加显示隧道掩码（不接车）
│   └── 2_open_goal_gui.sh               # 赛间 3.2：打开 map 帧标点 GUI（保存战术点位与路线）
├── 04_match2_prior_nav/
│   └── start_prior_nav.sh               # 第 2 场起：有图全功能比赛导航（自动资产自检 + 终端日志）
└── 05_rmul2027_slalom/
    ├── 1_start_slalom_reality.sh        # 绕桩实车（白盒清单 + gimbal_bridge_slalom.yaml）
    ├── 2_start_slalom_sim.sh            # 绕桩纯交互仿真（Gazebo + RViz2，支持 --bench 自动计圈速）
    └── README.md                        # 绕桩快速用法说明
```

---

## 按阶段照敲（4 步完成全赛程切换）

### 阶段 1：第 1 场（无图边打边建图，默认不过洞求稳）
发车前务必在启动区**紧贴固定直角边摆正车体**（误差 `< 5 cm / 2°`），保证建出的图横平竖直、后续 `init_pose=[0,0,0]` 秒锁。
本阶段默认 `USE_TUNNEL_ALIGN=False`（低矮洞口自动标为障碍绕行、0 误进过洞风险、建图更直；若确需第 1 场开实时过洞，可手动加 `USE_TUNNEL_ALIGN=True`）。

```bash
# 终端 1：启动无图边打边建图（默认不过洞，自动每 30~60 s 存图，覆盖完整 7 分钟，日志落盘 log/match_logs/）
./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh

# 终端 2（强烈建议开）：掉电安全 mcap 兜底录包（断电不丢数据，赛后可离线重炼地图）
./match_ops/01_match1_slam_nav/2_record_backup_bag.sh
```

---

### 阶段 2：赛间 P 图 + 涂洞（1~2 分钟，免 GIMP）

```bash
# 2.1 自动把最新的 auto_map_*.{yaml,pgm} 和 scans*.pcd 归位到 map/pcd/reality/game.*
./match_ops/02_between_match_edit_map/1_install_map.sh

# 2.2 一站式擦掉敌车残影（涂白 254）、补画虚拟墙（涂黑 0）、涂抹 4 个隧道口（保存 game_tunnel_mask）
#     注意：绝对不要旋转 .pgm 地图，否则会和 3D .pcd 坐标系错位！
./match_ops/02_between_match_edit_map/2_paint_map_and_tunnels.sh
```

---

### 阶段 3：赛间离线标点（1~2 分钟，无需接车）
> 必须在阶段 2 底图**定稿后再标点**（修改底图会改变 `map_id`）。

```bash
# 终端 1：加载最终地图 + RViz（自动叠加显示隧道掩码）
./match_ops/03_between_match_annotate/1_launch_map_preview.sh

# 终端 2：打开 map 帧标点 GUI（在 RViz 中确认 Fixed Frame=map，用 Publish Point 点选保存）
./match_ops/03_between_match_annotate/2_open_goal_gui.sh
```

---

### 阶段 4：第 2 场起（有图全功能导航）

```bash
# 启动前自动检查 game.yaml / game.pgm / game.pcd / game_tunnel_mask.yaml，日志自动落盘 log/match_logs/
./match_ops/04_match2_prior_nav/start_prior_nav.sh
```

---

### 阶段 5：RMUL2027 绕桩竞速（`rmul2027` 隔离分支）

```bash
# 查看所有模式与 YAML 对照表、当前进程、串口和地图
./start_nav.sh status

# 纯交互绕桩仿真（无后台脚本干扰，RViz2 里随意点 Nav2 Goal）
./start_nav.sh slalom-sim

# 实车绕桩竞速（先 --dry-run 核对白盒参数清单）
./start_nav.sh slalom --dry-run
./start_nav.sh slalom --world slalom --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/slalom_painted.yaml
```

---

## 上实车首次试跑核对项
- 实车核心参数与 launch 透传（`tunnel_mask_yaml`、动态车过滤、NHC-Z、双雷达光学罩盲区、保守先降底、iSAM2 重定位滑窗）已完成同步；
- 上车首测仅需结合实车硬件核对 3 项物理量：
  1. 双雷达外参重合度（`mid360_new_sentry_dual.json`）与 `point_lio.preprocess.self_filter_cyl_center_xy`；
  2. 抬升 TOP / BOTTOM 时主雷达光心离地高度（`lidar_z_offset_high/low`）；
  3. 首次假洞试跑可先将 `velocity_smoother.max_velocity` 临时限至 `[1.0, 1.0, 1.5]` 测稳后再放开。
