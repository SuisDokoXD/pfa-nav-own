# `tools/` — 底层脚本与开发运维目录

> **比赛现场不需要点进 `tools/`！**
> 比赛按阶段操作请直接进仓库根目录的 [**`match_ops/`**](../match_ops/README.md)（里面只有 `01 → 02 → 03 → 04` 四个阶段文件夹）。

---

## 本目录只保留 3 个清晰的顶层子目录

| 目录 | 定位 | 里面是什么 |
|---|---|---|
| [`map/`](map/README.md) | 地图底层工具（被 `match_ops/02`、`03` 调用） | `prepare_reality_map.sh`（归位）、`paint_tunnel_mask.py`（修底图 + 涂洞 GUI）、`annotate_map.sh`（离线标点预览）、`convert_session_points.py` |
| `match_start/` | 实车/仿真底层启动脚本（被 `match_ops/01`、`04` 调用） | `reality/nav_new_sentry.sh`（新哨兵实车入口）、`reality/nav.sh`（旧车/底层入口）、`simulation/`（仿真启动与建图） |
| `dev/` | 平时开发、仿真回归与运维（比赛现场不用碰） | `audit/`（静态审计）、`autostart/`（systemd/桌面开机自启模板）、`maintenance/`（清残留进程/缓存）、`recording/`（掉电安全录包底层）、`regression/`（仿真 8 段回归）、`setup/`（装机依赖与 systemd）、`sim/`（CAD 转 STL / 模型工具） |

---

## 常用开发/运维命令速查

```bash
# 工作区只读静态审计
python3 tools/dev/audit/workspace_audit.py --root .

# 安全清理未跟踪大文件与日志（先演练，确认后加 --apply）
bash tools/dev/maintenance/clean_workspace.sh
bash tools/dev/maintenance/clean_workspace.sh --apply

# 清理残留 ROS 2 / Gazebo 进程与 /dev/shm
bash tools/dev/maintenance/kill_ros2_leftovers.sh --include-sim --force

# 仿真先验 8 段 / 无图 SLAM 自动回归（详见 tools/dev/regression/README.md）
bash tools/dev/regression/run_slam_regression.sh
```
