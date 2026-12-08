# tools/regression — 仿真自动回归与体素感知健康审计

面向 `rmuc_2027` + `new_sentry_robot` 的一键 Gazebo 闭环回归套件。所有日志、JSON 报告与保存的 2D 地图默认输出到 `log/regression/`（已被 `.gitignore` 忽略）。

> 启动前注意：两个 `.sh` 回归脚本都会弹出 Ignition Gazebo 桌面 GUI 窗口，并在退出时自动调用 `tools/dev/maintenance/kill_ros2_leftovers.sh` 清理残留进程与 `/dev/shm/fastrtps_*`。

## 文件说明

| 文件 | 用途 |
|---|---|
| `run_prior_ab_test.sh` | 先验地图 8 段全 4 洞穿行回归（`slam:=False` + `tunnel_mask_map`） |
| `ab_prior_tunnel_test.py` | 8 段导航与定位误差 / 敌方门架快照执行器（由 `run_prior_ab_test.sh` 调用） |
| `run_slam_regression.sh` | 无图 SLAM 实时建图 + 往返过洞回归（`slam:=True`，支持 `--route left_tunnel\|outpost`） |
| `voxel_health_audit.py` | 共享 3 项体素感知健康审计 CLI（噪点 / 平地误判成墙 / 坡面误判成墙）+ 2D 地图孤立噪点统计 |

## 常用命令

```bash
# 1. 无图 SLAM 左洞往返回归（默认输出到 log/regression/）
bash tools/dev/regression/run_slam_regression.sh

# 1b. 无图 SLAM 红方前哨站上下坡往返
bash tools/dev/regression/run_slam_regression.sh --route outpost --tag slam_outpost

# 2. 先验地图 8 段全流程回归（大体积 .pcd 不入库，按需用 --map / --pcd 指定）
bash tools/dev/regression/run_prior_ab_test.sh demo_watch \
  --map <MAP_YAML> --pcd <PRIOR_PCD>

# 3. 对已有导航日志离线跑 3 项体素感知健康审计
python3 tools/dev/regression/voxel_health_audit.py \
  --log log/regression/demo_watch_nav.log --tag demo_watch --profile prior --show-table
```
