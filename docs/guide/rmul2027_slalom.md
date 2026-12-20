# RMUL2027 6m × 1m 绕桩竞速配置说明（方案 A）

本方案在 `rmul2027` 分支上以**完全隔离**的方式新增，**不修改**任何现有代码、默认 launch 文件或默认实车/仿真参数（仅在 `gz_world.yaml` 末尾追加 `rmul2027_slalom` 出生点）。

## 1. 隔离文件清单
- 实车竞速参数：[nav2_params_new_sentry_slalom.yaml](../../src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params_new_sentry_slalom.yaml)
- 仿真竞速参数：[config/simulation/nav2_params_new_sentry_slalom.yaml](../../src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params_new_sentry_slalom.yaml)
- 实车启动脚本：[launch_slalom_reality.sh](../../tools/dev/robot/launch_slalom_reality.sh)
- 1:1 Gazebo 仿真场地：[rmul2027_slalom_world.sdf](../../src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/worlds/rmul2027_slalom_world.sdf)
- 仿真资产生成 & 自动评测：[gen_slalom_sim_assets.py](../../tools/dev/robot/gen_slalom_sim_assets.py)、[bench_slalom_sim.py](../../tools/dev/robot/bench_slalom_sim.py)、[run_slalom_sim_bench.sh](../../tools/dev/robot/run_slalom_sim_bench.sh)

关键隔离设计：
- 仅 **`global_costmap`** 启用 `static_layer`，严格读取你在 `.pgm` 上画的 4 条虚拟隔断。
- **`local_costmap`** 通过 `static_layer.enabled: false` 禁用静态地图更新（保留插件占位仅用于预加载 ROS Humble 的 `liblayers.so`，避免改动 `pb_nav2_plugins`），只看实时激光点云（`intensity_voxel_layer`），确保 1.0 m 间距直道不会被两侧膨胀层重叠拖慢，同时真实标志物和真墙仍由雷达实时防撞。
- **`FollowPath.max_robot_pose_search_dist: 1.5`**：防止 180° 发卡弯处路径搜索跳到 1.0 m 外的平行回程直道。

## 2. Gazebo 仿真调参结果（1:1 `6m × 1m` 四桩）

| 轮次 | `v_max` | `lat_accel / decel` | 圈速 | 路程 | 均速 / 极速 | P1 / P2 / P3 / P4 间隙 | 最小间隙 | 状态 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `iter1_base_2p8` | `2.8` | `2.2 / 3.0` | `19.20 s` | `38.76 m` | `2.02 / 2.78 m/s` | `0.130 / 0.084 / 0.061 / 0.074` | `0.061 m` | 四桩全绕 / 0撞停 |
| `iter2_tuned_fast` | `3.4` | `2.8 / 4.0` | `16.26 s` | `39.75 m` | `2.44 / 3.41 m/s` | `0.097 / 0.054 / 0.062 / 0.087` | `0.054 m` | 四桩全绕 / 0撞停 |
| **`iter3_fast_wide`（选用）** | **`3.8`** | **`3.1 / 4.5`** | **`15.68 s`** | **`40.51 m`** | **`2.58 / 3.80 m/s`** | **`0.159 / 0.121 / 0.112 / 0.103`** | **`0.103 m`** | **四桩全绕 / 0撞停** |
| **`final_verified`（提交复测）** | **`3.8`** | **`3.1 / 4.5`** | **`15.96 s`** | **`40.59 m`** | **`2.54 / 3.79 m/s`** | **`0.137 / 0.115 / 0.102 / 0.129`** | **`0.102 m`** | **四桩全绕 / 0撞停** |
| `iter4_peak` | `4.2` | `3.6 / 5.0` | `14.90 s` | `41.00 m` | `2.75 / 4.15 m/s` | `0.119 / 0.074 / 0.067 / 0.113` | `0.067 m` | 四桩全绕 / 0撞停（P2 外抛摆动） |

最终同步到仿真与实车竞速 YAML 的核心调优项（`iter3_fast_wide`）：
- `FollowPath`: `v_linear_max: 3.8`、`translation_kp: 6.0`、`profile_max_lat_accel: 3.1`、`profile_max_decel: 4.5`、`profile_horizon_m: 3.2`、`min_lookahead_dist: 0.28`、`max_lookahead_dist: 1.05`、`max_chord_deviation: 0.04`、`cte_kp: 3.0`、`max_cte_vel: 1.0`、`repulsion_cost_threshold: 160`、`repulsion_gain: 0.45`、`max_repulsion_vel: 0.40`
- `velocity_smoother`: `max_velocity: [3.8, 3.8, 3.0]`、`max_accel/decel: ±7.5`
- `local_costmap.inflation_layer`: `inflation_radius: 0.65`、`cost_scaling_factor: 3.5`
- `global_costmap`: `robot_radius: 0.28`、`inflation_radius: 0.80`、`cost_scaling_factor: 3.0`
- `planner_server.GridBased`: `cost_travel_multiplier: 5.0`、`cost_penalty: 4.0`、`smoother.w_smooth: 0.15`、`smoother.w_data: 0.40`

### 复现 Gazebo 仿真（可弹窗观看）
```bash
# 自动生成仿真 PCD 与 P 图（首次运行需要）
python3 tools/dev/robot/gen_slalom_sim_assets.py
# 无头计时评测
bash tools/dev/robot/run_slalom_sim_bench.sh --tag test_run
# 可视化弹窗观看 Gazebo + RViz
bash tools/dev/robot/run_slalom_sim_bench.sh --tag watch --gui --rviz
```

## 3. 2D 栅格地图 P 图规则（不影响重定位）
`small_gicp_relocalization` 和 `point_lio` 只读取 3D `.pcd`，完全不看 2D `.pgm`：
1. **保持 3D `.pcd` 原封不动**，不改 `.yaml` 的 `origin`、`resolution`，不裁剪 `.pgm` 尺寸。
2. 另存 `*_painted.pgm`（黑 `0` = 障碍，白 `254` = 可通行，灰 `205` = 未知）与 `*_painted.yaml`。
3. 画 **4 条横向黑线**（建议 **2 像素 = 10 cm 宽**）：
   - 隔断 1：左边界 → 标志物 1（右下）中心（绕右）
   - 隔断 2：标志物 2（中左）中心 → 右边界（绕左）
   - 隔断 3：左边界 → 标志物 3（中右）中心（绕右）
   - 隔断 4：标志物 4（左上）中心 → 右边界（绕左冲终点）
4. 给 **4 个真实标志物** 外圈多扩 **5–10 cm** 黑色包络（与仿真 `PYLON_PAD_M = 0.08` 一致）。

## 4. 2 机器同步与现场启动提醒
```bash
git fetch origin
git checkout rmul2027
git pull origin rmul2027
source /opt/ros/humble/setup.bash
colcon build --packages-select pb2025_nav_bringup --symlink-install

bash tools/dev/robot/launch_slalom_reality.sh \
  --world slalom \
  --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/slalom_painted.yaml
```
- **实车首跑安全提示**：仓库默认已同步仿真最优档 `3.8 m/s`；但考虑到当前实车有两个轮子机械状态偏弱，**现场首跑建议先把 `v_linear_max` 与 `velocity_smoother.max_velocity` 临时调回 `2.8 m/s`（`lat_accel=2.2, decel=3.0`）摸底**，确认不外抛、不擦桩后再逐档拉升到 `3.4 -> 3.8 m/s`。
- 发一次 **`Nav2 Goal` 到终点框** 即可连续绕完 4 个发卡弯；**务必关闭小陀螺**。
