# RMUL2027 6m × 1m 绕桩竞速配置说明（方案 A）

本方案在 `rmul2027` 分支上以**完全隔离**的方式新增，**不修改**任何现有代码、默认 launch 文件或默认实车/仿真参数（仅在 `gz_world.yaml` 末尾追加 `rmul2027_slalom` 出生点）。

## 1. 隔离文件清单
- 实车竞速参数：[nav2_params_new_sentry_slalom.yaml](../../src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params_new_sentry_slalom.yaml)
- 仿真竞速参数：[config/simulation/nav2_params_new_sentry_slalom.yaml](../../src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params_new_sentry_slalom.yaml)
- 实车低延迟串口配置：[gimbal_bridge_slalom.yaml](../../src/pb2025_sentry_nav/gimbal_bridge/config/gimbal_bridge_slalom.yaml)
- 实车启动脚本：[launch_slalom_reality.sh](../../tools/dev/robot/launch_slalom_reality.sh)
- 1:1 Gazebo 仿真场地：[rmul2027_slalom_world.sdf](../../src/rmu_gazebo_simulator/rmu_gazebo_simulator/resource/worlds/rmul2027_slalom_world.sdf)
- 仿真资产生成 & 自动评测：[gen_slalom_sim_assets.py](../../tools/dev/robot/gen_slalom_sim_assets.py)、[bench_slalom_sim.py](../../tools/dev/robot/bench_slalom_sim.py)、[run_slalom_sim_bench.sh](../../tools/dev/robot/run_slalom_sim_bench.sh)

关键隔离设计：
- 仅 **`global_costmap`** 启用 `static_layer`，严格读取你在 `.pgm` 上画的 4 条虚拟隔断。
- **`local_costmap`** 通过 `static_layer.enabled: false` 禁用静态地图更新（保留插件占位仅用于预加载 ROS Humble 的 `liblayers.so`，避免改动 `pb_nav2_plugins`），只看实时激光点云（`intensity_voxel_layer`），确保 1.0 m 间距直道不会被两侧膨胀层重叠拖慢，同时真实标志物和真墙仍由雷达实时防撞。
- **`FollowPath.max_robot_pose_search_dist: 1.2`**：防止 180° 发卡弯处路径搜索跳到 1.0 m 外的平行回程直道。

## 2. Gazebo 仿真调参演进（1:1 `6m × 1m` 四桩，零改 C++）

| 轮次 | `v_max` | `lat / decel` | 圈速 | 路程 | 均速 / 极速 | P1 / P2 / P3 / P4 间隙 | 最小间隙 | 结论 |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `iter1_base_2p8` | `2.8` | `2.2 / 3.0` | `19.20 s` | `38.76 m` | `2.02 / 2.78` | `0.130 / 0.084 / 0.061 / 0.074` | `0.061 m` | 基线（四桩全绕 / 0撞停） |
| `iter2_tuned_fast` | `3.4` | `2.8 / 4.0` | `16.26 s` | `39.75 m` | `2.44 / 3.41` | `0.097 / 0.054 / 0.062 / 0.087` | `0.054 m` | 提速但入弯偏近 |
| `iter3_fast_wide` | `3.8` | `3.1 / 4.5` | `15.68 s` | `40.51 m` | `2.58 / 3.80` | `0.159 / 0.121 / 0.112 / 0.103` | `0.103 m` | 旧安全冠军 |
| `iter4_peak` | `4.2` | `3.6 / 5.0` | `14.90 s` | `41.00 m` | `2.75 / 4.15` | `0.119 / 0.074 / 0.067 / 0.113` | `0.067 m` | P2 外抛摆动 |
| `iter5_unleash_ctrl` | `4.5` | `3.8 / 4.5` | `14.02 s` | `40.18 m` | `2.87 / 4.55` | `0.107 / 0.067 / 0.055 / 0.117` | `0.055 m` | 解锁 6 个隐藏限速瓶颈 |
| `iter6_tight_map_and_line` | `5.0` | `4.4 / 4.6` | `14.25 s` | `39.47 m` | `2.77 / 4.86` | `0.172 / 0.120 / 0.133 / 0.111` | `0.111 m` | `PYLON_PAD_M=0.11` 大幅增距 |
| `iter7_max_attack` | `5.8` | `5.6 / 5.0` | `10.23 s` | `26.77 m` | `2.62 / 5.70` | `0.156 / 0.082 / 0.052 / 0.963` | `0.052 m` | **失败**：P3 外抛穿隔断漏绕 P4 |
| **`iter8_refine`（选用）** | **`5.2`** | **`4.8 / 4.3`** | **`12.08 s`** | **`39.56 m`** | **`3.28 / 5.17`** | **`0.133 / 0.088 / 0.111 / 0.118`** | **`0.088 m`** | **四桩全绕 / 0撞停 / 零摆动** |
| **`final_turbo_verified`（复测）** | **`5.2`** | **`4.8 / 4.3`** | **`12.35 s`** | **`39.20 m`** | **`3.17 / 5.21`** | **`0.104 / 0.112 / 0.095 / 0.121`** | **`0.095 m`** | 飞冲档复测（终点会滑出 0.8–1.2 m） |
| **`stop_in_box_v1`（当前默认）** | **`4.0`** | **`3.0 / 2.8`** | **`16.37 s`** | **`38.76 m`** | **`2.37 / 3.98`** | **`0.148 / 0.134 / 0.099 / 0.118`** | **`0.099 m`** | **高速过弯+终点稳停进框（`goal_error=0.203 m`、`71/71` GICP、`0` 撞停）** |

### 挖出并解锁的 6 个隐藏限速瓶颈（纯 YAML + `.pgm`）
1. **`max_lookahead_dist_rate: 0.5 -> 6.0`、`lookahead_dist_filter_alpha: 0.2 -> 0.8`**：原先出弯后前瞻距离爬升极慢（~1.4 s），严重压制 5 条直道加速。
2. **`translation_kp: 12.0`、`ki: 0.0`、`kd: 0.0`**：防止弯道缩短前瞻距离时 PID 误压油门，把平滑加减速 100% 交给 `computeLookaheadVelocityLimit` 与 `velocity_smoother`。
3. **`use_interpolation: true`**：启用 14 步二分插值前瞻点，消除离散栅格跳变。
4. **`curvature_backward_dist: 0.25`、`curvature_forward_dist: 0.35`、`curvature_min: 0.65`**：缩短曲率窗减少提前 0.7 m 误刹车。
5. **`controller_frequency: 50.0`、`smoothing_frequency: 50.0`、`local_costmap.update_frequency: 20.0`** + 终点飞冲（`xy_goal_tolerance: 0.30`、`approach_velocity_scaling_dist: 0.28`、`min_approach_linear_velocity: 1.8`）。
6. **`PYLON_PAD_M: 0.08 -> 0.11 m`**：用 1 像素额外包络换取收紧 `global_costmap.inflation_radius: 0.50` 与平滑圆弧（`w_smooth: 0.35, w_data: 0.20, max_iterations: 400`），同时压低 `repulsion_gain: 0.20` 消除直道末段小起伏。

> **为什么 `5.2 m/s` 是 Gazebo 物理上限？** Gazebo 的 `MecanumDrive2` 插件限制纵向最大推力为 `100 N`（约 `5.0 m/s²` 刹车上限），`iter7` 在 `5.7 m/s` 下超出物理刹车能力外抛穿过了第 4 条隔断；实车底盘**功率不限**且抓地力更高时，可在实车逐档验证是否能进一步缩短刹车距离压进 `10–11 s`（同时注意终点框后预留减速缓冲空间！）。

### 统一白盒入口（推荐）
```bash
./start_nav.sh status         # 查看分支、进程、串口、地图及 5 种模式对应的 YAML
./start_nav.sh slalom-sim     # 纯交互 Gazebo + Nav2 + RViz2（无后台脚本抢点）
./start_nav.sh slalom-bench   # 无界面自动计圈速基准
./start_nav.sh slalom --dry-run
./start_nav.sh stop           # 一键清理所有残留进程和 SHM
```

### 复现 Gazebo 仿真（底层脚本）
```bash
python3 tools/dev/robot/gen_slalom_sim_assets.py
bash tools/dev/robot/run_slalom_sim_bench.sh --tag test_run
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
4. 给 **4 个真实标志物** 外圈多扩 **`>= 11 cm`** 黑色包络（与仿真 `PYLON_PAD_M = 0.11` 一致）。

## 4. 稳妥版上位机低延迟通讯配置（全部隔离在 `rmul2027`）
- **`velocity_smoother.smoothing_frequency: 50 -> 200 Hz`**：保留软斜坡与防打滑保护（照顾两个磨损轮），异步排队延迟从 `~10.5 ms` 降到 `~3.0 ms`。
- **`gimbal_bridge`（`gimbal_bridge_slalom.yaml`）**：启用 `tx_on_cmd_vel: true`（`eventfd` + `ppoll` 事件唤醒直发，`< 0.4 ms`）、`min_tx_interval_ms: 2.0`（硬限 500 Hz 防突发连发冲击 C 板接收缓冲）、`tx_rate_hz: 25.0`（40 ms 空闲心跳，5× 裕度低于电控 200 ms 超时且不与 50 Hz 指令撞上 2 ms 最小间隔）、`ros_pub_rate_hz: 200.0`（减半上行反馈延迟）；默认 [gimbal_bridge.yaml](../../src/pb2025_sentry_nav/gimbal_bridge/config/gimbal_bridge.yaml) 保持 `tx_on_cmd_vel: false` 不变，且 RX 突发多帧时改为优先发布最新一帧。
- **`point_lio.odometry.fast_odom_rate_hz: 50 -> 100 Hz`**：基于 200 Hz IMU 前推位姿，平均位姿滞后从 `~10 ms` 降到 `~5 ms`。
- **小陀螺相位提前量**：实车 `spin_latency_lead_sec` 由 `0.035 s` 回调至 `0.020 s`（若启用小陀螺需在台上复核）。

## 5. 2 机器同步与现场启动提醒
```bash
git fetch origin
git checkout rmul2027
git pull origin rmul2027
source /opt/ros/humble/setup.bash
colcon build --packages-select gimbal_bridge pb2025_nav_bringup --symlink-install

./start_nav.sh slalom \
  --world slalom \
  --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/slalom_painted.yaml
```
- **实车首跑安全提示**：仓库当前默认已切换到稳停可控档 **`4.0 m/s`（`lat_accel=3.0, decel=2.8, approach_dist=2.0 m, min_approach=0.20, xy_tol=0.18 m`）**；考虑到当前实车有两个轮子机械状态偏弱，**现场首跑仍建议先把 `v_linear_max` 与 `velocity_smoother.max_velocity` 临时调到 `2.8 m/s` 摸底**，确认不外抛、不擦桩后再逐档拉升到 `3.4 -> 4.0 m/s`。
- 发一次 **`Nav2 Goal` 到终点框** 即可连续绕完 4 个发卡弯；**务必关闭小陀螺**，并在终点框后留出充足急停缓冲距离。
