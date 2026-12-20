# RMUL2027 6m × 1m 绕桩竞速配置说明（方案 A）

本方案在 `rmul2027` 分支上以**完全隔离**的方式新增，**不修改**任何现有代码、默认 launch 文件或默认实车/仿真参数。

## 1. 隔离文件清单
- 独立竞速参数：[nav2_params_new_sentry_slalom.yaml](../../src/pb2025_sentry_nav/pb2025_nav_bringup/config/reality/nav2_params_new_sentry_slalom.yaml)
  - 仅 **`global_costmap`** 保留 `static_layer`，严格读取你在 `.pgm` 上画的 4 条虚拟隔断。
  - **`local_costmap`** 通过 `static_layer.enabled: false` 禁用静态地图更新（保留插件占位仅用于预加载 ROS Humble 的 `liblayers.so`，避免改动 `pb_nav2_plugins`），只看实时激光点云（`intensity_voxel_layer`），确保 1.0 m 间距直道不会被两侧膨胀层重叠拖慢或左右推挤，同时真实标志物和真墙仍由雷达实时防撞。
  - **`FollowPath.max_robot_pose_search_dist: 1.5`**：防止 180° 发卡弯处路径搜索跳到 1.0 m 外的平行回程直道。
  - 保持所有 LiDAR、Point-LIO、`small_gicp_relocalization`、TF 与话题定义与默认实车配置一致。
- 独立启动脚本：[launch_slalom_reality.sh](../../tools/dev/robot/launch_slalom_reality.sh)
  - 默认关闭隧道模块（`use_tunnel_align:=False`），启用 `use_voxel_clearance:=True`、`slam:=False`、`use_rviz:=True`。

## 2. 2D 栅格地图 P 图规则（不影响重定位）
`small_gicp_relocalization` 和 `point_lio` 只读取 3D `.pcd`，完全不看 2D `.pgm`，因此：

1. **保持 3D `.pcd` 原封不动**，也**不要改动 `.yaml` 的 `origin`、`resolution` 或裁剪 `.pgm` 尺寸**。
2. 另存一份 `*_painted.pgm`（8-bit 灰度：黑 `0` = 障碍，白 `254` = 可通行，灰 `205` = 未知）和对应的 `*_painted.yaml`（只改 `image:` 字段指向新 `.pgm`）。
3. 在 `.pgm` 上画 **4 条横向黑线**（建议 **2 像素 = 10 cm 宽**，防 8 邻域斜穿）：
   - **隔断 1**：左边界 → 标志物 1（右下）中心（逼车绕标志物 1 **右侧**）
   - **隔断 2**：标志物 2（中左）中心 → 右边界（逼车绕标志物 2 **左侧**）
   - **隔断 3**：左边界 → 标志物 3（中右）中心（逼车绕标志物 3 **右侧**）
   - **隔断 4**：标志物 4（左上）中心 → 右边界（逼车绕标志物 4 **左侧**直冲终点）
4. 给 **4 个真实标志物** 外圈多扩 **5–10 cm** 黑色包络，防止发卡弯擦碰犯规。

## 3. 2 机器同步与启动命令
在 **2 机器** 上切到 `rmul2027` 分支并编译 `pb2025_nav_bringup`：

```bash
git fetch origin
git checkout rmul2027
git pull origin rmul2027
source /opt/ros/humble/setup.bash
colcon build --packages-select pb2025_nav_bringup --symlink-install
```

启动竞速先验导航（假设原图叫 `slalom.pcd`，P 过的 2D 图叫 `slalom_painted.yaml`）：

```bash
bash tools/dev/robot/launch_slalom_reality.sh \
  --world slalom \
  --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/reality/slalom_painted.yaml
```

- 发一次 **`Nav2 Goal` 到终点框** 即可一次性规划并连续跑完 4 个 180° 发卡弯。
- **务必关闭小陀螺**（保持全向底盘平移绕桩），避免侧向抓地力下降导致发卡弯外抛擦桩。
- 若需离线回放排查：加 `--replay`（可选 `--no-rviz`）。

## 4. 现场逐档提速顺序
默认起始档为安全高配档，实测无擦桩后再**同步**上调 `FollowPath.v_linear_max`（及 `v_linear_min` 对称负值）与 `velocity_smoother.max_velocity`（及 `min_velocity`）：

| 档位 | `v_linear_max` / `max_velocity` | `profile_max_lat_accel` | `profile_max_decel` | 说明 |
|---|---:|---:|---:|---|
| 1 档（默认） | `2.8 m/s` | `2.2` | `3.0` | 首跑摸底，确认发卡弯不外抛、不碰桩 |
| 2 档 | `3.2 m/s` | `2.6` | `3.5` | 直道与弯心稳定后再升 |
| 3 档 | `3.5 m/s` | `3.0` | `3.5` | 结合当前两轮机械状态谨慎实测 |

- 切勿盲目增大 `max_chord_deviation`（保持 `0.06`）或 `min_lookahead_dist`（保持 `0.35`），否则发卡弯会内切擦桩。
