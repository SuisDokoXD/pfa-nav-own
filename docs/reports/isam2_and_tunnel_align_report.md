# GTSAM iSAM2 全阶段（Stage 1 + 2 + 3）与过洞感知/控制前后对比报告

> 测试环境：RMUC 2027 仿真赛场（Ignition Gazebo 6 + ROS 2 Humble），`new_sentry_robot`（双 Mid-360 + 四连杆升降机构）。  
> 实车安全红线：本系列全部改动严格隔离仿真配置与共享算法层，**0 个实车配置文件/实车 launch 文件被修改**。

---

## 1. Before vs After 核心对比总览

![GTSAM iSAM2 Stage 1 + Stage 2 + Stage 3 Before / After Verification](assets/isam2_before_after_comparison.png)

![Before vs After 50 Hz Tunnel Alignment, Centering & Reliability](assets/tunnel_align_50hz_curves.png)

### 1.1 无图 SLAM（Before 开环 / Stage 1 `slam_toolbox` vs After Stage 3 iSAM2 实时 2D TF + 2D `/map`）

| 指标 | Before：旧过洞 + `slam_toolbox` (`left_v11/v12`, `outpost_v7`) | Stage 1：修好过洞 + 后台 iSAM2 PCD (`left_v13`, `outpost_v10`) | **After Stage 3：iSAM2 实时 2D TF + 异步 2D `/map` (`v2`, `v3`, `outpost_v1`)** | 变化 |
| :--- | :---: | :---: | :---: | :---: |
| `left_tunnel` 4 段通过率与总耗时 | `2/4 FAIL (91.3 s)` / `4/4 (62.6 s)` | `4/4 PASS (51.8 s)` | **`8/8 PASS (43.0 s / 44.7 s)`** | **耗时 -52%（vs v11）/ -15%（vs Stage 1）** |
| `outpost` 4 段通过率与总耗时 | `4/4 (33.8 s, 2×BACK_OUT)` | `4/4 PASS (32.3 s)` | **`4/4 PASS (30.5 s, 0×BACK_OUT)`** | **零误退、更快** |
| `left_tunnel` 终点定位漂移 `final_drift` | `0.158 m`（v11） | `0.023–0.036 m` | **`0.004 m`**（v3 常规）/ `0.043 m`（v2 含 `-0.86 m` Z 崩塌闭环） | **低至 4 mm** |
| Point-LIO Z 塌陷 3D 闭环能力 | 无（开环点云垂直裂层） | 后台离线闭环导出 | **`stage3_left_tf_v2` 实测消除 `-0.862 m` Z 漂移**（`end_odom_z=-1.030m -> opt=-0.168m`），同步触发 `4.6 ms` 2D 重栅格化 | **实时 3D+2D 一体闭环** |
| 过洞期间 `map->odom` TF 跳变 | N/A（静态单位阵） | N/A（静态单位阵） | **`0.0000 m / 0.000°`**（跨 3 轮共 `1,278` 次过洞采样完全冻结） | **过洞零 TF 扰动** |
| 2D `/map` 孤立 1px 噪点比例 | `6.10%–7.13%`（116–135 个） | `5.29%–6.33%`（98–110 个，且有射线阴影） | **`0.00%`（0 个孤立噪点，零射线阴影）** | **-100%** |
| 停障次数 `collision_stops` | `17–45` 次 | `0–5` 次 | **`0 / 0 / 0` 次** | **清零** |
| `nav2_container` 平均 CPU | `~53%` | `48.4%–52.9%` | **`40.4%–46.9%`**（关闭 `slam_toolbox` 与 `pointcloud_to_laserscan`） | **-10% ~ -12%** |

### 1.2 有图先验定位（Phase 2：Before 无状态 `small_gicp` vs After GTSAM iSAM2 Fixed-Lag 平滑器）

| 指标（8 段全流程回归） | Before：无状态 `small_gicp` (`prior_stateless_sync`) | **After：iSAM2 Fixed-Lag 常规 (`prior_isam2_sync`)** | **After：iSAM2 v7 极端压力（中场 `-1.22 m` Z 崩塌自动重锁）** | 变化（常规） |
| :--- | :---: | :---: | :---: | :---: |
| 8 段通过率 | `8/8` | **`8/8`** | **`8/8`**（`3_BLUE_OUTPOST_UP` 13.3 s） | 稳定 100% |
| 同步定位误差 `sync_loc_err` p95 / max | `78.1 / 162.1 mm` | **`72.5 / 99.0 mm`** | `77.7 / 164.9 mm` | **max -39%** |
| `map->odom` 单步 XY 跳变 p95 / max | `33.2 / 122.2 mm` | **`11.3 / 23.4 mm`** | `14.0 / 48.1 mm` | **max -81%** |
| `map->odom` 单步 Z 跳变 p95 / max | `79.4 / 266.6 mm` | **`21.1 / 37.9 mm`** | `33.9 / 139.0 mm` | **max -86%** |
| `map->odom` 单步 Yaw 跳变 p95 / max | `0.08° / 0.18°` | **`0.03° / 0.07°`** | `0.03° / 0.10°` | **max -61%** |

### 1.3 过洞 50 Hz 控制与感知可靠性（Before v2..v12 vs After 8 轮最终回归 36/36 段）

| 指标 | Before（v2..v12） | **After（Stage 1+2+3 最终 8 轮 / 36 段）** | 根因修复 |
| :--- | :---: | :---: | :--- |
| `STOP_AND_ALIGN` 朝向对齐耗时 | `2.95 s`（耦合停滞） / `3.77 s`（贴墙卡转） | **`0.95–1.56 s`**（底盘超调 `0.0°`） | 云台-底盘解耦 + 50 Hz 编码器相位超前 + 贴墙横向脱困轻推 |
| `APPROACH_CENTER` 横向对中 | `5.32 s -> APPROACH_ABORT`（静摩擦卡死 / 120 mm 振荡） | **`0.96–1.44 s`**（`dv` 超调 **`0.0 mm`**，0 反转） | 过静摩擦门控破滞 + 横向平滑限速 |
| `Live front obstacle` 矮梁/Z 漂移误停障 | `15` 次（含红方前哨站下台阶误退） | **`0` 次** | `ClearanceGrid` `out.is_live` 底盘碰撞带新鲜点门控 + Pass 5 修复 |
| `INNER T1` 拖底卡死（`4s stall` / `belly`） | `2` 次（`q_cmd=0.04 -> 1.1 mm` 净空撞 `7 mm` 坎） | **`0` 次**（`q_cmd=0.13 -> +11.0 mm` 净空） | 提升仿真 `BOTTOM` 目标角 + 一次超低防卡脱困脉冲 |
| Point-LIO Z 跳变伪墙（`stage2_prior_v6`） | `2/8 FAIL`（+0.94 m 回弹把平地判成 `1,336` 障碍） | **`8/8 PASS`**（吸收 `-1.22 m` 崩塌） | `ClearanceGrid::shiftVerticalFrame` + 出洞 `ClearGlobalCostmap-PostTunnel` |
| `BACK_OUT` 误后退 | `5` 次 | **`0` 次** | 高位遇矮梁直接下蹲 + 倒角安全内墙间距 + `2.50 m` 直行前瞻 |

---

## 2. 自动化测试与体素 3 项感知健康审计

- **全量 C++ GTest**：**99/99 PASS**（零编译警告）：
  - `loop_closure_3d`: `test_pose_graph_optimizer` (**9/9**) + `test_stage3_tf_and_map` (**6/6**)
  - `small_gicp_relocalization`: `test_localization_smoother` (**7/7**)
  - `voxel_clearance`: `test_clearance_grid` (**38/38**) + `test_pose_sync` (**5/5**)
  - `tunnel_align`: `test_tunnel_geometry` (**34/34**)
- **静态审计**：`python3 tools/audit/workspace_audit.py --root .` — **0 errors**。
- **Stage 3 体素 3 项健康审计明细**：
  - `stage3_left_tf_v2`: `NOISE [PASS]` (`near=250/388, far=438/1163, tilted=4`) | `FLAT [PASS]` (`st_live=417/833, slab=9, bz=13`) | `SLOPE [PASS]` (`slab=2/15, slp=17`)
  - `stage3_left_tf_v3`: `NOISE [PASS]` (`near=228/411, far=439/1198, tilted=9`) | `FLAT [PASS]` (`st_live=409/812, slab=8, bz=5`) | `SLOPE [PASS]` (`slab=0/19, slp=23`)
  - `stage3_outpost_tf_v1`: `NOISE [WARN]` (`far=582/1072, tilted=13`) | `FLAT [WARN]` (`st_live=492/739, slab=5, bz=5`) | `SLOPE [PASS]` (`slab=0/1, slp=28`)

---

## 3. 仿真启动方式

```bash
# Stage 1：后台 3D iSAM2 闭环导出 scans_isam2.pcd（保留 slam_toolbox 与静态 map->odom TF）
bash tools/regression/run_slam_regression.sh --route left_tunnel --isam2

# Stage 3：实时 20 Hz 限速平滑 2D map->odom TF（过洞冻结）+ 异步 2D /map 重栅格化
bash tools/regression/run_slam_regression.sh --route left_tunnel --isam2 --isam2-tf

# 一键建图装图（启用 Stage 3）
USE_ISAM2_LOOP_CLOSURE=True ISAM2_PUBLISH_TF=True ./tools/match_start/simulation/sim_slam_install_map.sh rmuc_2027
```
