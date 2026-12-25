# 离线标点（把目标点绑定到一张地图）

用途：**建图完成后，用最终版地图标点**，供之后"导入同一张图"的先验导航使用。
不需要实车、不需要 LIO、不需要 Nav2。

## 为什么必须绑定 map_id

目标点 JSON 里记录 `frame`：

- `frame: "map"` —— 会写入 `map.map_id`（对 `/map` 的宽高/分辨率/origin/栅格做 sha256）。
  先验导航加载**同一张图**时校验通过；换成别的图、或对地图做过调平/改 origin，`map_id` 变化，工具会**拒绝加载**（这是保护，不是故障）。
- `frame: "odom"` —— 临时点，只保存 JSON、不导出 auto_nav 航点 YAML，**仅当前会话有效**。

> 注意：建图过程中 `/map` 每 0.2 s 刷新，`map_id` 会随地图变化。**不要在建图途中录正式点**，
> 建图结束、保存地图、确认不再修改地图之后再标点。

## 操作流程

```bash
# 1) 建图（slam 模式）；无裁判系统可参考 match_ops/01_match1_slam_nav/
./match_ops/01_match1_slam_nav/1_start_slam_and_map.sh

# 2) 走完场地后保存地图
ros2 service call /map_saver/save_map nav2_msgs/srv/SaveMap \
  "{map_topic: map, map_url: /绝对路径/site, image_format: pgm}"
#    同时确认 point_lio 的 PCD（scans.pcd）也已保存

# 3) 若需要调平/改原点：在这一步之前用 CloudCompare 处理完
# 3.5) 若需要修底图噪点/擦通洞口黑格/涂抹隧道掩码（必须在标点之前修改底图！）：
python3 tools/map/paint_tunnel_mask.py --map /绝对路径/site.yaml

# 4) 用最终定稿地图标点（只起 map_server + 静态 TF；若有同目录 _tunnel_mask.yaml 会自动发布 tunnel_mask_map 预览）
tools/map/annotate_map.sh --map /绝对路径/site.yaml --rviz

# 5) 另开终端打开录点界面（默认已是 map 帧）
python3 auto_nav/online_slam_goal_gui.py --record-frame map
```

### 离线工具与 `map_id` 协同规则

| 操作 | 是否修改 `<map>.pgm` | 是否改变 `map_id` | 对已有 `map` 帧点位/路线的影响 |
|---|---|---|---|
| `paint_tunnel_mask.py` **仅涂抹模式 `1: 隧道掩码`**（不勾选“擦通原图黑格”） | 否（只写 `<map>_tunnel_mask.{yaml,pgm}`） | **不变** | 已有标点/路线全部继续有效，随时可补涂或微调掩码 |
| `paint_tunnel_mask.py` **模式 `2/3` 修底图** 或勾选“保存时擦通原图涂抹区黑格” | **是**（自动备份 `.pgm.bak_*` 后覆写） | **会变** | 保存前会弹窗确认；保存后旧点位会因 `map_id` 变化被拒绝，需重新标点 |
| `annotate_map.sh` 离线加载地图 | 否（只读发布 `/map` 与可选 `tunnel_mask_map`） | **不变** | 正常绑定当前底图 `map_id` |
| `sim_slam_install_map.sh` 重装仿真新图 | **是**（覆盖 `game.{yaml,pgm}`） | **会变** | 自动将旧 `game_tunnel_mask.{yaml,pgm}` 移入备份目录，防止旧掩码错位残留 |

## 标点时的三条硬约束

1. **RViz 的 Fixed Frame 必须是 `map`**。`online_slam_goal.py` 会校验点击点的 `header.frame_id`，
   Frame 不对会被拒绝录点。
2. **拿不到 `/map` 时拒绝保存**：录点脚本现在不再写 `map: null` 的坏文件，而是报错退出。
3. **地图一旦修改，旧点作废**：调平、改 origin、替换图片都会改变 `map_id`。

## 验收（建议每次换图都做一遍）
1. `annotate_map.sh` + GUI 记一个点；
2. 关闭后按**先验图定位模式**启动，加载同一张 `site.yaml`；
3. GUI 能打开该点、不报 `map_id` 不一致 → 通过；
4. 实车发一次目标，确认到点。

## 建图会话的 odom 点 → map 点（转换）

建图时 GUI 录的是 **odom 临时点**（`runtime/sessions/<session_id>/points/`）。地图定稿后，
用转换脚本把它们变成带 `map_id` 的 map 点：

```bash
# 1) 先只起最终地图（提供权威 /map）
tools/map/annotate_map.sh --map /绝对路径/game.yaml

# 2) 另开终端转换（默认输出到 online_slam_goals/reality/，离线 GUI 直接可见）
python3 tools/map/convert_session_points.py --session-id <session_id>
```

- `--map-odom "dx dy dyaw_deg"`：建图会话的 `map→odom`；SLAM 模式恒等，填 `0 0 0`（默认）。
- `--out DIR`：改输出目录；`--force`：允许覆盖同名点（默认不覆盖）。
- 只处理 `frame=="odom"` 的点，已是 map 的点会被跳过。
- 输出里带 `source.session_id`，便于回溯来源。

> ⚠️ 当前实现下，GUI **正常关闭**会删除该会话的 `points/`（`route_session.finish_session`），
> 所以转换必须在 GUI 关闭**之前**完成。若要"关掉再转换"，需要改成关闭时保留 points。

### 目录结构（实车）

```
online_slam_goals/reality/
├── <point_name>.json        # map 点（离线 GUI 录的 或 转换出来的，平铺）
└── routes/
    ├── <route_name>.json    # 路线（v2）
    └── <route_name>.yaml    # map 路线额外导出的 auto_nav 航点（含 Map.map_id）
```



## 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| `ros2 node list` 出现重复 `/map_server`，随后 `lifecycle get` 报 `Node not found` | ros2 daemon 缓存了已退出的节点 | 脚本启动时会 `ros2 daemon stop` 清缓存；也可手动执行 |
| 自己写的订阅端收不到 `/map` | `/map` 是 `transient_local`（latched） | 订阅必须设置 `durability=TRANSIENT_LOCAL` |
| 点击后 GUI 报"本次点击已拒绝" | RViz Fixed Frame 不是 `map` | 改 Fixed Frame |
| 已有 `/map_server` 在跑 | 脚本检测到会直接退出（exit 4） | 先结束旧节点 |

## 建图后离线修底图与涂抹隧道掩码（`paint_tunnel_mask.py`）

无图建图模式（`slam:=True`）不保存历史隧道记忆，只做实时单格真镂空检测。建图完成后，可用同一个交互式栅格工具**修底图（去噪/擦通/补墙，替代外部 GIMP）并按格子涂抹隧道掩码**：

```bash
python3 tools/map/paint_tunnel_mask.py \
  --map src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/game.yaml
```

- **三种编辑模式**（顶部工具栏或快捷键 `1` / `2` / `3` 切换，均支持按 `R` 切换矩形框选、`Ctrl+Z` 撤销 30 步、滚轮缩放、中键/Shift+左键平移）：
  1. **`1: 隧道掩码`（默认，安全不改 `map_id`）**：左键涂抹隧道格子（橙色半透明），右键擦除掩码；只写入同目录 `<map>_tunnel_mask.{pgm,yaml}`，**不改动原图 `<map>.pgm`**。
  2. **`2: 擦除底图障碍`（白 254）**：左键将原图黑色障碍/噪点擦白为可通行，右键还原该像素为磁盘原值。
  3. **`3: 补画底图墙体`（黑 0）**：左键在原图补画黑色墙体/禁行区，右键擦白。
- **底图修改保护**：若修改了底图像素或勾选“保存时擦通原图涂抹区黑格”，按 `Ctrl+S` 保存时会弹出 **`map_id` 变更确认框**，确认后才自动备份 `<map>.pgm.bak_YYYYMMDD_HHMMSS` 并覆写底图；建议在 `annotate_map.sh` 离线标点**之前**完成底图修改。
- **自动预览与一致性校验**：
  - 使用 `annotate_map.sh --map <site>.yaml --rviz` 标点时，若同目录存在 `<site>_tunnel_mask.yaml`，会自动发布到 `tunnel_mask_map`（`Durability=Transient Local`）供 RViz 叠加预览。
  - 先验图导航（`slam:=False use_tunnel_align:=True`）和 `annotate_map.sh` 中的 `tunnel_mask_publisher_node` 都会严格校验掩码与底图的**宽高、分辨率、origin** 一致性；若底图被替换导致不匹配，节点会打印 `ERROR` 并拒绝发布，避免错位误降底盘。
  - 仅路径进入已涂抹的隧道格子时才触发停小陀螺、对齐洞口、降底盘穿洞，完全离开涂抹区后再抬升；开阔区与斜坡彻底零误触发。
