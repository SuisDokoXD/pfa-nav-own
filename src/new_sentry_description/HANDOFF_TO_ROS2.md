# 新型四轮抬升全向哨兵机器人 — 上位机 ROS2 / Ignition Gazebo 6 仿真交接包

本目录 (`new_sentry_description/`) 是从 `11.4雏形全向轮抬升底盘+弹仓不想改了.STEP` 全自动转换、归零、去杂件、减面并校验后的完整 ROS2 机器人描述包，完全对齐上位机 **Ignition Gazebo 6 + `pb2025_robot_description` + `rmu_gazebo_simulator`** 架构要求。

---

## 1. 目录结构

```text
new_sentry_description/
├── urdf/
│   ├── new_sentry.urdf                         # 标准 ROS2 URDF (package://new_sentry_description/meshes/...)
│   └── new_sentry_local.urdf                   # 相对路径版 (../meshes/...)，可直接运行 `ign sdf -p`
├── meshes/                                     # Blender 轻量化二进制 STL（米制，已对齐各 Link 局部系）
│   ├── chassis.stl                             # 下轮组承载（4×M3508 + 电机座 + 轮组保护）
│   ├── omni_wheel.stl                          # 6 寸全向轮本体（4 轮共用，已按对称朝向配置）
│   ├── lifter_platform.stl                     # 升降主体（碳板框架 + 装甲板 + 弹仓 + 电池 + 四连杆 + Yaw 底座）
│   ├── gimbal_yaw.stl                          # Yaw 云台（含小电脑、C 板、灯条、双 Mid-360 支架）
│   └── gimbal_pitch.stl                        # Pitch 发射机构（3508 摩擦轮 + 测速 + VT03 + 工业相机）
├── config/
│   ├── joint_limits_and_kinematics.yaml        # 完整关节树、限位、PID 增益与 /lifter_cmd 状态映射
│   ├── robot_params.yaml                       # 机器可读全车尺寸、高低位包络、双雷达/相机精确位姿
│   └── ros_gz_bridge_lifter_snippet.yaml       # ros_gz_bridge.yaml 桥接配置片段
├── sdf/
│   └── simulation_robot_lifter_snippet.sdf.xmacro # Ignition Gazebo 6 插件 + 双 Mid-360 xmacro 片段
├── package.xml / CMakeLists.txt                # 可直接作为独立 ROS2 包放入 src/ 编译
└── HANDOFF_TO_ROS2.md                          # 本文档
```

---

## 2. 上位机对接核心参数速查表

### 2.1 升降行程与高低位整车外包尺寸

> **零位约定（已严格对齐上位机文档）**：
> - **`lifter_joint = 0.00000 m`** → **最高位 TOP（正常小陀螺行进姿态）**
> - **`lifter_joint = -0.19179 m`** → **最低位 BOTTOM（低矮过洞姿态）**
> - **`lifter_joint = -0.09589 m`** → **中间位 MIDDLE**

| 状态 | `lifter_joint` 目标值 | 水平外包（含轮组保护） | 水平外包（升降装甲板） | **整车总高（主体/测速/雷达）** | **整车总高（含 VT03 图传天线）** | 底盘下沿离地间隙 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **TOP（正常/小陀螺）** | **`0.00000 m`** | `0.786 × 0.786 m` | `0.622 × 0.622 m` | **`0.4324 m` (432.4 mm)** | **`0.4676 m` (467.6 mm)** | `0.1974 m` |
| **BOTTOM（过洞）** | **`-0.19179 m`** | `0.786 × 0.786 m` | `0.622 × 0.622 m` | **`0.2406 m` (240.6 mm)** | **`0.2758 m` (275.8 mm)** | `0.0056 m` |

- **升降有效行程**：**`0.19179 m` (`191.79 mm`)**（实车 4 套四连杆摆臂长 `200.00 mm`，连杆间距 `57.00 mm`）。
- **底盘驱动几何（`MecanumDrive2` 参数）**：
  - `wheel_radius` = **`0.073406 m`**（全向轮滚子精确外径 `146.81 mm`）
  - `wheel_separation` = **`0.5680 m`**（轮心 `Y = ±0.284 m`）
  - `wheelbase` = **`0.5680 m`**（轮心 `X = ±0.284 m`）

### 2.2 双 Livox Mid-360 雷达 & 工业相机精确安装位姿

两颗 Mid-360 均固连在 **`gimbal_yaw`** 上（随云台转动、随 `lifter_platform` 升降）；工业相机固连在 **`gimbal_pitch`** 上。下表坐标已考虑 Livox Mid-360 官方光心高度（距底座 `47 mm`）：

| 传感器 | 父 Link | 相对父 Link 位置 `xyz (m)` | 相对父 Link 姿态 `rpy (rad / deg)` | TOP 姿态离地高度 (`Z_world`) | BOTTOM 姿态离地高度 (`Z_world`) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **右前水平 Mid-360** (`livox_horizontal_link`) | `gimbal_yaw` | `(+0.12715, -0.15817, +0.06349)` | `(0.0, 0.0, 0.0)` / `(0°, 0°, 0°)` | **`0.4032 m`** | **`0.2114 m`** |
| **左后 30° 倾斜 Mid-360** (`livox_tilted_link`) | `gimbal_yaw` | `(-0.12027, +0.17108, +0.05832)` | `(-0.523599, 0.0, 0.0)` / `(-30°, 0°, 0°)` | **`0.3980 m`** | **`0.2063 m`** |
| **海康工业相机** (`camera_link`) | `gimbal_pitch` | `(+0.19816, -0.08200, -0.01156)` | `(0.0, 0.0, 0.0)` / `(0°, 0°, 0°)` | **`0.3935 m`** | **`0.2018 m`** |

> **30° 雷达倾角说明**：`roll = -0.523599 rad (-30°)` 表示雷达顶面法向（`+Z_livox`）在 `gimbal_yaw` 坐标系下指向 `(0, +0.5000, +0.8660)`，即**向左外侧 (`+Y`) 倾斜精确 30.00°**。

---

## 3. 保留的核心运动学树与命名

```text
base_footprint (Z=0 地面投影)
 └─(fixed)─► chassis                          # 下轮组承载 + 4 套轮组保护
              ├─(continuous, Y轴)─► front_left_wheel   (front_left_wheel_joint)
              ├─(continuous, Y轴)─► front_right_wheel  (front_right_wheel_joint)
              ├─(continuous, Y轴)─► rear_left_wheel    (rear_left_wheel_joint)
              ├─(continuous, Y轴)─► rear_right_wheel   (rear_right_wheel_joint)
              └─(prismatic,  Z轴)─► lifter_platform    (lifter_joint: [-0.19179, 0.0])
                                     └─(continuous, Z轴)─► gimbal_yaw (gimbal_yaw_joint)
                                                            ├─(fixed)─► livox_horizontal_link
                                                            ├─(fixed)─► livox_tilted_link
                                                            └─(revolute, Y轴)─► gimbal_pitch (gimbal_pitch_joint)
                                                                                 └─(fixed)─► camera_link ─► camera_optical_frame
```

---

## 4. 网格轻量化与 CAD 清洗汇总

- **已自动修正**：原 STEP 倒置 Z 轴翻转（`Rx 180°` 保右手系）、Yaw 初始偏角 `2.878°` 归零、Pitch 初始仰角 `2.591°` 归零、剔除 23 处辅助件（地板、装甲板干涉范围、`定位模块V2_安装要求` 净空锥、`M3508` 供应商漂浮支架与参考弹丸）。
- **视觉/碰撞分离**：`<visual>` 采用 Blender `Planar + Collapse` 减面后的轻量化 STL（总计 `123.8 MB → 14.16 MB`，`297,045` 三角面）；`<collision>` 全部为低面数 `<sphere>` / `<box>` 精确包络（4 轮球体半径 `0.073406 m`，车体/云台/雷达分块盒体）。

| 网格文件 | 三角面数（原始 → 轻量化） | 文件体积 | 减面包围盒最大偏差 |
| :--- | :---: | :---: | :---: |
| `omni_wheel.stl` | 63,912 → **18,000** | 3.13 MB → **0.86 MB** | `0.59 mm` |
| `chassis.stl` | 356,914 → **28,000** | 17.06 MB → **1.33 MB** | `1.04 mm` |
| `lifter_platform.stl` | 1,059,725 → **110,769** | 50.82 MB → **5.28 MB** | `2.10 mm` |
| `gimbal_yaw.stl` | 770,820 → **77,949** | 36.89 MB → **3.72 MB** | `5.02 mm` |
| `gimbal_pitch.stl` | 332,420 → **62,327** | 15.87 MB → **2.97 MB** | `0.07 mm` |

---

## 5. 上位机 Ubuntu ROS2 快速集成步骤

1. **拷贝模型包**：将整个 `new_sentry_description/` 目录拷贝至上位机工作空间 `src/`（或将 `meshes/*.stl` 拷入 `src/pb2025_robot_description/meshes/new_sentry/` 并将 URDF 内 `package://new_sentry_description/meshes/` 替换为 `package://pb2025_robot_description/meshes/new_sentry/`）。
2. **校验 URDF 并导出基础 SDF**：
   ```bash
   check_urdf new_sentry_description/urdf/new_sentry.urdf
   cd new_sentry_description/urdf
   ign sdf -p new_sentry_local.urdf > new_sentry_base.sdf
   ```
3. **合并 SDF 插件与双雷达**：参考 [simulation_robot_lifter_snippet.sdf.xmacro](sdf/simulation_robot_lifter_snippet.sdf.xmacro) 将 `MecanumDrive2`、`JointPositionController`（含 `lifter_joint`、`gimbal_yaw_joint`、`gimbal_pitch_joint`）、`JointStatePublisher` 与两颗 `<xmacro_block name="livox" .../>` 挂载进 `simulation_robot.sdf.xmacro`（整车按 28.0 kg 配重、升降体以上总重 `20.4 kg`，建议在 `<link name="lifter_platform">` 下添加 `<gravity>0</gravity>` 防止悬架下沉）。
4. **添加桥接**：将 [ros_gz_bridge_lifter_snippet.yaml](config/ros_gz_bridge_lifter_snippet.yaml) 合并进 `rmu_gazebo_simulator/config/ros_gz_bridge.yaml`。
5. **对接模拟电控 (`sim_cboard_emulator_node.cpp`)**：按 [joint_limits_and_kinematics.yaml](config/joint_limits_and_kinematics.yaml) 中的 `lifter_cmd_targets`（`0=0.0`, `1=-0.19179`, `2=-0.095895`）斜坡发布到 `/<robot_name>/lifter_joint_cmd_pos`，并从 `/joint_states` 读取 `lifter_joint` 真实物理位移回传 `/lifter_state`。
