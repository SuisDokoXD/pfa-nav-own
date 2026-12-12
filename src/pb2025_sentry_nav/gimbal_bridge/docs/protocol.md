# C 板串口协议对照表（水母哨兵统一版：52 B / 91 B）

> 本文档对应 `gimbal_bridge` 包里的 `include/gimbal_bridge/sp_protocol.hpp`，并与电控仓库 `CwaysY/Jellyfish`（`chassis` / `nav` 分支）的 `modules/master_machine/master_process.h` **逐字节严格一致**。
> 同时覆盖导航（过洞/升降/iSAM2 实测反馈）与自瞄（追击前馈/力矩/状态位/`cmd_seq`）。

---

## 1. 物理层

| 项 | 值 |
|---|---|
| 接口 | USB CDC ACM（`/dev/ttyACM0`） |
| 波特率 | 115200（虚拟，实际速率由 USB 决定） |
| 数据格式 | 8N1，无流控 |
| 字节序 | **小端**（STM32 与 x86 一致） |
| float | IEEE 754 单精度，4 字节 |
| 结构体 | `#pragma pack(1)`，无填充 |

两个方向的帧长**不同**，必须按各自的 `sizeof` 收发：

- 上位机 → C 板：**52 字节**
- C 板 → 上位机：**91 字节**

---

## 2. 上位机 → C 板：`VisionToGimbal`（52 字节）

| 偏移 | 字段 | 类型 | 大小 | 说明 |
|---:|---|---|---:|---|
| 0 | `head[0]` | uint8 | 1 | 固定 `'S'` = 0x53 |
| 1 | `head[1]` | uint8 | 1 | 固定 `'P'` = 0x50 |
| 2 | `mode` | uint8 | 1 | 0=不控云台不开火（允许纯导航底盘受控） 1=控云台不开火 2=控云台并开火 |
| 3 | `yaw` | float32 | 4 | 云台世界系偏航目标角，弧度（俯视逆时针为正） |
| 7 | `yaw_vel` | float32 | 4 | 偏航角速度前馈，rad/s |
| 11 | `yaw_acc` | float32 | 4 | 偏航角加速度前馈，rad/s² |
| 15 | `pitch` | float32 | 4 | 云台俯仰目标角，弧度（右手系低头为正） |
| 19 | `pitch_vel` | float32 | 4 | 俯仰角速度前馈，rad/s |
| 23 | `pitch_acc` | float32 | 4 | 俯仰角加速度前馈，rad/s² |
| 27 | `vx` | float32 | 4 | 云台枪口系前向速度，m/s |
| 31 | `vy` | float32 | 4 | 云台枪口系左向速度，m/s |
| 35 | `angle_diff` | float32 | 4 | 旧版导航转向角差，弧度（常规自瞄与新版导航发 0） |
| **39** | **`vw`** | float32 | 4 | 小陀螺目标角速度，rad/s（CCW+，0=停转不自旋） |
| **43** | **`desire_lifter_pos`** | uint8 | 1 | 升降目标：0=顶 1=底 2=中，**255=保持不变** |
| **44** | **`tunnel_align_active`** | uint8 | 1 | 请求过洞底盘航向对齐，1=请求 |
| **45** | **`tunnel_align_angle_deg`** | float32 | 4 | 过洞对齐目标角（底盘目标相对云台朝向，deg，CCW+） |
| **49** | **`cmd_seq`** | uint8 | 1 | **新增** 指令序号，每发一包自增 +1（自然回绕），下位机用 `ack_cmd_seq` 回执 |
| **50** | `crc16` | uint16 | 2 | **偏移变更**（原 49）前 50 字节的 CRC |
| | | | **52** | |

**安全约定**：`desire_lifter_pos = 255` 表示"不要动升降"，上电与急停时应保持该值；断发超过 200 ms 电控自动回退安全/手动状态。

---

## 3. C 板 → 上位机：`GimbalToVision`（91 字节）

| 偏移 | 字段 | 类型 | 大小 | 说明 |
|---:|---|---|---:|---|
| 0 | `head[0]` | uint8 | 1 | `'S'` |
| 1 | `head[1]` | uint8 | 1 | `'P'` |
| 2 | `mode` | uint8 | 1 | C 板当前模式 |
| 3 | `q[4]` | float32×4 | 16 | 云台系→世界系四元数，顺序 **w x y z**（不含横滚） |
| 19 | `yaw` | float32 | 4 | 世界系累计偏航角，弧度（CCW+） |
| 23 | `yaw_vel` | float32 | 4 | 机体 z 轴偏航角速度，rad/s |
| 27 | `pitch` | float32 | 4 | 世界系俯仰角，弧度（右手系低头为正） |
| 31 | `pitch_vel` | float32 | 4 | 机体 y 轴俯仰角速度，rad/s |
| 35 | `bullet_speed` | float32 | 4 | 弹速，m/s |
| 39 | `bullet_count` | uint16 | 2 | 累计发弹数 |
| 41 | `projectile_allowance` | uint16 | 2 | 剩余允许发弹量 |
| 43 | `current_hp` | uint16 | 2 | 当前血量 |
| 45 | `current_outpost_hp` | uint16 | 2 | 前哨站血量 |
| 47 | `current_base_hp` | uint16 | 2 | 基地血量 |
| 49 | `game_state` | uint8 | 1 | 0未开始 1准备 2自检 3倒计时 4比赛中 5结算 |
| 50 | `stage_remain_time` | uint16 | 2 | 当前阶段剩余，秒 |
| **52** | **`lifter_current_pos`** | uint8 | 1 | 当前档位：0=顶 1=底 2=中 |
| **53** | **`is_transformable`** | uint8 | 1 | 1=升降已到位且趋稳；0=正在升降或未进入 ACTIVE |
| **54** | **`tunnel_yaw_aligned`** | uint8 | 1 | 1=过洞底盘航向对齐完成 |
| **55** | **`transform_state`** | float32 | 4 | 归一化高度进度，0~100%（0=最低，100=最高） |
| **59** | **`lifter_joint_rad`** | float32 | 4 | 四腿髋角实测均值（rad，0=最低，负=升高） |
| **63** | **`gimbal_rel_yaw_rad`** | float32 | 4 | 云台相对底盘机械 yaw（rad，`[-π, π]`，CCW+） |
| **67** | **`chassis_vx_mps`** | float32 | 4 | 底盘系前向速度（m/s，前 +X） |
| **71** | **`chassis_vy_mps`** | float32 | 4 | 底盘系左向速度（m/s，左 +Y） |
| **75** | **`chassis_wz_radps`** | float32 | 4 | 底盘角速度（rad/s，CCW+） |
| **79** | **`mcu_time_us`** | uint32 | 4 | 姿态欧拉角到达时刻（us，DWT 32 位自然回绕） |
| **83** | **`yaw_torque_mNm`** | int16 | 2 | yaw 电机反馈力矩（mN·m） |
| **85** | **`pitch_torque_mNm`** | int16 | 2 | pitch 电机反馈力矩（mN·m） |
| **87** | **`flags`** | uint8 | 1 | bit0 链路在线 / bit1 yaw 高力矩 / bit2 pitch 高力矩 / bit3 拨弹中 / bit4 卡弹 / bit5 云台跟视觉 |
| **88** | **`ack_cmd_seq`** | uint8 | 1 | 最近一包校验通过的下行 `cmd_seq` 回执 |
| **89** | `crc16` | uint16 | 2 | **偏移变更**（原 59）前 89 字节的 CRC |
| | | | **91** | |

`q[4]` 顺序是 **w x y z**。由四元数求偏航角：

```c
yaw = 2.0f * atan2f(q[3], q[0]);   // q[3]=z, q[0]=w
```

---

## 4. CRC16

多项式 `0x1021`（反射形式 `0x8408`），初值 `0xFFFF`，**无最终取反**。

```c
uint16_t crc16(const uint8_t * data, uint32_t len)
{
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; ++i) {
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0x8408U)
                             : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}
```

**计算范围**：整帧去掉末尾 2 字节 CRC。

**存放顺序**：小端，`buf[N-2]` 是低字节，`buf[N-1]` 是高字节。

校验：

```c
uint16_t got = (uint16_t)(buf[N-2] | (buf[N-1] << 8));
if (crc16(buf, N - 2) != got) { /* 丢弃该帧 */ }
```

参考测试向量（可用于验证移植是否正确）：

| 输入 | 输出 |
|---|---|
| 空（长度 0） | `0xFFFF` |
| `"S"` | `0x6F99` |
| `"SP"` | `0x5BA2` |
| `"SP"` + 37 个 0x00（共 39 字节） | `0x3FFA` |

---

## 5. 与旧版的差异（改固件时重点看这里）

| 项 | 旧版（51/61） | 统一版（52/91） | 影响 |
|---|---|---|---|
| `VisionToGimbal` 大小 | 51 | **52** | 收包长度为 52，偏移 49 新增 `cmd_seq` |
| `GimbalToVision` 大小 | 61 | **91** | 发包长度为 91，追加 24 B iSAM2 + 6 B 自瞄字段 |
| `VisionToGimbal.crc16` 偏移 | 49 | **50** | CRC 覆盖前 50 字节 |
| `GimbalToVision.crc16` 偏移 | 59 | **89** | CRC 覆盖前 89 字节 |
| 前 49 / 59 字节 | — | **完全不变** | 原有字段偏移没动 |

**只算旧版 51 / 61 字节的两端会一帧都收不到**，因为长度和 CRC 位置都对不上。

---

## 6. ROS 2 话题映射（`gimbal_bridge_node`）

| 方向 | 话题 | 类型 | 对应字段 |
|---|---|---|---|
| 订阅 | `/cmd_vel` | `geometry_msgs/Twist` | `linear.x/y -> vx/vy`, `angular.z -> vw` |
| 订阅 | `/gimbal_aim` | `geometry_msgs/Vector3` | `x -> yaw`, `y -> pitch`, `z -> mode` |
| 订阅 | `/lifter_cmd` | `std_msgs/UInt8` | `data -> desire_lifter_pos`（0 顶 / 1 底 / 2 中 / 255 不动） |
| 订阅 | `/tunnel_align` | `geometry_msgs/Vector3` | `x -> tunnel_align_angle_deg`, `y != 0 -> tunnel_align_active` |
| 订阅 | `/auto_aim_enable` | `std_msgs/Bool` | `false` 时强制 `mode=0` |
| 发布 | `/gimbal_state` | `sensor_msgs/Imu` | `orientation=q`, `angular_velocity=[yaw_vel, pitch_vel, mode]` |
| 发布 | `/lifter_state` | `std_msgs/Int32MultiArray` | `[lifter_current_pos, is_transformable, transform_state*100, tunnel_yaw_aligned]` |
| 发布 | `/chassis_odom_twist` | `geometry_msgs/TwistStamped` | `chassis_vx_mps`, `chassis_vy_mps`, `chassis_wz_radps`（`base_footprint`） |
| 发布 | `/gimbal_rel_yaw` | `std_msgs/Float32` | `gimbal_rel_yaw_rad`（rad，CCW+） |
| 发布 | `/lifter_joint_rad` | `std_msgs/Float32` | `lifter_joint_rad`（rad，四腿实测均值） |
| 发布 | `/mcu_feedback_flags` | `std_msgs/UInt8` | `flags`（bit0 链路在线 / bit5 云台跟视觉） |
| 发布 | `/gimbal_rx_hz` | `std_msgs/Float32` | C 板实际接收帧率（Hz） |

---

## 7. 联调验证步骤

1. **单向**：只让 C 板发，上位机看能否稳定解析出 `yaw`、`q`、`lifter_current_pos`
2. **CRC**：故意改坏一个字节，确认两端都丢弃
3. **字段映射**：上位机发 `desire_lifter_pos=1`，C 板回 `lifter_current_pos=1` 且 `transform_state` 从 0 涨到 100
4. **安全值**：发 `desire_lifter_pos=255`，确认升降不动
5. **全零复位**：断开发送后 C 板应在 1 秒内回到 `mode=0` 的静止状态
