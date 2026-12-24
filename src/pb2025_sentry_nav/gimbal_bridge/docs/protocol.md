# C 板串口协议对照表（V2+fric：44 B / 63 B）

> 本文档对应 `gimbal_bridge` 包里的 `include/gimbal_bridge/sp_protocol.hpp`，并与电控仓库 `CwaysY/Jellyfish`（`chassis @ 015d664` 分支）的 `modules/master_machine/master_process.h` **逐字节严格一致**。
> 上行 **63 B < 64 B**（USB FS 单包发送、无拆包/零 ZLP），且由云台板按 DM-IMU 500 Hz 新帧触发（掉线时 50 Hz 兜底心跳），消除 50% 重复帧与时间戳抖动。

## 1. 物理层与帧长

- 接口：USB CDC ACM（`/dev/gimbal` / `/dev/ttyACM0`），小端，`#pragma pack(1)`，IEEE 754 `float32`。
- 上位机 → C 板（`VisionToGimbal`）：**44 字节**（V1 为 52 B）。
- C 板 → 上位机（`GimbalToVision`）：**63 字节**（V2 为 58 B，V1 为 91 B）。
- CRC16：反射多项式 `0x8408`，初值 `0xFFFF`，无终值取反，小端存放在最后 2 字节。

## 2. 下行：`VisionToGimbal`（44 B）

| 偏移 | 字段 | 类型 | 字节 | 说明 |
|---:|---|---|---:|---|
| 0..1 | `head[2]` | u8[2] | 2 | `'S'`, `'P'` (`0x53 0x50`) |
| 2 | `cmd_flags` | u8 | 1 | `bit0..1`: `mode` (0=不控,1=控不开火,2=控并开火,3=标定预留)<br>`bit2..3`: `desire_lifter_pos` (0=顶,1=底,2=中,**3=不动**)<br>`bit4`: `tunnel_align_active` (1=过洞对齐)<br>`bit5..7`: 保留 0 |
| 3..6 | `yaw` | float | 4 | 云台世界系目标 yaw（rad，CCW+） |
| 7..10 | `yaw_vel` | float | 4 | rad/s |
| 11..14 | `yaw_acc` | float | 4 | rad/s² |
| 15..18 | `pitch` | float | 4 | 云台世界系目标 pitch（rad，右手系低头为正） |
| 19..22 | `pitch_vel` | float | 4 | rad/s |
| 23..26 | `pitch_acc` | float | 4 | rad/s² |
| 27..30 | `vx` | float | 4 | 云台枪口系前向速度（m/s） |
| 31..34 | `vy` | float | 4 | 云台枪口系左向速度（m/s） |
| 35..38 | `vw` | float | 4 | 小陀螺角速度（rad/s，CCW+） |
| 39..40 | `tunnel_align_angle_cdeg` | int16 | 2 | 过洞对齐目标角（0.01 deg，`[-18000..+18000]`，CCW+） |
| 41 | `cmd_seq` | u8 | 1 | 每包自增 +1 |
| 42..43 | `crc16` | u16 | 2 | 前 42 字节 CRC16 |

## 3. 上行：`GimbalToVision`（63 B）

| 偏移 | 字段 | 类型 | 字节 | 说明 |
|---:|---|---|---:|---|
| 0..1 | `head[2]` | u8[2] | 2 | `'S'`, `'P'` |
| 2..5 | `yaw` | float | 4 | 世界系累计 yaw（rad，CCW+） |
| 6..9 | `yaw_vel` | float | 4 | 机体 z 轴角速度（rad/s） |
| 10..13 | `pitch` | float | 4 | 世界系 pitch（rad，右手系低头为正） |
| 14..17 | `pitch_vel` | float | 4 | 机体 y 轴角速度（rad/s） |
| 18..21 | `bullet_speed` | float | 4 | 枪口射速（m/s） |
| 22..23 | `bullet_count` | u16 | 2 | 累计发弹数 |
| 24..25 | `projectile_allowance` | u16 | 2 | 剩余发弹量 |
| 26..27 | `current_hp` | u16 | 2 | 当前血量 |
| 28..29 | `current_outpost_hp` | u16 | 2 | 前哨站血量 |
| 30..31 | `current_base_hp` | u16 | 2 | 基地血量 |
| 32 | `game_state` | u8 | 1 | 0~5（4=比赛中） |
| 33..34 | `stage_remain_time` | u16 | 2 | 当前阶段剩余时间（s） |
| 35..36 | `lifter_height_01mm` | u16 | 2 | 四腿实测平均高度（0.1 mm，范围 `0..6553.5 mm`） |
| 37..40 | `gimbal_rel_yaw_rad` | float | 4 | 云台相对底盘机械 yaw（rad，`[-π, π]`，CCW+） |
| 41..42 | `chassis_vx_mms` | int16 | 2 | 底盘系前向速度（mm/s） |
| 43..44 | `chassis_vy_mms` | int16 | 2 | 底盘系左向速度（mm/s） |
| 45..48 | `mcu_time_us` | u32 | 4 | DM-IMU 欧拉角到达时刻（us，DWT 32 位自然回绕） |
| 49..50 | `yaw_torque_mNm` | int16 | 2 | yaw 驱动器反馈力矩（mN·m） |
| 51..52 | `pitch_torque_mNm` | int16 | 2 | pitch 驱动器反馈力矩（mN·m） |
| 53..54 | `status_flags` | u16 | 2 | `bit0` link_ok / `bit1` yaw高力矩 / `bit2` pitch高力矩 / `bit3` 拨弹中 / `bit4` 卡弹 / `bit5` 云台跟视觉 / `bit6` 通信测试请求 / `bit7` 发射遥测有效<br>`bit8..9` mode / `bit10..11` lifter_current_pos (0顶,1底,2中,3未知) / `bit12` is_transformable / `bit13` tunnel_yaw_aligned / `bit14` 摩擦轮使能 / `bit15` 摩擦轮达速 |
| 55 | `ack_cmd_seq` | u8 | 1 | 最近一包校验通过的下行 `cmd_seq` |
| 56..57 | `fric_l_rpm` | int16 | 2 | 左摩擦轮实测转速（rpm，正常发射为负） |
| 58..59 | `fric_r_rpm` | int16 | 2 | 右摩擦轮实测转速（rpm，正常发射为正） |
| 60 | `fric_temp_c` | u8 | 1 | 双摩擦轮较高电机温度（°C） |
| 61..62 | `crc16` | u16 | 2 | 前 61 字节 CRC16 |

## 4. 四元数重构（上位机本地计算）

V2 不再在线上发送冗余的 `q[4]`，上位机由 `(yaw, pitch)`（无横滚，先绕 +y 转 pitch 再绕 +z 转 yaw）重构，与 V1 固件数学完全一致：

```cpp
float cy = std::cos(0.5F * yaw),   sy = std::sin(0.5F * yaw);
float cp = std::cos(0.5F * pitch), sp = std::sin(0.5F * pitch);
q = {cy * cp, -sy * sp, cy * sp, sy * cp};  // w, x, y, z
```

## 5. 跨端 CRC16 校验向量（与 `Jellyfish` `crc16.c` 实测一致）

- **TX (44 B)** `CRC16 = 0xD6EE`：
  `53 50 16 00 00 00 3F 00 00 80 3F 00 00 00 C0 CD CC CC 3D 00 00 80 3E 00 00 00 BF 00 00 A0 3F 00 00 00 BF 00 00 40 40 53 EE 2A EE D6`
- **RX (63 B 实机抓包)** `CRC16 = 0x76D5`：
  `53 50 99 FB 84 C2 00 B0 25 3C D7 B2 0A 3E 00 00 74 BB 00 00 00 00 00 00 00 00 00 00 00 00 00 00 04 00 00 CA 02 11 7C 46 C0 00 00 00 00 F6 17 70 7B FE FF 02 00 80 05 48 00 00 00 00 19 D5 76`
