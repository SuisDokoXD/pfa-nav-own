#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace gimbal_bridge
{

/// CRC16: poly 0x1021 reflected (0x8408), init 0xFFFF, no final xor.
/// Matches tools::get_crc16() in the aim program and CRC16_Calc() on the C board.
inline uint16_t crc16(const uint8_t * data, std::size_t len)
{
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1) ^ 0x8408U)
                       : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

/// Sentinel meaning "leave the lifter where it is".
constexpr uint8_t LIFTER_NO_CHANGE = 0xFFU;
/// Lifter positions, matching the C board enum.
constexpr uint8_t LIFTER_TOP = 0U;
constexpr uint8_t LIFTER_BOTTOM = 1U;
constexpr uint8_t LIFTER_MIDDLE = 2U;

#pragma pack(push, 1)

/// Host -> C board. 52 bytes (matches Jellyfish master_process.h).
///
/// Layout note:
/// - Offsets 0..48 match the tunnel/lifter protocol;
/// - Offset 49 adds `cmd_seq` (uint8, wraps 0..255, incremented every TX frame);
/// - Offset 50..51 is CRC16 over the first 50 bytes.
struct VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode = 0;  // 0 = no control (nav-only allowed), 1 = control gimbal, 2 = control + fire
  float yaw = 0.0F;
  float yaw_vel = 0.0F;
  float yaw_acc = 0.0F;
  float pitch = 0.0F;
  float pitch_vel = 0.0F;
  float pitch_acc = 0.0F;
  float vx = 0.0F;
  float vy = 0.0F;
  float angle_diff = 0.0F;

  // ---- tunnel / lifter extension ----
  float vw = 0.0F;                               // chassis yaw rate, rad/s (CCW+)
  uint8_t desire_lifter_pos = LIFTER_NO_CHANGE;  // 0 top, 1 bottom, 2 middle, 0xFF no change
  uint8_t tunnel_align_active = 0;               // 1 = request chassis heading alignment
  float tunnel_align_angle_deg = 0.0F;           // target chassis yaw relative to gimbal, deg (CCW+)

  // ---- sequence / CRC ----
  uint8_t cmd_seq = 0;                           // incremented +1 every transmitted packet
  uint16_t crc16 = 0;
};
static_assert(sizeof(VisionToGimbal) == 52, "VisionToGimbal must be 52 bytes");
static_assert(offsetof(VisionToGimbal, vw) == 39, "vw offset must be 39");
static_assert(offsetof(VisionToGimbal, desire_lifter_pos) == 43, "desire_lifter_pos offset must be 43");
static_assert(offsetof(VisionToGimbal, tunnel_align_active) == 44, "tunnel_align_active offset must be 44");
static_assert(offsetof(VisionToGimbal, tunnel_align_angle_deg) == 45, "tunnel_align_angle_deg offset must be 45");
static_assert(offsetof(VisionToGimbal, cmd_seq) == 49, "cmd_seq offset must be 49");
static_assert(offsetof(VisionToGimbal, crc16) == 50, "VisionToGimbal crc16 offset must be 50");

/// C board -> host. 91 bytes (matches Jellyfish master_process.h).
///
/// Layout note:
/// - Offsets 0..58: original vision + tunnel/lifter state;
/// - Offsets 59..82: 24 B iSAM2 / real-robot kinematics feedback;
/// - Offsets 83..88: 6 B auto-aim torque/flags/ack feedback;
/// - Offsets 89..90: CRC16 over the first 89 bytes.
struct GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode = 0;
  float q[4] = {1.0F, 0.0F, 0.0F, 0.0F};  // w x y z (gimbal -> world, x fwd / y left / z up)
  float yaw = 0.0F;
  float yaw_vel = 0.0F;
  float pitch = 0.0F;
  float pitch_vel = 0.0F;
  float bullet_speed = 0.0F;
  uint16_t bullet_count = 0;
  uint16_t projectile_allowance = 0;
  uint16_t current_hp = 0;
  uint16_t current_outpost_hp = 0;
  uint16_t current_base_hp = 0;
  uint8_t game_state = 0;
  uint16_t stage_remain_time = 0;

  // ---- tunnel / lifter feedback ----
  uint8_t lifter_current_pos = LIFTER_NO_CHANGE;  // 0 top, 1 bottom, 2 middle
  uint8_t is_transformable = 1;                   // 1 settled, 0 moving / stowed / jammed
  uint8_t tunnel_yaw_aligned = 0;                 // 1 chassis heading aligned
  float transform_state = 0.0F;                   // 0..100 % (0 = lowest, 100 = highest)

  // ---- iSAM2 / real-robot kinematics feedback (24 B) ----
  float lifter_joint_rad = 0.0F;    // 4-leg mean measured hip angle (rad), 0 = lowest, negative = higher
  float gimbal_rel_yaw_rad = 0.0F;  // gimbal yaw relative to chassis (rad, [-pi, pi], CCW+)
  float chassis_vx_mps = 0.0F;      // chassis-frame forward velocity (m/s, +X)
  float chassis_vy_mps = 0.0F;      // chassis-frame left velocity (m/s, +Y)
  float chassis_wz_radps = 0.0F;    // chassis angular rate (rad/s, CCW+)
  uint32_t mcu_time_us = 0;         // attitude sample timestamp (us, DWT 32-bit wrap)

  // ---- auto-aim feedback (6 B) ----
  int16_t yaw_torque_mNm = 0;       // yaw motor feedback torque (mN·m)
  int16_t pitch_torque_mNm = 0;     // pitch motor feedback torque (mN·m)
  uint8_t flags = 0;                // bit0 link_ok / bit1 yaw_sat / bit2 pitch_sat / bit3 load / bit4 jam / bit5 vision_follow
  uint8_t ack_cmd_seq = 0;          // echo of last valid VisionToGimbal.cmd_seq

  uint16_t crc16 = 0;
};
static_assert(sizeof(GimbalToVision) == 91, "GimbalToVision must be 91 bytes");
static_assert(offsetof(GimbalToVision, lifter_current_pos) == 52, "lifter_current_pos offset must be 52");
static_assert(offsetof(GimbalToVision, transform_state) == 55, "transform_state offset must be 55");
static_assert(offsetof(GimbalToVision, lifter_joint_rad) == 59, "lifter_joint_rad offset must be 59");
static_assert(offsetof(GimbalToVision, gimbal_rel_yaw_rad) == 63, "gimbal_rel_yaw_rad offset must be 63");
static_assert(offsetof(GimbalToVision, chassis_vx_mps) == 67, "chassis_vx_mps offset must be 67");
static_assert(offsetof(GimbalToVision, chassis_vy_mps) == 71, "chassis_vy_mps offset must be 71");
static_assert(offsetof(GimbalToVision, chassis_wz_radps) == 75, "chassis_wz_radps offset must be 75");
static_assert(offsetof(GimbalToVision, mcu_time_us) == 79, "mcu_time_us offset must be 79");
static_assert(offsetof(GimbalToVision, yaw_torque_mNm) == 83, "yaw_torque_mNm offset must be 83");
static_assert(offsetof(GimbalToVision, pitch_torque_mNm) == 85, "pitch_torque_mNm offset must be 85");
static_assert(offsetof(GimbalToVision, flags) == 87, "flags offset must be 87");
static_assert(offsetof(GimbalToVision, ack_cmd_seq) == 88, "ack_cmd_seq offset must be 88");
static_assert(offsetof(GimbalToVision, crc16) == 89, "GimbalToVision crc16 offset must be 89");

#pragma pack(pop)

inline void finalizeTx(VisionToGimbal & p)
{
  p.crc16 = crc16(reinterpret_cast<const uint8_t *>(&p), sizeof(p) - sizeof(p.crc16));
}

inline bool checkRx(const GimbalToVision & p)
{
  if (p.head[0] != 'S' || p.head[1] != 'P') {
    return false;
  }
  return crc16(reinterpret_cast<const uint8_t *>(&p), sizeof(p) - sizeof(p.crc16)) == p.crc16;
}

}  // namespace gimbal_bridge
