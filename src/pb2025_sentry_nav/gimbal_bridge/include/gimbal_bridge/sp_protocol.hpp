#pragma once

#include <algorithm>
#include <cmath>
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

/// ROS-level sentinel meaning "leave the lifter where it is" (unchanged for downstream nodes).
constexpr uint8_t LIFTER_NO_CHANGE = 0xFFU;
/// Lifter positions, matching the C board enum.
constexpr uint8_t LIFTER_TOP = 0U;
constexpr uint8_t LIFTER_BOTTOM = 1U;
constexpr uint8_t LIFTER_MIDDLE = 2U;
/// Wire-level 2-bit encoding for "no change / unknown" in V2 cmd_flags / status_flags.
constexpr uint8_t LIFTER_WIRE_NO_CHANGE = 3U;

/// V2 status_flags bit definitions (matches Jellyfish master_process.h).
constexpr uint16_t STATUS_LINK_OK_BIT = (1U << 0);
constexpr uint16_t STATUS_YAW_SAT_BIT = (1U << 1);
constexpr uint16_t STATUS_PITCH_SAT_BIT = (1U << 2);
constexpr uint16_t STATUS_LOADER_ACTIVE_BIT = (1U << 3);
constexpr uint16_t STATUS_JAMMED_BIT = (1U << 4);
constexpr uint16_t STATUS_VISION_FOLLOW_BIT = (1U << 5);
constexpr uint16_t STATUS_COMM_TEST_REQ_BIT = (1U << 6);
constexpr uint16_t STATUS_LAUNCH_VALID_BIT = (1U << 7);
constexpr uint16_t STATUS_MODE_SHIFT = 8U;
constexpr uint16_t STATUS_LIFTER_POS_SHIFT = 10U;
constexpr uint16_t STATUS_TRANSFORMABLE_BIT = (1U << 12);
constexpr uint16_t STATUS_TUNNEL_ALIGNED_BIT = (1U << 13);
constexpr uint16_t STATUS_FRIC_ON_BIT = (1U << 14);
constexpr uint16_t STATUS_FRIC_READY_BIT = (1U << 15);

inline uint8_t encodeLifterWireBits(uint8_t ros_pos)
{
  return (ros_pos <= LIFTER_MIDDLE) ? ros_pos : LIFTER_WIRE_NO_CHANGE;
}

inline uint8_t packCmdFlags(uint8_t mode, uint8_t ros_lifter_pos, bool tunnel_align_active)
{
  const uint8_t mode_bits = static_cast<uint8_t>(mode & 0x03U);
  const uint8_t lifter_bits = static_cast<uint8_t>((encodeLifterWireBits(ros_lifter_pos) & 0x03U) << 2);
  const uint8_t align_bit = tunnel_align_active ? 0x10U : 0x00U;
  return static_cast<uint8_t>(mode_bits | lifter_bits | align_bit);
}

inline uint16_t packStatusFlags(
  uint8_t low_flags, uint8_t gimbal_mode, uint8_t lifter_pos, bool transformable,
  bool tunnel_yaw_aligned)
{
  return static_cast<uint16_t>(
    (static_cast<uint16_t>(low_flags) & 0x00FFU) |
    ((static_cast<uint16_t>(gimbal_mode) & 0x03U) << STATUS_MODE_SHIFT) |
    ((static_cast<uint16_t>(lifter_pos) & 0x03U) << STATUS_LIFTER_POS_SHIFT) |
    (transformable ? STATUS_TRANSFORMABLE_BIT : 0U) |
    (tunnel_yaw_aligned ? STATUS_TUNNEL_ALIGNED_BIT : 0U));
}

/// Wrap angle (deg) to [-180, 180] and encode as signed 0.01 deg (int16_t).
inline int16_t encodeAngleCdeg(float deg)
{
  if (!std::isfinite(deg)) {
    return 0;
  }
  const float wrapped = std::remainder(deg, 360.0F);
  const float scaled = std::clamp(wrapped * 100.0F, -18000.0F, 18000.0F);
  return static_cast<int16_t>(std::lround(scaled));
}

struct QuatWXYZ
{
  float w = 1.0F;
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
};

/// Reconstruct gimbal->world quaternion (no roll) from (yaw_rad, pitch_rad),
/// matching the V1 MCU formula bit-for-bit: first pitch about +y (down+), then yaw about +z (CCW+).
inline QuatWXYZ reconstructGimbalQuat(float yaw_rad, float pitch_rad)
{
  if (!std::isfinite(yaw_rad) || !std::isfinite(pitch_rad)) {
    return {};
  }
  const float half_yaw = 0.5F * yaw_rad;
  const float half_pitch = 0.5F * pitch_rad;
  const float cy = std::cos(half_yaw);
  const float sy = std::sin(half_yaw);
  const float cp = std::cos(half_pitch);
  const float sp = std::sin(half_pitch);
  return {cy * cp, -sy * sp, cy * sp, sy * cp};
}

#pragma pack(push, 1)

/// Host -> C board (V2). 44 bytes (matches Jellyfish master_process.h).
struct VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t cmd_flags = packCmdFlags(0U, LIFTER_NO_CHANGE, false);  // b0..1 mode, b2..3 lifter, b4 align
  float yaw = 0.0F;
  float yaw_vel = 0.0F;
  float yaw_acc = 0.0F;
  float pitch = 0.0F;
  float pitch_vel = 0.0F;
  float pitch_acc = 0.0F;
  float vx = 0.0F;
  float vy = 0.0F;
  float vw = 0.0F;                     // chassis yaw rate, rad/s (CCW+)
  int16_t tunnel_align_angle_cdeg = 0; // target chassis yaw rel gimbal, 0.01 deg ([-18000..+18000], CCW+)
  uint8_t cmd_seq = 0;                 // incremented +1 every transmitted packet
  uint16_t crc16 = 0;

  uint8_t mode() const { return static_cast<uint8_t>(cmd_flags & 0x03U); }
  uint8_t lifterWirePos() const { return static_cast<uint8_t>((cmd_flags >> 2) & 0x03U); }
  bool tunnelAlignActive() const { return (cmd_flags & 0x10U) != 0U; }
  float tunnelAlignAngleDeg() const { return static_cast<float>(tunnel_align_angle_cdeg) * 0.01F; }
};
static_assert(sizeof(VisionToGimbal) == 44, "VisionToGimbal must be 44 bytes (V2)");
static_assert(offsetof(VisionToGimbal, cmd_flags) == 2, "cmd_flags offset must be 2");
static_assert(offsetof(VisionToGimbal, yaw) == 3, "yaw offset must be 3");
static_assert(offsetof(VisionToGimbal, vx) == 27, "vx offset must be 27");
static_assert(offsetof(VisionToGimbal, vw) == 35, "vw offset must be 35");
static_assert(offsetof(VisionToGimbal, tunnel_align_angle_cdeg) == 39, "tunnel_align_angle_cdeg offset must be 39");
static_assert(offsetof(VisionToGimbal, cmd_seq) == 41, "cmd_seq offset must be 41");
static_assert(offsetof(VisionToGimbal, crc16) == 42, "VisionToGimbal crc16 offset must be 42");

/// C board -> host (V2+fric). 63 bytes (< 64 B USB FS single packet, zero ZLP).
struct GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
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
  uint16_t lifter_height_01mm = 0;    // 4-leg mean measured height, 0.1 mm (0..6553.5 mm)
  float gimbal_rel_yaw_rad = 0.0F;    // gimbal yaw relative to chassis (rad, [-pi, pi], CCW+)
  int16_t chassis_vx_mms = 0;         // chassis-frame forward velocity (mm/s, +X)
  int16_t chassis_vy_mms = 0;         // chassis-frame left velocity (mm/s, +Y)
  uint32_t mcu_time_us = 0;           // DM-IMU euler arrival timestamp (us, DWT 32-bit wrap)
  int16_t yaw_torque_mNm = 0;         // yaw motor feedback torque (mN·m)
  int16_t pitch_torque_mNm = 0;       // pitch motor feedback torque (mN·m)
  uint16_t status_flags = 0;          // b0..7 low flags, b8..9 mode, b10..11 lifter_pos, b12 xfm, b13 aligned, b14..15 fric
  uint8_t ack_cmd_seq = 0;            // echo of last valid VisionToGimbal.cmd_seq
  int16_t fric_l_rpm = 0;             // left friction wheel speed (rpm, negative in normal firing)
  int16_t fric_r_rpm = 0;             // right friction wheel speed (rpm, positive in normal firing)
  uint8_t fric_temp_c = 0;            // max motor temperature of both friction wheels (deg C)
  uint16_t crc16 = 0;

  uint8_t lowFlags() const { return static_cast<uint8_t>(status_flags & 0x00FFU); }
  uint8_t gimbalMode() const { return static_cast<uint8_t>((status_flags >> STATUS_MODE_SHIFT) & 0x03U); }
  uint8_t lifterCurrentPos() const
  {
    return static_cast<uint8_t>((status_flags >> STATUS_LIFTER_POS_SHIFT) & 0x03U);
  }
  bool isTransformable() const { return (status_flags & STATUS_TRANSFORMABLE_BIT) != 0U; }
  bool tunnelYawAligned() const { return (status_flags & STATUS_TUNNEL_ALIGNED_BIT) != 0U; }
  bool isLaunchValid() const { return (status_flags & STATUS_LAUNCH_VALID_BIT) != 0U; }
  bool isFricOn() const { return (status_flags & STATUS_FRIC_ON_BIT) != 0U; }
  bool isFricReady() const { return (status_flags & STATUS_FRIC_READY_BIT) != 0U; }
  float lifterHeightMeters() const { return static_cast<float>(lifter_height_01mm) * 1.0e-4F; }
  float chassisVxMps() const { return static_cast<float>(chassis_vx_mms) * 1.0e-3F; }
  float chassisVyMps() const { return static_cast<float>(chassis_vy_mms) * 1.0e-3F; }
};
static_assert(sizeof(GimbalToVision) == 63, "GimbalToVision must be 63 bytes (V2+fric, single USB FS packet)");
static_assert(offsetof(GimbalToVision, yaw) == 2, "yaw offset must be 2");
static_assert(offsetof(GimbalToVision, game_state) == 32, "game_state offset must be 32");
static_assert(offsetof(GimbalToVision, lifter_height_01mm) == 35, "lifter_height_01mm offset must be 35");
static_assert(offsetof(GimbalToVision, gimbal_rel_yaw_rad) == 37, "gimbal_rel_yaw_rad offset must be 37");
static_assert(offsetof(GimbalToVision, chassis_vx_mms) == 41, "chassis_vx_mms offset must be 41");
static_assert(offsetof(GimbalToVision, chassis_vy_mms) == 43, "chassis_vy_mms offset must be 43");
static_assert(offsetof(GimbalToVision, mcu_time_us) == 45, "mcu_time_us offset must be 45");
static_assert(offsetof(GimbalToVision, yaw_torque_mNm) == 49, "yaw_torque_mNm offset must be 49");
static_assert(offsetof(GimbalToVision, pitch_torque_mNm) == 51, "pitch_torque_mNm offset must be 51");
static_assert(offsetof(GimbalToVision, status_flags) == 53, "status_flags offset must be 53");
static_assert(offsetof(GimbalToVision, ack_cmd_seq) == 55, "ack_cmd_seq offset must be 55");
static_assert(offsetof(GimbalToVision, fric_l_rpm) == 56, "fric_l_rpm offset must be 56");
static_assert(offsetof(GimbalToVision, fric_r_rpm) == 58, "fric_r_rpm offset must be 58");
static_assert(offsetof(GimbalToVision, fric_temp_c) == 60, "fric_temp_c offset must be 60");
static_assert(offsetof(GimbalToVision, crc16) == 61, "GimbalToVision crc16 offset must be 61");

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
