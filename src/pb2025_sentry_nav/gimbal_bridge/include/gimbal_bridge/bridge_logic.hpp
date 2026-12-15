#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "gimbal_bridge/sp_protocol.hpp"

namespace gimbal_bridge
{

/// Returns value when finite, otherwise fallback (default 0.0F).
inline float sanitizeFiniteFloat(double value, float fallback = 0.0F)
{
  return std::isfinite(value) ? static_cast<float>(value) : fallback;
}

/// Sanitizes an aim mode encoded as a double into uint8_t [0, 255].
inline uint8_t sanitizeModeByte(double value, uint8_t fallback = 0U)
{
  if (!std::isfinite(value)) {
    return fallback;
  }
  const double clamped = std::clamp(value, 0.0, 255.0);
  return static_cast<uint8_t>(clamped);
}

/// Converts transform_state (0..100 %) to centi-units safely without float->int UB.
inline int32_t sanitizeTransformStateCenti(float transform_state)
{
  if (!std::isfinite(transform_state)) {
    return 0;
  }
  const float scaled = std::clamp(transform_state * 100.0F, -1000000.0F, 1000000.0F);
  return static_cast<int32_t>(scaled);
}

/// Snapshot of latest ROS command inputs held by GimbalBridge.
struct BridgeCommandState
{
  float vx = 0.0F;
  float vy = 0.0F;
  float vw = 0.0F;
  bool has_cmd_vel = false;
  double cmd_vel_age_sec = 0.0;

  float yaw = 0.0F;
  float pitch = 0.0F;
  uint8_t mode = 0U;
  bool enable = true;

  uint8_t lifter_cmd = LIFTER_NO_CHANGE;

  uint8_t align_active = 0U;
  float align_angle_deg = 0.0F;
  bool has_align = false;
  double align_age_sec = 0.0;

  /// Reset motion & alignment commands safely (e.g. on serial disconnect/reconnect).
  /// Leaves lifter_cmd at LIFTER_NO_CHANGE so the physical robot never raises blindly.
  void resetForReconnect(uint8_t default_mode)
  {
    vx = 0.0F;
    vy = 0.0F;
    vw = 0.0F;
    has_cmd_vel = false;
    cmd_vel_age_sec = 0.0;
    yaw = 0.0F;
    pitch = 0.0F;
    mode = default_mode;
    lifter_cmd = LIFTER_NO_CHANGE;
    align_active = 0U;
    align_angle_deg = 0.0F;
    has_align = false;
    align_age_sec = 0.0;
  }
};

struct TxSafetyConfig
{
  double cmd_vel_timeout_sec = 0.5;
  double tunnel_align_timeout_sec = 1.0;
};

/// Build a CRC-finalized 52-byte VisionToGimbal frame with timeout & finiteness guards.
inline VisionToGimbal buildSafeTxFrame(
  const BridgeCommandState & state, const TxSafetyConfig & cfg, uint8_t cmd_seq)
{
  VisionToGimbal tx;
  const bool cmd_vel_stale =
    state.has_cmd_vel && cfg.cmd_vel_timeout_sec > 0.0 &&
    state.cmd_vel_age_sec > cfg.cmd_vel_timeout_sec;
  const bool align_stale =
    state.has_align && cfg.tunnel_align_timeout_sec > 0.0 &&
    state.align_age_sec > cfg.tunnel_align_timeout_sec;

  tx.mode = state.enable ? state.mode : 0U;
  tx.yaw = sanitizeFiniteFloat(state.yaw);
  tx.pitch = sanitizeFiniteFloat(state.pitch);

  const bool vel_finite =
    std::isfinite(state.vx) && std::isfinite(state.vy) && std::isfinite(state.vw);
  if (cmd_vel_stale || !vel_finite) {
    tx.vx = 0.0F;
    tx.vy = 0.0F;
    tx.vw = 0.0F;
  } else {
    tx.vx = state.vx;
    tx.vy = state.vy;
    tx.vw = state.vw;
  }

  tx.desire_lifter_pos = state.lifter_cmd;

  if (align_stale || state.align_active == 0U || !std::isfinite(state.align_angle_deg)) {
    tx.tunnel_align_active = 0U;
    tx.tunnel_align_angle_deg = 0.0F;
  } else {
    tx.tunnel_align_active = 1U;
    tx.tunnel_align_angle_deg = state.align_angle_deg;
  }

  tx.cmd_seq = cmd_seq;
  finalizeTx(tx);
  return tx;
}

/// Build a safe shutdown/idle frame (zero velocity, align off, lifter untouched).
inline VisionToGimbal buildSafeStopFrame(uint8_t cmd_seq)
{
  VisionToGimbal tx;
  tx.mode = 0U;
  tx.vx = 0.0F;
  tx.vy = 0.0F;
  tx.vw = 0.0F;
  tx.desire_lifter_pos = LIFTER_NO_CHANGE;
  tx.tunnel_align_active = 0U;
  tx.tunnel_align_angle_deg = 0.0F;
  tx.cmd_seq = cmd_seq;
  finalizeTx(tx);
  return tx;
}

/// Extract all valid 91-byte GimbalToVision frames from an accumulating byte buffer.
/// Handles leading noise, false 'S','P' headers inside payloads, sticky back-to-back
/// frames, and split trailing frames cleanly without dropping partial tail bytes.
inline std::size_t extractValidRxFrames(
  std::vector<uint8_t> & acc, std::vector<GimbalToVision> & out_frames,
  std::size_t max_backlog_bytes = 8192U)
{
  std::size_t parsed = 0U;
  std::size_t i = 0U;
  constexpr std::size_t kFrameSize = sizeof(GimbalToVision);

  while (i + kFrameSize <= acc.size()) {
    if (acc[i] != 'S' || acc[i + 1U] != 'P') {
      ++i;
      continue;
    }
    GimbalToVision frame;
    std::memcpy(&frame, acc.data() + i, kFrameSize);
    if (checkRx(frame)) {
      out_frames.push_back(frame);
      ++parsed;
      i += kFrameSize;
    } else {
      ++i;
    }
  }

  if (i > 0U) {
    acc.erase(acc.begin(), acc.begin() + static_cast<std::ptrdiff_t>(i));
  }
  if (acc.size() > max_backlog_bytes) {
    // Keep only the last (kFrameSize - 1) bytes so a split valid frame at the tail survives.
    const std::size_t keep = std::min(acc.size(), kFrameSize - 1U);
    acc.erase(acc.begin(), acc.end() - static_cast<std::ptrdiff_t>(keep));
  }
  return parsed;
}

}  // namespace gimbal_bridge
