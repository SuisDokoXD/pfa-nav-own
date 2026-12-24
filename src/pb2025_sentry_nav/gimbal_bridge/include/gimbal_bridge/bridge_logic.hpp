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

/// Converts normalized lifter height (%) to centi-units safely without float->int UB.
inline int32_t sanitizeTransformStateCenti(float transform_state)
{
  if (!std::isfinite(transform_state)) {
    return 0;
  }
  const float scaled = std::clamp(transform_state * 100.0F, -1000000.0F, 1000000.0F);
  return static_cast<int32_t>(scaled);
}

/// Converts measured chassis height (m) into normalized 0..100 % over [h_min_m, h_max_m].
inline float computeLifterPercent(float height_m, float h_min_m, float h_max_m)
{
  if (!std::isfinite(height_m) || !std::isfinite(h_min_m) || !std::isfinite(h_max_m)) {
    return 0.0F;
  }
  const float span = h_max_m - h_min_m;
  if (span <= 1.0e-6F) {
    return 0.0F;
  }
  return std::clamp((height_m - h_min_m) / span, 0.0F, 1.0F) * 100.0F;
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

/// Build a CRC-finalized 44-byte V2 VisionToGimbal frame with timeout & finiteness guards.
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

  const uint8_t mode = state.enable ? state.mode : 0U;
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

  bool align_active = false;
  if (align_stale || state.align_active == 0U || !std::isfinite(state.align_angle_deg)) {
    tx.tunnel_align_angle_cdeg = 0;
  } else {
    align_active = true;
    tx.tunnel_align_angle_cdeg = encodeAngleCdeg(state.align_angle_deg);
  }

  tx.cmd_flags = packCmdFlags(mode, state.lifter_cmd, align_active);
  tx.cmd_seq = cmd_seq;
  finalizeTx(tx);
  return tx;
}

/// Build a safe shutdown/idle frame (zero velocity, align off, lifter untouched).
inline VisionToGimbal buildSafeStopFrame(uint8_t cmd_seq)
{
  VisionToGimbal tx;
  tx.cmd_flags = packCmdFlags(0U, LIFTER_NO_CHANGE, false);
  tx.vx = 0.0F;
  tx.vy = 0.0F;
  tx.vw = 0.0F;
  tx.tunnel_align_angle_cdeg = 0;
  tx.cmd_seq = cmd_seq;
  finalizeTx(tx);
  return tx;
}

/// Extract all valid 63-byte V2+fric GimbalToVision frames from an accumulating byte buffer.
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

struct LifterFilterConfig
{
  /// Suppress same-posture vibration dropouts shorter than this (<=0 disables filter completely).
  double chatter_debounce_sec = 0.30;
  /// Immediately report moving (xfm=0) if transform_state shifts >= this many % from settled value.
  float move_pct_thresh = 6.0F;
  /// Require raw_xfm==1 continuously for this long before declaring a real lift settled.
  double settle_confirm_sec = 0.05;
  /// Auto-unlock to xfm=1 if raw_xfm==0 while transform_state stays motionless for this long (<=0 disables).
  double stationary_unfreeze_sec = 2.0;
  /// Max transform_state fluctuation (%) considered motionless for stationary_unfreeze_sec.
  float still_pct_band = 2.0F;
};

/// Suppresses high-frequency wheel-vibration chatter on C-board `is_transformable` while
/// preserving zero-latency detection of real lift strokes (posture change or >=6% travel)
/// and preventing permanent perception freeze when stowed/unpowered at startup.
class LifterTransformableFilter
{
public:
  explicit LifterTransformableFilter(const LifterFilterConfig & cfg = {}) : cfg_(cfg) {}

  void setConfig(const LifterFilterConfig & cfg) { cfg_ = cfg; }

  void reset()
  {
    initialized_ = false;
    filtered_xfm_ = true;
    stationary_unfrozen_ = false;
    settled_pos_ = LIFTER_NO_CHANGE;
    settled_pct_ = 0.0F;
    zero_since_sec_ = -1.0;
    one_since_sec_ = -1.0;
    still_since_sec_ = -1.0;
    still_anchor_pct_ = 0.0F;
  }

  bool update(double now_sec, uint8_t raw_pos, bool raw_xfm, float raw_pct)
  {
    if (cfg_.chatter_debounce_sec <= 0.0) {
      filtered_xfm_ = raw_xfm;
      stationary_unfrozen_ = false;
      return raw_xfm;
    }

    const float pct = std::isfinite(raw_pct) ? raw_pct : settled_pct_;

    if (!initialized_) {
      initialized_ = true;
      filtered_xfm_ = raw_xfm;
      stationary_unfrozen_ = false;
      settled_pos_ = raw_pos;
      settled_pct_ = pct;
      zero_since_sec_ = raw_xfm ? -1.0 : now_sec;
      one_since_sec_ = -1.0;
      still_since_sec_ = now_sec;
      still_anchor_pct_ = pct;
      return filtered_xfm_;
    }

    if (filtered_xfm_) {
      if (raw_xfm) {
        settled_pos_ = raw_pos;
        settled_pct_ = pct;
        zero_since_sec_ = -1.0;
        stationary_unfrozen_ = false;
      } else {
        if (zero_since_sec_ < 0.0 || now_sec < zero_since_sec_) {
          zero_since_sec_ = now_sec;
        }
        const bool pos_changed = (raw_pos != settled_pos_);
        const bool pct_moved = std::fabs(pct - settled_pct_) >= cfg_.move_pct_thresh;
        // Once auto-unfrozen while parked/stowed with raw_xfm=0 continuously, do NOT re-freeze
        // on held_long (which would create a 2.0s/0.3s sawtooth); only real motion re-arms freeze.
        const bool held_long =
          !stationary_unfrozen_ && (now_sec - zero_since_sec_) >= cfg_.chatter_debounce_sec;
        if (pos_changed || pct_moved || held_long) {
          filtered_xfm_ = false;
          stationary_unfrozen_ = false;
          one_since_sec_ = -1.0;
          still_since_sec_ = now_sec;
          still_anchor_pct_ = pct;
          settled_pos_ = raw_pos;
        }
      }
    } else {
      if (raw_xfm) {
        if (one_since_sec_ < 0.0 || now_sec < one_since_sec_) {
          one_since_sec_ = now_sec;
        }
        if ((now_sec - one_since_sec_) >= std::max(0.0, cfg_.settle_confirm_sec)) {
          filtered_xfm_ = true;
          stationary_unfrozen_ = false;
          settled_pos_ = raw_pos;
          settled_pct_ = pct;
          zero_since_sec_ = -1.0;
          one_since_sec_ = -1.0;
        }
      } else {
        one_since_sec_ = -1.0;
        if (
          still_since_sec_ < 0.0 || now_sec < still_since_sec_ ||
          std::fabs(pct - still_anchor_pct_) > cfg_.still_pct_band ||
          raw_pos != settled_pos_)
        {
          still_anchor_pct_ = pct;
          still_since_sec_ = now_sec;
          settled_pos_ = raw_pos;
        } else if (
          cfg_.stationary_unfreeze_sec > 0.0 &&
          (now_sec - still_since_sec_) >= cfg_.stationary_unfreeze_sec)
        {
          filtered_xfm_ = true;
          stationary_unfrozen_ = true;
          settled_pos_ = raw_pos;
          settled_pct_ = pct;
          zero_since_sec_ = -1.0;
        }
      }
    }
    return filtered_xfm_;
  }

private:
  LifterFilterConfig cfg_{};
  bool initialized_ = false;
  bool filtered_xfm_ = true;
  bool stationary_unfrozen_ = false;
  uint8_t settled_pos_ = LIFTER_NO_CHANGE;
  float settled_pct_ = 0.0F;
  double zero_since_sec_ = -1.0;
  double one_since_sec_ = -1.0;
  double still_since_sec_ = -1.0;
  float still_anchor_pct_ = 0.0F;
};

}  // namespace gimbal_bridge
