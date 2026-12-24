// Copyright 2026 PFA Navigation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef POINT_LIO__LIO_HEALTH_WATCHDOG_HPP_
#define POINT_LIO__LIO_HEALTH_WATCHDOG_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

namespace point_lio
{

enum class LioHealthFault
{
  OK = 0,
  NON_FINITE = 1,
  SPEED_EXCEEDED = 2,
  POS_JUMP = 3,
  NON_LIFT_Z_JUMP = 4,
};

inline const char * lioHealthFaultToString(LioHealthFault f)
{
  switch (f) {
    case LioHealthFault::OK: return "OK";
    case LioHealthFault::NON_FINITE: return "NON_FINITE";
    case LioHealthFault::SPEED_EXCEEDED: return "SPEED_EXCEEDED";
    case LioHealthFault::POS_JUMP: return "POS_JUMP";
    case LioHealthFault::NON_LIFT_Z_JUMP: return "NON_LIFT_Z_JUMP";
  }
  return "UNKNOWN";
}

struct LioHealthWatchdogParams
{
  bool enabled = true;
  double max_frame_jump_m = 1.5;        // single-frame 3D jump ceiling (scaled for long dt)
  double max_speed_m_s = 8.0;           // physical sentry max is ~2.5 m/s
  double max_non_lift_z_jump_m = 1.0;   // single-frame vertical explosion ceiling when not lifting
  double max_sensor_gap_sec = 1.0;      // warning threshold when LiDAR stops arriving
  std::size_t reset_confirm_frames = 2;  // consecutive divergent frames before EKF soft reset
};

struct LioHealthDecision
{
  LioHealthFault fault = LioHealthFault::OK;
  bool allow_publish = true;
  bool request_ekf_reset = false;
  bool soft_vel_clamp_recommended = false;
  double pos_jump_m = 0.0;
  double z_jump_m = 0.0;
  double speed_m_s = 0.0;
};

/// Monitors Point-LIO per-frame pose & velocity sanity, blocks dirty/NaN odometry from reaching
/// Nav2/voxel_clearance/GICP, and triggers safe EKF soft-reset on persistent divergence.
class LioHealthWatchdog
{
public:
  explicit LioHealthWatchdog(const LioHealthWatchdogParams & params = LioHealthWatchdogParams{})
  : params_(params)
  {
  }

  void setParams(const LioHealthWatchdogParams & params) { params_ = params; }
  const LioHealthWatchdogParams & params() const { return params_; }

  void reset()
  {
    has_last_good_ = false;
    last_good_stamp_sec_ = 0.0;
    last_good_wall_sec_ = 0.0;
    last_good_pos_.setZero();
    consec_faults_ = 0;
  }

  /// Check if sensor frames have stalled longer than max_sensor_gap_sec using caller-supplied
  /// monotonic seconds (same clock domain as the wall_sec passed to evaluateFrame).
  bool isSensorGapExceeded(double now_wall_sec, double * out_gap_sec = nullptr) const
  {
    if (!params_.enabled || !has_last_good_ || params_.max_sensor_gap_sec <= 0.0) {
      if (out_gap_sec) *out_gap_sec = 0.0;
      return false;
    }
    const double gap = now_wall_sec - last_good_wall_sec_;
    if (out_gap_sec) *out_gap_sec = gap;
    return gap > params_.max_sensor_gap_sec;
  }

  LioHealthDecision evaluateFrame(
    double stamp_sec,
    const Eigen::Vector3d & pos,
    const Eigen::Matrix3d & rot,
    const Eigen::Vector3d & vel,
    bool is_lifting,
    double wall_sec = -1.0)
  {
    const double eff_wall_sec = (wall_sec >= 0.0) ? wall_sec : stamp_sec;
    LioHealthDecision out;
    if (!params_.enabled) {
      recordGood(stamp_sec, eff_wall_sec, pos);
      return out;
    }

    // 1. Strict finiteness & rotation sanity check (instant block + instant reset)
    const bool finite_ok =
      std::isfinite(stamp_sec) && pos.allFinite() && rot.allFinite() && vel.allFinite();
    if (!finite_ok) {
      out.fault = LioHealthFault::NON_FINITE;
      out.allow_publish = false;
      out.request_ekf_reset = true;
      ++consec_faults_;
      ++total_blocked_frames_;
      return out;
    }

    if (has_last_good_) {
      const double dt = stamp_sec - last_good_stamp_sec_;
      if (dt >= -0.5) {
        out.pos_jump_m = (pos - last_good_pos_).norm();
        out.z_jump_m = std::abs(pos.z() - last_good_pos_.z());
      }
    }

    const double speed = vel.norm();
    out.speed_m_s = speed;
    if (params_.max_speed_m_s > 0.0 && speed > params_.max_speed_m_s) {
      out.fault = LioHealthFault::SPEED_EXCEEDED;
      out.allow_publish = false;
      out.soft_vel_clamp_recommended =
        (!has_last_good_) || (out.pos_jump_m < 0.80 && out.z_jump_m < 0.40);
      ++consec_faults_;
      ++total_blocked_frames_;
      out.request_ekf_reset =
        (consec_faults_ >= std::max<std::size_t>(1, params_.reset_confirm_frames));
      return out;
    }

    if (has_last_good_) {
      const double dt = stamp_sec - last_good_stamp_sec_;
      // Handle clock jump backwards cleanly by re-anchoring
      if (dt < -0.5) {
        recordGood(stamp_sec, eff_wall_sec, pos);
        return out;
      }

      const double jump_3d = out.pos_jump_m;
      const double jump_z = out.z_jump_m;

      // Scale jump ceiling gently only when dt exceeds a normal 0.15s scan interval
      const double dt_scale = std::max(1.0, dt / 0.15);
      const double eff_jump_lim = params_.max_frame_jump_m * std::min(dt_scale, 4.0);

      if (params_.max_frame_jump_m > 0.0 && jump_3d > eff_jump_lim) {
        out.fault = LioHealthFault::POS_JUMP;
        out.allow_publish = false;
        ++consec_faults_;
        ++total_blocked_frames_;
        out.request_ekf_reset =
          (consec_faults_ >= std::max<std::size_t>(1, params_.reset_confirm_frames));
        return out;
      }

      if (!is_lifting && params_.max_non_lift_z_jump_m > 0.0 && jump_z > params_.max_non_lift_z_jump_m) {
        out.fault = LioHealthFault::NON_LIFT_Z_JUMP;
        out.allow_publish = false;
        ++consec_faults_;
        ++total_blocked_frames_;
        out.request_ekf_reset =
          (consec_faults_ >= std::max<std::size_t>(1, params_.reset_confirm_frames));
        return out;
      }
    }

    recordGood(stamp_sec, eff_wall_sec, pos);
    return out;
  }

  std::size_t totalBlockedFrames() const { return total_blocked_frames_; }
  std::size_t consecutiveFaults() const { return consec_faults_; }

private:
  void recordGood(double stamp_sec, double wall_sec, const Eigen::Vector3d & pos)
  {
    has_last_good_ = true;
    last_good_stamp_sec_ = stamp_sec;
    last_good_wall_sec_ = wall_sec;
    last_good_pos_ = pos;
    consec_faults_ = 0;
  }

  LioHealthWatchdogParams params_;
  bool has_last_good_ = false;
  double last_good_stamp_sec_ = 0.0;
  double last_good_wall_sec_ = 0.0;
  Eigen::Vector3d last_good_pos_{0.0, 0.0, 0.0};
  std::size_t consec_faults_ = 0;
  std::size_t total_blocked_frames_ = 0;
};

}  // namespace point_lio

#endif  // POINT_LIO__LIO_HEALTH_WATCHDOG_HPP_
