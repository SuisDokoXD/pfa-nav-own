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

#ifndef SMALL_GICP_RELOCALIZATION__WHEEL_ODOM_INTEGRATOR_HPP_
#define SMALL_GICP_RELOCALIZATION__WHEEL_ODOM_INTEGRATOR_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>

#include "small_gicp_relocalization/localization_smoother.hpp"

namespace small_gicp_relocalization
{

struct WheelOdomIntegratorParams
{
  double gimbal_yaw_timeout_sec = 0.25;
  double max_sample_dt_sec = 0.15;
  double min_coverage_ratio = 0.60;
  double max_speed_mps = 5.0;
  /// Horizontal lever arm (m) from gimbal_yaw origin to lidar_odometry child frame
  /// (livox_horizontal_link) expressed in gimbal_yaw frame.
  double lever_arm_x_m = 0.0;
  double lever_arm_y_m = 0.0;
  std::size_t max_buffer_samples = 500;
};

/// Pure C++ wheel-velocity integrator for dual-yaw / spinning-chassis robots.
///
/// Transforms chassis-frame wheel velocity (vx_c, vy_c) from MCU feedback into the
/// world-stabilized gimbal frame via live mechanical encoder angle `gimbal_rel_yaw_rad`
/// (theta_{g|c} = yaw_gimbal - yaw_chassis, CCW+):
///     v_g = R_z(-theta_{g|c}) * v_c
/// and integrates exact 2D displacement in the window start body frame, accounting for
/// simultaneous turret yaw rotation and gimbal->lidar lever arm.
class WheelOdomIntegrator
{
public:
  explicit WheelOdomIntegrator(
    const WheelOdomIntegratorParams & params = WheelOdomIntegratorParams())
  : params_(params)
  {
  }

  void setParams(const WheelOdomIntegratorParams & params) { params_ = params; }
  const WheelOdomIntegratorParams & params() const { return params_; }

  void reset()
  {
    samples_.clear();
    has_rel_yaw_ = false;
    has_odom_yaw_ = false;
  }

  void pushGimbalRelYaw(double stamp_sec, double gimbal_rel_yaw_rad)
  {
    if (!std::isfinite(stamp_sec) || !std::isfinite(gimbal_rel_yaw_rad)) {
      return;
    }
    last_rel_yaw_sec_ = stamp_sec;
    last_rel_yaw_rad_ = gimbal_rel_yaw_rad;
    has_rel_yaw_ = true;
  }

  void pushOdomYaw(double stamp_sec, double odom_yaw_rad)
  {
    if (!std::isfinite(stamp_sec) || !std::isfinite(odom_yaw_rad)) {
      return;
    }
    last_odom_yaw_sec_ = stamp_sec;
    last_odom_yaw_rad_ = odom_yaw_rad;
    has_odom_yaw_ = true;
  }

  void pushChassisTwist(double stamp_sec, double vx_c, double vy_c, double wz_c)
  {
    if (
      !std::isfinite(stamp_sec) || !std::isfinite(vx_c) || !std::isfinite(vy_c) ||
      !std::isfinite(wz_c))
    {
      return;
    }
    if (std::hypot(vx_c, vy_c) > params_.max_speed_mps) {
      return;
    }
    if (!has_rel_yaw_ || std::abs(stamp_sec - last_rel_yaw_sec_) > params_.gimbal_yaw_timeout_sec) {
      return;
    }
    if (!samples_.empty() && stamp_sec <= samples_.back().stamp_sec) {
      return;
    }

    // Rotate chassis-frame wheel velocity into gimbal_yaw frame: v_g = R_z(-theta_{g|c}) * v_c
    const double c = std::cos(last_rel_yaw_rad_);
    const double s = std::sin(last_rel_yaw_rad_);
    const double v_gx = vx_c * c + vy_c * s;
    const double v_gy = -vx_c * s + vy_c * c;

    Sample sample;
    sample.stamp_sec = stamp_sec;
    sample.v_gx = v_gx;
    sample.v_gy = v_gy;
    sample.has_odom_yaw = has_odom_yaw_ && (std::abs(stamp_sec - last_odom_yaw_sec_) <= 0.5);
    sample.odom_yaw_rad = sample.has_odom_yaw ? last_odom_yaw_rad_ : 0.0;

    samples_.push_back(sample);
    while (samples_.size() > params_.max_buffer_samples) {
      samples_.pop_front();
    }
  }

  /// Integrate wheel displacement over [t_start, t_end] in the body frame at `t_start`.
  /// Prunes samples older than t_end - 0.1 s.
  WheelOdomMeasurement consumeWindow(
    double t_start, double t_end, double yaw_start, double yaw_end)
  {
    WheelOdomMeasurement out;
    if (
      !std::isfinite(t_start) || !std::isfinite(t_end) || !std::isfinite(yaw_start) ||
      !std::isfinite(yaw_end) || t_end <= t_start + 1e-4)
    {
      return out;
    }

    const double total_dt = t_end - t_start;
    if (samples_.size() < 2) {
      pruneBefore(t_end - 0.1);
      return out;
    }

    // Reject windows whose front/back samples were evicted or never received so a ring-buffer
    // wrap never returns a truncated partial integral that still clears min_coverage_ratio.
    if (
      samples_.front().stamp_sec > t_start + params_.max_sample_dt_sec ||
      samples_.back().stamp_sec < t_end - params_.max_sample_dt_sec)
    {
      pruneBefore(t_end - 0.1);
      return out;
    }

    double dx = 0.0;
    double dy = 0.0;
    double dist = 0.0;
    double covered_dt = 0.0;

    for (std::size_t i = 1; i < samples_.size(); ++i) {
      const auto & prev = samples_[i - 1];
      const auto & curr = samples_[i];
      const double seg_t0 = std::max(t_start, prev.stamp_sec);
      const double seg_t1 = std::min(t_end, curr.stamp_sec);
      const double dt = seg_t1 - seg_t0;
      if (dt <= 0.0) {
        continue;
      }
      if ((curr.stamp_sec - prev.stamp_sec) > params_.max_sample_dt_sec) {
        continue;
      }

      // Midpoint gimbal-frame velocity rotated into t_start body frame
      const double v_gx = 0.5 * (prev.v_gx + curr.v_gx);
      const double v_gy = 0.5 * (prev.v_gy + curr.v_gy);

      double dyaw = 0.0;
      if (prev.has_odom_yaw && curr.has_odom_yaw) {
        const double y_mid = prev.odom_yaw_rad + 0.5 * wrapAngle(curr.odom_yaw_rad - prev.odom_yaw_rad);
        dyaw = wrapAngle(y_mid - yaw_start);
      } else {
        const double frac = ((0.5 * (seg_t0 + seg_t1)) - t_start) / total_dt;
        dyaw = frac * wrapAngle(yaw_end - yaw_start);
      }

      const double c = std::cos(dyaw);
      const double s = std::sin(dyaw);
      const double step_dx = (c * v_gx - s * v_gy) * dt;
      const double step_dy = (s * v_gx + c * v_gy) * dt;

      dx += step_dx;
      dy += step_dy;
      dist += std::hypot(step_dx, step_dy);
      covered_dt += dt;
    }

    // Add exact horizontal turret lever-arm motion: (R_z(yaw_end - yaw_start) - I) * lever_arm
    const double dyaw_total = wrapAngle(yaw_end - yaw_start);
    const double ct = std::cos(dyaw_total);
    const double st = std::sin(dyaw_total);
    dx += (ct - 1.0) * params_.lever_arm_x_m - st * params_.lever_arm_y_m;
    dy += st * params_.lever_arm_x_m + (ct - 1.0) * params_.lever_arm_y_m;

    pruneBefore(t_end - 0.1);

    if (
      covered_dt >= params_.min_coverage_ratio * total_dt && std::isfinite(dx) &&
      std::isfinite(dy) && std::isfinite(dist))
    {
      out.valid = true;
      out.dx_m = dx;
      out.dy_m = dy;
      out.distance_m = dist;
    }
    return out;
  }

  std::size_t sampleCount() const { return samples_.size(); }

private:
  struct Sample
  {
    double stamp_sec = 0.0;
    double v_gx = 0.0;
    double v_gy = 0.0;
    bool has_odom_yaw = false;
    double odom_yaw_rad = 0.0;
  };

  static double wrapAngle(double a)
  {
    while (a > M_PI) {
      a -= 2.0 * M_PI;
    }
    while (a < -M_PI) {
      a += 2.0 * M_PI;
    }
    return a;
  }

  void pruneBefore(double cutoff_sec)
  {
    while (samples_.size() > 1 && samples_[1].stamp_sec < cutoff_sec) {
      samples_.pop_front();
    }
  }

  WheelOdomIntegratorParams params_;
  std::deque<Sample> samples_;
  bool has_rel_yaw_ = false;
  double last_rel_yaw_sec_ = -1e9;
  double last_rel_yaw_rad_ = 0.0;
  bool has_odom_yaw_ = false;
  double last_odom_yaw_sec_ = -1e9;
  double last_odom_yaw_rad_ = 0.0;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__WHEEL_ODOM_INTEGRATOR_HPP_
