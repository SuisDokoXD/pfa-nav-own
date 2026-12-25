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

#ifndef VOXEL_CLEARANCE__LIFTER_HEIGHT_MAPPER_HPP_
#define VOXEL_CLEARANCE__LIFTER_HEIGHT_MAPPER_HPP_

#include <algorithm>
#include <cmath>

namespace voxel_clearance
{

struct LifterHeightMapperConfig
{
  double pos_top_m{0.0};
  double pos_bottom_m{-0.19179};
  double pos_middle_m{-0.095895};
  /// Real Jellyfish C-board hip angle endpoints (rad): 0 = lowest (BOTTOM), -1.2602 = highest (TOP).
  double hip_q_min_rad{-1.2602};
  double hip_q_max_rad{0.0};
  /// Maximum age (seconds) before /lifter_joint_rad falls back to /lifter_state.
  double hip_angle_timeout_sec{0.5};
  /// True when /lifter_state[2] (transform_state * 100) is absolute normalized height
  /// (0 = BOTTOM, 10000 = TOP, matching Jellyfish vision_cmd.c).
  /// False for legacy transition-progress emulators (0 = start, 10000 = destination).
  bool transform_state_is_absolute_height{true};
};

/// Pure C++ continuous lifter displacement mapper for real-robot dynamic LiDAR TF.
/// Priority 1: continuous measured hip angle (/lifter_joint_rad) when fresh.
/// Priority 2: /lifter_state absolute normalized height (or legacy transition progress).
class LifterHeightMapper
{
public:
  explicit LifterHeightMapper(const LifterHeightMapperConfig & cfg = LifterHeightMapperConfig())
  : cfg_(cfg),
    current_z_m_(cfg.pos_top_m),
    prev_steady_z_m_(cfg.pos_top_m),
    target_z_m_(cfg.pos_top_m)
  {
  }

  double posIndexToMeters(int pos) const
  {
    if (pos == 0) {
      return cfg_.pos_top_m;
    }
    if (pos == 1) {
      return cfg_.pos_bottom_m;
    }
    if (pos == 2) {
      return cfg_.pos_middle_m;
    }
    // Unknown / fault pos code: retain last known height instead of snapping to TOP.
    return current_z_m_;
  }

  /// Update from measured 4-leg mean hip angle (rad), e.g. Jellyfish /lifter_joint_rad.
  void updateHipAngle(double hip_rad, double now_sec)
  {
    if (!std::isfinite(hip_rad) || !std::isfinite(now_sec)) {
      return;
    }
    const double span = cfg_.hip_q_min_rad - cfg_.hip_q_max_rad;
    if (std::abs(span) < 1e-6) {
      return;
    }
    const double lift = std::clamp((hip_rad - cfg_.hip_q_max_rad) / span, 0.0, 1.0);
    hip_z_m_ = cfg_.pos_bottom_m + lift * (cfg_.pos_top_m - cfg_.pos_bottom_m);
    last_hip_rad_ = hip_rad;
    last_hip_sec_ = now_sec;
    has_hip_ = true;
  }

  /// Update from /lifter_state: [pos, is_transformable, transform_state_centi, ...].
  void updateLifterState(int pos, bool stationary, bool has_progress, int progress_centi)
  {
    const double norm = has_progress
      ? std::clamp(static_cast<double>(progress_centi) / 10000.0, 0.0, 1.0)
      : (stationary ? 1.0 : 0.5);

    if (cfg_.transform_state_is_absolute_height) {
      if (has_progress) {
        // Jellyfish convention: 0 = lowest (BOTTOM), 10000 = highest (TOP),
        // monotonic in BOTH TOP->BOTTOM and BOTTOM->TOP directions.
        current_z_m_ = cfg_.pos_bottom_m + norm * (cfg_.pos_top_m - cfg_.pos_bottom_m);
      } else {
        current_z_m_ = posIndexToMeters(pos);
      }
      prev_steady_z_m_ = current_z_m_;
      target_z_m_ = current_z_m_;
      moving_ = !stationary;
      return;
    }

    // Legacy transition-progress mode (0 = previous steady pos, 10000 = target pos).
    if (stationary) {
      current_z_m_ = posIndexToMeters(pos);
      prev_steady_z_m_ = current_z_m_;
      target_z_m_ = current_z_m_;
      moving_ = false;
    } else {
      if (!moving_) {
        prev_steady_z_m_ = current_z_m_;
        target_z_m_ = (pos == 0) ? cfg_.pos_bottom_m : cfg_.pos_top_m;
        moving_ = true;
      }
      current_z_m_ = prev_steady_z_m_ + norm * (target_z_m_ - prev_steady_z_m_);
    }
  }

  /// Return best-estimate continuous lifter joint position (m) at `now_sec`.
  double currentPositionMeters(double now_sec) const
  {
    if (has_hip_ && std::isfinite(now_sec) &&
        (now_sec - last_hip_sec_) >= -0.1 &&
        (now_sec - last_hip_sec_) <= cfg_.hip_angle_timeout_sec)
    {
      return hip_z_m_;
    }
    return current_z_m_;
  }

  /// Return normalized lift in [0.0 (BOTTOM), 1.0 (TOP)] at `now_sec`.
  double currentNormalizedLift(double now_sec) const
  {
    const double span = cfg_.pos_top_m - cfg_.pos_bottom_m;
    if (std::abs(span) < 1e-9) {
      return 1.0;
    }
    return std::clamp((currentPositionMeters(now_sec) - cfg_.pos_bottom_m) / span, 0.0, 1.0);
  }

  /// Return Dongbu 4-bar leg joint angle +q (rad) in [q_bottom_rad, q_top_rad] (e.g. [0.04, 1.234]
  /// matching new_sentry_robot.sdf.xmacro). Uses direct measured hip angle when fresh.
  double currentFourBarAngleRad(
    double now_sec, double q_bottom_rad = 0.040, double q_top_rad = 1.234) const
  {
    if (usingHipAngle(now_sec)) {
      const double span = cfg_.hip_q_min_rad - cfg_.hip_q_max_rad;
      if (std::abs(span) > 1e-6) {
        const double frac = std::clamp((last_hip_rad_ - cfg_.hip_q_max_rad) / span, 0.0, 1.0);
        return q_bottom_rad + frac * (q_top_rad - q_bottom_rad);
      }
    }
    const double lift = currentNormalizedLift(now_sec);
    // Invert sinusoidal 4-bar height relation h(q) ~ sin(q) -> q = asin(sin_lo + lift*(sin_hi-sin_lo))
    const double s_lo = std::sin(q_bottom_rad);
    const double s_hi = std::sin(q_top_rad);
    return std::asin(std::clamp(s_lo + lift * (s_hi - s_lo), -1.0, 1.0));
  }

  bool usingHipAngle(double now_sec) const
  {
    return has_hip_ && std::isfinite(now_sec) &&
           (now_sec - last_hip_sec_) >= -0.1 &&
           (now_sec - last_hip_sec_) <= cfg_.hip_angle_timeout_sec;
  }

private:
  LifterHeightMapperConfig cfg_;
  double current_z_m_{0.0};
  double prev_steady_z_m_{0.0};
  double target_z_m_{0.0};
  bool moving_{false};

  bool has_hip_{false};
  double hip_z_m_{0.0};
  double last_hip_rad_{0.0};
  double last_hip_sec_{-1e9};
};

}  // namespace voxel_clearance

#endif  // VOXEL_CLEARANCE__LIFTER_HEIGHT_MAPPER_HPP_
