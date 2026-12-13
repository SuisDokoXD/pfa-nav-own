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

#ifndef FAKE_VEL_TRANSFORM__SPIN_PHASE_COMPENSATION_HPP_
#define FAKE_VEL_TRANSFORM__SPIN_PHASE_COMPENSATION_HPP_

#include <algorithm>
#include <cmath>

namespace fake_vel_transform
{

struct SpinTwist2D
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

/// Predict current or actuator-phase-led robot yaw during continuous gimbal/chassis spin.
/// Combines clamped odometry staleness (odom_age_sec) with optional CAN/actuator lead
/// (actuator_lead_sec, set to 0.0 for TF and >0.0 for real-robot chassis cmd_vel projection).
inline double predictSpinCompensatedYaw(
  double base_yaw_rad, double wz_rad_s, double odom_age_sec, double actuator_lead_sec,
  double max_odom_extrap_sec = 0.15, double max_odom_age_sec = 0.25)
{
  if (!std::isfinite(base_yaw_rad) || !std::isfinite(wz_rad_s)) {
    return std::isfinite(base_yaw_rad) ? base_yaw_rad : 0.0;
  }
  const double wz_clamped = std::clamp(wz_rad_s, -15.0, 15.0);
  if (std::abs(wz_clamped) <= 1e-3) {
    return base_yaw_rad;
  }

  double age_term = 0.0;
  if (std::isfinite(odom_age_sec) && odom_age_sec > 0.0 && odom_age_sec < max_odom_age_sec) {
    age_term = std::min(odom_age_sec, std::max(0.0, max_odom_extrap_sec));
  }

  const double lead_term =
    std::isfinite(actuator_lead_sec) ? std::clamp(actuator_lead_sec, -0.10, 0.15) : 0.0;

  return base_yaw_rad + wz_clamped * (age_term + lead_term);
}

/// Rotate an omnidirectional velocity command from the non-rotating fake base frame into the
/// rotating physical base/gimbal frame at yaw_eff_rad, adding spin_speed when enabled.
inline SpinTwist2D projectTwistToChassisFrame(
  double vx_fake, double vy_fake, double wz_cmd, double yaw_eff_rad, double spin_speed,
  bool use_spin_speed)
{
  const double c = std::cos(yaw_eff_rad);
  const double s = std::sin(yaw_eff_rad);
  SpinTwist2D out;
  out.vx = vx_fake * c + vy_fake * s;
  out.vy = -vx_fake * s + vy_fake * c;
  out.wz = use_spin_speed ? (wz_cmd + spin_speed) : wz_cmd;
  return out;
}

/// Determine whether tunnel alignment is actively guarding the chassis inside/near a narrow
/// tunnel based on the TunnelAssistController `tunnel_align` Vector3 contract (`y > 0.5` = active)
/// and freshness relative to the ROS clock (`dt in [-0.25, timeout_sec]`).
inline bool isTunnelAlignGuardActive(
  bool tunnel_align_active, double dt_since_msg_sec, double timeout_sec = 1.0)
{
  if (!tunnel_align_active || !std::isfinite(dt_since_msg_sec) || timeout_sec <= 0.0) {
    return false;
  }
  return dt_since_msg_sec >= -0.25 && dt_since_msg_sec <= timeout_sec;
}

/// Suppress blind Nav2 behavior_server recovery velocities (when FollowPath/local_plan is idle)
/// while tunnel alignment is actively guarding the chassis inside/near a narrow tunnel.
inline bool shouldBlockBlindRecoveryInTunnel(
  bool tunnel_align_guard_active, bool controller_fresh)
{
  return tunnel_align_guard_active && !controller_fresh;
}

}  // namespace fake_vel_transform

#endif  // FAKE_VEL_TRANSFORM__SPIN_PHASE_COMPENSATION_HPP_
