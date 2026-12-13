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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "fake_vel_transform/spin_phase_compensation.hpp"

using fake_vel_transform::predictSpinCompensatedYaw;
using fake_vel_transform::projectTwistToChassisFrame;

TEST(SpinPhaseCompensationTest, StationaryReturnsBaseYawUnchanged)
{
  const double yaw = predictSpinCompensatedYaw(1.234, 0.0, 0.08, 0.035);
  EXPECT_NEAR(yaw, 1.234, 1e-12);
}

TEST(SpinPhaseCompensationTest, HighSpeedSpinAppliesOdomAgeAndActuatorLead)
{
  // 8 rad/s spin, 20 ms odom age + 40 ms CAN/motor lead -> +0.48 rad
  const double yaw = predictSpinCompensatedYaw(0.5, 8.0, 0.02, 0.04);
  EXPECT_NEAR(yaw, 0.5 + 8.0 * 0.06, 1e-9);
}

TEST(SpinPhaseCompensationTest, ClampsStaleOdomAgeAndHandlesNonFiniteInputs)
{
  // odom_age = 0.20s clamped to 0.15s; lead = 0.03s -> total dt = 0.18s
  const double yaw_clamped = predictSpinCompensatedYaw(0.0, 5.0, 0.20, 0.03);
  EXPECT_NEAR(yaw_clamped, 5.0 * 0.18, 1e-9);

  // odom_age >= 0.25s treated as stale -> age_term = 0, lead_term still applies
  const double yaw_stale = predictSpinCompensatedYaw(0.0, 5.0, 0.50, 0.03);
  EXPECT_NEAR(yaw_stale, 5.0 * 0.03, 1e-9);

  // NaN angular velocity safely returns base yaw
  const double yaw_nan =
    predictSpinCompensatedYaw(0.75, std::numeric_limits<double>::quiet_NaN(), 0.02, 0.03);
  EXPECT_NEAR(yaw_nan, 0.75, 1e-12);
}

TEST(SpinPhaseCompensationTest, TwistProjectionIsOrthogonalAndAddsSpinWhenEnabled)
{
  const double yaw = M_PI / 2.0;  // +90 deg
  const auto p = projectTwistToChassisFrame(1.5, 0.0, 0.2, yaw, 3.14, true);
  // World +X vector expressed in +90 deg rotated body frame is -Y
  EXPECT_NEAR(p.vx, 0.0, 1e-9);
  EXPECT_NEAR(p.vy, -1.5, 1e-9);
  EXPECT_NEAR(p.wz, 3.34, 1e-9);

  const auto p_no_spin = projectTwistToChassisFrame(1.5, -0.5, 0.2, 0.42, 3.14, false);
  EXPECT_NEAR(std::hypot(p_no_spin.vx, p_no_spin.vy), std::hypot(1.5, -0.5), 1e-9);
  EXPECT_NEAR(p_no_spin.wz, 0.2, 1e-9);
}

TEST(TunnelRecoveryGuardTest, FreshTunnelAlignBlocksBlindRecoveryWhenFollowPathIdle)
{
  using fake_vel_transform::isTunnelAlignGuardActive;
  using fake_vel_transform::shouldBlockBlindRecoveryInTunnel;

  EXPECT_TRUE(isTunnelAlignGuardActive(true, 0.05, 1.0));
  EXPECT_TRUE(isTunnelAlignGuardActive(true, 0.99, 1.0));
  EXPECT_FALSE(isTunnelAlignGuardActive(true, 1.05, 1.0));   // stale watchdog expiry
  EXPECT_FALSE(isTunnelAlignGuardActive(false, 0.05, 1.0));  // open field
  EXPECT_FALSE(isTunnelAlignGuardActive(true, std::numeric_limits<double>::quiet_NaN(), 1.0));

  // Inside tunnel + FollowPath idle (behavior_server BackUpFreeSpace) -> BLOCKED
  EXPECT_TRUE(shouldBlockBlindRecoveryInTunnel(true, false));
  // Inside tunnel + FollowPath actively stepping (TunnelAssistController) -> ALLOWED
  EXPECT_FALSE(shouldBlockBlindRecoveryInTunnel(true, true));
  // Open field + FollowPath idle (open-field BackUpFreeSpace) -> ALLOWED
  EXPECT_FALSE(shouldBlockBlindRecoveryInTunnel(false, false));
}
