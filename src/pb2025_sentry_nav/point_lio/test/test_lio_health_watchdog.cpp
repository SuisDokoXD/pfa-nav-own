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

#include <limits>

#include "point_lio/lio_health_watchdog.hpp"

namespace point_lio
{

TEST(LioHealthWatchdogTest, AllowsNormalMotionAndSmallLiftSteps)
{
  LioHealthWatchdog wd;
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

  auto d0 = wd.evaluateFrame(10.0, Eigen::Vector3d(0.0, 0.0, 0.0), I, Eigen::Vector3d(0.0, 0.0, 0.0), false);
  EXPECT_EQ(d0.fault, LioHealthFault::OK);
  EXPECT_TRUE(d0.allow_publish);
  EXPECT_FALSE(d0.request_ekf_reset);

  // Fast 2.5 m/s sprint over 0.1 s -> 0.25 m displacement (well within 1.5 m ceiling)
  auto d1 = wd.evaluateFrame(10.1, Eigen::Vector3d(0.25, 0.0, 0.02), I, Eigen::Vector3d(2.5, 0.0, 0.1), false);
  EXPECT_EQ(d1.fault, LioHealthFault::OK);
  EXPECT_TRUE(d1.allow_publish);
  EXPECT_FALSE(d1.request_ekf_reset);

  // Sensor gap check within normal cadence
  double gap = 0.0;
  EXPECT_FALSE(wd.isSensorGapExceeded(10.5, &gap));
  EXPECT_TRUE(wd.isSensorGapExceeded(11.3, &gap));
  EXPECT_GT(gap, 1.0);
}

TEST(LioHealthWatchdogTest, BlocksNaNAndTriggersImmediateReset)
{
  LioHealthWatchdog wd;
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  wd.evaluateFrame(1.0, Eigen::Vector3d::Zero(), I, Eigen::Vector3d::Zero(), false);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto d = wd.evaluateFrame(1.1, Eigen::Vector3d(nan, 0.0, 0.0), I, Eigen::Vector3d::Zero(), false);
  EXPECT_EQ(d.fault, LioHealthFault::NON_FINITE);
  EXPECT_FALSE(d.allow_publish);
  EXPECT_TRUE(d.request_ekf_reset);
  EXPECT_EQ(wd.totalBlockedFrames(), 1U);
}

TEST(LioHealthWatchdogTest, BlocksSpeedExplosionAndJumpAndResetsOnConsecutiveFaults)
{
  LioHealthWatchdog wd;
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  wd.evaluateFrame(1.0, Eigen::Vector3d(1.0, 2.0, 0.0), I, Eigen::Vector3d(1.0, 0.0, 0.0), false);

  // Frame 1: speed explosion (12 m/s > 8 m/s) -> blocked, not reset yet (confirm=2)
  auto d1 = wd.evaluateFrame(1.1, Eigen::Vector3d(1.2, 2.0, 0.0), I, Eigen::Vector3d(12.0, 0.0, 0.0), false);
  EXPECT_EQ(d1.fault, LioHealthFault::SPEED_EXCEEDED);
  EXPECT_FALSE(d1.allow_publish);
  EXPECT_FALSE(d1.request_ekf_reset);

  // Frame 2: huge 3.0 m position jump -> blocked AND triggers EKF reset
  auto d2 = wd.evaluateFrame(1.2, Eigen::Vector3d(4.0, 2.0, 0.0), I, Eigen::Vector3d(1.0, 0.0, 0.0), false);
  EXPECT_EQ(d2.fault, LioHealthFault::POS_JUMP);
  EXPECT_FALSE(d2.allow_publish);
  EXPECT_TRUE(d2.request_ekf_reset);

  wd.reset();
  auto d3 = wd.evaluateFrame(2.0, Eigen::Vector3d(0.0, 0.0, 0.0), I, Eigen::Vector3d::Zero(), false);
  EXPECT_EQ(d3.fault, LioHealthFault::OK);
  EXPECT_TRUE(d3.allow_publish);
}

TEST(LioHealthWatchdogTest, DistinguishesNonLiftZJumpFromLiftMotion)
{
  LioHealthWatchdog wd;
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  wd.evaluateFrame(5.0, Eigen::Vector3d(0.0, 0.0, 0.0), I, Eigen::Vector3d::Zero(), false);

  // 1.15 m vertical jump when NOT lifting -> blocked as NON_LIFT_Z_JUMP
  auto d_bad = wd.evaluateFrame(5.1, Eigen::Vector3d(0.0, 0.0, 1.15), I, Eigen::Vector3d::Zero(), false);
  EXPECT_EQ(d_bad.fault, LioHealthFault::NON_LIFT_Z_JUMP);
  EXPECT_FALSE(d_bad.allow_publish);

  // Same vertical jump with is_lifting=true stays under 1.5 m 3D jump limit -> not flagged as NON_LIFT_Z_JUMP
  auto d_lift = wd.evaluateFrame(5.2, Eigen::Vector3d(0.0, 0.0, 1.15), I, Eigen::Vector3d::Zero(), true);
  EXPECT_EQ(d_lift.fault, LioHealthFault::OK);
  EXPECT_TRUE(d_lift.allow_publish);
}

TEST(LioHealthWatchdogTest, SpeedExceededReportsRealPosJumpAndRecommendsSoftVelClamp)
{
  LioHealthWatchdog wd;
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  wd.evaluateFrame(2.0, Eigen::Vector3d(5.0, 0.0, 0.0), I, Eigen::Vector3d(1.0, 0.0, 0.0), false);

  // Healthy position (+0.20 m) with collision velocity spike (11.1 m/s) -> clamp recommended
  auto d_clamp = wd.evaluateFrame(
    2.1, Eigen::Vector3d(5.2, 0.0, 0.0), I, Eigen::Vector3d(11.1, 0.0, 0.0), false);
  EXPECT_EQ(d_clamp.fault, LioHealthFault::SPEED_EXCEEDED);
  EXPECT_FALSE(d_clamp.allow_publish);
  EXPECT_NEAR(d_clamp.pos_jump_m, 0.20, 1e-6);
  EXPECT_NEAR(d_clamp.z_jump_m, 0.0, 1e-6);
  EXPECT_TRUE(d_clamp.soft_vel_clamp_recommended);

  // Diverged position (+1.00 m >= 0.80 m) with velocity spike -> no soft clamp
  auto d_noc = wd.evaluateFrame(
    2.2, Eigen::Vector3d(6.0, 0.0, 0.0), I, Eigen::Vector3d(11.1, 0.0, 0.0), false);
  EXPECT_EQ(d_noc.fault, LioHealthFault::SPEED_EXCEEDED);
  EXPECT_NEAR(d_noc.pos_jump_m, 1.00, 1e-6);
  EXPECT_FALSE(d_noc.soft_vel_clamp_recommended);
}

}  // namespace point_lio
