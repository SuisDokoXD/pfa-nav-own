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

#include "small_gicp_relocalization/wheel_odom_integrator.hpp"

using small_gicp_relocalization::WheelOdomIntegrator;
using small_gicp_relocalization::WheelOdomIntegratorParams;

TEST(WheelOdomIntegratorTest, RotatesSpinningChassisVelocityIntoGimbalFrame)
{
  // World-fixed gimbal faces +X (odom_yaw = 0). Chassis spins continuously at +3.14 rad/s (CCW+)
  // while the robot translates at constant +1.2 m/s along world +X and -0.4 m/s along world +Y!
  // At time t, chassis_yaw = wz * t, so gimbal_rel_yaw = 0 - wz * t = -wz * t.
  WheelOdomIntegratorParams params;
  params.min_coverage_ratio = 0.80;
  WheelOdomIntegrator integ(params);

  const double vx_world = 1.2;
  const double vy_world = -0.4;
  const double wz = 3.14159265;
  const double dt = 0.01;

  for (int i = 0; i <= 50; ++i) {
    const double t = i * dt;
    const double theta_gc = -wz * t;  // gimbal_yaw - chassis_yaw
    // Chassis-frame velocity: v_c = R_z(+theta_gc) * v_g (matches Jellyfish chassis.c)
    const double c = std::cos(theta_gc);
    const double s = std::sin(theta_gc);
    const double vx_c = vx_world * c - vy_world * s;
    const double vy_c = vx_world * s + vy_world * c;

    integ.pushOdomYaw(t, 0.0);
    integ.pushGimbalRelYaw(t, theta_gc);
    integ.pushChassisTwist(t, vx_c, vy_c, wz);
  }

  const auto meas = integ.consumeWindow(0.0, 0.5, 0.0, 0.0);
  ASSERT_TRUE(meas.valid);
  EXPECT_NEAR(meas.dx_m, 0.60, 1e-3);
  EXPECT_NEAR(meas.dy_m, -0.20, 1e-3);
  EXPECT_NEAR(meas.distance_m, std::hypot(0.60, -0.20), 1e-3);
}

TEST(WheelOdomIntegratorTest, AccountsForSimultaneousTurretSlewAndLeverArm)
{
  // Stationary chassis (vx_c=0, vy_c=0), turret rotates +90 deg CCW from 0 to pi/2.
  // With lever arm (0.10, -0.20) in gimbal_yaw frame, lidar origin displacement in t0 frame is:
  // R_z(90 deg) * (0.10, -0.20) - (0.10, -0.20) = (0.20, 0.10) - (0.10, -0.20) = (0.10, 0.30).
  WheelOdomIntegratorParams params;
  params.lever_arm_x_m = 0.10;
  params.lever_arm_y_m = -0.20;
  WheelOdomIntegrator integ(params);

  for (int i = 0; i <= 25; ++i) {
    const double t = i * 0.01;
    const double yaw = (M_PI / 2.0) * (t / 0.25);
    integ.pushOdomYaw(t, yaw);
    integ.pushGimbalRelYaw(t, yaw);
    integ.pushChassisTwist(t, 0.0, 0.0, 0.0);
  }

  const auto meas = integ.consumeWindow(0.0, 0.25, 0.0, M_PI / 2.0);
  ASSERT_TRUE(meas.valid);
  EXPECT_NEAR(meas.dx_m, 0.10, 1e-4);
  EXPECT_NEAR(meas.dy_m, 0.30, 1e-4);
}

TEST(WheelOdomIntegratorTest, RejectsStaleGimbalYawOrInsufficientCoverage)
{
  WheelOdomIntegrator integ;
  integ.pushGimbalRelYaw(0.0, 0.0);
  // Stale gimbal_rel_yaw at t=1.0 (> 0.25 s) -> twist samples must be dropped
  for (int i = 0; i <= 20; ++i) {
    integ.pushChassisTwist(1.0 + i * 0.01, 1.0, 0.0, 0.0);
  }
  const auto m_stale = integ.consumeWindow(1.0, 1.2, 0.0, 0.0);
  EXPECT_FALSE(m_stale.valid);

  // Fresh gimbal yaw but only 20% coverage of window -> rejected
  for (int i = 0; i <= 4; ++i) {
    const double t = 2.0 + i * 0.01;
    integ.pushGimbalRelYaw(t, 0.0);
    integ.pushChassisTwist(t, 1.0, 0.0, 0.0);
  }
  const auto m_short = integ.consumeWindow(2.0, 2.5, 0.0, 0.0);
  EXPECT_FALSE(m_short.valid);
}

TEST(WheelOdomIntegratorTest, RejectsWindowWhenFrontSamplesWereEvicted)
{
  WheelOdomIntegratorParams params;
  params.min_coverage_ratio = 0.60;
  params.max_buffer_samples = 500;  // 5.0 s at 100 Hz
  params.max_sample_dt_sec = 0.25;
  WheelOdomIntegrator integ(params);

  for (int i = 0; i <= 600; ++i) {
    const double t = i * 0.01;  // 0.0 .. 6.0 s -> front samples 0.0 .. ~1.0 s evicted
    integ.pushGimbalRelYaw(t, 0.0);
    integ.pushChassisTwist(t, 1.0, 0.0, 0.0);
  }

  // Remaining buffer covers [~1.0, 6.0], which is > 80% of [0.0, 5.8], but start was evicted.
  const auto meas = integ.consumeWindow(0.0, 5.8, 0.0, 0.0);
  EXPECT_FALSE(meas.valid);
}
