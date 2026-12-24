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

#include "point_lio/imu_odom_predictor.hpp"

using point_lio_fast::ImuOdomPredictor;
using point_lio_fast::ImuOdomPredictorParams;

TEST(ImuOdomPredictorTest, ConstantVelocityAndYawIntegrationIsAccurate)
{
  ImuOdomPredictorParams params;
  params.rate_hz = 50.0;
  params.max_extrap_sec = 0.20;
  ImuOdomPredictor pred(params);

  const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
  const Eigen::Vector3d bg(0.01, -0.02, 0.03);
  const Eigen::Vector3d ba(0.05, -0.04, 0.02);

  pred.resetAnchorAndReplay(
    1.0, Eigen::Vector3d(1.0, 2.0, 0.0), Eigen::Matrix3d::Identity(),
    Eigen::Vector3d(1.5, 0.0, 0.0), bg, ba, gravity);

  // Feed 200 Hz IMU for 0.10 s: pure Z spin at 4.0 rad/s, zero inertial accel (acc_meas = -g + ba)
  const double wz = 4.0;
  const Eigen::Vector3d gyro_meas = Eigen::Vector3d(0.0, 0.0, wz) + bg;
  const Eigen::Vector3d acc_meas = Eigen::Vector3d(0.0, 0.0, 9.81) + ba;
  int pub_count = 0;
  for (int i = 1; i <= 20; ++i) {
    const double t = 1.0 + i * 0.005;
    EXPECT_TRUE(pred.pushAndIntegrateImu(t, gyro_meas, acc_meas));
    if (pred.shouldPublish()) {
      ++pub_count;
      pred.markPublished();
    }
  }

  // Expected position: (1.0 + 1.5 * 0.10, 2.0, 0.0) = (1.15, 2.0, 0.0); yaw = 0.40 rad
  EXPECT_NEAR(pred.state().pos.x(), 1.15, 1e-4);
  EXPECT_NEAR(pred.state().pos.y(), 2.0, 1e-4);
  EXPECT_NEAR(pred.state().pos.z(), 0.0, 1e-4);

  const double yaw = std::atan2(
    2.0 * (pred.state().rot.w() * pred.state().rot.z() +
           pred.state().rot.x() * pred.state().rot.y()),
    1.0 - 2.0 * (pred.state().rot.y() * pred.state().rot.y() +
                 pred.state().rot.z() * pred.state().rot.z()));
  EXPECT_NEAR(yaw, 0.40, 1e-4);
  EXPECT_NEAR(pred.state().omega_body.z(), wz, 1e-6);
  // 50 Hz over 0.10 s -> 5-6 publications
  EXPECT_GE(pub_count, 5);
  EXPECT_LE(pub_count, 6);
}

TEST(ImuOdomPredictorTest, AnchorResetReplaysBufferedImuSamplesAfterSolveDelay)
{
  ImuOdomPredictor pred;
  const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
  const Eigen::Vector3d acc_flat(0.0, 0.0, 9.81);

  // Buffer 40 ms of 200 Hz IMU samples arriving while Point-LIO is solving frame t=2.00
  for (int i = 0; i <= 8; ++i) {
    pred.pushAndIntegrateImu(2.00 + i * 0.005, Eigen::Vector3d(0.0, 0.0, 2.0), acc_flat);
  }
  EXPECT_FALSE(pred.hasAnchor());

  // Now IKF finishes for t=2.00 with velocity 2.0 m/s along +X -> replay advances to t=2.04!
  pred.resetAnchorAndReplay(
    2.00, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), Eigen::Vector3d(2.0, 0.0, 0.0),
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);

  EXPECT_TRUE(pred.hasAnchor());
  EXPECT_NEAR(pred.state().stamp_sec, 2.04, 1e-9);
  EXPECT_NEAR(pred.state().pos.x(), 0.08, 1e-4);
}

TEST(ImuOdomPredictorTest, StopsExtrapolatingPastMaxHorizonAndClampsImpactAccel)
{
  ImuOdomPredictorParams params;
  params.max_extrap_sec = 0.10;
  params.max_world_accel_mps2 = 10.0;
  ImuOdomPredictor pred(params);

  const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
  pred.resetAnchorAndReplay(
    5.0, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);

  // Huge 500 m/s^2 collision spike must be clamped to 10 m/s^2 -> dv <= 0.10 m/s in 10 ms
  EXPECT_TRUE(
    pred.pushAndIntegrateImu(5.01, Eigen::Vector3d::Zero(), Eigen::Vector3d(500.0, 0.0, 9.81)));
  EXPECT_LE(pred.state().vel_world.norm(), 0.101);

  // Past max_extrap_sec (5.15 > 5.0 + 0.10), integration freezes safely
  EXPECT_FALSE(
    pred.pushAndIntegrateImu(5.15, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.0, 9.81)));
}

TEST(ImuOdomPredictorTest, ForcePublishNeverEmitsDuplicateOrBackwardStamp)
{
  ImuOdomPredictor pred;
  const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
  const Eigen::Vector3d acc_flat(0.0, 0.0, 9.81);

  pred.resetAnchorAndReplay(
    10.0, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0),
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);
  EXPECT_TRUE(pred.shouldPublish(true));
  pred.markPublished();

  // Dedicated IMU thread advances and publishes up to t=10.16
  for (int i = 1; i <= 32; ++i) {
    const double t = 10.0 + i * 0.005;
    EXPECT_TRUE(pred.pushAndIntegrateImu(t, Eigen::Vector3d::Zero(), acc_flat));
    if (pred.shouldPublish(false)) {
      pred.markPublished();
    }
  }
  EXPECT_NEAR(pred.state().stamp_sec, 10.16, 1e-9);

  // Main thread finishes LiDAR frame t=10.10 and replays buffered IMU up to t=10.16 (already pub'd)
  pred.resetAnchorAndReplay(
    10.10, Eigen::Vector3d(0.10, 0.0, 0.0), Eigen::Matrix3d::Identity(),
    Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);
  EXPECT_NEAR(pred.state().stamp_sec, 10.16, 1e-9);
  EXPECT_FALSE(pred.shouldPublish(true));

  // Next IMU sample at t=10.165 advances monotonically
  EXPECT_TRUE(pred.pushAndIntegrateImu(10.165, Eigen::Vector3d::Zero(), acc_flat));
  EXPECT_TRUE(pred.shouldPublish(true));
}

TEST(ImuOdomPredictorTest, AnchorResetBlendsDiscrepancySmoothlyWithoutSnap)
{
  ImuOdomPredictorParams params;
  params.anchor_blend_tau_sec = 0.10;
  params.max_blend_pos_m = 0.50;
  ImuOdomPredictor pred(params);

  const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
  const Eigen::Vector3d acc_flat(0.0, 0.0, 9.81);

  pred.resetAnchorAndReplay(
    1.00, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity(), Eigen::Vector3d(1.0, 0.0, 0.0),
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);

  for (int i = 1; i <= 20; ++i) {
    EXPECT_TRUE(pred.pushAndIntegrateImu(1.00 + i * 0.005, Eigen::Vector3d::Zero(), acc_flat));
  }
  const double x_before = pred.state().pos.x();  // 0.10 m

  // Second 10 Hz LIO anchor shifts by +6 cm at t=1.10 -> output must stay C0-continuous (no snap!)
  pred.resetAnchorAndReplay(
    1.10, Eigen::Vector3d(0.16, 0.0, 0.0), Eigen::Matrix3d::Identity(),
    Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);
  EXPECT_NEAR(pred.state().pos.x(), x_before, 1e-6);

  // Over next 0.10 s (= 1 tau), raw advances to 0.26 m; output smoothly converges ~63% of the 6 cm
  for (int i = 1; i <= 20; ++i) {
    EXPECT_TRUE(pred.pushAndIntegrateImu(1.10 + i * 0.005, Eigen::Vector3d::Zero(), acc_flat));
  }
  const double expected_after_1tau = 0.26 - 0.06 * std::exp(-1.0);
  EXPECT_NEAR(pred.state().pos.x(), expected_after_1tau, 2e-3);

  // Huge >0.50 m reloc/reset jump must snap immediately
  pred.resetAnchorAndReplay(
    1.20, Eigen::Vector3d(2.00, 0.0, 0.0), Eigen::Matrix3d::Identity(),
    Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);
  EXPECT_NEAR(pred.state().pos.x(), 2.00, 1e-6);
}

TEST(ImuOdomPredictorTest, BackloggedAnchorResetAtExtrapCapNeverFreezesOrTeleports)
{
  ImuOdomPredictorParams params;
  params.max_extrap_sec = 0.20;
  params.anchor_blend_tau_sec = 0.08;
  params.max_blend_pos_m = 0.50;
  ImuOdomPredictor pred(params);

  const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
  const Eigen::Vector3d acc_flat(0.0, 0.0, 9.81);
  const Eigen::Vector3d vel(2.0, 0.0, 0.0);

  // Live IMU is already 0.60 s ahead of the 10 Hz LIO anchors (t = 1.00 .. 1.90)
  for (int i = 0; i <= 180; ++i) {
    pred.pushAndIntegrateImu(1.00 + i * 0.005, Eigen::Vector3d::Zero(), acc_flat);
  }

  double prev_x = 0.0;
  for (int k = 0; k < 4; ++k) {
    const double t_anchor = 1.00 + 0.10 * k;
    const double x_anchor = 2.0 * (t_anchor - 1.00);
    pred.resetAnchorAndReplay(
      t_anchor, Eigen::Vector3d(x_anchor, 0.0, 0.0), Eigen::Matrix3d::Identity(),
      vel, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), gravity);
    const double cur_x = pred.state().pos.x();
    if (k > 0) {
      const double step_dx = cur_x - prev_x;
      EXPECT_GT(step_dx, 0.15);
      EXPECT_LT(step_dx, 0.25);
    }
    prev_x = cur_x;
  }
}
