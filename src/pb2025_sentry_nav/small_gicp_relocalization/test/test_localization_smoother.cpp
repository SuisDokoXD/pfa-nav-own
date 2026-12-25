// Copyright 2025 Lihan Chen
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

#include "small_gicp_relocalization/localization_smoother.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kDeg = M_PI / 180.0;

Eigen::Isometry3d makePose(double x, double y, double z, double r, double p, double yaw)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << x, y, z;
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()))
                 .toRotationMatrix();
  return T;
}

Eigen::Matrix<double, 6, 6> makeIsoHessian(double h_rot = 2e5, double h_trans = 2e5)
{
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * h_rot;
  H.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * h_trans;
  return H;
}

TEST(LocalizationSmootherTest, LocksLateralAxisWhilePropagatingDegenerateTunnelAxis)
{
  SmootherParams params;
  params.lag_sec = 5.0;
  params.warmup_frames = 2;
  LocalizationSmoother smoother(params);

  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  // Two open-hub warmup frames establishing exact pose
  for (int k = 1; k <= 2; ++k) {
    GicpMeasurement m;
    m.valid = true;
    m.converged = true;
    m.T_map_body = makePose(0.5 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    m.H = makeIsoHessian();
    m.inlier_ratio = 0.85;
    m.mean_error = 0.05;
    auto res = smoother.update(0.5 * k, m.T_map_body, m);
    ASSERT_TRUE(res.priorAccepted());
  }

  // Enter narrow tunnel for 10 frames (5.0 s): X is degenerate (false +0.35 m longitudinal bias),
  // while Y & Z have crisp parallel wall/floor constraints correcting a slow +0.01 m/step odom Y drift.
  Eigen::Matrix<double, 6, 6> H_tunnel = Eigen::Matrix<double, 6, 6>::Zero();
  H_tunnel.diagonal() << 2e5, 2e5, 2e5, 500.0, 3e5, 3.5e5;

  for (int k = 3; k <= 12; ++k) {
    const double true_x = 0.5 * k;
    const double odom_y = 0.01 * (k - 2);  // accumulates +0.10 m lateral drift in odom
    const Eigen::Isometry3d odom = makePose(true_x, odom_y, 0.0, 0.0, 0.0, 0.0);

    GicpMeasurement m;
    m.valid = true;
    m.converged = true;
    m.T_map_body = makePose(true_x + 0.35, 0.0, 0.0, 0.0, 0.0, 0.0);
    m.H = H_tunnel;
    m.inlier_ratio = 0.78;
    m.mean_error = 0.08;

    auto res = smoother.update(0.5 * k, odom, m);
    ASSERT_TRUE(res.priorAccepted());
    EXPECT_EQ(res.degenerate_trans_axes, 1);
    // Longitudinal X resists the +0.35 m degenerate GICP bias
    EXPECT_LT(std::abs(res.T_map_body_opt.translation().x() - true_x), 0.03);
    // Lateral Y stays tightly anchored to tunnel walls (< 0.02 m) despite +0.10 m odom drift
    EXPECT_LT(std::abs(res.T_map_body_opt.translation().y()), 0.02);
  }
}

TEST(LocalizationSmootherTest, Rejects2mOutlierSpikeWithoutJump)
{
  SmootherParams params;
  params.warmup_frames = 2;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.4 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.85, 0.05};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }

  // Inject a 2.0 m single-frame GICP outlier spike
  const auto odom5 = makePose(2.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement spike{true, true, makePose(4.0, 0.0, 0.0, 0.0, 0.0, 0.0), makeIsoHessian(),
                        0.90, 0.05};
  auto res = smoother.update(2.5, odom5, spike);
  EXPECT_EQ(res.prior_status, PriorStatus::REJECTED_INNOVATION_TRANS);
  EXPECT_LT((res.T_map_body_opt.translation() - odom5.translation()).norm(), 0.01);

  // Also test a moderate 0.25 m transient outlier (passes 0.8 m hard gate, damped by Huber + window)
  const auto odom6 = makePose(2.4, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement mild{true, true, makePose(2.65, 0.0, 0.0, 0.0, 0.0, 0.0), makeIsoHessian(),
                       0.80, 0.10};
  auto res6 = smoother.update(3.0, odom6, mild);
  EXPECT_TRUE(res6.priorAccepted());
  EXPECT_LT(std::abs(res6.T_map_body_opt.translation().x() - 2.4), 0.05);
}

TEST(LocalizationSmootherTest, RejectsYawOutlierAndBadQualityMeasurements)
{
  SmootherParams params;
  params.warmup_frames = 1;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  GicpMeasurement good{true, true, makePose(0.5, 0.0, 0.0, 0.0, 0.0, 0.0), makeIsoHessian(),
                       0.9,  0.05};
  ASSERT_TRUE(smoother.update(0.5, good.T_map_body, good).priorAccepted());

  const auto odom2 = makePose(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement bad_yaw{
    true, true, makePose(1.0, 0.0, 0.0, 0.0, 0.0, 40.0 * kDeg), makeIsoHessian(), 0.9, 0.05};
  EXPECT_EQ(
    smoother.update(1.0, odom2, bad_yaw).prior_status, PriorStatus::REJECTED_INNOVATION_YAW);

  GicpMeasurement low_inl{true, true, odom2, makeIsoHessian(), 0.15, 0.05};
  EXPECT_EQ(
    smoother.update(1.5, odom2, low_inl).prior_status, PriorStatus::REJECTED_LOW_INLIER_RATIO);

  GicpMeasurement hi_err{true, true, odom2, makeIsoHessian(), 0.80, 2.0};
  EXPECT_EQ(
    smoother.update(2.0, odom2, hi_err).prior_status, PriorStatus::REJECTED_HIGH_MEAN_ERROR);
}

TEST(LocalizationSmootherTest, Survives6ConsecutiveNonConvergedFramesAndRecoversSmoothly)
{
  SmootherParams params;
  params.lag_sec = 5.0;
  params.warmup_frames = 1;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  GicpMeasurement m0{true, true, makePose(0.5, 0.0, 0.0, 0.0, 0.0, 0.0), makeIsoHessian(),
                     0.9,  0.05};
  ASSERT_TRUE(smoother.update(0.5, m0.T_map_body, m0).priorAccepted());

  // 6 consecutive frames (3.0 s) where GICP does not converge
  for (int k = 2; k <= 7; ++k) {
    const auto odom = makePose(0.5 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement fail;
    fail.valid = true;
    fail.converged = false;
    auto res = smoother.update(0.5 * k, odom, fail);
    EXPECT_EQ(res.prior_status, PriorStatus::REJECTED_NOT_CONVERGED);
    EXPECT_FALSE(res.solver_recovered);
    EXPECT_NEAR(res.T_map_body_opt.translation().x(), 0.5 * k, 1e-4);
  }

  // Recover smoothly when GICP converges again across fixed-lag marginalization (> 5.0 s)
  for (int k = 8; k <= 18; ++k) {
    const auto odom = makePose(0.5 * k, 0.05, 0.0, 0.0, 0.0, 0.0);
    const auto gt = makePose(0.5 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement ok{true, true, gt, makeIsoHessian(), 0.85, 0.05};
    auto res = smoother.update(0.5 * k, odom, ok);
    EXPECT_TRUE(res.priorAccepted());
    EXPECT_FALSE(res.solver_recovered);
  }
  EXPECT_LT(std::abs(smoother.latestMapToOdom().translation().y() + 0.05), 0.01);
}

TEST(LocalizationSmootherTest, ResetsCleanlyOnInitialPoseAndWarmupSnaps)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.warmup_snap_trans_m = 0.25;
  LocalizationSmoother smoother(params);

  // Start near origin, then teleport via /initialpose to (10, -5)
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);
  const auto new_m2o = makePose(10.0, -5.0, 0.0, 0.0, 0.0, 0.5);
  const auto odom = makePose(1.0, 2.0, 0.0, 0.0, 0.0, 0.0);
  smoother.reset(new_m2o, odom, 10.0);
  EXPECT_TRUE(smoother.inWarmup());
  EXPECT_LT((smoother.latestMapToOdom().translation() - new_m2o.translation()).norm(), 1e-9);

  // First GICP match corrects a 0.60 m initial offset immediately via warmup snap
  const auto true_body = new_m2o * odom * makePose(0.60, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement m{true, true, true_body, makeIsoHessian(), 0.88, 0.04};
  auto res = smoother.update(10.5, odom, m);
  EXPECT_EQ(res.prior_status, PriorStatus::ACCEPTED_WARMUP_SNAP);
  EXPECT_LT((res.T_map_body_opt.translation() - true_body.translation()).norm(), 1e-6);
}

TEST(LocalizationSmootherTest, HandlesNonMonotonicTimestampsAndRotatedDegeneracy)
{
  SmootherParams params;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 10.0);

  // Backward timestamp should not crash IncrementalFixedLagSmoother
  const auto p1 = makePose(0.2, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement m1{true, true, p1, makeIsoHessian(), 0.9, 0.05};
  auto res = smoother.update(9.5, p1, m1);
  EXPECT_TRUE(res.priorAccepted());
  EXPECT_FALSE(res.solver_recovered);

  // 45-deg rotated tunnel degeneracy preserves exact eigenvector orientation
  const double c = std::cos(M_PI / 4.0);
  const double s = std::sin(M_PI / 4.0);
  Eigen::Matrix3d R45;
  R45 << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
  Eigen::Matrix3d D = Eigen::Vector3d(400.0, 2e5, 3e5).asDiagonal();
  Eigen::Matrix<double, 6, 6> H_rot = Eigen::Matrix<double, 6, 6>::Zero();
  H_rot.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
  H_rot.bottomRightCorner<3, 3>() = R45 * D * R45.transpose();

  int degen_cnt = 0;
  const auto H_spd =
    LocalizationSmoother::shapeInformationMatrix(H_rot, params, nullptr, nullptr, &degen_cnt);
  EXPECT_EQ(degen_cnt, 1);

  const Eigen::Matrix3d H_tt = H_spd.bottomRightCorner<3, 3>();
  const Eigen::Vector3d along(c, s, 0.0);
  const Eigen::Vector3d across(-s, c, 0.0);
  EXPECT_NEAR((along.transpose() * H_tt * along)(0, 0), params.degenerate_trans_info, 1e-4);
  EXPECT_GT((across.transpose() * H_tt * across)(0, 0), 500.0);
}

TEST(LocalizationSmootherTest, ConsistentThreeFramePriorRelocksAfterOdomZJump)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.max_trans_innovation_m = 0.80;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.3 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.92, 0.04};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }
  ASSERT_FALSE(smoother.inWarmup());

  // Simulate abrupt Point-LIO Z jump of +1.50 m after a ramp bump while GICP stays locked to map.
  // Frames 1 and 2 must remain REJECTED (guarding against transient spikes); frame 3 confirms and
  // cleanly re-anchors map->odom instead of starving in odom-only mode forever.
  for (int k = 1; k <= 3; ++k) {
    const double x = 1.2 + 0.2 * k;
    const auto odom_jumped = makePose(x, 0.0, 1.50, 0.0, 0.0, 0.0);
    const auto gicp_true = makePose(x, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, gicp_true, makeIsoHessian(), 0.96, 0.05};
    const auto res = smoother.update(2.0 + 0.5 * k, odom_jumped, m);
    if (k < 3) {
      EXPECT_EQ(res.prior_status, PriorStatus::REJECTED_INNOVATION_TRANS);
    } else {
      EXPECT_EQ(res.prior_status, PriorStatus::ACCEPTED_WARMUP_SNAP);
      EXPECT_NEAR(res.T_map_body_opt.translation().z(), 0.0, 1e-4);
      EXPECT_NEAR(res.T_map_odom_opt.translation().z(), -1.50, 1e-4);
    }
  }
}

TEST(LocalizationSmootherTest, DecoupledPureZInnovationAcceptedImmediately)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.max_trans_innovation_m = 0.80;
  params.max_z_innovation_m = 1.50;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.2 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.95, 0.04};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }
  ASSERT_FALSE(smoother.inWarmup());

  // Pure-Z jump of +0.92 m with tight XY (0.02 m) and yaw (0.0 deg) & high quality -> accepted!
  const auto odom_z = makePose(1.0, 0.0, 0.92, 0.0, 0.0, 0.0);
  const auto gicp_z = makePose(1.02, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement mz{true, true, gicp_z, makeIsoHessian(), 0.99, 0.05};
  const auto rz = smoother.update(2.5, odom_z, mz);
  EXPECT_EQ(rz.prior_status, PriorStatus::ACCEPTED);
  EXPECT_NEAR(rz.innovation_z_m, 0.92, 1e-3);
  EXPECT_NEAR(rz.innovation_xy_m, 0.02, 1e-3);
  EXPECT_LT(std::abs(rz.T_map_body_opt.translation().z()), 0.25);
}

TEST(LocalizationSmootherTest, LargeHorizontalInnovationStillRejectedWhenZDecoupled)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.max_trans_innovation_m = 0.80;
  params.max_z_innovation_m = 1.50;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.2 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.95, 0.04};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }

  // Horizontal jump of 0.95 m MUST still be rejected even with max_z_innovation_m = 1.50
  const auto odom_p = makePose(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  const auto gicp_bad = makePose(1.95, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement mb{true, true, gicp_bad, makeIsoHessian(), 0.99, 0.04};
  const auto rb = smoother.update(2.5, odom_p, mb);
  EXPECT_EQ(rb.prior_status, PriorStatus::REJECTED_INNOVATION_TRANS);
}

TEST(LocalizationSmootherTest, SingleAxisTunnelDegeneracyAllowsPureZThreeFrameRelock)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.max_trans_innovation_m = 0.80;
  params.max_z_innovation_m = 1.50;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.2 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.95, 0.04};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }

  // Build single-axis degenerate Hessian (degenerate along corridor X, well-constrained in Y & Z)
  Eigen::Matrix<double, 6, 6> H_tun = Eigen::Matrix<double, 6, 6>::Zero();
  H_tun.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
  H_tun.bottomRightCorner<3, 3>() = Eigen::Vector3d(400.0, 2e5, 2e5).asDiagonal();

  // Huge +2.10 m pure-Z jump (> max_z_innovation_m=1.50) in a 1-axis degenerate tunnel:
  // relocks cleanly on frame 3 instead of resetting relock_confirm_count_!
  for (int k = 1; k <= 3; ++k) {
    const double x = 0.8 + 0.2 * k;
    const auto odom_j = makePose(x, 0.0, 2.10, 0.0, 0.0, 0.0);
    const auto gicp_t = makePose(x, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, gicp_t, H_tun, 0.96, 0.05};
    const auto r = smoother.update(2.0 + 0.5 * k, odom_j, m);
    if (k < 3) {
      EXPECT_EQ(r.prior_status, PriorStatus::REJECTED_INNOVATION_TRANS);
    } else {
      EXPECT_EQ(r.prior_status, PriorStatus::ACCEPTED_WARMUP_SNAP);
      EXPECT_NEAR(r.T_map_odom_opt.translation().z(), -2.10, 1e-4);
    }
  }
}

TEST(LocalizationSmootherTest, RealisticMeanErrorPureZJumpAcceptedWithoutStall)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.max_trans_innovation_m = 0.80;
  params.max_z_innovation_m = 1.50;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.2 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 1.00, 0.22};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }

  // Realistic rmuc_2027 pure-Z drift (-1.18 m) with normal converged GICP mean_error=0.24
  // and tight XY (0.04 m) + yaw (0.0 deg): must be accepted immediately (no 200-frame stall).
  const auto odom_z = makePose(1.0, 0.0, -1.18, 0.0, 0.0, 0.0);
  const auto gicp_z = makePose(1.04, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement mz{true, true, gicp_z, makeIsoHessian(), 1.00, 0.24};
  const auto rz = smoother.update(2.5, odom_z, mz);
  EXPECT_EQ(rz.prior_status, PriorStatus::ACCEPTED);
  EXPECT_NEAR(rz.innovation_z_m, 1.18, 1e-3);
  EXPECT_NEAR(rz.innovation_xy_m, 0.04, 1e-3);

  // Horizontal outlier with same mean_error=0.24 must still be rejected.
  const auto odom_h = makePose(1.2, 0.0, -1.18, 0.0, 0.0, 0.0);
  const auto gicp_bad = makePose(2.3, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement mb{true, true, gicp_bad, makeIsoHessian(), 1.00, 0.24};
  const auto rb = smoother.update(3.0, odom_h, mb);
  EXPECT_EQ(rb.prior_status, PriorStatus::REJECTED_INNOVATION_TRANS);
}

TEST(LocalizationSmootherTest, WheelOdomRejectsHorizontalLioTeleportInDegenerateTunnel)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.wheel_odom_enable = true;
  params.wheel_xy_sigma = 0.03;
  params.wheel_lio_mismatch_thresh_m = 0.30;
  params.wheel_lio_mismatch_inflate = 6.0;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.2 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.95, 0.05};
    WheelOdomMeasurement w{true, 0.2, 0.0, 0.2};
    const auto r = smoother.update(0.5 * k, p, m, false, false, w);
    ASSERT_TRUE(r.priorAccepted());
    EXPECT_TRUE(r.wheel_factor_attached);
    EXPECT_FALSE(r.wheel_lio_mismatch);
  }

  // Inside a 1-axis degenerate straight tunnel (X corridor unobservable in GICP):
  // True motion is dx = +0.20 m (x = 1.00 m), wheels measure +0.20 m,
  // but Point-LIO glitches and teleports +0.90 m (x_odom = 1.70 m)!
  Eigen::Matrix<double, 6, 6> H_tun = Eigen::Matrix<double, 6, 6>::Zero();
  H_tun.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
  H_tun.bottomRightCorner<3, 3>() = Eigen::Vector3d(400.0, 2e5, 2e5).asDiagonal();

  const auto odom_glitch = makePose(1.70, 0.0, 0.0, 0.0, 0.0, 0.0);
  const auto gicp_tun = makePose(1.65, 0.0, 0.0, 0.0, 0.0, 0.0);  // slid along degenerate X
  GicpMeasurement mt{true, true, gicp_tun, H_tun, 0.90, 0.08};
  WheelOdomMeasurement w_true{true, 0.20, 0.0, 0.20};

  const auto r = smoother.update(2.5, odom_glitch, mt, false, false, w_true);
  EXPECT_TRUE(r.wheel_factor_attached);
  EXPECT_TRUE(r.wheel_lio_mismatch);
  // Wheel factor anchors X close to true 1.00 m instead of following LIO glitch to 1.70 m!
  EXPECT_NEAR(r.T_map_body_opt.translation().x(), 1.00, 0.15);
}

TEST(LocalizationSmootherTest, HuberWheelFactorResistsWheelSpinoutAgainstWall)
{
  SmootherParams params;
  params.warmup_frames = 3;
  params.wheel_odom_enable = true;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 4; ++k) {
    const auto p = makePose(0.2 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.95, 0.04};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }

  // Robot pressed against a wall: true & LIO & GICP displacement is 0.02 m,
  // while spinning wheels falsely report +1.80 m!
  const auto p_true = makePose(0.82, 0.0, 0.0, 0.0, 0.0, 0.0);
  GicpMeasurement m_good{true, true, p_true, makeIsoHessian(), 0.96, 0.04};
  WheelOdomMeasurement w_spinout{true, 1.80, 0.0, 1.80};

  const auto r = smoother.update(2.5, p_true, m_good, false, false, w_spinout);
  EXPECT_TRUE(r.priorAccepted());
  EXPECT_TRUE(r.wheel_factor_attached);
  // Asymmetric guard must NOT inflate LIO during wheel spinout!
  EXPECT_FALSE(r.wheel_lio_mismatch);
  EXPECT_NEAR(r.T_map_body_opt.translation().x(), 0.82, 0.03);
}

TEST(LocalizationSmootherTest, FloorCeilingZDoesNotFlagStrongXYAsDegenerate)
{
  SmootherParams params;
  params.degenerate_trans_eig_ratio = 0.04;

  // Real-log Hessians from 2026-12-25 runs where dense floor+ceiling inflate Z eigenvalue.
  {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
    H.bottomRightCorner<3, 3>() = Eigen::Vector3d(3214.0, 15000.0, 224290.0).asDiagonal();

    int degen_cnt = -1;
    const auto H_spd =
      LocalizationSmoother::shapeInformationMatrix(H, params, nullptr, nullptr, &degen_cnt);
    EXPECT_EQ(degen_cnt, 0);
    EXPECT_NEAR(H_spd(3, 3), params.info_scale * 3214.0, 1e-3);
  }
  {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
    H.bottomRightCorner<3, 3>() = Eigen::Vector3d(7735.0, 30000.0, 482159.0).asDiagonal();

    int degen_cnt = -1;
    const auto H_spd =
      LocalizationSmoother::shapeInformationMatrix(H, params, nullptr, nullptr, &degen_cnt);
    EXPECT_EQ(degen_cnt, 0);
    EXPECT_NEAR(H_spd(3, 3), params.info_scale * 7735.0, 1e-3);
  }
  // Dense long featureless tunnel (2000/200000 = 0.01 < 0.04) must still be flagged degenerate!
  {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
    H.bottomRightCorner<3, 3>() = Eigen::Vector3d(2000.0, 200000.0, 300000.0).asDiagonal();

    int degen_cnt = -1;
    const auto H_spd =
      LocalizationSmoother::shapeInformationMatrix(H, params, nullptr, nullptr, &degen_cnt);
    EXPECT_EQ(degen_cnt, 1);
    EXPECT_NEAR(H_spd(3, 3), params.degenerate_trans_info, 1e-4);
  }
  // Genuinely weak tunnel axis must still be flagged as degenerate.
  {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * 2e5;
    H.bottomRightCorner<3, 3>() = Eigen::Vector3d(500.0, 30000.0, 482159.0).asDiagonal();

    int degen_cnt = -1;
    const auto H_spd =
      LocalizationSmoother::shapeInformationMatrix(H, params, nullptr, nullptr, &degen_cnt);
    EXPECT_EQ(degen_cnt, 1);
    EXPECT_NEAR(H_spd(3, 3), params.degenerate_trans_info, 1e-4);
  }
}

TEST(LocalizationSmootherTest, FarFromOriginRelockIgnoresLeverArmAmplification)
{
  SmootherParams params;
  params.warmup_frames = 2;
  params.max_trans_innovation_m = 0.80;
  LocalizationSmoother smoother(params);
  smoother.reset(Eigen::Isometry3d::Identity(), makePose(20.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0);

  for (int k = 1; k <= 3; ++k) {
    const auto p = makePose(20.0 + 0.1 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    GicpMeasurement m{true, true, p, makeIsoHessian(), 0.95, 0.04};
    ASSERT_TRUE(smoother.update(0.5 * k, p, m).priorAccepted());
  }

  // Simulate 1.2 m relock at 20 m from odom origin with +/-0.8 deg yaw jitter between frames:
  // at origin ||M2.t - M1.t|| ~= 20 * 0.028 = 0.56 m > 0.25 m, but at robot pose diff is ~1 cm!
  const double yaws[3] = {0.0, 1.0 * kDeg, 0.2 * kDeg};
  for (int k = 0; k < 3; ++k) {
    const auto odom = makePose(20.3 + 0.05 * k, 0.0, 0.0, 0.0, 0.0, 0.0);
    const auto gicp = makePose(21.5 + 0.05 * k, 0.0, 0.0, 0.0, 0.0, yaws[k]);
    GicpMeasurement m{true, true, gicp, makeIsoHessian(), 0.95, 0.04};
    const auto res = smoother.update(2.0 + 0.5 * k, odom, m);
    if (k < 2) {
      EXPECT_EQ(res.prior_status, PriorStatus::REJECTED_INNOVATION_TRANS);
    } else {
      EXPECT_EQ(res.prior_status, PriorStatus::ACCEPTED_WARMUP_SNAP);
      EXPECT_NEAR(res.T_map_body_opt.translation().x(), 21.60, 1e-4);
    }
  }
}

}  // namespace
}  // namespace small_gicp_relocalization
