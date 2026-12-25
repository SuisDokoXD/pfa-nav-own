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
#include <vector>

#include "loop_closure_3d/pose_graph_optimizer.hpp"

namespace loop_closure_3d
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

Eigen::Matrix<double, 6, 6> makeWellConstrainedHessian(double h_rot = 2e5, double h_trans = 2e5)
{
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  H.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * h_rot;
  H.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * h_trans;
  return H;
}

TEST(PoseGraphOptimizerTest, ClosesDrifted100mRectangleLoop)
{
  OptimizerParams params;
  params.required_consecutive_large_loops = 1;
  params.cauchy_scale = 5.0;  // keep pull strong on clean large loop closure
  PoseGraphOptimizer opt(params);

  // Build 100-keyframe rectangle returning to origin (perimeter = 100 m) with gradual drift:
  // final accumulated drift = (+0.40 m X, -0.25 m Y, +0.15 m Z, +4.0 deg yaw).
  constexpr int kSteps = 100;
  std::vector<Eigen::Isometry3d> gt(kSteps + 1);
  for (int i = 0; i <= kSteps; ++i) {
    double x = 0.0;
    double y = 0.0;
    if (i <= 25) {
      x = i * 1.2;
      y = 0.0;
    } else if (i <= 50) {
      x = 30.0;
      y = (i - 25) * 0.8;
    } else if (i <= 75) {
      x = 30.0 - (i - 50) * 1.2;
      y = 20.0;
    } else {
      x = 0.0;
      y = 20.0 - (i - 75) * 0.8;
    }
    gt[i] = makePose(x, y, 0.0, 0.0, 0.0, 0.0);

    const double frac = static_cast<double>(i) / static_cast<double>(kSteps);
    const Eigen::Isometry3d drifted = makePose(
      x + 0.40 * frac,
      y - 0.25 * frac,
      0.15 * frac,
      0.0,
      0.0,
      4.0 * kDeg * frac);
    ASSERT_TRUE(opt.addOdometryKeyFrame(static_cast<std::uint64_t>(i), drifted));
  }

  ASSERT_NEAR(opt.optimizedPose(kSteps).translation().x(), 0.40, 1e-4);
  ASSERT_NEAR(opt.optimizedPose(kSteps).translation().z(), 0.15, 1e-4);

  // Exact loop measurement between KF 0 and KF 100 (both at origin)
  // Typical 360-deg LiDAR rotational Hessian at r~3-5 m is ~5-10x translational Hessian.
  const Eigen::Isometry3d T_0_100 = gt[0].inverse() * gt[kSteps];
  const auto decision = opt.tryAddLoopFactor(
    0, kSteps, T_0_100, makeWellConstrainedHessian(2e6, 4e5), 0.85, 0.05, true);

  EXPECT_TRUE(decision.accepted()) << loopRejectReasonToString(decision.reason);
  EXPECT_EQ(opt.numLoopFactors(), 1u);

  const Eigen::Isometry3d closed = opt.optimizedPose(kSteps);
  EXPECT_LT(closed.translation().norm(), 0.01);
  EXPECT_LT(
    std::abs(PoseGraphOptimizer::yawDifferenceRad(Eigen::Matrix3d::Identity(), closed.rotation())),
    0.5 * kDeg);
}

TEST(PoseGraphOptimizerTest, Rejects180DegSymmetricDecoyLoop)
{
  PoseGraphOptimizer opt;
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(opt.addOdometryKeyFrame(i, makePose(i * 0.5, 0.0, 0.0, 0.0, 0.0, 0.0)));
  }
  // Return close to start in position (within loop_search_radius), facing same direction
  ASSERT_TRUE(opt.addOdometryKeyFrame(20, makePose(0.1, 0.05, 0.0, 0.0, 0.0, 0.0)));

  const Eigen::Isometry3d before = opt.optimizedPose(20);

  // Inject an RMUC-style 180-deg symmetric decoy measurement
  const Eigen::Isometry3d decoy = makePose(0.1, 0.05, 0.0, 0.0, 0.0, M_PI);
  const auto decision = opt.tryAddLoopFactor(
    0, 20, decoy, makeWellConstrainedHessian(), 0.98, 0.02, true);

  EXPECT_EQ(decision.reason, LoopRejectReason::PRIOR_YAW_GATE);
  EXPECT_NEAR(decision.prior_yaw_diff_deg, 180.0, 1e-3);
  EXPECT_EQ(opt.numLoopFactors(), 0u);
  EXPECT_NEAR((opt.optimizedPose(20).translation() - before.translation()).norm(), 0.0, 1e-9);
}

TEST(PoseGraphOptimizerTest, RejectsLargeTranslationOutlier)
{
  PoseGraphOptimizer opt;
  ASSERT_TRUE(opt.addOdometryKeyFrame(0, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(1, makePose(0.5, 0.0, 0.0, 0.0, 0.0, 0.0)));

  // 2.5 m mismatch exceeds default 1.2 m prior translation gate
  const auto decision = opt.tryAddLoopFactor(
    0, 1, makePose(3.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    makeWellConstrainedHessian(), 0.90, 0.03, true);

  EXPECT_EQ(decision.reason, LoopRejectReason::PRIOR_TRANS_GATE);
  EXPECT_EQ(opt.numLoopFactors(), 0u);
}

TEST(PoseGraphOptimizerTest, RejectsDegenerateNarrowTunnelHessian)
{
  PoseGraphOptimizer opt;
  ASSERT_TRUE(opt.addOdometryKeyFrame(0, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(1, makePose(0.2, 0.0, 0.0, 0.0, 0.0, 0.0)));

  // Case A: absolute eigenvalue below min_trans_eigenvalue (lambda_x = 2.0 < 25.0)
  Eigen::Matrix<double, 6, 6> H_sparse = Eigen::Matrix<double, 6, 6>::Zero();
  H_sparse.diagonal() << 500.0, 500.0, 500.0, 2.0, 800.0, 800.0;
  auto d1 = opt.tryAddLoopFactor(
    0, 1, makePose(0.2, 0.0, 0.0, 0.0, 0.0, 0.0), H_sparse, 0.80, 0.05, true);
  EXPECT_EQ(d1.reason, LoopRejectReason::DEGENERATE_CORRIDOR);

  // Case B: dense tunnel scan (lambda_x = 750 > 25, but lambda_x / lambda_z = 0.002 < 0.01)
  Eigen::Matrix<double, 6, 6> H_tunnel = Eigen::Matrix<double, 6, 6>::Zero();
  H_tunnel.diagonal() << 2e5, 2e5, 2e5, 750.0, 3e5, 3.5e5;
  auto d2 = opt.tryAddLoopFactor(
    0, 1, makePose(0.2, 0.0, 0.0, 0.0, 0.0, 0.0), H_tunnel, 0.85, 0.05, true);
  EXPECT_EQ(d2.reason, LoopRejectReason::DEGENERATE_CORRIDOR);
  EXPECT_EQ(opt.numLoopFactors(), 0u);
}

TEST(PoseGraphOptimizerTest, RejectsLowInlierAndHighError)
{
  PoseGraphOptimizer opt;
  ASSERT_TRUE(opt.addOdometryKeyFrame(0, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(1, makePose(0.1, 0.0, 0.0, 0.0, 0.0, 0.0)));

  auto d_conv = opt.tryAddLoopFactor(
    0, 1, makePose(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), makeWellConstrainedHessian(), 0.9, 0.05, false);
  EXPECT_EQ(d_conv.reason, LoopRejectReason::NOT_CONVERGED);

  auto d_inl = opt.tryAddLoopFactor(
    0, 1, makePose(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), makeWellConstrainedHessian(), 0.25, 0.05, true);
  EXPECT_EQ(d_inl.reason, LoopRejectReason::LOW_INLIER_RATIO);

  auto d_err = opt.tryAddLoopFactor(
    0, 1, makePose(0.1, 0.0, 0.0, 0.0, 0.0, 0.0), makeWellConstrainedHessian(), 0.80, 1.20, true);
  EXPECT_EQ(d_err.reason, LoopRejectReason::HIGH_MEAN_ERROR);
}

TEST(PoseGraphOptimizerTest, GroundNormalizationEliminates91mmLifterStep)
{
  constexpr double kTopOffset = 0.3048;
  constexpr double kMidOffset = 0.2592;
  constexpr double kBotOffset = 0.2136;

  // Flat ground at z = 0; physical LiDAR drops by -91.2 mm across TOP -> MID -> BOT -> TOP
  const Eigen::Isometry3d lidar_top = makePose(0.0, 0.0, kTopOffset, 0.0, 0.0, 0.0);
  const Eigen::Isometry3d lidar_mid = makePose(1.0, 0.0, kMidOffset, 0.0, 0.0, 0.0);
  const Eigen::Isometry3d lidar_bot = makePose(2.0, 0.0, kBotOffset, 0.0, 0.0, 0.0);
  const Eigen::Isometry3d lidar_bot_ret = makePose(0.0, 0.0, kBotOffset, 0.0, 0.0, 0.0);

  const Eigen::Isometry3d kf0 = PoseGraphOptimizer::normalizeGroundPose(lidar_top, kTopOffset);
  const Eigen::Isometry3d kf1 = PoseGraphOptimizer::normalizeGroundPose(lidar_mid, kMidOffset);
  const Eigen::Isometry3d kf2 = PoseGraphOptimizer::normalizeGroundPose(lidar_bot, kBotOffset);
  const Eigen::Isometry3d kf3 = PoseGraphOptimizer::normalizeGroundPose(lidar_bot_ret, kBotOffset);

  EXPECT_NEAR(kf0.translation().z(), 0.0, 1e-9);
  EXPECT_NEAR(kf1.translation().z(), 0.0, 1e-9);
  EXPECT_NEAR(kf2.translation().z(), 0.0, 1e-9);
  EXPECT_NEAR(kf3.translation().z(), 0.0, 1e-9);

  // Verify tilted reprojection is an exact mathematical identity (zero Z bias on 11.8 deg ramp)
  const Eigen::Isometry3d tilted_lidar = makePose(4.7, 5.2, 0.55, 0.02, 11.8 * kDeg, 0.7);
  const Eigen::Isometry3d tilted_kf =
    PoseGraphOptimizer::normalizeGroundPose(tilted_lidar, kMidOffset);
  EXPECT_TRUE(PoseGraphOptimizer::isPoseTilted(tilted_kf, 6.0));

  const Eigen::Vector3d p_odom(5.3, 4.9, 0.24);
  const Eigen::Vector3d p_local = tilted_kf.inverse() * p_odom;
  const Eigen::Vector3d p_reproj = tilted_kf * p_local;
  EXPECT_LT((p_reproj - p_odom).norm(), 1e-12);

  // Loop closure between TOP KF0 and BOT KF3 produces zero 91.2 mm vertical step
  PoseGraphOptimizer opt;
  ASSERT_TRUE(opt.addOdometryKeyFrame(0, kf0, false, false));
  ASSERT_TRUE(opt.addOdometryKeyFrame(1, kf1, false, true));
  ASSERT_TRUE(opt.addOdometryKeyFrame(2, kf2, false, true));
  ASSERT_TRUE(opt.addOdometryKeyFrame(3, kf3, false, false));

  const auto dec = opt.tryAddLoopFactor(
    0, 3, Eigen::Isometry3d::Identity(), makeWellConstrainedHessian(), 0.90, 0.04, true);
  EXPECT_TRUE(dec.accepted());
  for (std::uint64_t id = 0; id <= 3; ++id) {
    EXPECT_NEAR(opt.optimizedPose(id).translation().z(), 0.0, 1e-4);
  }
}

TEST(PoseGraphOptimizerTest, TiltAdaptiveNoiseAbsorbsZErrorOnRampSegment)
{
  OptimizerParams params;
  params.odom_z_sigma = 0.01;
  params.tilted_z_sigma = 0.12;
  params.cauchy_scale = 5.0;
  params.required_consecutive_large_loops = 1;
  PoseGraphOptimizer opt(params);

  // KFs 0..5 flat, KFs 6..10 tilted ramp where +0.20 m Z error accumulated, KFs 11..16 flat back to origin
  double z_cur = 0.0;
  for (int i = 0; i <= 16; ++i) {
    const bool tilted = (i >= 6 && i <= 10);
    if (tilted) {
      z_cur += 0.04;  // +0.20 m drift strictly on the ramp
    }
    const double angle = 2.0 * M_PI * static_cast<double>(i) / 16.0;
    const double x = 4.0 * (1.0 - std::cos(angle));
    const double y = 4.0 * std::sin(angle);
    ASSERT_TRUE(opt.addOdometryKeyFrame(i, makePose(x, y, z_cur, 0.0, 0.0, 0.0), tilted, false));
  }

  // Loop closure anchors KF 16 back to z = 0 matching KF 0
  const auto dec = opt.tryAddLoopFactor(
    0, 16, Eigen::Isometry3d::Identity(), makeWellConstrainedHessian(4e5, 4e5), 0.9, 0.03, true);
  ASSERT_TRUE(dec.accepted());

  // Measure mean |dz_correction| per edge on flat vs tilted segments (both world Z and local BetweenFactor Z)
  auto edgeWorldZCorr = [&](int k) {
    const double dz_odom =
      opt.odometryPose(k).translation().z() - opt.odometryPose(k - 1).translation().z();
    const double dz_opt =
      opt.optimizedPose(k).translation().z() - opt.optimizedPose(k - 1).translation().z();
    return std::abs(dz_opt - dz_odom);
  };
  auto edgeLocalZCorr = [&](int k) {
    const double dz_odom =
      (opt.odometryPose(k - 1).inverse() * opt.odometryPose(k)).translation().z();
    const double dz_opt =
      (opt.optimizedPose(k - 1).inverse() * opt.optimizedPose(k)).translation().z();
    return std::abs(dz_opt - dz_odom);
  };

  double flat_world_sum = 0.0;
  double flat_local_sum = 0.0;
  int flat_cnt = 0;
  double ramp_world_sum = 0.0;
  double ramp_local_sum = 0.0;
  int ramp_cnt = 0;
  for (int k = 1; k <= 16; ++k) {
    if (k >= 6 && k <= 10) {
      ramp_world_sum += edgeWorldZCorr(k);
      ramp_local_sum += edgeLocalZCorr(k);
      ++ramp_cnt;
    } else {
      flat_world_sum += edgeWorldZCorr(k);
      flat_local_sum += edgeLocalZCorr(k);
      ++flat_cnt;
    }
  }
  const double flat_world_mean = flat_world_sum / flat_cnt;
  const double ramp_world_mean = ramp_world_sum / ramp_cnt;
  const double flat_local_mean = flat_local_sum / flat_cnt;
  const double ramp_local_mean = ramp_local_sum / ramp_cnt;

  // Local BetweenFactor variance ratio (0.12 / 0.01)^2 = 144 -> ramp absorbs vastly more Z error;
  // in world Z, small SE(3) roll/pitch adjustments share a fraction across the 4m circle (>5x).
  EXPECT_GT(ramp_local_mean, 50.0 * flat_local_mean);
  EXPECT_GT(ramp_world_mean, 5.0 * flat_world_mean);
  EXPECT_NEAR(opt.optimizedPose(16).translation().z(), 0.0, 0.01);
}

TEST(PoseGraphOptimizerTest, ConsecutiveConfirmationGatesLargeLoopShifts)
{
  OptimizerParams params;
  params.large_loop_shift_threshold_m = 0.35;
  params.required_consecutive_large_loops = 2;
  params.consecutive_kf_window = 3;
  PoseGraphOptimizer opt(params);

  for (int i = 0; i <= 10; ++i) {
    ASSERT_TRUE(opt.addOdometryKeyFrame(i, makePose(i * 0.8, 0.0, 0.0, 0.0, 0.0, 0.0)));
  }
  // Return with 0.50 m shift (> 0.35 m threshold, <= 1.2 m hard gate)
  ASSERT_TRUE(opt.addOdometryKeyFrame(11, makePose(0.50, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(12, makePose(1.30, 0.0, 0.0, 0.0, 0.0, 0.0)));

  auto d1 = opt.tryAddLoopFactor(
    0, 11, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), makeWellConstrainedHessian(), 0.85, 0.05, true);
  EXPECT_EQ(d1.reason, LoopRejectReason::PENDING_CONFIRMATION);
  EXPECT_EQ(opt.numLoopFactors(), 0u);

  // Second consistent measurement (KF 12 aligns with KF 1 -> same -0.50 m shift) confirms it!
  auto d2 = opt.tryAddLoopFactor(
    1, 12, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), makeWellConstrainedHessian(), 0.85, 0.05, true);
  EXPECT_EQ(d2.reason, LoopRejectReason::ACCEPTED);
  EXPECT_EQ(opt.numLoopFactors(), 1u);
}

TEST(PoseGraphOptimizerTest, ConsecutiveLargeLoopIgnoresOriginYawLeverArm)
{
  OptimizerParams params;
  params.large_loop_shift_threshold_m = 0.35;
  params.required_consecutive_large_loops = 2;
  params.consecutive_kf_window = 3;
  params.consecutive_consistency_trans_m = 0.30;
  params.consecutive_consistency_yaw_deg = 8.0;
  PoseGraphOptimizer opt(params);

  // Far-from-origin loop closure: at x = 15 m, a 1.5 deg yaw difference induces a
  // ~0.39 m lever-arm translation at the map origin (> 0.30 m), even though the robot-pose
  // shift in map frame is identical.
  ASSERT_TRUE(opt.addOdometryKeyFrame(0, makePose(15.0, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(1, makePose(15.8, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(2, makePose(15.5, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(3, makePose(16.3, 0.0, 0.0, 0.0, 0.0, 0.0)));

  auto d1 = opt.tryAddLoopFactor(
    0, 2, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), makeWellConstrainedHessian(), 0.85, 0.05, true);
  EXPECT_EQ(d1.reason, LoopRejectReason::PENDING_CONFIRMATION);

  auto d2 = opt.tryAddLoopFactor(
    1, 3, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 1.5 * kDeg),
    makeWellConstrainedHessian(), 0.85, 0.05, true);
  EXPECT_EQ(d2.reason, LoopRejectReason::ACCEPTED);
  EXPECT_EQ(opt.numLoopFactors(), 1u);
}

TEST(PoseGraphOptimizerTest, ClampedInformationIsAlwaysStrictlySpdAndReprojectsCleanly)
{
  Eigen::Matrix<double, 6, 6> H_bad = Eigen::Matrix<double, 6, 6>::Zero();
  H_bad.diagonal() << -50.0, 1e9, 100.0, 0.0, 5e8, 500.0;
  H_bad(0, 4) = 1e4;
  H_bad(4, 0) = 1e4;

  const auto H_spd = PoseGraphOptimizer::buildClampedInformation(
    H_bad, 0.005, 10.0, 4000.0, 10.0, 2500.0);
  EXPECT_TRUE(H_spd.allFinite());
  EXPECT_LT((H_spd - H_spd.transpose()).norm(), 1e-10);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(H_spd);
  EXPECT_GE(eig.eigenvalues().minCoeff(), 9.99);
  EXPECT_LE(eig.eigenvalues().maxCoeff(), 4000.01);

  // Reprojection merges overlapping planar frames after pose correction
  auto c0 = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  c0->points.push_back(pcl::PointXYZ(1.0f, 2.0f, 0.0f));
  auto c1 = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  c1->points.push_back(pcl::PointXYZ(0.0f, 2.0f, 0.0f));

  std::vector<std::pair<Eigen::Isometry3d, pcl::PointCloud<pcl::PointXYZ>::ConstPtr>> frames = {
    {makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), c0},
    {makePose(1.0, 0.0, 0.0, 0.0, 0.0, 0.0), c1},
  };
  auto merged = PoseGraphOptimizer::reprojectPointCloud(frames, 0.05, 1);
  ASSERT_EQ(merged->size(), 1u);
  EXPECT_NEAR(merged->points[0].x, 1.0f, 1e-4f);
  EXPECT_NEAR(merged->points[0].y, 2.0f, 1e-4f);
}

TEST(PoseGraphOptimizerTest, WheelOdomRejectsHorizontalLioTeleportInSlamGraph)
{
  OptimizerParams params;
  params.wheel_odom_enable = true;
  params.wheel_xy_sigma = 0.03;
  params.wheel_lio_mismatch_thresh_m = 0.30;
  params.wheel_lio_mismatch_inflate = 6.0;
  PoseGraphOptimizer opt(params);

  ASSERT_TRUE(opt.addOdometryKeyFrame(0, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)));
  ASSERT_TRUE(opt.addOdometryKeyFrame(
    1, makePose(0.8, 0.0, 0.0, 0.0, 0.0, 0.0), false, false, WheelOdomEdge{true, 0.8, 0.0, 0.8}));

  // Straight tunnel impact: true motion is +0.8 m (x=1.6 m) measured by wheels,
  // while Point-LIO teleports +1.7 m (x_odom = 2.5 m).
  ASSERT_TRUE(opt.addOdometryKeyFrame(
    2, makePose(2.5, 0.0, 0.0, 0.0, 0.0, 0.0), false, false, WheelOdomEdge{true, 0.8, 0.0, 0.8}));

  EXPECT_EQ(opt.numWheelFactors(), 2u);
  EXPECT_EQ(opt.numWheelLioMismatches(), 1u);
  EXPECT_NEAR(opt.optimizedPose(2).translation().x(), 1.6, 0.10);
}

TEST(PoseGraphOptimizerTest, HuberWheelFactorResistsWheelSpinoutInSlamGraph)
{
  OptimizerParams params;
  params.wheel_odom_enable = true;
  PoseGraphOptimizer opt(params);

  ASSERT_TRUE(opt.addOdometryKeyFrame(0, makePose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)));
  // Robot pressed against wall: true & LIO motion is +0.10 m while spinning wheels report +2.0 m.
  ASSERT_TRUE(opt.addOdometryKeyFrame(
    1, makePose(0.10, 0.0, 0.0, 0.0, 0.0, 0.0), false, false, WheelOdomEdge{true, 2.0, 0.0, 2.0}));

  EXPECT_EQ(opt.numWheelFactors(), 1u);
  EXPECT_EQ(opt.numWheelLioMismatches(), 0u);
  EXPECT_NEAR(opt.optimizedPose(1).translation().x(), 0.10, 0.05);
}

}  // namespace
}  // namespace loop_closure_3d
