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
#include "loop_closure_3d/stage3_tf_and_map.hpp"

namespace loop_closure_3d
{
namespace
{

constexpr double kDeg = M_PI / 180.0;

Eigen::Isometry3d makePose3D(double x, double y, double z, double r, double p, double yaw)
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

TEST(Stage3TfAndMapTest, Planar2DMapToOdomHasZeroTiltLeverArm)
{
  // Robot on an 11.8 deg ramp far from origin: odom has +0.12 m Z drift and +2.0 deg pitch error,
  // but ZERO XY/yaw error. Lever-arm-free 2D projection must yield exact identity map->odom.
  const Eigen::Isometry3d T_odom_kf = makePose3D(15.0, -8.0, 0.85, 0.5 * kDeg, 13.8 * kDeg, 0.6);
  const Eigen::Isometry3d T_map_kf = makePose3D(15.0, -8.0, 0.73, 0.0, 11.8 * kDeg, 0.6);

  const Pose2D m2o = computeMapToOdom2D(T_map_kf, T_odom_kf);
  EXPECT_NEAR(m2o.x, 0.0, 1e-12);
  EXPECT_NEAR(m2o.y, 0.0, 1e-12);
  EXPECT_NEAR(m2o.yaw, 0.0, 1e-12);

  // Also check pure planar 3D conversion has zero Z, roll, pitch.
  const Eigen::Isometry3d T_2d = m2o.toIsometry3d();
  EXPECT_NEAR(T_2d.translation().z(), 0.0, 1e-12);
  EXPECT_NEAR(T_2d.rotation()(2, 2), 1.0, 1e-12);

  // Non-zero XY + yaw shift on tilted ramp maps odom_kf to map_kf identically in SE(2).
  const Eigen::Isometry3d T_map_shifted =
    makePose3D(14.70, -7.80, 0.70, 0.0, 11.8 * kDeg, 0.6 + 3.0 * kDeg);
  const Pose2D m2o_shift = computeMapToOdom2D(T_map_shifted, T_odom_kf);
  const Pose2D mapped = m2o_shift.compose(Pose2D::fromIsometry3d(T_odom_kf));
  EXPECT_NEAR(mapped.x, 14.70, 1e-10);
  EXPECT_NEAR(mapped.y, -7.80, 1e-10);
  EXPECT_NEAR(wrapAngleRad(mapped.yaw - (0.6 + 3.0 * kDeg)), 0.0, 1e-10);
}

TEST(Stage3TfAndMapTest, SlewRateClampsStepAndPreventsYawLeverArmSwing)
{
  SlewTfParams params;
  params.max_trans_step_m = 0.08;
  params.max_yaw_step_rad = 2.0 * kDeg;
  SlewLimitedTf2D smoother(params);

  // Robot is 10 m away from map origin; loop corrects +4.0 deg yaw around the robot so its
  // map XY position does not change, only yaw changes by +4.0 deg.
  const Pose2D robot_odom{10.0, 0.0, 0.0};
  const Pose2D target_robot_map{10.0, 0.0, 4.0 * kDeg};
  const Pose2D target_m2o = target_robot_map.compose(robot_odom.inverse());
  smoother.setTarget(target_m2o);

  // Tick 1: yaw advances by exactly 2.0 deg, robot XY moves 0.000 m (no sideways swing!).
  const auto s1 = smoother.step(false, robot_odom);
  EXPECT_TRUE(s1.moved);
  EXPECT_NEAR(s1.robot_trans_step_m, 0.0, 1e-9);
  EXPECT_NEAR(s1.robot_yaw_step_rad, 2.0 * kDeg, 1e-9);
  const Pose2D p1 = s1.published_m2o.compose(robot_odom);
  EXPECT_NEAR(p1.x, 10.0, 1e-9);
  EXPECT_NEAR(p1.y, 0.0, 1e-9);
  EXPECT_NEAR(p1.yaw, 2.0 * kDeg, 1e-9);

  // Tick 2: reaches exact target.
  const auto s2 = smoother.step(false, robot_odom);
  EXPECT_TRUE(s2.moved);
  EXPECT_NEAR(s2.remaining_trans_m, 0.0, 1e-9);
  EXPECT_NEAR(s2.remaining_yaw_rad, 0.0, 1e-9);
  const Pose2D p2 = s2.published_m2o.compose(robot_odom);
  EXPECT_NEAR(p2.x, 10.0, 1e-9);
  EXPECT_NEAR(p2.y, 0.0, 1e-9);
  EXPECT_NEAR(p2.yaw, 4.0 * kDeg, 1e-9);
}

TEST(Stage3TfAndMapTest, TunnelFreezeHoldsTfConstantThenSmoothlyCatchesUp)
{
  SlewTfParams params;
  params.max_trans_step_m = 0.08;
  params.max_yaw_step_rad = 2.0 * kDeg;
  SlewLimitedTf2D smoother(params);

  const Pose2D robot_odom{2.0, 5.95, 0.0};
  // Loop correction of (+0.40 m X, +6.0 deg yaw) arrives while inside a tunnel.
  const Pose2D target_robot_map{2.40, 5.95, 6.0 * kDeg};
  smoother.setTarget(target_robot_map.compose(robot_odom.inverse()));

  // 10 ticks while tunnel_align_status != IDLE: published TF must stay bit-for-bit constant!
  for (int tick = 0; tick < 10; ++tick) {
    const auto res = smoother.step(true, robot_odom);
    EXPECT_TRUE(res.was_frozen);
    EXPECT_FALSE(res.moved);
    EXPECT_DOUBLE_EQ(res.published_m2o.x, 0.0);
    EXPECT_DOUBLE_EQ(res.published_m2o.y, 0.0);
    EXPECT_DOUBLE_EQ(res.published_m2o.yaw, 0.0);
    EXPECT_NEAR(res.remaining_trans_m, 0.40, 1e-9);
  }

  // Exit tunnel (IDLE): 0.40 m at 0.08 m/tick takes 5 ticks; 6.0 deg at 2.0 deg/tick takes 3 ticks.
  for (int tick = 1; tick <= 5; ++tick) {
    const auto res = smoother.step(false, robot_odom);
    EXPECT_FALSE(res.was_frozen);
    EXPECT_LE(res.robot_trans_step_m, 0.08 + 1e-9);
    EXPECT_LE(res.robot_yaw_step_rad, 2.0 * kDeg + 1e-9);
  }

  const Pose2D p_final = smoother.published().compose(robot_odom);
  EXPECT_NEAR(p_final.x, 2.40, 1e-9);
  EXPECT_NEAR(p_final.y, 5.95, 1e-9);
  EXPECT_NEAR(p_final.yaw, 6.0 * kDeg, 1e-9);
}

TEST(Stage3TfAndMapTest, ReRasterizerEliminatesGhostWallAndCarvesTunnelsCleanly)
{
  Map2DRasterParams params;
  params.resolution = 0.05;
  params.max_range_m = 10.0;
  params.bounds_quantum_m = 1.0;
  params.bounds_padding_m = 0.5;

  // Build synthetic terrain_map_ext scan:
  //   - A 2x2 sub-cell solid wall at x = 3.0 m, y in [-1.0, 1.0] (intensity = 1.0)
  //   - A flat free floor (0.10 m centers) for x in [0.5, 2.5], y in [-1.0, 1.0] (intensity = 0.0)
  //   - A single isolated 1-px noise dot at (1.5, 1.8) that despeckle should remove
  std::vector<RawPoint2DI> scan_pass1;
  for (double y = -1.0; y <= 1.0; y += 0.05) {
    scan_pass1.push_back(RawPoint2DI{2.975f, static_cast<float>(y), 1.0f});
    scan_pass1.push_back(RawPoint2DI{3.025f, static_cast<float>(y), 1.0f});
  }
  for (double x = 0.55; x <= 2.45; x += 0.10) {
    for (double y = -0.95; y <= 0.95; y += 0.10) {
      scan_pass1.push_back(RawPoint2DI{static_cast<float>(x), static_cast<float>(y), 0.0f});
    }
  }
  scan_pass1.push_back(RawPoint2DI{1.525f, 1.825f, 1.0f});  // isolated 1-px speckle

  // Pass 1 observed at odom pose (0, 0, 0).
  const Pose2D p0{0.0, 0.0, 0.0};
  auto local0 = Map2DRasterizer::extractLocalScan2D(scan_pass1, p0, params);
  ASSERT_FALSE(local0->empty());

  // Pass 2 observes the exact same physical wall in local frame, but open-loop odometry
  // drifted by +0.35 m in X (creating a ghosted double wall before loop closure!).
  const Pose2D p1_drifted{0.35, 0.0, 0.0};
  const Pose2D p1_closed{0.0, 0.0, 0.0};

  const auto grid_before = Map2DRasterizer::rasterize(
    {Frame2D{p0, local0}, Frame2D{p1_drifted, local0}}, nullptr, params);
  const auto grid_after = Map2DRasterizer::rasterize(
    {Frame2D{p0, local0}, Frame2D{p1_closed, local0}}, nullptr, params);

  ASSERT_FALSE(grid_before.empty());
  ASSERT_FALSE(grid_after.empty());

  // Before loop closure: double ghost wall (~2x occupied cells).
  // After loop closure: collapses back to a single crisp wall!
  EXPECT_GT(grid_before.occupied_count, grid_after.occupied_count + 30U);
  EXPECT_GE(grid_after.despeckled_count, 1U);

  // Verify the 0.10 m FREE_2X2 floor produced ZERO checkerboard unknown holes inside [0.6, 2.4] x [-0.8, 0.8].
  int unknown_floor_holes = 0;
  for (double wx = 0.62; wx <= 2.38; wx += 0.05) {
    for (double wy = -0.78; wy <= 0.78; wy += 0.05) {
      const int gx = static_cast<int>(std::floor((wx - grid_after.origin_x) / grid_after.resolution));
      const int gy = static_cast<int>(std::floor((wy - grid_after.origin_y) / grid_after.resolution));
      ASSERT_GE(gx, 0);
      ASSERT_LT(gx, static_cast<int>(grid_after.width));
      ASSERT_GE(gy, 0);
      ASSERT_LT(gy, static_cast<int>(grid_after.height));
      const std::int8_t val =
        grid_after.data[static_cast<std::size_t>(gy) * grid_after.width + static_cast<std::size_t>(gx)];
      if (val != 0) {
        ++unknown_floor_holes;
      }
    }
  }
  EXPECT_EQ(unknown_floor_holes, 0);

  // Verify pose-shift trigger fires on > 0.05 m or > 1.0 deg, and stays quiet below.
  const auto shift_big = Map2DRasterizer::computeMaxPoseShift(
    {{0, p0}, {1, p1_drifted}}, {{0, p0}, {1, p1_closed}}, 0.05, 1.0);
  EXPECT_TRUE(shift_big.exceeds_threshold);
  EXPECT_NEAR(shift_big.max_trans_m, 0.35, 1e-9);

  const auto shift_small = Map2DRasterizer::computeMaxPoseShift(
    {{0, p0}, {1, Pose2D{0.02, 0.0, 0.4 * kDeg}}}, {{0, p0}, {1, p0}}, 0.05, 1.0);
  EXPECT_FALSE(shift_small.exceeds_threshold);

  // Verify passable LOW_CLEARANCE (intensity = -1.0 -> CARVE_FREE) carves a tunnel open even if
  // one distant keyframe previously marked it as occupied.
  std::vector<RawPoint2DI> tunnel_obs_far = {
    {1.025f, 0.025f, 1.0f}, {1.075f, 0.025f, 1.0f},
    {1.025f, 0.075f, 1.0f}, {1.075f, 0.075f, 1.0f},
  };
  std::vector<RawPoint2DI> tunnel_carve_near = {
    {1.025f, 0.025f, -1.0f}, {1.075f, 0.025f, -1.0f},
    {1.025f, 0.075f, -1.0f}, {1.075f, 0.075f, -1.0f},
  };
  auto far_scan = Map2DRasterizer::extractLocalScan2D(tunnel_obs_far, Pose2D{-6.0, 0.0, 0.0}, params);
  auto near_carve = Map2DRasterizer::extractLocalScan2D(tunnel_carve_near, Pose2D{0.0, 0.0, 0.0}, params);
  const auto carved_grid = Map2DRasterizer::rasterize(
    {Frame2D{Pose2D{-6.0, 0.0, 0.0}, far_scan}, Frame2D{Pose2D{0.0, 0.0, 0.0}, near_carve}},
    nullptr, params);
  ASSERT_FALSE(carved_grid.empty());
  EXPECT_EQ(carved_grid.occupied_count, 0U);
  EXPECT_GE(carved_grid.free_count, 4U);
}

TEST(Stage3TfAndMapTest, RejectsOneFrameTransientGlitchesAndClearsTraversedFootprint)
{
  Map2DRasterParams params;
  params.resolution = 0.05;
  params.max_range_m = 10.0;
  params.near_range_m = 5.0;

  // Case A: Single far-field 2x2 glitch (r = 7 m -> w = 1 < min_occ_weight=2) is rejected once
  // >= 2 frames exist, whereas a true far wall observed by 2 frames (w = 1 + 1 = 2) is kept!
  std::vector<RawPoint2DI> glitch_only = {
    {7.025f, 0.025f, 1.0f}, {7.075f, 0.025f, 1.0f},
    {7.025f, 0.075f, 1.0f}, {7.075f, 0.075f, 1.0f},
    {7.025f, 2.025f, 1.0f}, {7.075f, 2.025f, 1.0f},
    {7.025f, 2.075f, 1.0f}, {7.075f, 2.075f, 1.0f},
  };
  std::vector<RawPoint2DI> real_far_wall = {
    {7.025f, 2.025f, 1.0f}, {7.075f, 2.025f, 1.0f},
    {7.025f, 2.075f, 1.0f}, {7.075f, 2.075f, 1.0f},
  };
  auto s0 = Map2DRasterizer::extractLocalScan2D(glitch_only, Pose2D{0.0, 0.0, 0.0}, params);
  auto s1 = Map2DRasterizer::extractLocalScan2D(real_far_wall, Pose2D{0.0, 0.2, 0.0}, params);
  const auto g_far = Map2DRasterizer::rasterize(
    {Frame2D{Pose2D{0.0, 0.0, 0.0}, s0}, Frame2D{Pose2D{0.0, 0.2, 0.0}, s1}}, nullptr, params);
  ASSERT_FALSE(g_far.empty());
  EXPECT_EQ(g_far.occupied_count, 4U);  // only the 2-frame-confirmed wall survives

  // Case B: A 1-frame near transient glitch at (1.5, 0.0) seen as FREE by 1 subsequent near frame
  // is erased (occ_score=2*2=4 < free_score=3*2=6), AND a traversed robot footprint stays FREE.
  std::vector<RawPoint2DI> near_glitch = {
    {1.525f, 0.025f, 1.0f}, {1.575f, 0.025f, 1.0f},
    {1.525f, 0.075f, 1.0f}, {1.575f, 0.075f, 1.0f},
  };
  std::vector<RawPoint2DI> near_free = {
    {1.55f, 0.05f, 0.0f},
  };
  auto ng = Map2DRasterizer::extractLocalScan2D(near_glitch, Pose2D{0.0, 0.0, 0.0}, params);
  auto nf = Map2DRasterizer::extractLocalScan2D(near_free, Pose2D{0.5, 0.0, 0.0}, params);
  const auto g_erased = Map2DRasterizer::rasterize(
    {Frame2D{Pose2D{0.0, 0.0, 0.0}, ng}, Frame2D{Pose2D{0.5, 0.0, 0.0}, nf}}, nullptr, params);
  ASSERT_FALSE(g_erased.empty());
  EXPECT_EQ(g_erased.occupied_count, 0U);
}

TEST(Stage3TfAndMapTest, Symmetric180DegDecoyLeavesLiveMapToOdomUncorrupted)
{
  PoseGraphOptimizer opt;
  SlewLimitedTf2D smoother;
  for (int i = 0; i < 20; ++i) {
    ASSERT_TRUE(opt.addOdometryKeyFrame(i, makePose3D(i * 0.5, 0.0, 0.0, 0.0, 0.0, 0.0)));
  }
  ASSERT_TRUE(opt.addOdometryKeyFrame(20, makePose3D(0.1, 0.05, 0.0, 0.0, 0.0, 0.0)));

  // Inject RMUC 180-deg symmetric decoy.
  const auto decision = opt.tryAddLoopFactor(
    0, 20, makePose3D(0.1, 0.05, 0.0, 0.0, 0.0, M_PI),
    makeWellConstrainedHessian(), 0.98, 0.02, true);
  EXPECT_EQ(decision.reason, LoopRejectReason::PRIOR_YAW_GATE);

  Eigen::Isometry3d T_map = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_odom = Eigen::Isometry3d::Identity();
  ASSERT_TRUE(opt.latestKeyFramePoses(T_map, T_odom));
  smoother.setTarget(computeMapToOdom2D(T_map, T_odom));
  const auto step = smoother.step(false, Pose2D::fromIsometry3d(T_odom));
  EXPECT_NEAR(step.published_m2o.x, 0.0, 1e-9);
  EXPECT_NEAR(step.published_m2o.y, 0.0, 1e-9);
  EXPECT_NEAR(step.published_m2o.yaw, 0.0, 1e-9);
}

TEST(Stage3TfAndMapTest, FilterDynamicCells2DStripsMovingRobotButPreservesStaticWallsAndFreeSpace)
{
  std::vector<RawPoint2DI> pts = {
    // Dynamic enemy obstacle points around (2.0, 0.5)
    {2.00f, 0.50f, 1.0f},
    {2.10f, 0.55f, 1.0f},
    {1.90f, 0.45f, 1.0f},
    // FREE and CARVE_FREE points at the same spot (MUST be preserved!)
    {2.00f, 0.50f, 0.0f},
    {2.05f, 0.50f, -1.0f},
    // Adjacent static wall at x = 3.0 m (> 0.25 m away, MUST be preserved!)
    {3.00f, 0.50f, 1.0f},
    {3.00f, 0.60f, 1.0f},
  };
  const std::vector<std::pair<float, float>> dyn_xy = {
    {2.00f, 0.50f},
    {2.10f, 0.52f},
  };

  const std::size_t removed = Map2DRasterizer::filterDynamicCells2D(pts, dyn_xy, 0.25);
  EXPECT_EQ(removed, 3U);
  ASSERT_EQ(pts.size(), 4U);

  int free_kept = 0;
  int wall_kept = 0;
  for (const auto & p : pts) {
    if (p.intensity < 0.5f) {
      ++free_kept;
    } else if (p.x > 2.8f) {
      ++wall_kept;
    }
  }
  EXPECT_EQ(free_kept, 2);
  EXPECT_EQ(wall_kept, 2);
}

TEST(Stage3TfAndMapTest, FilterDynamicCells2DEmptyInputsNoOp)
{
  std::vector<RawPoint2DI> pts = {{1.0f, 1.0f, 1.0f}, {2.0f, 2.0f, 0.0f}};
  const std::size_t removed = Map2DRasterizer::filterDynamicCells2D(pts, {}, 0.25);
  EXPECT_EQ(removed, 0U);
  EXPECT_EQ(pts.size(), 2U);
}

}  // namespace
}  // namespace loop_closure_3d
