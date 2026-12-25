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
#include <vector>

#include "tunnel_align/tunnel_geometry.hpp"

namespace tunnel_align
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
double deg2rad(double d) { return d * kPi / 180.0; }
double rad2deg(double r) { return r * 180.0 / kPi; }
}  // namespace

TEST(TunnelGeometryTest, SquareChassisSymmetryNeverTurnsMoreThan45Deg)
{
  const double tunnel_north = deg2rad(90.0);
  // Chassis at +30 deg: nearest 90-deg equivalent of 90 deg is 0 deg (-30 deg turn).
  const double chosen = selectNearestSymmetricHeading(tunnel_north, deg2rad(30.0), 4);
  EXPECT_NEAR(rad2deg(chosen), 0.0, 1e-6);

  // Sweep all initial chassis headings and verify error <= 45 deg.
  for (int deg = -180; deg <= 180; deg += 5) {
    const double h = selectNearestSymmetricHeading(deg2rad(17.0), deg2rad(deg), 4);
    const double err_deg = std::abs(rad2deg(normalizeAngleRad(h - deg2rad(deg))));
    EXPECT_LE(err_deg, 45.001);
  }
}

TEST(TunnelGeometryTest, OptionARelativeGimbalMatchesWorkedExample)
{
  // Tunnel = +90 deg, gimbal = +30 deg, chassis currently aligned with gimbal (+30 deg).
  // Exact heading (fold=1): chassis target = 90 deg -> rel gimbal = +60 deg.
  const double cmd_exact = computeTunnelAlignAngleDeg(
    AlignAngleMode::RELATIVE_GIMBAL, deg2rad(90.0), deg2rad(30.0), deg2rad(30.0), 0.0, 1);
  EXPECT_NEAR(cmd_exact, 60.0, 1e-6);

  // Square chassis (fold=4): nearest symmetric target to +30 deg is 0 deg -> rel gimbal = -30 deg.
  const double cmd_sq = computeTunnelAlignAngleDeg(
    AlignAngleMode::RELATIVE_GIMBAL, deg2rad(90.0), deg2rad(30.0), deg2rad(30.0), 0.0, 4);
  EXPECT_NEAR(cmd_sq, -30.0, 1e-6);

  // Gimbal rotates independently to +50 deg while chassis stays near 0 deg:
  // target stays 0 deg -> rel gimbal updates to -50 deg so chassis stays locked to tunnel!
  const double cmd_tracking = computeTunnelAlignAngleDeg(
    AlignAngleMode::RELATIVE_GIMBAL, deg2rad(90.0), deg2rad(50.0), deg2rad(0.0), 0.0, 4);
  EXPECT_NEAR(cmd_tracking, -50.0, 1e-6);
}

TEST(TunnelGeometryTest, OptionBImuWorldSubtractsMapImuOffset)
{
  // Tunnel = +90 deg, gimbal map = +30 deg, gimbal IMU = -15 deg -> offset = +45 deg.
  // Exact heading target in IMU frame = 90 - 45 = +45 deg.
  const double cmd = computeTunnelAlignAngleDeg(
    AlignAngleMode::IMU_WORLD, deg2rad(90.0), deg2rad(30.0), deg2rad(80.0), deg2rad(45.0), 1);
  EXPECT_NEAR(cmd, 45.0, 1e-6);

  // CW-positive firmware sign_multiplier = -1.0 flips sign cleanly.
  const double cmd_cw = computeTunnelAlignAngleDeg(
    AlignAngleMode::IMU_WORLD, deg2rad(90.0), deg2rad(30.0), deg2rad(80.0), deg2rad(45.0), 1, -1.0);
  EXPECT_NEAR(cmd_cw, -45.0, 1e-6);
}

TEST(TunnelGeometryTest, EstimateTunnelFromAngledParallelWallsAndOffset)
{
  // True corridor runs at +25 deg, width = 1.00 m (half-width = 0.50 m).
  // Robot is at (0, 0), shifted +0.12 m to the LEFT of corridor centerline
  // (left wall at 0.38 m, right wall at 0.62 m).
  const double true_heading = deg2rad(25.0);
  const double c = std::cos(true_heading);
  const double s = std::sin(true_heading);
  const double nx = -s;
  const double ny = c;

  std::vector<Point2D> pts;
  for (double t = -0.5; t <= 2.4; t += 0.10) {
    // Left wall (at +0.38 m) + outer wall layer at +0.54 m (tests inner-face selection)
    pts.push_back({t * c + 0.38 * nx, t * s + 0.38 * ny});
    pts.push_back({t * c + 0.54 * nx, t * s + 0.54 * ny});
    // Right wall (at -0.62 m)
    pts.push_back({t * c - 0.62 * nx, t * s - 0.62 * ny});
  }

  // Provide an initial path heading with 10 deg error (+15 deg instead of +25 deg).
  const TunnelEstimate est = estimateTunnelFromWalls(pts, {0.0, 0.0}, deg2rad(15.0));
  ASSERT_TRUE(est.valid);
  EXPECT_FALSE(est.front_blocked);
  EXPECT_NEAR(rad2deg(est.axis_heading_rad), 25.0, 0.5);
  EXPECT_NEAR(est.corridor_width_m, 1.00, 0.03);
  EXPECT_NEAR(est.left_wall_dist_m, 0.38, 0.02);
  EXPECT_NEAR(est.right_wall_dist_m, 0.62, 0.02);
  EXPECT_NEAR(est.lateral_offset_m, 0.12, 0.02);
}

TEST(TunnelGeometryTest, FrontObstacleDetectionTriggersSafetyStop)
{
  std::vector<Point2D> pts;
  for (double t = -0.4; t <= 2.0; t += 0.10) {
    pts.push_back({t, 0.50});
    pts.push_back({t, -0.50});
  }
  // Place an obstacle straight ahead inside the corridor at x = 0.30 m
  pts.push_back({0.30, -0.05});
  pts.push_back({0.30, 0.00});
  pts.push_back({0.30, 0.05});

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {0.0, 0.0}, 0.0);
  EXPECT_TRUE(est.valid);
  EXPECT_TRUE(est.front_blocked);
}

TEST(TunnelGeometryTest, CenteredTraverseVelocityPushesBackToCenterline)
{
  // Tunnel along +X (0 rad), robot shifted +0.10 m LEFT -> must command negative vy (RIGHT).
  const Vec2D v = computeCenteredTraverseVelocity(0.0, 0.10, 0.45, 1.5, 0.25);
  EXPECT_NEAR(v.vx, 0.45, 1e-6);
  EXPECT_NEAR(v.vy, -0.15, 1e-6);

  // Large offset clamps lateral velocity cleanly.
  const Vec2D v_clamped = computeCenteredTraverseVelocity(deg2rad(90.0), -0.50, 0.40, 2.0, 0.20);
  // Tunnel along +Y (90 deg), robot shifted RIGHT (-0.50) -> v_lat = +0.20 (LEFT = -X in map).
  EXPECT_NEAR(v_clamped.vx, -0.20, 1e-6);
  EXPECT_NEAR(v_clamped.vy, 0.40, 1e-6);
}

TEST(TunnelGeometryTest, CircularOffsetFilterHandlesPiWrapSmoothly)
{
  CircularOffsetFilter filter(0.3);
  filter.update(deg2rad(178.0));
  const double v = filter.update(deg2rad(-178.0));
  // Average across ±180 deg must stay near ±180 deg, NEVER jump near 0 deg!
  EXPECT_GT(std::abs(rad2deg(v)), 175.0);
}

TEST(TunnelGeometryTest, FullAngleSearchFindsObliqueCorridor60DegOffSeed)
{
  // Corridor along +90 deg (+Y), robot at (-0.12, 0.0) shifted +0.12 m left of center,
  // but seed heading (e.g. gimbal without active plan) is +30 deg (60 deg off!).
  std::vector<Point2D> pts;
  for (double y = -0.5; y <= 2.2; y += 0.12) {
    pts.push_back({-0.50, y});
    pts.push_back({+0.50, y});
  }
  const TunnelEstimate est =
    estimateTunnelFromWalls(pts, {-0.12, 0.0}, deg2rad(30.0), TunnelEstimatorParams{}, true);
  ASSERT_TRUE(est.valid);
  EXPECT_NEAR(rad2deg(est.axis_heading_rad), 90.0, 1.0);
  EXPECT_NEAR(est.corridor_width_m, 1.00, 0.04);
  EXPECT_NEAR(est.lateral_offset_m, 0.12, 0.03);
}

TEST(TunnelGeometryTest, Full360SearchFindsTunnelDirectlyBehindGimbalAt180Deg)
{
  // Room B -> Room A return scenario: robot sits at x=+2.20, y=+0.05 with gimbal facing East (0 deg),
  // while the 0.533m dumbbell tunnel lies directly BEHIND it to the West (x in [-1.7, +1.7], 180 deg)!
  std::vector<Point2D> pts;
  for (double x = -1.70; x <= 1.72; x += 0.10) {
    pts.push_back({x, +0.2665});
    pts.push_back({x, -0.2665});
  }
  // Room B west wall around doorway (x = +1.70, |y| >= 0.2665)
  for (int i = 3; i <= 15; ++i) {
    pts.push_back({1.70, +i * 0.12});
    pts.push_back({1.70, -i * 0.12});
  }
  TunnelEstimatorParams p;
  p.min_half_width = 0.14;
  p.roi_max_x = 3.2;
  p.slice_length = 0.16;
  p.wall_inlier_band = 0.22;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {2.20, 0.05}, 0.0, p, true);
  ASSERT_TRUE(est.valid);
  // Must choose 180 deg (West, INTO the tunnel), NOT 0 deg (East, deeper into Room B)!
  EXPECT_GT(std::abs(rad2deg(est.axis_heading_rad)), 178.0);
  EXPECT_NEAR(est.corridor_width_m, 0.533, 0.03);
  // Facing West (180 deg), +Y is to the robot's RIGHT -> y=+0.05 means robot is shifted RIGHT (-0.05 m)!
  EXPECT_NEAR(est.lateral_offset_m, -0.05, 0.02);
}

TEST(TunnelGeometryTest, LockedHeadingAtTunnelExitIgnoresPerpendicularRoomWall)
{
  // Robot is exiting dumbbell tunnel at x=1.58, y=-0.01 heading East (0 deg).
  // Tunnel walls are behind it; perpendicular Room B west wall stands at x=1.70, |y|>=0.27.
  std::vector<Point2D> pts;
  for (int i = 3; i <= 15; ++i) {
    pts.push_back({1.70, +i * 0.10});
    pts.push_back({1.70, -i * 0.10});
  }
  TunnelEstimatorParams p;
  p.min_half_width = 0.04;
  p.front_obstacle_half_width = 0.12;

  const TunnelEstimate est = evaluateTunnelAtLockedHeading(pts, {1.58, -0.01}, 0.0, p);
  EXPECT_FALSE(est.valid);
  EXPECT_FALSE(est.front_blocked);
  // Doorway wall at x=1.70 (lx=+0.12, |ly| in [0.30, 0.40]) is still inside the spin clearance envelope!
  EXPECT_TRUE(est.spin_zone_blocked);
}

TEST(TunnelGeometryTest, LockedHeadingStaysValidAndBlocksSpinNearTunnelExit)
{
  // Regression for Room B -> Room A return jam at x=-1.25 (0.35m before West exit at x=-1.60):
  // Point-LIO's 0.50m blind sphere hides live forward wall points (<0.58m ahead), leaving memorized
  // side/rear tunnel walls at x in [-1.60, -0.60]. Heading is locked to 180 deg (West).
  std::vector<Point2D> pts;
  for (double x = -1.60; x <= -0.60; x += 0.04) {
    pts.push_back({x, +0.2665});
    pts.push_back({x, -0.2665});
  }
  TunnelEstimatorParams p;
  p.roi_min_x = -0.6;
  p.roi_max_x = 3.2;
  p.min_half_width = 0.04;
  p.slice_length = 0.16;
  p.wall_inlier_band = 0.22;
  p.spin_clear_half_length = 0.45;
  p.spin_clear_half_width = 0.42;

  // 1) Still 0.35 m inside tunnel (x = -1.25): MUST stay valid AND block spin!
  const TunnelEstimate inside = evaluateTunnelAtLockedHeading(pts, {-1.25, 0.0}, kPi, p);
  EXPECT_TRUE(inside.valid);
  EXPECT_TRUE(inside.spin_zone_blocked);
  EXPECT_NEAR(inside.corridor_width_m, 0.533, 0.03);

  // 2) Right at West doorway exit (x = -1.60): rear tunnel walls still fill [-0.6, 0.0] -> valid & spin blocked!
  const TunnelEstimate at_exit = evaluateTunnelAtLockedHeading(pts, {-1.60, 0.0}, kPi, p);
  EXPECT_TRUE(at_exit.valid);
  EXPECT_TRUE(at_exit.spin_zone_blocked);

  // 3) 0.55 m past West exit (x = -2.15): completely clear of tunnel -> invalid & spin safe!
  const TunnelEstimate clear = evaluateTunnelAtLockedHeading(pts, {-2.15, 0.0}, kPi, p);
  EXPECT_FALSE(clear.valid);
  EXPECT_FALSE(clear.spin_zone_blocked);
}

TEST(TunnelGeometryTest, LiveFrontPathBlockedIgnoresClearCorridorAndDetectsRealObstacle)
{
  TunnelEstimatorParams p;
  p.front_obstacle_min_x = 0.15;
  p.front_obstacle_check_dist = 0.42;
  p.front_obstacle_half_width = 0.12;
  p.front_obstacle_min_points = 3;

  // Clean 0.533 m corridor side walls at |y| = 0.2665 m: must NOT block front path!
  std::vector<Point2D> clear_pts;
  for (double x = 0.0; x <= 1.0; x += 0.05) {
    clear_pts.push_back({x, +0.2665});
    clear_pts.push_back({x, -0.2665});
  }
  EXPECT_FALSE(isFrontPathBlocked(clear_pts, {0.0, 0.0}, 0.0, p));

  // Real obstacle placed dead ahead at x = 0.30 m, |y| <= 0.05 m: MUST block!
  auto blocked_pts = clear_pts;
  blocked_pts.push_back({0.30, -0.04});
  blocked_pts.push_back({0.30, 0.00});
  blocked_pts.push_back({0.30, +0.04});
  EXPECT_TRUE(isFrontPathBlocked(blocked_pts, {0.0, 0.0}, 0.0, p));
}

TEST(TunnelGeometryTest, Full360SearchRejectsWideRoomWallAndFindsNarrowTunnel)
{
  // Regression: standing 0.50m in front of a long room wall (x=+0.50) with distant wall/clutter
  // 1.30m behind (x=-1.30) forms a fake 1.80m wide corridor along ±90 deg with MORE slices than
  // the real 0.533m tunnel along 0 deg! max_corridor_width must reject the 1.80m room gap and
  // select the real 0.533m tunnel along 0 deg.
  std::vector<Point2D> pts;
  // Long room wall on +X (x = +0.50, y in [-2.8, -0.27] U [0.27, 2.8])
  for (double y = 0.30; y <= 2.80; y += 0.10) {
    pts.push_back({0.50, +y});
    pts.push_back({0.50, -y});
  }
  // Distant wall on -X (x = -1.30, y in [-2.8, 2.8]) -> 1.80m total width along ±90 deg
  for (double y = -2.80; y <= 2.80; y += 0.10) {
    pts.push_back({-1.30, y});
  }
  // Real 0.533m tunnel extending +X from x = +0.50 to x = +2.20
  for (double x = 0.55; x <= 2.20; x += 0.10) {
    pts.push_back({x, +0.2665});
    pts.push_back({x, -0.2665});
  }

  TunnelEstimatorParams p;
  p.roi_max_x = 3.2;
  p.min_half_width = 0.04;
  p.max_half_width = 1.00;
  p.min_corridor_width = 0.40;
  p.max_corridor_width = 1.25;
  p.slice_length = 0.16;
  p.wall_inlier_band = 0.22;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {0.0, 0.0}, deg2rad(-90.0), p, true);
  ASSERT_TRUE(est.valid);
  EXPECT_NEAR(rad2deg(est.axis_heading_rad), 0.0, 2.0);
  EXPECT_NEAR(est.corridor_width_m, 0.533, 0.04);
}

TEST(TunnelGeometryTest, Full360SearchRejectsLShapedRoomCorner)
{
  // Exact regression for the Room B (6.70, 0.48) false positive:
  // b_west_north runs along x = 6.20, y in [0.27, 3.00] (0.50m west of robot);
  // b_north runs perpendicular along y = 3.00, x in [6.20, 10.40];
  // tunnel north wall is completely occluded by b_west_north, only tunnel south wall visible!
  std::vector<Point2D> pts;
  for (double y = 0.27; y <= 3.00; y += 0.05) {
    pts.push_back({6.20, y});
  }
  for (double y = -3.00; y <= -0.27; y += 0.05) {
    pts.push_back({6.20, y});
  }
  for (double x = 6.20; x <= 10.40; x += 0.05) {
    pts.push_back({x, 3.00});
  }
  // Only south inner tunnel wall visible through opening
  for (double x = 4.60; x <= 6.16; x += 0.05) {
    pts.push_back({x, -0.2665});
  }

  TunnelEstimatorParams p;
  p.roi_min_x = -0.6;
  p.roi_max_x = 3.2;
  p.min_half_width = 0.04;
  p.max_half_width = 1.00;
  p.min_corridor_width = 0.40;
  p.max_corridor_width = 1.25;
  p.slice_length = 0.16;
  p.wall_inlier_band = 0.22;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {6.70, 0.48}, 0.0, p, true);
  EXPECT_FALSE(est.valid);
}

TEST(TunnelGeometryTest, DiscoveryRejectsCappedDeadEndCorridor)
{
  // Parallel side walls at y = ±0.2665, but solid back wall seals the corridor at x = 1.20!
  std::vector<Point2D> pts;
  for (double x = 0.20; x <= 1.20; x += 0.05) {
    pts.push_back({x, +0.2665});
    pts.push_back({x, -0.2665});
  }
  for (double y = -0.26; y <= 0.26; y += 0.04) {
    pts.push_back({1.20, y});
  }

  TunnelEstimatorParams p;
  p.min_half_width = 0.04;
  p.max_half_width = 1.00;
  p.min_corridor_width = 0.40;
  p.max_corridor_width = 1.25;
  p.slice_length = 0.16;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {0.0, 0.0}, 0.0, p, true);
  EXPECT_FALSE(est.valid);
}

TEST(TunnelGeometryTest, DetectDoorwayOpeningFindsOccludedTunnelFromOffCenterAndFar)
{
  // Room B doorway at x = 6.20, opening y in [-0.2665, +0.2665], perpendicular wall b_north at y = 3.00.
  // Only south inner tunnel wall (x in [4.60, 6.16], y = -0.2665) is visible through the doorway.
  std::vector<Point2D> pts;
  for (double y = 0.2665; y <= 3.00; y += 0.05) {
    pts.push_back({6.20, y});
  }
  for (double y = -3.00; y <= -0.2665; y += 0.05) {
    pts.push_back({6.20, y});
  }
  for (double x = 6.20; x <= 10.40; x += 0.05) {
    pts.push_back({x, 3.00});
  }
  for (double x = 4.60; x <= 6.16; x += 0.05) {
    pts.push_back({x, -0.2665});
  }

  TunnelEstimatorParams p;
  p.min_corridor_width = 0.40;
  p.max_corridor_width = 1.25;

  // Case 1: exact 13:11 off-center position (6.70, 0.48)
  const DoorwayEstimate dw1 = detectDoorwayOpening(pts, {6.70, 0.48}, p);
  ASSERT_TRUE(dw1.valid);
  EXPECT_NEAR(dw1.center_odom.x, 6.20, 0.06);
  EXPECT_NEAR(dw1.center_odom.y, 0.00, 0.06);
  EXPECT_GT(std::abs(rad2deg(dw1.axis_heading_rad)), 176.0);
  EXPECT_NEAR(dw1.opening_width_m, 0.533, 0.08);

  // Case 2: far AND off-center (8.50, 1.00) -> 2.3 m from wall, 1.0 m north of centerline
  const DoorwayEstimate dw2 = detectDoorwayOpening(pts, {8.50, 1.00}, p);
  ASSERT_TRUE(dw2.valid);
  EXPECT_NEAR(dw2.center_odom.x, 6.20, 0.08);
  EXPECT_NEAR(dw2.center_odom.y, 0.00, 0.08);
  EXPECT_GT(std::abs(rad2deg(dw2.axis_heading_rad)), 176.0);
}

TEST(TunnelGeometryTest, DetectDoorwayOpeningRejectsSolidWallCornerAndShadowGap)
{
  // L-corner + a 0.60 m shadow hole in a solid wall with ZERO tunnel depth behind it!
  std::vector<Point2D> pts;
  for (double y = -2.50; y <= -0.30; y += 0.05) {
    pts.push_back({6.20, y});
  }
  for (double y = +0.30; y <= 2.50; y += 0.05) {
    pts.push_back({6.20, y});
  }
  for (double x = 6.20; x <= 9.50; x += 0.05) {
    pts.push_back({x, 2.50});
  }
  // Notice: NO points behind x = 6.20 -> must NOT be mistaken for a real tunnel doorway!
  TunnelEstimatorParams p;
  p.min_corridor_width = 0.40;
  p.max_corridor_width = 1.25;

  const DoorwayEstimate dw = detectDoorwayOpening(pts, {7.20, 0.50}, p);
  EXPECT_FALSE(dw.valid);
}

TEST(TunnelGeometryTest, PathTriggerFiresRightBeforeNarrowTunnelAndIgnoresFarOrWideOrRoom)
{
  // Build a straight path from x = -4.5 to x = +4.5 through a 0.533 m narrow tunnel at x in [-1.6, +1.6]
  std::vector<Point2D> path;
  for (double x = -4.5; x <= 4.5; x += 0.10) {
    path.push_back({x, 0.0});
  }
  std::vector<Point2D> narrow_walls;
  for (double x = -1.6; x <= 1.6; x += 0.05) {
    narrow_walls.push_back({x, +0.2665});
    narrow_walls.push_back({x, -0.2665});
  }

  TunnelEstimatorParams ep;
  ep.min_half_width = 0.04;
  ep.max_half_width = 1.00;
  ep.min_corridor_width = 0.40;
  ep.max_corridor_width = 1.25;
  ep.slice_length = 0.16;
  PathTriggerParams tp;

  // 1) Far away in Room A (x = -4.0, 2.4m before doorway): MUST NOT trigger yet!
  const PathTunnelTrigger far_trig = detectTunnelAlongPath(path, {-4.0, 0.0}, narrow_walls, ep, tp);
  EXPECT_FALSE(far_trig.triggered);

  // 2) Approaching doorway (x = -2.7, 1.1m before doorway): MUST trigger along 0 deg!
  const PathTunnelTrigger near_trig = detectTunnelAlongPath(path, {-2.7, 0.0}, narrow_walls, ep, tp);
  ASSERT_TRUE(near_trig.triggered);
  EXPECT_TRUE(near_trig.by_narrow_walls);
  EXPECT_NEAR(rad2deg(near_trig.tunnel_heading_rad), 0.0, 2.0);
  EXPECT_NEAR(near_trig.corridor_width_m, 0.533, 0.04);

  // 3) Exited into Room B heading away from tunnel (x = +2.3): MUST NOT re-trigger!
  const PathTunnelTrigger exit_trig = detectTunnelAlongPath(path, {+2.3, 0.0}, narrow_walls, ep, tp);
  EXPECT_FALSE(exit_trig.triggered);

  // 4) Wide 1.00 m normal corridor (safe for spinning): MUST NOT trigger!
  std::vector<Point2D> wide_walls;
  for (double x = -1.6; x <= 1.6; x += 0.05) {
    wide_walls.push_back({x, +0.50});
    wide_walls.push_back({x, -0.50});
  }
  const PathTunnelTrigger wide_trig = detectTunnelAlongPath(path, {-2.5, 0.0}, wide_walls, ep, tp);
  EXPECT_FALSE(wide_trig.triggered);

  // 5) Goal ends right in front of doorway (short path ending at x = -1.7): MUST NOT trigger!
  std::vector<Point2D> short_path;
  for (double x = -3.0; x <= -1.7; x += 0.10) {
    short_path.push_back({x, 0.0});
  }
  const PathTunnelTrigger short_trig =
    detectTunnelAlongPath(short_path, {-2.5, 0.0}, narrow_walls, ep, tp);
  EXPECT_FALSE(short_trig.triggered);

  // 6) Low-clearance overhead bar along wide path (future lifting robot): MUST trigger by_low_clearance!
  auto lc_bar = [](const Point2D & pt) { return pt.x >= -1.6 && pt.x <= -1.0; };
  const PathTunnelTrigger lc_trig =
    detectTunnelAlongPath(path, {-2.5, 0.0}, wide_walls, ep, tp, lc_bar);
  ASSERT_TRUE(lc_trig.triggered);
  EXPECT_TRUE(lc_trig.by_low_clearance);
  EXPECT_NEAR(rad2deg(lc_trig.tunnel_heading_rad), 0.0, 2.0);
}

TEST(TunnelGeometryTest, NewSentryWideTunnelAndFourFoldSymmetry)
{
  // New lifting sentry: 0.786 m square chassis, 0.886 m clear tunnel (y = +-0.443 m),
  // 4-fold symmetry chooses nearest 90-deg heading within +-45 deg.
  std::vector<Point2D> path;
  for (double x = -5.0; x <= 5.0; x += 0.10) {
    path.push_back({x, 0.0});
  }
  std::vector<Point2D> walls;
  for (double x = -1.6; x <= 1.6; x += 0.05) {
    walls.push_back({x, +0.443});
    walls.push_back({x, -0.443});
  }

  TunnelEstimatorParams ep;
  ep.min_half_width = 0.05;
  ep.max_half_width = 1.25;
  ep.min_corridor_width = 0.78;
  ep.max_corridor_width = 1.55;
  ep.slice_length = 0.18;
  ep.spin_clear_half_length = 0.56;
  ep.spin_clear_half_width = 0.54;

  PathTriggerParams tp;
  tp.min_lookahead_m = 0.30;
  tp.max_lookahead_m = 1.50;
  tp.max_narrow_corridor_width_m = 1.05;

  const PathTunnelTrigger trig = detectTunnelAlongPath(path, {-2.7, 0.0}, walls, ep, tp);
  ASSERT_TRUE(trig.triggered);
  EXPECT_NEAR(trig.corridor_width_m, 0.886, 0.04);

  // Inside tunnel: spin envelope (0.54 m half-width > 0.443 m wall) MUST report spin_zone_blocked!
  const TunnelEstimate inside = evaluateTunnelAtLockedHeading(walls, {0.0, 0.0}, 0.0, ep);
  EXPECT_TRUE(inside.valid);
  EXPECT_TRUE(inside.spin_zone_blocked);

  // 4-fold symmetry from 70 deg chassis angle to 0 deg tunnel picks +90 deg (only 20 deg turn!)
  const double sym_target = selectNearestSymmetricHeading(0.0, deg2rad(70.0), 4);
  EXPECT_NEAR(rad2deg(sym_target), 90.0, 1e-6);
}

TEST(TunnelGeometryTest, TrimUnsafeGoalTailBacksOffDoorwayMouthAndWallGoals)
{
  // Path from x = 0.00 to x = 2.97 (0.05 m spacing); local_costmap inscribed (>=253) starts at x >= 2.88.
  std::vector<Point2D> path;
  for (double x = 0.0; x <= 2.95 + 1e-6; x += 0.05) {
    path.push_back({x, 0.0});
  }
  path.push_back({2.97, 0.0});

  auto doorway_cost = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 2.88) {
      return static_cast<uint8_t>(253);
    }
    return static_cast<uint8_t>(120);
  };

  GoalTrimParams params;
  params.unsafe_cost_threshold = 253;
  params.end_check_window_m = 0.10;
  params.max_trim_distance_m = 0.70;
  params.safety_margin_m = 0.08;

  const GoalTrimResult r = trimUnsafeGoalTail(path, doorway_cost, params);
  ASSERT_TRUE(r.trimmed);
  ASSERT_GE(r.new_size, 2u);
  ASSERT_LT(r.new_size, path.size());
  // Last safe pose is x=2.85; with 0.08 m safety margin, endpoint backs off to <= 2.77 (x=2.75)
  EXPECT_LE(path[r.new_size - 1].x, 2.77);
  EXPECT_GE(path[r.new_size - 1].x, 2.70);

  // 1) Open-room goal (cost < 253 or unknown 255 / out-of-bounds) -> untouched
  auto open_cost = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x > 2.5) {
      return std::nullopt;
    }
    return static_cast<uint8_t>(0);
  };
  const GoalTrimResult r_open = trimUnsafeGoalTail(path, open_cost, params);
  EXPECT_FALSE(r_open.trimmed);
  EXPECT_EQ(r_open.new_size, path.size());

  // 2) Deep corridor goal (> max_trim_distance_m = 0.70 m inside inscribed) -> untouched
  auto deep_corridor_cost = [](const Point2D & p) -> std::optional<uint8_t> {
    return static_cast<uint8_t>(p.x >= 1.80 ? 253 : 0);
  };
  const GoalTrimResult r_deep = trimUnsafeGoalTail(path, deep_corridor_cost, params);
  EXPECT_FALSE(r_deep.trimmed);
  EXPECT_EQ(r_deep.new_size, path.size());

  // 3) Entire path unsafe (robot already inside inscribed) -> refuse to falsely claim reached
  auto all_unsafe = [](const Point2D &) -> std::optional<uint8_t> {
    return static_cast<uint8_t>(254);
  };
  const GoalTrimResult r_stuck = trimUnsafeGoalTail(path, all_unsafe, params);
  EXPECT_FALSE(r_stuck.trimmed);
  EXPECT_EQ(r_stuck.new_size, path.size());

  // 4) Unknown cells (255) at goal -> treated as non-blocking (untouched)
  auto unknown_goal = [](const Point2D &) -> std::optional<uint8_t> {
    return static_cast<uint8_t>(255);
  };
  const GoalTrimResult r_unk = trimUnsafeGoalTail(path, unknown_goal, params);
  EXPECT_FALSE(r_unk.trimmed);
}

TEST(TunnelGeometryTest, ObliqueDoorwayOpeningRecoversExactWidthAndNormal)
{
  // Oblique wall whose true normal is 22 deg (12 deg away from nearest 10-deg grid bin, 2 deg from 5-deg bin)
  // Test at 12.4 deg off a 5-deg bin? Wait: 5-deg sweep hits 20 deg -> delta_theta = +2.4 deg,
  // and verify opening_w = gap / cos(delta_theta) recovers exact 0.90 m width & normal across oblique walls.
  const double theta_true = deg2rad(22.4);
  const double cr = std::cos(theta_true);
  const double sr = std::sin(theta_true);
  const double u_wall = 1.80;
  const double true_width = 0.90;
  const Point2D anchor{0.5, -0.3};

  std::vector<Point2D> pts;
  auto addWallPt = [&](double u, double s) {
    pts.push_back({anchor.x + u * cr - s * sr, anchor.y + u * sr + s * cr});
  };
  // Flanking walls on both sides of the 0.90 m doorway opening (dense 0.02 m spacing)
  for (double s = -1.35; s <= -0.5 * true_width + 1e-6; s += 0.02) {
    addWallPt(u_wall, s);
  }
  for (double s = 0.5 * true_width; s <= 1.35 + 1e-6; s += 0.02) {
    addWallPt(u_wall, s);
  }
  // Inner tunnel depth walls behind the doorway
  for (double u = u_wall + 0.30; u <= u_wall + 1.50; u += 0.05) {
    addWallPt(u, -0.5 * true_width);
    addWallPt(u, +0.5 * true_width);
  }

  TunnelEstimatorParams params;
  params.min_corridor_width = 0.78;
  params.max_corridor_width = 1.55;
  params.doorway_min_wall_dist = 0.45;
  params.doorway_max_wall_dist = 4.50;
  params.doorway_wall_band_m = 0.14;
  params.doorway_min_flank_length = 0.35;
  params.doorway_min_flank_points = 4;

  const DoorwayEstimate dw = detectDoorwayOpening(pts, anchor, params);
  ASSERT_TRUE(dw.valid);
  EXPECT_NEAR(rad2deg(normalizeAngleRad(dw.axis_heading_rad - theta_true)), 0.0, 0.25);
  EXPECT_NEAR(dw.opening_width_m, true_width, 0.015);
  const Point2D expected_center{anchor.x + u_wall * cr, anchor.y + u_wall * sr};
  EXPECT_NEAR(dw.center_odom.x, expected_center.x, 0.02);
  EXPECT_NEAR(dw.center_odom.y, expected_center.y, 0.02);
}

TEST(TunnelGeometryTest, ClampGoalToBoundsPreventsOutOfMapWraparound)
{
  // Initial SLAM map bounds x in [-4.76, 3.32], y in [-4.03, 4.05]
  // 1) In-bounds goal passes through untouched
  const auto in_res = clampGoalToBounds({0.0, 0.0}, {2.8, 1.5}, -4.76, -4.03, 3.32, 4.05, 0.25);
  EXPECT_FALSE(in_res.clamped);
  EXPECT_NEAR(in_res.goal.x, 2.8, 1e-9);
  EXPECT_NEAR(in_res.goal.y, 1.5, 1e-9);

  // 2) Straight OOB goal (9.5, 0.0) clamps to eastern frontier (3.07, 0.0), NEVER backward!
  const auto oob_x = clampGoalToBounds({0.0, 0.0}, {9.5, 0.0}, -4.76, -4.03, 3.32, 4.05, 0.25);
  EXPECT_TRUE(oob_x.clamped);
  EXPECT_NEAR(oob_x.goal.x, 3.07, 1e-9);
  EXPECT_NEAR(oob_x.goal.y, 0.0, 1e-9);

  // 3) Diagonal OOB goal (9.5, -3.0) stays strictly on the ray from robot to goal
  const auto oob_diag = clampGoalToBounds({0.0, 0.0}, {9.5, -3.0}, -4.76, -4.03, 3.32, 4.05, 0.25);
  EXPECT_TRUE(oob_diag.clamped);
  EXPECT_NEAR(oob_diag.goal.x, 3.07, 1e-9);
  EXPECT_NEAR(oob_diag.goal.y, -3.0 * (3.07 / 9.5), 1e-6);
}

TEST(TunnelGeometryTest, SnapFrontierGoalLeavesTraversableAndUnknownUntouched)
{
  const Point2D start{0.0, 0.0};
  const Point2D raw_goal{8.0, -4.0};
  const Point2D clamped{3.0, -2.0};
  for (uint8_t cost : {uint8_t{0}, uint8_t{100}, uint8_t{255}}) {
    const Point2D res = snapFrontierGoalToTraversable(
      start, raw_goal, clamped, -2.0, -3.0, 4.0, 3.0,
      [cost](const Point2D &) -> std::optional<uint8_t> { return cost; });
    EXPECT_NEAR(res.x, clamped.x, 1e-9);
    EXPECT_NEAR(res.y, clamped.y, 1e-9);
  }
}

TEST(TunnelGeometryTest, SnapFrontierGoalDetoursAroundBlockedPlatformTowardRawGoal)
{
  // 2 m wide lethal/inscribed platform straddling the clamped frontier point (3.0, -1.0),
  // with open corridors above (y > 0.0) and below (y < -2.0); raw_goal lies far south-east so
  // the snapped point must detour onto the south side within bounds.
  const Point2D start{0.0, 0.0};
  const Point2D raw_goal{5.0, -5.0};
  const Point2D clamped{3.0, -1.0};
  auto query = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 2.0 && p.x <= 4.0 && p.y >= -2.0 && p.y <= 0.0) {
      return (p.y > -1.0) ? uint8_t{253} : uint8_t{254};
    }
    return uint8_t{0};
  };

  const Point2D snapped = snapFrontierGoalToTraversable(
    start, raw_goal, clamped, -1.0, -2.7, 3.8, 2.5, query);
  const auto snapped_cost = query(snapped);
  ASSERT_TRUE(snapped_cost.has_value());
  EXPECT_LT(*snapped_cost, 253);
  EXPECT_LT(snapped.y, -2.0);
  EXPECT_GE(snapped.x, -1.0);
  EXPECT_LE(snapped.x, 3.8);
  EXPECT_GE(snapped.y, -2.7);
  EXPECT_LE(snapped.y, 2.5);
  EXPECT_GT(std::hypot(snapped.x - start.x, snapped.y - start.y), 0.35);
}

TEST(TunnelGeometryTest, SnapFrontierGoalRespectsStartRadiusAndFallsBackWhenFullyBlocked)
{
  const Point2D start{1.0, 0.0};
  const Point2D raw_goal{6.0, 0.0};
  const Point2D clamped{1.4, 0.0};

  // Only cells right on top of start (dist <= 0.35 m) are free; all others are lethal.
  auto near_start_only = [&start](const Point2D & p) -> std::optional<uint8_t> {
    return (std::hypot(p.x - start.x, p.y - start.y) <= 0.35) ? uint8_t{0} : uint8_t{254};
  };
  const Point2D fallback_near = snapFrontierGoalToTraversable(
    start, raw_goal, clamped, -2.0, -2.0, 4.0, 2.0, near_start_only);
  EXPECT_NEAR(fallback_near.x, clamped.x, 1e-9);
  EXPECT_NEAR(fallback_near.y, clamped.y, 1e-9);

  // Fully lethal grid falls back cleanly to clamped goal.
  const Point2D fallback_all = snapFrontierGoalToTraversable(
    start, raw_goal, clamped, -2.0, -2.0, 4.0, 2.0,
    [](const Point2D &) -> std::optional<uint8_t> { return uint8_t{254}; });
  EXPECT_NEAR(fallback_all.x, clamped.x, 1e-9);
  EXPECT_NEAR(fallback_all.y, clamped.y, 1e-9);
}

TEST(TunnelGeometryTest, OpenEntryCompetitionTunnelSnapsTriggerToCenterline)
{
  // RMUC 2027 open-entry 0.795 m curbed lane (y = 5.58..6.375, true centerline y = 5.9775, NO front wall)
  std::vector<Point2D> walls;
  for (double x = -1.45; x <= 0.65; x += 0.08) {
    walls.push_back({x, 5.580});
    walls.push_back({x, 6.375});
  }
  // Slightly off-center Nav2 path (y = 6.08 instead of 5.9775, ~10 cm north of true centerline)
  std::vector<Point2D> path;
  for (double x = -3.0; x <= 2.0; x += 0.15) {
    path.push_back({x, 6.08});
  }

  TunnelEstimatorParams ep;
  ep.min_half_width = 0.05;
  ep.max_half_width = 1.25;
  ep.min_corridor_width = 0.68;
  ep.max_corridor_width = 1.55;
  ep.slice_length = 0.18;

  PathTriggerParams tp;
  tp.min_lookahead_m = 0.25;
  tp.max_lookahead_m = 2.30;
  tp.max_narrow_corridor_width_m = 1.05;

  const PathTunnelTrigger trig = detectTunnelAlongPath(path, {-2.5, 6.08}, walls, ep, tp);
  ASSERT_TRUE(trig.triggered);
  EXPECT_TRUE(trig.by_narrow_walls);
  EXPECT_NEAR(trig.corridor_width_m, 0.795, 0.02);
  // Trigger point MUST be snapped onto exact corridor centerline y = 5.9775 (not left at path y = 6.08!)
  EXPECT_NEAR(trig.trigger_point_odom.y, 5.9775, 0.015);
}

TEST(TunnelGeometryTest, MaskOnlyTriggerIgnoresUnpaintedWallsAndSnapsOnPaintedZone)
{
  std::vector<Point2D> walls;
  for (double x = -1.45; x <= 0.65; x += 0.08) {
    walls.push_back({x, -0.40});
    walls.push_back({x, +0.40});
  }
  std::vector<Point2D> path;
  for (double x = -3.0; x <= 2.0; x += 0.12) {
    path.push_back({x, 0.08});
  }

  TunnelEstimatorParams ep;
  ep.min_half_width = 0.05;
  ep.max_half_width = 1.25;
  ep.min_corridor_width = 0.68;
  ep.max_corridor_width = 1.55;
  ep.slice_length = 0.18;

  PathTriggerParams tp;
  tp.min_lookahead_m = 0.25;
  tp.max_lookahead_m = 2.30;
  tp.sample_step_m = 0.12;
  tp.max_narrow_corridor_width_m = 0.90;
  tp.min_low_clearance_hits = 2;
  tp.trigger_by_narrow_walls = false;

  // 1) No painted cells -> MUST NOT trigger even with 0.80 m narrow walls!
  auto empty_mask = [](const Point2D &) { return false; };
  const PathTunnelTrigger no_trig = detectTunnelAlongPath(path, {-2.5, 0.08}, walls, ep, tp, empty_mask);
  EXPECT_FALSE(no_trig.triggered);

  // 2) Painted tunnel cells at x in [-1.20, -0.75] -> triggers cleanly & snaps onto y = 0.0 centerline!
  auto painted_mask = [](const Point2D & p) { return p.x >= -1.20 && p.x <= -0.75 && std::abs(p.y) <= 0.45; };
  const PathTunnelTrigger yes_trig = detectTunnelAlongPath(path, {-2.5, 0.08}, walls, ep, tp, painted_mask);
  ASSERT_TRUE(yes_trig.triggered);
  EXPECT_TRUE(yes_trig.by_low_clearance);
  EXPECT_FALSE(yes_trig.by_narrow_walls);
  EXPECT_NEAR(yes_trig.trigger_point_odom.y, 0.0, 0.015);
}

TEST(TunnelGeometryTest, SqrtDampedVelocityProfileContinuityAndActiveBraking)
{
  const double kp = 3.6;
  const double kd = 0.32;
  const double a_dec = 1.6;
  const double v_max = 0.65;
  const double e_lin = a_dec / (kp * kp);  // 0.123457 m

  // 1) Inside linear zone with zero velocity -> exact kp * err
  EXPECT_NEAR(computeSqrtDampedVelocity1D(0.05, 0.0, kp, kd, a_dec, v_max), kp * 0.05, 1e-9);
  EXPECT_NEAR(computeSqrtDampedVelocity1D(-0.05, 0.0, kp, kd, a_dec, v_max), -kp * 0.05, 1e-9);

  // 2) C^1 continuity right across e_lin crossover
  const double v_below = computeSqrtDampedVelocity1D(e_lin - 1e-5, 0.0, kp, 0.0, a_dec, v_max);
  const double v_above = computeSqrtDampedVelocity1D(e_lin + 1e-5, 0.0, kp, 0.0, a_dec, v_max);
  EXPECT_NEAR(v_below, v_above, 2e-4);

  // 3) Sqrt deceleration zone stays below linear extrapolation and clamps at v_max
  const double v_mid = computeSqrtDampedVelocity1D(0.18, 0.0, kp, 0.0, a_dec, v_max);
  EXPECT_LT(v_mid, kp * 0.18);
  EXPECT_NEAR(v_mid, std::sqrt(2.0 * a_dec * (0.18 - 0.5 * e_lin)), 1e-9);
  EXPECT_DOUBLE_EQ(computeSqrtDampedVelocity1D(0.50, 0.0, kp, 0.0, a_dec, v_max), v_max);

  // 4) Active velocity damping brakes BEFORE crossing zero when approaching centerline fast
  const double v_brake = computeSqrtDampedVelocity1D(0.02, 0.35, kp, kd, a_dec, v_max);
  EXPECT_LT(v_brake, 0.0);  // 3.6*0.02 - 0.32*0.35 = 0.072 - 0.112 = -0.040 m/s active braking!
}

TEST(TunnelGeometryTest, SqrtDampedStepResponseSuppressesOvershootVsPureP)
{
  // Simulate 2nd-order lateral plant (inner velocity loop lag tau=0.20s + 0.05s delay) from y0=0.35 m
  auto simulate = [](double kp, double kd, double a_dec) {
    double y = 0.35;
    double v = 0.0;
    double cmd_prev = 0.0;
    double min_y = y;
    const double dt = 0.05;
    const double tau = 0.20;
    for (int k = 0; k < 120; ++k) {
      const double cmd = computeSqrtDampedVelocity1D(-y, v, kp, kd, a_dec, 0.65);
      // 1-tick (50 ms) transport delay + 1st-order inertia lag
      v += (dt / tau) * (cmd_prev - v);
      y += v * dt;
      cmd_prev = cmd;
      min_y = std::min(min_y, y);
    }
    return std::make_pair(std::max(0.0, -min_y), std::abs(y));
  };

  const auto [overshoot_p, final_p] = simulate(3.6, 0.0, 0.0);
  const auto [overshoot_pd, final_pd] = simulate(3.6, 0.35, 1.6);

  EXPECT_GT(overshoot_p, 0.025);      // Pure P overshoots > 2.5 cm under lag+delay
  EXPECT_LT(overshoot_pd, overshoot_p * 0.4);  // Sqrt+D cuts overshoot by >60%
  EXPECT_LT(overshoot_pd, 0.012);     // Sqrt+D overshoot < 1.2 cm
  EXPECT_LT(final_pd, 1e-3);          // Converges to exact centerline
}

TEST(TunnelGeometryTest, CenteredTraverseVelocityWithDampingPreservesForwardSpeed)
{
  // Robot at +0.04 m left of centerline, already moving back right at -0.25 m/s along 90 deg (+Y) axis
  const Vec2D vel = computeCenteredTraverseVelocity(
    kPi / 2.0, 0.04, 1.20, 3.6, 0.60, 0.30, -0.25, 1.8);
  // Along +Y axis: forward is +vy = 1.20; left normal is (-1, 0), so v_lat = 3.6*(-0.04) - 0.30*(-0.25) = -0.069
  // vx = -v_lat = +0.069 (gentler than undamped +0.144!)
  EXPECT_NEAR(vel.vy, 1.20, 1e-6);
  EXPECT_NEAR(vel.vx, 0.069, 1e-6);
}

TEST(TunnelGeometryTest, BreakawayFloorPreservesActiveBrakingAndMovingCoast)
{
  // 1. Active D-term counter-braking (err > 0, v_cmd < 0): MUST NOT sign-flip to +floor!
  EXPECT_NEAR(applyBreakawayFloor1D(+0.05, -0.04, +0.50, 0.28, 0.025, 0.06), -0.04, 1e-9);
  EXPECT_NEAR(applyBreakawayFloor1D(-0.05, +0.03, -0.45, 0.28, 0.025, 0.06), +0.03, 1e-9);

  // 2. Already moving toward target faster than creep speed (v_toward >= 0.06): leave PD untouched!
  EXPECT_NEAR(applyBreakawayFloor1D(+0.05, +0.04, +0.30, 0.12, 0.025, 0.06), +0.04, 1e-9);
  EXPECT_NEAR(applyBreakawayFloor1D(-0.05, -0.04, -0.20, 0.12, 0.025, 0.06), -0.04, 1e-9);

  // 3. Truly stalled/creeping outside min_err: boost smoothly to static-friction floor
  EXPECT_NEAR(applyBreakawayFloor1D(+0.05, +0.04, +0.01, 0.12, 0.025, 0.06), +0.12, 1e-9);
  EXPECT_NEAR(applyBreakawayFloor1D(-0.05, -0.04, +0.02, 0.12, 0.025, 0.06), -0.12, 1e-9);

  // 4. Inside min_err deadband or already above floor: untouched
  EXPECT_NEAR(applyBreakawayFloor1D(+0.02, +0.03, 0.0, 0.12, 0.025, 0.06), +0.03, 1e-9);
  EXPECT_NEAR(applyBreakawayFloor1D(+0.08, +0.24, 0.0, 0.12, 0.025, 0.06), +0.24, 1e-9);
}

TEST(TunnelGeometryTest, ApproachCenteringWith100msLagDoesNotPingPong)
{
  // Closed-loop 2nd-order mecanum plant (tau=0.28s + 100ms delay + 10Hz sample-and-hold odom)
  // comparing legacy unconditional 0.28 m/s floor (kp=3.0, dec=1.6, 0.55/0.45 EMA)
  // vs gated 0.12 m/s applyBreakawayFloor1D (kp=2.3, dec=1.1, 0.25/0.75 EMA).
  auto simulate = [](bool legacy_hammer) {
    double dv = 0.45;
    double v = 0.0;
    double dv_pipe[3] = {0.45, 0.45, 0.45};  // 2-tick (100 ms) Point-LIO transport delay
    double held_dv = 0.45;
    double est_v = 0.0;
    int sign_flips = 0;
    int prev_sign = 1;
    double max_overshoot = 0.0;
    const double dt = 0.05;
    const double tau = 0.28;
    for (int k = 0; k < 120; ++k) {
      // 10 Hz Point-LIO odometry updates every 2nd 20 Hz control tick
      if (k % 2 == 0) {
        const double new_dv = dv_pipe[0];
        const double raw_v = (held_dv - new_dv) / 0.10;
        const double ema_keep = legacy_hammer ? 0.55 : 0.25;
        est_v = ema_keep * est_v + (1.0 - ema_keep) * raw_v;
        held_dv = new_dv;
      }
      const double kp = legacy_hammer ? 3.0 : 2.3;
      const double dec = legacy_hammer ? 1.6 : 1.1;
      double cmd = computeSqrtDampedVelocity1D(held_dv, est_v, kp, 0.32, dec, 0.90);
      if (legacy_hammer) {
        if (std::abs(held_dv) > 0.038 && std::abs(cmd) < 0.28) {
          cmd = (held_dv > 0.0) ? 0.28 : -0.28;
        }
      } else {
        const double fl = (std::abs(held_dv) > 0.038) ? 0.12 : 0.0;
        cmd = applyBreakawayFloor1D(held_dv, cmd, est_v, fl, 0.025, 0.06);
      }
      v += (dt / tau) * (cmd - v);
      dv -= v * dt;
      dv_pipe[0] = dv_pipe[1];
      dv_pipe[1] = dv_pipe[2];
      dv_pipe[2] = dv;
      max_overshoot = std::max(max_overshoot, -dv);
      if (std::abs(dv) > 0.038) {
        const int s = (dv > 0.0) ? 1 : -1;
        if (s != prev_sign) {
          ++sign_flips;
          prev_sign = s;
        }
      }
    }
    return std::tuple<int, double, double>(sign_flips, max_overshoot, std::abs(dv));
  };

  const auto [flips_old, ov_old, err_old] = simulate(true);
  const auto [flips_new, ov_new, err_new] = simulate(false);
  EXPECT_GE(flips_old, 1);         // Legacy 0.28 m/s hammer overshoots past -3.8 cm (~72 mm)
  EXPECT_GT(ov_old, 0.055);
  EXPECT_EQ(flips_new, 0);         // Gated 0.12 m/s + tuned Sqrt+PD has zero sign flips!
  EXPECT_LT(ov_new, 0.018);        // Overshoot cut >4x (< 18 mm << 38 mm window)
  EXPECT_LT(err_new, 0.005);
  (void)err_old;
}

TEST(TunnelGeometryTest, InnerLaneCurbPreferredOverLongerArenaPerimeterWall)
{
  // Reproduces stage1_left_v2 outer lane geometry in a 5.0 m discovery ROI:
  // Robot at (10.5, 6.95) facing west (-180 deg).
  // South divider wall at y=6.55 (+0.40 left), shorter north lane curb at y=7.35 (-0.40 right,
  // x in [8.2, 10.6]), and long arena perimeter wall at y=8.02 (-1.07 right, x in [5.5, 11.2]).
  // Previously the 5.0 m ROI median jumped across y=7.35 to y=8.02 -> false width=1.47 m centered
  // directly on top of the y=7.35 curb!
  std::vector<Point2D> pts;
  for (double x = 8.2; x <= 10.6; x += 0.12) {
    pts.push_back({x, 6.55});
    pts.push_back({x, 7.35});
  }
  for (double x = 5.5; x <= 11.2; x += 0.12) {
    pts.push_back({x, 8.02});
  }

  TunnelEstimatorParams p;
  p.roi_min_x = -0.7;
  p.roi_max_x = 5.0;
  p.min_half_width = 0.05;
  p.max_half_width = 1.25;
  p.min_corridor_width = 0.68;
  p.max_corridor_width = 1.55;  // Even with wide limit, MUST lock the true 0.80 m inner lane!
  p.slice_length = 0.18;
  p.wall_inlier_band = 0.25;
  p.min_slices_per_side = 3;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {10.5, 6.95}, deg2rad(180.0), p, false);
  ASSERT_TRUE(est.valid);
  EXPECT_NEAR(est.corridor_width_m, 0.80, 0.05);
  EXPECT_NEAR(est.lateral_offset_m, 0.00, 0.05);
}

TEST(TunnelGeometryTest, SingleWallChamferDoesNotTiltAxis)
{
  // Reproduces stage2_prior_v2 EP8/EP12 regression: straight 0.80 m tunnel along 0 deg (x in [0, 3])
  // with a 3-slice 0.14 m inward chamfer / mouth artifact at x in [0.0, 0.45] on the left wall.
  // selectInnerWallRefY MUST require a clear separate-wall gap (>= 0.35 m) so it does not split
  // the single wall and tilt the fitted axis by 5-7 deg into the wall!
  std::vector<Point2D> pts;
  for (double x = 0.0; x <= 3.0; x += 0.12) {
    const double ly = (x < 0.48) ? (0.26 + 0.30 * x) : 0.40;
    pts.push_back({x, ly});
    pts.push_back({x, -0.40});
  }
  TunnelEstimatorParams p;
  p.roi_min_x = -0.7;
  p.roi_max_x = 3.5;
  p.min_half_width = 0.05;
  p.max_half_width = 0.95;
  p.min_corridor_width = 0.68;
  p.max_corridor_width = 1.12;
  p.slice_length = 0.18;
  p.wall_inlier_band = 0.25;
  p.min_slices_per_side = 3;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {0.0, 0.0}, 0.0, p, false);
  ASSERT_TRUE(est.valid);
  EXPECT_LT(std::abs(rad2deg(est.axis_heading_rad)), 1.5);
  EXPECT_NEAR(est.corridor_width_m, 0.80, 0.05);
}

TEST(TunnelGeometryTest, LongitudinalDividerWallInsideWideSpanRejected)
{
  // Two outer walls 1.48 m apart (y = +-0.74 m) with a sparse longitudinal dividing curb running
  // down the interior (y = +0.02 m, x in [0.5, 2.1]) -> MUST reject as a fake split corridor!
  std::vector<Point2D> pts;
  for (double x = -0.5; x <= 3.5; x += 0.15) {
    pts.push_back({x, +0.74});
    pts.push_back({x, -0.74});
  }
  for (double x = 0.6; x <= 2.0; x += 0.20) {
    pts.push_back({x, +0.02});
  }

  TunnelEstimatorParams p;
  p.roi_min_x = -0.7;
  p.roi_max_x = 3.5;
  p.min_half_width = 0.05;
  p.max_half_width = 1.25;
  p.min_corridor_width = 0.68;
  p.max_corridor_width = 1.55;
  p.slice_length = 0.18;
  p.wall_inlier_band = 0.20;
  p.min_slices_per_side = 3;
  p.max_interior_block_points = 5;

  const TunnelEstimate est = estimateTunnelFromWalls(pts, {0.0, 0.0}, 0.0, p, false);
  EXPECT_FALSE(est.valid);
}

TEST(TunnelGeometryTest, ChassisYawDecoupledFromGimbalSlewEliminatesWhip)
{
  // Closed-loop 50 Hz simulation reproducing STOP_AND_ALIGN_GIMBAL:
  // Chassis starts at +20 deg (target 0 deg); gimbal starts at -120 deg (target +17.5 deg).
  // 10 Hz Point-LIO odometry has 100 ms transport lag (5 ticks at 50 Hz).
  auto runSim = [](bool coupled_legacy) {
    const double dt = 0.02;
    const double target_c = 0.0;
    const double target_g = deg2rad(17.54);
    double th_c = deg2rad(20.0);
    double w_c = 0.0;
    double th_g = deg2rad(-120.0);
    double w_g = 0.0;
    double g_pipe[6];
    for (double & v : g_pipe) {
      v = th_g;
    }
    double held_g_odom = th_g;
    double est_gwz = 0.0;
    double cmd_spin_hist[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double joint_wz = 0.0;
    double prev_joint = normalizeAngleRad(th_g - th_c);
    bool g_locked = false;
    double g_hold = 0.0;
    double g_lock_t = -1.0;
    int c_reversals = 0;
    int prev_c_sign = 1;
    double max_c_overshoot_deg = 0.0;
    double max_c_wrong_way_deg = 0.0;
    double g_overshoot_deg = 0.0;

    for (int k = 0; k < 150; ++k) {
      const double t = k * dt;
      if (k % 5 == 0) {
        const double ng = g_pipe[0];
        const double raw_gwz = normalizeAngleRad(ng - held_g_odom) / 0.10;
        est_gwz = 0.35 * est_gwz + 0.65 * raw_gwz;
        held_g_odom = ng;
      }
      const double cur_joint = normalizeAngleRad(th_g - th_c);
      const double raw_jwz = normalizeAngleRad(-(cur_joint - prev_joint)) / dt;
      joint_wz = 0.65 * joint_wz + 0.35 * raw_jwz;
      prev_joint = cur_joint;

      double cmd_spin = 0.0;
      if (!g_locked) {
        double pred_g = held_g_odom;
        if (!coupled_legacy) {
          double dy = 0.0;
          for (int i = 0; i < 5; ++i) {
            dy += cmd_spin_hist[i] * dt;
          }
          pred_g = normalizeAngleRad(held_g_odom + 0.85 * dy);
        }
        const double raw_ge = normalizeAngleRad(target_g - held_g_odom);
        const double ge = normalizeAngleRad(target_g - pred_g);
        const bool in_tol = coupled_legacy
          ? (std::abs(raw_ge) <= deg2rad(1.5))
          : (std::abs(raw_ge) <= deg2rad(1.5) && std::abs(ge) <= deg2rad(1.5) && std::abs(est_gwz) <= 0.45);
        g_hold = in_tol ? (g_hold + dt) : 0.0;
        if (g_hold >= 0.06) {
          g_locked = true;
          g_lock_t = t;
        } else if (std::abs(ge) > deg2rad(1.5)) {
          if (coupled_legacy) {
            cmd_spin = std::clamp(4.0 * ge - 0.30 * est_gwz, -4.5, 4.5);
          } else {
            const double gwz_mix = 0.45 * est_gwz + 0.55 * cmd_spin_hist[5];
            cmd_spin = computeSqrtDampedVelocity1D(ge, gwz_mix, 3.5, 0.35, 6.5, 4.5);
          }
        }
      }

      const double cmd_deg = rad2deg(normalizeAngleRad(target_c - held_g_odom));
      const double chassis_rel_g = -cur_joint;
      const double c_err = normalizeAngleRad(deg2rad(cmd_deg) - chassis_rel_g);
      double cmd_wz = 0.0;
      if (coupled_legacy) {
        cmd_wz = std::clamp(6.0 * c_err - 0.65 * joint_wz, -5.0, 5.0);
      } else if (g_locked && (t - g_lock_t) >= 0.15) {
        cmd_wz = computeSqrtDampedVelocity1D(c_err, joint_wz, 4.5, 0.65, 7.5, 4.0);
      }

      // First-order actuator response (gimbal tau=0.05s, chassis yaw tau=0.14s)
      w_g += (dt / 0.05) * (cmd_spin - w_g);
      w_c += (dt / 0.14) * (cmd_wz - w_c);
      th_g = normalizeAngleRad(th_g + w_g * dt);
      th_c = normalizeAngleRad(th_c + w_c * dt);
      for (int i = 0; i < 5; ++i) {
        g_pipe[i] = g_pipe[i + 1];
        cmd_spin_hist[i] = cmd_spin_hist[i + 1];
      }
      g_pipe[5] = th_g;
      cmd_spin_hist[5] = cmd_spin;

      const double c_deg = rad2deg(th_c);
      max_c_overshoot_deg = std::max(max_c_overshoot_deg, -c_deg);
      max_c_wrong_way_deg = std::max(max_c_wrong_way_deg, c_deg - 20.0);
      g_overshoot_deg = std::max(g_overshoot_deg, rad2deg(normalizeAngleRad(th_g - target_g)));
      if (std::abs(c_deg) > 3.5) {
        const int s = (c_deg > 0.0) ? 1 : -1;
        if (s != prev_c_sign) {
          ++c_reversals;
          prev_c_sign = s;
        }
      }
    }
    return std::tuple<int, double, double, double>(
      c_reversals, max_c_wrong_way_deg, max_c_overshoot_deg, g_overshoot_deg);
  };

  const auto [rev_old, wrong_old, ov_old, gov_old] = runSim(true);
  const auto [rev_new, wrong_new, ov_new, gov_new] = runSim(false);
  // Legacy coupled loop violently whips the chassis the WRONG way (+>30 deg!) while gimbal slews
  EXPECT_GT(wrong_old, 25.0);
  // Decoupled loop has ZERO wrong-way whip, ZERO sign reversals, and near-zero overshoot!
  EXPECT_EQ(rev_new, 0);
  EXPECT_LT(wrong_new, 0.5);
  EXPECT_LT(ov_new, 1.5);
  EXPECT_LT(gov_new, 3.0);
  (void)rev_old;
  (void)ov_old;
  (void)gov_old;
}

TEST(TunnelGeometryTest, StraightAheadLookaheadAllowsEarlyTriggerWhileBlindCornerRejected)
{
  // Reproduces stage1_left_v12 Leg 2: aligned straight-ahead approach at 2.15-2.40 m with tiny
  // lateral offset (stage_dv <= 0.40 m) triggers cleanly up to 2.50 m so Nav2 never wanders into
  // flanking entrance walls, while oblique (>0.40 m) and 90-deg blind corners (>0.65 m) stay blocked.
  EXPECT_TRUE(isTunnelTriggerGeometryValid(2.15, 0.05, 2.10, 2.50, 0.40));
  EXPECT_TRUE(isTunnelTriggerGeometryValid(2.45, 0.35, 2.10, 2.50, 0.40));
  EXPECT_FALSE(isTunnelTriggerGeometryValid(2.60, 0.05, 2.10, 2.50, 0.40));
  EXPECT_FALSE(isTunnelTriggerGeometryValid(2.25, 0.55, 2.10, 2.50, 0.40));
  EXPECT_FALSE(isTunnelTriggerGeometryValid(2.25, 0.88, 2.10, 2.50, 0.40));
  EXPECT_FALSE(isTunnelTriggerGeometryValid(1.60, 0.72, 2.10, 2.50, 0.40));
  EXPECT_TRUE(isTunnelTriggerGeometryValid(1.90, 0.55, 2.10, 2.50, 0.40));
  EXPECT_TRUE(isTunnelTriggerGeometryValid(1.10, 0.72, 2.10, 2.50, 0.40));
}

TEST(TunnelGeometryTest, SingleWallExitClearanceHoldsExitAndPushesAwayFromRetainingWall)
{
  // Reproduces 6_ENEMY_WEST_ALIGNED east exit: north wall ended while south retaining wall
  // continues at y = -0.28 m right beside/ahead of the robot -> must block premature exit
  // and command negative push_lat_err_m (so v_lat = -kp * lat_err pushes LEFT into open space).
  std::vector<Point2D> right_wall;
  for (double x = -0.10; x <= 0.60; x += 0.10) {
    right_wall.push_back({x, -0.28});
  }
  const auto r_right = evaluateSingleWallExitClearance(right_wall, {0.0, 0.0}, 0.0, 0.40, 0.48);
  EXPECT_TRUE(r_right.single_wall_too_close);
  EXPECT_NEAR(r_right.min_wall_dist_m, 0.28, 1e-6);
  EXPECT_LT(r_right.push_lat_err_m, -0.15);

  // Once pushed out to 0.44 m (>= 0.40 m), exit is allowed cleanly.
  const auto r_clear = evaluateSingleWallExitClearance(right_wall, {0.0, 0.16}, 0.0, 0.40, 0.48);
  EXPECT_FALSE(r_clear.single_wall_too_close);

  // Symmetric check on left retaining wall -> positive push_lat_err_m pushes RIGHT.
  std::vector<Point2D> left_wall;
  for (double x = -0.10; x <= 0.60; x += 0.10) {
    left_wall.push_back({x, +0.30});
  }
  const auto r_left = evaluateSingleWallExitClearance(left_wall, {0.0, 0.0}, 0.0, 0.40, 0.48);
  EXPECT_TRUE(r_left.single_wall_too_close);
  EXPECT_GT(r_left.push_lat_err_m, +0.15);

  // Bilateral walls stay handled by normal bilateral corridor mode (not single-wall mode).
  std::vector<Point2D> both_walls = right_wall;
  both_walls.insert(both_walls.end(), left_wall.begin(), left_wall.end());
  const auto r_both = evaluateSingleWallExitClearance(both_walls, {0.0, 0.0}, 0.0, 0.40, 0.48);
  EXPECT_FALSE(r_both.single_wall_too_close);
}

TEST(TunnelGeometryTest, ConservativeLowerPosturePreventsOccludedBeamBumps)
{
  // Reproduces real dual Mid-360 self-occlusion on 0.253-0.259 m ENEMY_DIRECT beam (v4 Legs 5/6/7):
  // from TOP height, horizontal -7 deg cutoff + turret occlusion yields med >= ultra or ultra == 0.
  LowerPostureInputs leg5;
  leg5.has_live_lc = true;
  leg5.has_lidar_odom = true;
  leg5.robot_tilt_rad = 0.7 * kPi / 180.0;
  leg5.medium_low = 10;
  leg5.ultra_low = 1;
  // Legacy mode (default false) preserves existing behavior -> MIDDLE (2).
  EXPECT_EQ(selectLoweredLifterPosture(leg5), 2U);
  // Conservative mode prefers BOTTOM (1) initially so turret/barrel clears low beams cleanly.
  leg5.conservative_bottom_first = true;
  EXPECT_EQ(selectLoweredLifterPosture(leg5), 1U);

  // Leg 6 downhill ramp approach (tilt=11.1 deg, med=11, ultra=8) -> BOTTOM under conservative mode.
  LowerPostureInputs leg6 = leg5;
  leg6.robot_tilt_rad = 11.1 * kPi / 180.0;
  leg6.medium_low = 11;
  leg6.ultra_low = 8;
  EXPECT_EQ(selectLoweredLifterPosture(leg6), 1U);

  // Leg 7 zero-ultra reading (med=10, ultra=0) -> still BOTTOM under conservative mode.
  LowerPostureInputs leg7 = leg5;
  leg7.medium_low = 10;
  leg7.ultra_low = 0;
  leg7.using_static_tunnel_mask = true;
  EXPECT_EQ(selectLoweredLifterPosture(leg7), 1U);

  // After a prior BOTTOM unstick on the same traverse (and MIDDLE untried), allows MIDDLE (2).
  LowerPostureInputs retry = leg5;
  retry.stall_unstick_count = 1;
  EXPECT_EQ(selectLoweredLifterPosture(retry), 2U);

  // If MIDDLE already stalled this traverse, strictly forces BOTTOM (1).
  retry.middle_stalled_this_traverse = true;
  EXPECT_EQ(selectLoweredLifterPosture(retry), 1U);
}

TEST(TunnelGeometryTest, ProactiveRampLiftSeparatesOutpostCrestFromDirectApproach)
{
  // Uphill OUTPOST ramp (v4 Leg 3: climb=10.3 deg, med=8, ultra=1) -> proactively lift to MIDDLE.
  ProactiveMiddleInputs uphill;
  uphill.has_live_lc = true;
  uphill.climb_sin = std::sin(10.3 * kPi / 180.0);
  uphill.ahead_med = 8;
  uphill.ahead_ultra = 1;
  EXPECT_TRUE(shouldProactivelyLiftBottomToMiddle(uphill));

  // Flat DIRECT beam even with occluded med=24, ultra=0 -> NEVER lift on flat ground.
  ProactiveMiddleInputs flat = uphill;
  flat.allow_downhill_crest_lift = true;
  flat.climb_sin = std::sin(0.3 * kPi / 180.0);
  flat.ahead_med = 24;
  flat.ahead_ultra = 0;
  flat.roof_med = 20;
  flat.roof_ultra = 0;
  EXPECT_FALSE(shouldProactivelyLiftBottomToMiddle(flat));

  // Downhill convex OUTPOST crest (v3_clean Leg 2: -8.7 deg, roof 15:3, ahead 25:2) -> lift.
  ProactiveMiddleInputs outpost_down;
  outpost_down.has_live_lc = true;
  outpost_down.climb_sin = -std::sin(8.7 * kPi / 180.0);
  outpost_down.roof_med = 15;
  outpost_down.roof_ultra = 3;
  outpost_down.ahead_med = 25;
  outpost_down.ahead_ultra = 2;
  EXPECT_FALSE(shouldProactivelyLiftBottomToMiddle(outpost_down));  // disabled by default
  outpost_down.allow_downhill_crest_lift = true;
  EXPECT_TRUE(shouldProactivelyLiftBottomToMiddle(outpost_down));

  // Downhill DIRECT approach (v4 Leg 6: -11.1 deg, beam ahead so roof=0, ahead 11:8) -> stay BOTTOM.
  ProactiveMiddleInputs direct_down = outpost_down;
  direct_down.climb_sin = -std::sin(11.1 * kPi / 180.0);
  direct_down.roof_med = 0;
  direct_down.roof_ultra = 0;
  direct_down.ahead_med = 11;
  direct_down.ahead_ultra = 8;
  EXPECT_FALSE(shouldProactivelyLiftBottomToMiddle(direct_down));
}

TEST(TunnelGeometryTest, PostBeamCompactExitRoiIgnoresDistantUnrelatedWalls)
{
  TunnelEstimatorParams p;
  p.roi_min_x = -0.7;
  p.roi_max_x = 3.5;
  p.min_half_width = 0.05;
  p.max_half_width = 0.95;
  p.min_corridor_width = 0.68;
  p.max_corridor_width = 1.12;
  p.min_wall_length = 0.42;
  p.min_bilateral_overlap = 0.35;

  // Tunnel ended behind x = -0.75 m, but two unrelated highland/curb edges sit 1.7..3.1 m ahead.
  std::vector<Point2D> distant_only;
  for (double x = 1.70; x <= 3.10; x += 0.08) {
    distant_only.push_back({x, +0.42});
    distant_only.push_back({x, -0.42});
  }
  const auto long_est = evaluateTunnelAtLockedHeading(distant_only, {0.0, 0.0}, 0.0, p);
  EXPECT_TRUE(long_est.valid);  // long 3.5 m ROI falsely keeps corridor alive!

  TunnelEstimatorParams p_exit = p;
  p_exit.roi_min_x = -0.55;
  p_exit.roi_max_x = 1.05;
  const auto exit_est = evaluateTunnelAtLockedHeading(distant_only, {0.0, 0.0}, 0.0, p_exit);
  EXPECT_FALSE(exit_est.valid);  // compact post-beam ROI exits cleanly!

  // Genuine bilateral exit walls flanking the robot body ([-0.45, +0.90] m) MUST still hold!
  std::vector<Point2D> flanking_walls = distant_only;
  for (double x = -0.45; x <= 0.90; x += 0.08) {
    flanking_walls.push_back({x, +0.41});
    flanking_walls.push_back({x, -0.41});
  }
  const auto hold_est = evaluateTunnelAtLockedHeading(flanking_walls, {0.0, 0.0}, 0.0, p_exit);
  EXPECT_TRUE(hold_est.valid);
}

TEST(TunnelGeometryTest, UnstickBottomToMiddleRequiresRampTiltAndSafeRoof)
{
  // Reproduces v11 Leg 4 doorway snag: flat ground (tilt=0.2 deg) with roof_u=6 > roof_m=5
  // MUST NEVER lift to MIDDLE inside the tunnel!
  UnstickMiddleInputs flat_snag;
  flat_snag.has_lidar_odom = true;
  flat_snag.has_live_lc = true;
  flat_snag.robot_tilt_rad = 0.2 * kPi / 180.0;
  flat_snag.roof_ultra = 6;
  flat_snag.roof_med = 5;
  flat_snag.ahead_med = 14;
  flat_snag.ahead_ultra = 13;
  EXPECT_FALSE(shouldUnstickLiftBottomToMiddle(flat_snag));

  // Even with roof_ultra == 0 on flat ground, a flat stall is a side-wall snag, not belly-hang.
  UnstickMiddleInputs flat_clear = flat_snag;
  flat_clear.roof_ultra = 0;
  EXPECT_FALSE(shouldUnstickLiftBottomToMiddle(flat_clear));

  // Legitimate ramp belly stalls (tilt >= 4.0 deg, roof_med >= roof_ultra, ahead_med >= ahead_ultra)
  // MUST allow lifting to MIDDLE.
  UnstickMiddleInputs ramp_down = flat_snag;
  ramp_down.robot_tilt_rad = 6.5 * kPi / 180.0;
  ramp_down.roof_ultra = 8;
  ramp_down.roof_med = 12;
  ramp_down.ahead_med = 21;
  ramp_down.ahead_ultra = 16;
  EXPECT_TRUE(shouldUnstickLiftBottomToMiddle(ramp_down));

  UnstickMiddleInputs ramp_up = flat_snag;
  ramp_up.robot_tilt_rad = 10.9 * kPi / 180.0;
  ramp_up.roof_ultra = 5;
  ramp_up.roof_med = 5;
  ramp_up.ahead_med = 9;
  ramp_up.ahead_ultra = 7;
  EXPECT_TRUE(shouldUnstickLiftBottomToMiddle(ramp_up));

  // Steep ramp under a genuinely ultra-low beam (roof_ultra > roof_med) MUST stay BOTTOM!
  UnstickMiddleInputs ramp_ultra_low = ramp_down;
  ramp_ultra_low.roof_ultra = 8;
  ramp_ultra_low.roof_med = 3;
  EXPECT_FALSE(shouldUnstickLiftBottomToMiddle(ramp_ultra_low));
}

TEST(TunnelGeometryTest, OffCenterFlankBrushRoutesToApproachWhileTrappedOrUnderBeamRejects)
{
  // Reproduces v12 Leg 1 RED_DIRECT west doorway: brushing south outer flank wall (lat=-0.26 m,
  // right=0.14 m, left=0.66 m wide open, spin_zone_blocked=true, clear overhead & LOS) -> route
  // directly to APPROACH_DOORWAY instead of aborting via BACK_OUT + Nav2 re-trigger!
  OffCenterApproachInputs flank_brush;
  flank_brush.est_valid = true;
  flank_brush.lateral_offset_m = -0.26;
  flank_brush.right_wall_dist_m = 0.14;
  flank_brush.left_wall_dist_m = 0.66;
  flank_brush.spin_zone_blocked = true;
  flank_brush.overhead_low_at_robot = false;
  flank_brush.stage_los_clear = true;
  EXPECT_TRUE(shouldRouteOffCenterToApproach(flank_brush));

  // Under a low beam -> MUST NOT route to APPROACH_DOORWAY (must BACK_OUT / stay lowered).
  OffCenterApproachInputs under_beam = flank_brush;
  under_beam.overhead_low_at_robot = true;
  EXPECT_FALSE(shouldRouteOffCenterToApproach(under_beam));

  // Blocked LOS to centerline -> MUST NOT route to APPROACH_DOORWAY.
  OffCenterApproachInputs blocked_los = flank_brush;
  blocked_los.stage_los_clear = false;
  EXPECT_FALSE(shouldRouteOffCenterToApproach(blocked_los));

  // Symmetrically tight on both sides inside a narrow corridor (left=0.41, right=0.39) -> reject.
  OffCenterApproachInputs trapped = flank_brush;
  trapped.lateral_offset_m = -0.15;
  trapped.left_wall_dist_m = 0.41;
  trapped.right_wall_dist_m = 0.25;
  EXPECT_FALSE(shouldRouteOffCenterToApproach(trapped));

  // Leg 7a open-space 0.13 m off-center (> 0.12 m) -> route cleanly through APPROACH_DOORWAY.
  OffCenterApproachInputs open_off;
  open_off.est_valid = true;
  open_off.lateral_offset_m = -0.13;
  open_off.spin_zone_blocked = false;
  EXPECT_TRUE(shouldRouteOffCenterToApproach(open_off));

  // Nearly centered (0.06 m) -> go straight to ALIGN_TUNNEL/TRAVERSE.
  open_off.lateral_offset_m = -0.06;
  EXPECT_FALSE(shouldRouteOffCenterToApproach(open_off));
}

TEST(TunnelGeometryTest, DetectTunnelAlongPathLTurnUsesStraightInteriorChord)
{
  // Reproduces Leg 2 / Leg 7 90-deg L-turn approach into Outpost ramp tunnel:
  // Path travels East along y=5.95, curves 90-deg right right at the tunnel mouth (x=4.67, y=5.80),
  // then runs dead straight South (-90 deg) through the tunnel mask y in [4.20, 5.85].
  std::vector<Point2D> path;
  // East approach: x in [2.5, 4.1], y = 5.95
  for (int i = 0; i <= 16; ++i) {
    path.push_back({2.5 + 0.1 * i, 5.95});
  }
  // 90-deg circular arc fillet of radius 0.57 m centered at (4.10, 5.38), angle +90 deg -> 0 deg
  for (int i = 1; i <= 12; ++i) {
    const double ang = (0.5 * kPi) * (1.0 - static_cast<double>(i) / 12.0);
    path.push_back({4.10 + 0.57 * std::cos(ang), 5.38 + 0.57 * std::sin(ang)});
  }
  // Straight South tunnel interior + exit: x = 4.67, y from 5.30 down to 3.20
  for (int i = 1; i <= 21; ++i) {
    path.push_back({4.67, 5.38 - 0.1 * i});
  }

  auto mask = [](const Point2D & p) {
    return (p.x >= 4.25 && p.x <= 5.10 && p.y >= 4.20 && p.y <= 5.85);
  };
  TunnelEstimatorParams est_p;
  PathTriggerParams trig_p;
  trig_p.trigger_by_narrow_walls = false;
  trig_p.max_lookahead_m = 2.50;
  trig_p.min_low_clearance_hits = 2;

  const Point2D robot{3.20, 5.95};
  const PathTunnelTrigger trig = detectTunnelAlongPath(path, robot, {}, est_p, trig_p, mask);
  ASSERT_TRUE(trig.triggered);
  ASSERT_TRUE(trig.by_low_clearance);
  // Must align with the straight -90 deg tunnel interior, NOT the ~-50 deg mouth corner curve!
  const double err_deg = std::abs(normalizeAngleRad(trig.tunnel_heading_rad - (-0.5 * kPi))) * 180.0 / kPi;
  EXPECT_LT(err_deg, 5.0) << "Got crooked heading " << (trig.tunnel_heading_rad * 180.0 / kPi) << " deg";
}

TEST(TunnelGeometryTest, UnstickBottomToMiddleAllowsMediumRampCrestAtLowTilt)
{
  // Reproduces Leg 7 Outpost ramp crest belly hang: seesawed at 1.5 deg tilt under confirmed
  // 0.40 m MEDIUM-only roof (roof_ultra=0, ahead_ultra=0, roof_med=10, ahead_med=14).
  UnstickMiddleInputs crest;
  crest.has_lidar_odom = true;
  crest.has_live_lc = true;
  crest.robot_tilt_rad = 1.5 * kPi / 180.0;
  crest.roof_ultra = 0;
  crest.ahead_ultra = 0;
  crest.roof_med = 10;
  crest.ahead_med = 14;
  EXPECT_TRUE(shouldUnstickLiftBottomToMiddle(crest));

  // If ANY ultra-low cell is ahead at low tilt, must still stay BOTTOM!
  UnstickMiddleInputs crest_with_ultra = crest;
  crest_with_ultra.ahead_ultra = 1;
  EXPECT_FALSE(shouldUnstickLiftBottomToMiddle(crest_with_ultra));

  // Dead-flat ground (0.2 deg) still stays BOTTOM even with medium roof.
  UnstickMiddleInputs flat_med = crest;
  flat_med.robot_tilt_rad = 0.2 * kPi / 180.0;
  EXPECT_FALSE(shouldUnstickLiftBottomToMiddle(flat_med));

  // Ramp-foot threshold snag (0.7 deg tilt, roof_med=5, ahead_med=6, zero ultra-low) lifts to MIDDLE.
  UnstickMiddleInputs ramp_foot = crest;
  ramp_foot.robot_tilt_rad = 0.7 * kPi / 180.0;
  ramp_foot.roof_med = 5;
  ramp_foot.ahead_med = 6;
  EXPECT_TRUE(shouldUnstickLiftBottomToMiddle(ramp_foot));
}

TEST(TunnelGeometryTest, HasClearSegmentDetectsMidSegmentObstacleAndIgnoresSelfZone)
{
  const Point2D a{0.0, 0.0};
  const Point2D b{1.5, 0.0};
  // Points within 0.35 m of robot or > 0.18 m laterally must not block
  std::vector<Point2D> clear_pts = {
    {0.20, 0.0}, {0.25, 0.05}, {0.30, -0.05},
    {0.80, 0.35}, {0.90, -0.35}, {1.00, 0.25}
  };
  EXPECT_TRUE(hasClearSegmentOdom(a, b, clear_pts));

  // 3+ points right in the middle of the segment block LOS
  std::vector<Point2D> blocked_pts = clear_pts;
  blocked_pts.push_back({0.75, 0.05});
  blocked_pts.push_back({0.80, 0.00});
  blocked_pts.push_back({0.85, -0.04});
  EXPECT_FALSE(hasClearSegmentOdom(a, b, blocked_pts));
}

TEST(TunnelGeometryTest, RefineDoorwayMaskPcaSnaps38DegCrookedSeedAndBoundsJambNudge)
{
  // Elongated north-south mask strip centered at x=4.67, width ~0.75 m, length 1.60 m
  std::vector<Point2D> mask_pts;
  for (double y = 4.20; y <= 5.80; y += 0.05) {
    for (double x = 4.32; x <= 5.02; x += 0.05) {
      mask_pts.push_back({x, y});
    }
  }
  DoorwayEstimate dw;
  dw.valid = true;
  dw.center_odom = {4.82, 5.00};  // 15 cm off-center
  dw.axis_heading_rad = (-90.0 + 38.0) * kPi / 180.0;  // 38 deg crooked seed
  dw.opening_width_m = 0.90;

  // Oblique wall jambs slightly shifted left
  std::vector<Point2D> walls;
  for (double u = -0.20; u <= 0.50; u += 0.10) {
    walls.push_back({4.67 - 0.35, 5.00 + u});
    walls.push_back({4.67 + 0.48, 5.00 + u});
  }

  const bool centered = refineDoorwayWithMaskPointsAndJambs(dw, mask_pts, 0.05, walls, 42.0);
  EXPECT_TRUE(centered);
  // Axis snapped to exact -90 deg
  const double err_deg = std::abs(normalizeAngleRad(dw.axis_heading_rad - (-0.5 * kPi))) * 180.0 / kPi;
  EXPECT_LT(err_deg, 1.0);
  // Center pulled to ~4.67 with jamb nudge clamped within +-0.04 m
  EXPECT_NEAR(dw.center_odom.x, 4.67, 0.05);
}

TEST(TunnelGeometryTest, ComputeUphillFeedforwardBoostsSteepSlopeAndIgnoresFlat)
{
  EXPECT_DOUBLE_EQ(computeUphillFeedforwardSpeed(1.25, 0.01), 1.25);
  EXPECT_DOUBLE_EQ(computeUphillFeedforwardSpeed(1.25, -0.25), 1.25);
  // 18.4 deg uphill -> sin ~= 0.3156 -> 1.25 + 4.8 * 0.3156 = 2.76 -> clamped to 2.30
  EXPECT_NEAR(computeUphillFeedforwardSpeed(1.25, 0.3156, 2.30, 4.8, 0.04), 2.30, 1e-6);
  // 6 deg uphill -> sin ~= 0.1045 -> 1.25 + 4.8 * 0.1045 ~= 1.7516
  EXPECT_NEAR(computeUphillFeedforwardSpeed(1.25, 0.1045, 2.30, 4.8, 0.04), 1.7516, 1e-3);
}

TEST(TunnelGeometryTest, EvaluatePlanReversalDebouncesFlickerAndReactsImmediatelyToNewGoal)
{
  const Point2D robot{1.0, 0.0};
  const double locked_axis = 0.0;  // +X
  const Point2D old_goal{5.0, 0.0};

  // Forward path -> never reversed
  std::vector<Point2D> fwd_path = {{1.0, 0.0}, {2.0, 0.0}, {5.0, 0.0}};
  auto r0 = evaluatePlanReversal(fwd_path, robot, locked_axis, old_goal, true, 0, 4);
  EXPECT_FALSE(r0.reversed);
  EXPECT_EQ(r0.reversal_ticks, 0);

  // Same goal, transient 1-tick backward detour -> debounced (needs 4 ticks)
  std::vector<Point2D> rev_same_goal = {{1.0, 0.0}, {0.2, 0.0}, {-0.5, 0.0}, {5.0, 0.0}};
  auto r1 = evaluatePlanReversal(rev_same_goal, robot, locked_axis, old_goal, true, 0, 4);
  EXPECT_FALSE(r1.reversed);
  EXPECT_EQ(r1.reversal_ticks, 1);
  auto r3 = evaluatePlanReversal(rev_same_goal, robot, locked_axis, old_goal, true, 2, 4);
  EXPECT_FALSE(r3.reversed);
  EXPECT_EQ(r3.reversal_ticks, 3);
  auto r4 = evaluatePlanReversal(rev_same_goal, robot, locked_axis, old_goal, true, 3, 4);
  EXPECT_TRUE(r4.reversed);
  EXPECT_EQ(r4.reversal_ticks, 4);

  // Brand-new goal behind the robot -> reacts IMMEDIATELY on tick 1!
  std::vector<Point2D> rev_new_goal = {{1.0, 0.0}, {0.2, 0.0}, {-3.0, 0.0}};
  auto r_new = evaluatePlanReversal(rev_new_goal, robot, locked_axis, old_goal, true, 0, 4);
  EXPECT_TRUE(r_new.goal_changed);
  EXPECT_TRUE(r_new.reversed);
}

TEST(TunnelGeometryTest, RefineDoorwayWideShortPaintedMaskSnapsToPhysicalWallAxisAndCenter)
{
  // Short, over-painted 0.94 m x 0.53 m mask tilted +6 deg from true -90 deg and shifted +8 cm
  const double cx = 0.08;
  const double tilt = deg2rad(6.0);
  const double ct = std::cos(tilt);
  const double st = std::sin(tilt);
  std::vector<Point2D> mask_pts;
  for (double um = -0.45; um <= 0.45 + 1e-6; um += 0.05) {
    for (double vm = -0.24; vm <= 0.24 + 1e-6; vm += 0.04) {
      mask_pts.push_back({cx + um * ct - vm * st, um * st + vm * ct});
    }
  }

  DoorwayEstimate dw;
  dw.valid = true;
  dw.center_odom = {cx, 0.0};
  dw.axis_heading_rad = deg2rad(-90.0 + 6.0);
  dw.opening_width_m = 1.00;

  // Physical parallel 0.80 m-wide doorway walls centered at x=0.00 along -Y
  std::vector<Point2D> walls;
  for (double y = -0.28; y <= 0.28 + 1e-6; y += 0.04) {
    walls.push_back({-0.40, y});
    walls.push_back({0.40, y});
  }

  const bool centered = refineDoorwayWithMaskPointsAndJambs(dw, mask_pts, 0.05, walls, 42.0);
  EXPECT_TRUE(centered);
  const double err_deg = std::abs(rad2deg(normalizeAngleRad(dw.axis_heading_rad - deg2rad(-90.0))));
  EXPECT_LT(err_deg, 1.0);
  EXPECT_NEAR(dw.center_odom.x, 0.0, 0.02);
}

}  // namespace tunnel_align
