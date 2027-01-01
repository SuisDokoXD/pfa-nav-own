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

#include "pb_omni_pid_pursuit_controller/pursuit_geometry.hpp"

using namespace pb_omni_pid_pursuit_controller;  // NOLINT

namespace
{

std::vector<Point2D> makeStraightPath(
  double x0, double y0, double x1, double y1, double step = 0.05)
{
  std::vector<Point2D> pts;
  const double len = std::hypot(x1 - x0, y1 - y0);
  const int n = std::max(1, static_cast<int>(std::round(len / step)));
  for (int i = 0; i <= n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    pts.push_back({x0 + t * (x1 - x0), y0 + t * (y1 - y0)});
  }
  return pts;
}

std::vector<Point2D> makeRightAnglePath(double leg1_len, double leg2_len, double step = 0.05)
{
  auto pts = makeStraightPath(0.0, 0.0, leg1_len, 0.0, step);
  auto leg2 = makeStraightPath(leg1_len, 0.0, leg1_len, leg2_len, step);
  pts.insert(pts.end(), leg2.begin() + 1, leg2.end());
  return pts;
}

}  // namespace

TEST(PursuitGeometryTest, StraightPathKeepsFullLookahead)
{
  const auto path = makeStraightPath(0.0, 0.0, 2.0, 0.0, 0.05);
  LookaheadParams params;
  params.lookahead_dist = 0.8;
  params.max_chord_deviation = 0.06;
  params.use_interpolation = true;

  const auto res = selectClampedLookaheadPoint(path, params);
  EXPECT_NEAR(res.point.x, 0.8, 1e-3);
  EXPECT_NEAR(res.point.y, 0.0, 1e-3);
  EXPECT_NEAR(res.arc_length, 0.8, 1e-3);
  EXPECT_FALSE(res.clamped_by_chord);
  EXPECT_FALSE(res.clamped_by_los);
}

TEST(PursuitGeometryTest, StraightPathWithLateralOffsetDoesNotCollapse)
{
  // Robot is at (0,0), straight path runs parallel at y = +0.15 m.
  const auto path = makeStraightPath(0.0, 0.15, 2.0, 0.15, 0.05);
  LookaheadParams params;
  params.lookahead_dist = 0.8;
  params.max_chord_deviation = 0.06;
  params.use_interpolation = true;

  const auto res = selectClampedLookaheadPoint(path, params);
  EXPECT_GT(res.point.x, 0.75);
  EXPECT_NEAR(res.point.y, 0.15, 1e-3);
  EXPECT_FALSE(res.clamped_by_chord);
}

TEST(PursuitGeometryTest, RightAngleCornerClampsChordDeviationInterpolated)
{
  // 90-degree corner at (0.4, 0.0), lookahead = 1.0 m would badly cut the corner without clamping.
  const auto path = makeRightAnglePath(0.4, 1.2, 0.05);
  LookaheadParams params;
  params.lookahead_dist = 1.0;
  params.max_chord_deviation = 0.06;
  params.use_interpolation = true;

  const auto res = selectClampedLookaheadPoint(path, params);
  EXPECT_TRUE(res.clamped_by_chord);
  EXPECT_LE(res.max_chord_deviation, params.max_chord_deviation + 1e-3);
  EXPECT_NEAR(res.point.x, 0.4, 1e-3);
  // Corner apex is at (0.4, 0), chord from (0,0) to (0.4, y) has apex deviation <= 0.06 -> y <= ~0.061.
  EXPECT_LT(res.point.y, 0.07);
}

TEST(PursuitGeometryTest, RightAngleCornerClampsChordDeviationDiscreteMode)
{
  // Matches nav2_params.yaml where use_interpolation is false.
  const auto path = makeRightAnglePath(0.4, 1.2, 0.05);
  LookaheadParams params;
  params.lookahead_dist = 1.0;
  params.max_chord_deviation = 0.06;
  params.use_interpolation = false;

  const auto res = selectClampedLookaheadPoint(path, params);
  EXPECT_TRUE(res.clamped_by_chord);
  EXPECT_LE(res.max_chord_deviation, params.max_chord_deviation + 1e-6);
  EXPECT_NEAR(res.point.x, 0.4, 1e-6);
  EXPECT_LE(res.point.y, 0.06);
}

TEST(PursuitGeometryTest, CornerReleasesLookaheadOnceRobotReachesApex)
{
  // Robot is 0.04 m from the 90-degree apex: corner deviation <= 0.04 < 0.06, so carrot advances down leg 2.
  const auto path = makeRightAnglePath(0.04, 1.2, 0.05);
  LookaheadParams params;
  params.lookahead_dist = 0.8;
  params.max_chord_deviation = 0.06;
  params.use_interpolation = true;

  const auto res = selectClampedLookaheadPoint(path, params);
  EXPECT_FALSE(res.clamped_by_chord);
  EXPECT_NEAR(res.point.x, 0.04, 1e-3);
  EXPECT_GT(res.point.y, 0.75);
}

TEST(PursuitGeometryTest, CostmapLosClampsCarrotBeforeInnerCornerWall)
{
  // Gentle bend with a sharp inner-corner obstacle box at x in [0.25, 0.55], y in [0.05, 0.50].
  const auto path = makeRightAnglePath(0.6, 1.0, 0.05);
  auto cost_query = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 0.25 && p.x <= 0.55 && p.y >= 0.05 && p.y <= 0.50) {
      return uint8_t{253};
    }
    return uint8_t{0};
  };

  LookaheadParams params;
  params.lookahead_dist = 1.0;
  params.max_chord_deviation = 0.0;  // Disable geometric clamp to isolate LOS clamping.
  params.use_interpolation = true;
  params.use_costmap_los_clamp = true;
  params.los_cost_threshold = 180;
  params.inscribed_cost = 253;
  params.los_step_size = 0.02;

  const auto res = selectClampedLookaheadPoint(path, params, cost_query);
  EXPECT_TRUE(res.clamped_by_los);
  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, res.point, cost_query, 253, 0.02, true));
}

TEST(PursuitGeometryTest, NarrowPassableCorridorWithHighInflationCostIsNotBlocked)
{
  // Robot in open space (cost=20) entering a narrow navigable passage whose centerline has cost=210 (< 253).
  const auto path = makeStraightPath(0.0, 0.0, 1.5, 0.0, 0.05);
  auto cost_query = [](const Point2D & p) -> std::optional<uint8_t> {
    return (p.x >= 0.30) ? uint8_t{210} : uint8_t{20};
  };

  LookaheadParams params;  // Uses default los_cost_threshold = 253
  params.lookahead_dist = 0.8;
  params.use_interpolation = true;
  params.use_costmap_los_clamp = true;

  const auto res = selectClampedLookaheadPoint(path, params, cost_query);
  EXPECT_FALSE(res.clamped_by_los);
  EXPECT_NEAR(res.point.x, 0.8, 1e-3);
}

TEST(PursuitGeometryTest, ActualMotionSegmentDetectsInscribedObstacle253)
{
  auto cost_query = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 0.15 && p.x <= 0.30 && p.y >= 0.15 && p.y <= 0.30) {
      return uint8_t{253};  // INSCRIBED_INFLATED_OBSTACLE (< LETHAL 254)
    }
    return uint8_t{0};
  };

  // Diagonal shortcut from (0,0) to (0.4, 0.4) passes directly through the 253 inner corner.
  EXPECT_TRUE(isSegmentInCollision({0.0, 0.0}, {0.4, 0.4}, cost_query, 253, 0.02, true));
  // Staying along x-axis (0,0) -> (0.4, 0.0) is clear.
  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, {0.4, 0.0}, cost_query, 253, 0.02, true));
}

TEST(PursuitGeometryTest, RobotOn253BorderCanEscapeTowardLowerCost)
{
  auto cost_query = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x < 0.02) {
      return uint8_t{253};
    }
    return uint8_t{50};
  };
  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, {0.3, 0.0}, cost_query, 253, 0.05, true));
}

TEST(PursuitGeometryTest, UnknownCost255IsNotTreatedAsCollisionOrLosBlock)
{
  auto unknown_strip = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 0.20 && p.x <= 0.50) {
      return uint8_t{255};
    }
    return uint8_t{0};
  };
  auto all_unknown = [](const Point2D &) -> std::optional<uint8_t> { return uint8_t{255}; };
  auto inscribed_hit = [](const Point2D & p) -> std::optional<uint8_t> {
    return (p.x >= 0.30) ? uint8_t{253} : uint8_t{255};
  };
  auto lethal_hit = [](const Point2D & p) -> std::optional<uint8_t> {
    return (p.x >= 0.30) ? uint8_t{254} : uint8_t{255};
  };

  EXPECT_TRUE(isSegmentSafeForLookahead({0.8, 0.0}, unknown_strip, 253, 253, 0.02));
  EXPECT_TRUE(isSegmentSafeForLookahead({0.8, 0.0}, all_unknown, 253, 253, 0.02));
  EXPECT_FALSE(isSegmentSafeForLookahead({0.8, 0.0}, inscribed_hit, 253, 253, 0.02));
  EXPECT_FALSE(isSegmentSafeForLookahead({0.8, 0.0}, lethal_hit, 253, 253, 0.02));

  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, {0.8, 0.0}, unknown_strip, 253, 0.02, true));
  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, {0.8, 0.0}, all_unknown, 253, 0.02, true));
  EXPECT_FALSE(isSegmentInCollision({0.3, 0.0}, {0.3, 0.0}, all_unknown, 253, 0.02, false));
  EXPECT_TRUE(isSegmentInCollision({0.0, 0.0}, {0.8, 0.0}, inscribed_hit, 253, 0.02, true));
  EXPECT_TRUE(isSegmentInCollision({0.0, 0.0}, {0.8, 0.0}, lethal_hit, 253, 0.02, true));

  const auto path = makeStraightPath(0.0, 0.0, 1.5, 0.0, 0.05);
  LookaheadParams params;
  params.lookahead_dist = 0.8;
  params.use_interpolation = true;
  params.use_costmap_los_clamp = true;
  const auto res = selectClampedLookaheadPoint(path, params, unknown_strip);
  EXPECT_FALSE(res.clamped_by_los);
  EXPECT_NEAR(res.point.x, 0.8, 1e-3);
}

TEST(PursuitGeometryTest, CrossTrackErrorPullsPerpendicularToPath)
{
  // Robot at (0,0), straight path at y = +0.15 m going along +x.
  const auto path = makeStraightPath(-0.2, 0.15, 1.5, 0.15, 0.05);
  const auto cte = computeCrossTrackVector(path, 1.0);
  EXPECT_NEAR(cte.perpendicular_error.x, 0.0, 1e-6);
  EXPECT_NEAR(cte.perpendicular_error.y, 0.15, 1e-6);
  EXPECT_NEAR(cte.distance, 0.15, 1e-6);
}

TEST(PursuitGeometryTest, TrueArcLengthCurvatureDetectsRightAngleApex)
{
  const auto path = makeRightAnglePath(0.6, 1.0, 0.05);
  const auto cumulative = computeCumulativeArcLengths(path);

  // Straight section far from corner -> near-zero curvature.
  const auto straight_curv = computeArcLengthCurvature(path, cumulative, 0.15, 0.15, 0.15);
  EXPECT_LT(straight_curv.curvature, 1e-3);

  // At the corner apex (arc length = 0.6 m) -> high curvature (well above curvature_max = 0.7).
  const auto corner_curv = computeArcLengthCurvature(path, cumulative, 0.60, 0.30, 0.70);
  EXPECT_GT(corner_curv.curvature, 2.0);
}

TEST(PursuitGeometryTest, LookaheadFilterRejectsSingleFrameOdometrySpike)
{
  double prev = 0.5;
  // Single-frame odom finite-difference spike jumps raw lookahead from 0.5 m to 1.0 m.
  const double after_spike = smoothLookaheadDistance(1.0, prev, 0.2, 0.5, 0.05, 0.5, 1.0);
  EXPECT_LE(after_spike - prev, 0.025 + 1e-6);

  // Next frame returns to 0.5 m -> smoothly returns without oscillation.
  const double after_recover = smoothLookaheadDistance(0.5, after_spike, 0.2, 0.5, 0.05, 0.5, 1.0);
  EXPECT_LT(after_recover, after_spike);
  EXPECT_GE(after_recover, 0.5);
}

TEST(PursuitGeometryTest, LookaheadFilterTracksSustainedAcceleration)
{
  double dist = 0.5;
  for (int i = 0; i < 60; ++i) {
    dist = smoothLookaheadDistance(0.9, dist, 0.2, 0.5, 0.05, 0.5, 1.0);
  }
  EXPECT_NEAR(dist, 0.9, 1e-2);
}

TEST(PursuitGeometryTest, ArcLengthCurvatureIsTranslationInvariantAtLargeCoordinates)
{
  // Circular arc of exact radius R = 2.0 m (curvature = 0.5 1/m) shifted far from origin.
  const double R = 2.0;
  const double cx = 50000.0;
  const double cy = -30000.0;
  std::vector<Point2D> arc;
  for (int i = 0; i <= 40; ++i) {
    const double theta = static_cast<double>(i) * 0.025;  // 0.05 m arc step
    arc.push_back({cx + R * std::cos(theta), cy + R * std::sin(theta)});
  }
  const auto cumulative = computeCumulativeArcLengths(arc);
  const auto curv = computeArcLengthCurvature(arc, cumulative, 1.0, 0.3, 0.7);
  EXPECT_NEAR(curv.curvature, 1.0 / R, 1e-3);
}

TEST(PursuitGeometryTest, LookaheadVelocityProfileKeepsFullSpeedOnStraightAndBrakesBeforeTurn)
{
  // Straight path: full max_vel
  std::vector<Point2D> straight;
  for (int i = 0; i <= 30; ++i) {
    straight.push_back({i * 0.1, 0.0});
  }
  const auto s_cum = computeCumulativeArcLengths(straight);
  LookaheadVelocityProfileParams vp;
  vp.max_vel = 1.5;
  vp.min_vel = 0.25;
  vp.max_lat_accel = 1.2;
  vp.max_decel = 1.5;
  vp.horizon_m = 2.5;
  EXPECT_NEAR(computeLookaheadVelocityLimit(straight, s_cum, vp), 1.5, 1e-6);

  // Straight 0.4 m then sharp 90 deg turn: robot at s=0 must already brake below 1.5 m/s
  std::vector<Point2D> corner;
  for (int i = 0; i <= 8; ++i) {
    corner.push_back({i * 0.05, 0.0});
  }
  for (int i = 1; i <= 20; ++i) {
    corner.push_back({0.40, i * 0.05});
  }
  const auto c_cum = computeCumulativeArcLengths(corner);
  const double v_lim = computeLookaheadVelocityLimit(corner, c_cum, vp);
  EXPECT_LT(v_lim, 1.45);
  EXPECT_GE(v_lim, vp.min_vel);
}

TEST(PursuitGeometryTest, SoftCostmapRepulsionZeroInOpenPushesAwayFromWallAndCancelsInCorridor)
{
  SoftRepulsionParams rp;
  rp.sample_radius_m = 0.36;
  rp.cost_threshold = 120;
  rp.inscribed_cost = 253;
  rp.gain = 0.40;
  rp.max_vel = 0.35;

  // Open free space -> exact zero
  auto free_q = [](const Point2D &) -> std::optional<uint8_t> { return uint8_t{0}; };
  const auto r_free = computeSoftCostmapRepulsion(free_q, rp);
  EXPECT_DOUBLE_EQ(r_free.x, 0.0);
  EXPECT_DOUBLE_EQ(r_free.y, 0.0);

  // Wall on left (+Y >= 0.20) -> pushes right (-Y), strictly bounded <= max_vel
  auto left_wall = [](const Point2D & p) -> std::optional<uint8_t> {
    return (p.y > 0.10) ? uint8_t{220} : uint8_t{0};
  };
  const auto r_left = computeSoftCostmapRepulsion(left_wall, rp);
  EXPECT_NEAR(r_left.x, 0.0, 1e-6);
  EXPECT_LT(r_left.y, -0.05);
  EXPECT_LE(std::hypot(r_left.x, r_left.y), rp.max_vel + 1e-9);

  // Symmetric narrow corridor (|Y| > 0.10) -> cancels cleanly to zero
  auto corridor = [](const Point2D & p) -> std::optional<uint8_t> {
    return (std::abs(p.y) > 0.10) ? uint8_t{230} : uint8_t{0};
  };
  const auto r_corr = computeSoftCostmapRepulsion(corridor, rp);
  EXPECT_NEAR(r_corr.x, 0.0, 1e-6);
  EXPECT_NEAR(r_corr.y, 0.0, 1e-6);
}

TEST(PursuitGeometryTest, GoalProximityRepulsionScaleTapersSmoothlyToZeroNearGoal)
{
  EXPECT_DOUBLE_EQ(computeGoalProximityRepulsionScale(1.50, 0.90, 0.25), 1.0);
  EXPECT_DOUBLE_EQ(computeGoalProximityRepulsionScale(0.90, 0.90, 0.25), 1.0);
  EXPECT_NEAR(computeGoalProximityRepulsionScale(0.575, 0.90, 0.25), 0.5, 1e-9);
  EXPECT_DOUBLE_EQ(computeGoalProximityRepulsionScale(0.25, 0.90, 0.25), 0.0);
  EXPECT_DOUBLE_EQ(computeGoalProximityRepulsionScale(0.05, 0.90, 0.25), 0.0);
}

TEST(PursuitGeometryTest, OpenFieldDetourSidestepsFrontalObstacleCleanly)
{
  OpenFieldDetourParams dp;
  // Block straight ahead (+X in [0.15, 1.0], |Y| <= 0.25) with open left/right lanes
  auto frontal_block = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 0.15 && p.x <= 1.0 && std::abs(p.y) <= 0.25) {
      return uint8_t{254};
    }
    return uint8_t{0};
  };
  const auto res = selectOpenFieldDetourVelocity(0.0, 1.2, 0, frontal_block, dp);
  ASSERT_TRUE(res.found);
  EXPECT_FALSE(res.evasive_retreat);
  EXPECT_GT(res.vel.x, 0.0);
  EXPECT_GT(std::abs(res.vel.y), 0.25);
  EXPECT_LE(std::hypot(res.vel.x, res.vel.y), dp.max_detour_speed + 1e-9);
}

TEST(PursuitGeometryTest, OpenFieldDetourRespectsSideHysteresis)
{
  OpenFieldDetourParams dp;
  auto sym_block = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 0.15 && p.x <= 1.0 && std::abs(p.y) <= 0.22) {
      return uint8_t{254};
    }
    return uint8_t{0};
  };
  const auto left = selectOpenFieldDetourVelocity(0.0, 1.0, 1, sym_block, dp);
  const auto right = selectOpenFieldDetourVelocity(0.0, 1.0, -1, sym_block, dp);
  ASSERT_TRUE(left.found);
  ASSERT_TRUE(right.found);
  EXPECT_EQ(left.side_sign, 1);
  EXPECT_GT(left.vel.y, 0.0);
  EXPECT_EQ(right.side_sign, -1);
  EXPECT_LT(right.vel.y, 0.0);
}

TEST(PursuitGeometryTest, OpenFieldDetourRetreatsSafelyWhenFrontAndFlanksBlocked)
{
  OpenFieldDetourParams dp;
  // Block entire forward half-space + lateral flanks -> must choose rear retreat (> 115 deg)
  auto front_wall = [](const Point2D & p) -> std::optional<uint8_t> {
    return (p.x >= 0.04 || (p.x >= -0.20 && std::abs(p.y) >= 0.25)) ? uint8_t{254} : uint8_t{0};
  };
  const auto res = selectOpenFieldDetourVelocity(0.0, 1.2, 0, front_wall, dp);
  ASSERT_TRUE(res.found);
  EXPECT_TRUE(res.evasive_retreat);
  EXPECT_LT(res.vel.x, 0.0);
  EXPECT_LE(std::hypot(res.vel.x, res.vel.y), dp.max_evade_speed + 1e-9);
}

TEST(PursuitGeometryTest, OpenFieldDetourReturnsFalseWhenBoxedIn)
{
  OpenFieldDetourParams dp;
  auto all_lethal = [](const Point2D &) -> std::optional<uint8_t> { return uint8_t{254}; };
  const auto res = selectOpenFieldDetourVelocity(0.0, 1.0, 0, all_lethal, dp);
  EXPECT_FALSE(res.found);
}

TEST(PursuitGeometryTest, RobotTwoCellsInside253BorderCanEscapeToFreeButCannotMoveDeeper)
{
  auto border_q = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x < 0.0) {
      return uint8_t{254};
    }
    if (p.x < 0.08) {
      return uint8_t{253};
    }
    return uint8_t{0};
  };

  // Escaping out of a 2-cell (0.08 m <= 3 * 0.05 m) 253 plateau into free space is allowed.
  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, {0.30, 0.0}, border_q, 253, 0.05, true));
  EXPECT_TRUE(isSegmentSafeForLookahead({0.30, 0.0}, border_q, 253, 253, 0.05));

  // Moving deeper into lethal (254) is rejected.
  EXPECT_TRUE(isSegmentInCollision({0.0, 0.0}, {-0.10, 0.0}, border_q, 253, 0.05, true));
  EXPECT_FALSE(isSegmentSafeForLookahead({-0.10, 0.0}, border_q, 253, 253, 0.05));

  // Sliding along 253 without ever exiting to <253 is rejected.
  EXPECT_TRUE(isSegmentInCollision({0.0, 0.0}, {0.0, 0.20}, border_q, 253, 0.05, true));
  EXPECT_FALSE(isSegmentSafeForLookahead({0.0, 0.20}, border_q, 253, 253, 0.05));

  // Leaving 253 and then re-entering 253 is rejected.
  auto reentry_q = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x < 0.08 || p.x >= 0.22) {
      return uint8_t{253};
    }
    return uint8_t{0};
  };
  EXPECT_TRUE(isSegmentInCollision({0.0, 0.0}, {0.30, 0.0}, reentry_q, 253, 0.05, true));
}

TEST(PursuitGeometryTest, OpenFieldDetourFindsNarrowCorridorShortProbeEscape)
{
  OpenFieldDetourParams dp;
  // Block forward +X >= 0.12 and outer walls at |Y| >= 0.26 (0.52 m gap):
  // 0.60 m and 0.35 m lateral probes hit 254, while the 0.22 m micro probe is clear.
  auto tight_corridor = [](const Point2D & p) -> std::optional<uint8_t> {
    if (p.x >= 0.12 || std::abs(p.y) >= 0.26) {
      return uint8_t{254};
    }
    return uint8_t{0};
  };
  const auto res = selectOpenFieldDetourVelocity(0.0, 1.0, 0, tight_corridor, dp);
  ASSERT_TRUE(res.found);
  EXPECT_FALSE(isSegmentInCollision({0.0, 0.0}, {0.20 * res.vel.x / std::hypot(res.vel.x, res.vel.y), 0.20 * res.vel.y / std::hypot(res.vel.x, res.vel.y)}, tight_corridor, 253, 0.05, true));
}

TEST(PursuitGeometryTest, LookaheadVelocityProfileBrakesEarlierWithLeadTimeWithoutCuttingStraightTopSpeed)
{
  // Straightaway far from any turn keeps full 6.0 m/s even with brake_lead_time_sec active.
  const auto straight = makeStraightPath(0.0, 0.0, 8.0, 0.0, 0.1);
  const auto s_cum = computeCumulativeArcLengths(straight);
  LookaheadVelocityProfileParams vp;
  vp.max_vel = 6.0;
  vp.min_vel = 1.1;
  vp.curvature_min = 0.50;
  vp.max_lat_accel = 3.15;
  vp.max_decel = 2.75;
  vp.horizon_m = 5.6;
  vp.brake_lead_dist_m = 0.20;
  vp.brake_lead_time_sec = 0.30;
  vp.current_speed = 4.0;
  EXPECT_NEAR(computeLookaheadVelocityLimit(straight, s_cum, vp), 6.0, 1e-6);

  // Approaching a 90-deg turn 2.5 m ahead: lead time yields strictly lower cap than lead=0.
  const auto corner = makeRightAnglePath(2.5, 2.5, 0.05);
  const auto c_cum = computeCumulativeArcLengths(corner);
  LookaheadVelocityProfileParams vp_no_lead = vp;
  vp_no_lead.brake_lead_dist_m = 0.0;
  vp_no_lead.brake_lead_time_sec = 0.0;
  const double v_no_lead = computeLookaheadVelocityLimit(corner, c_cum, vp_no_lead);
  const double v_with_lead = computeLookaheadVelocityLimit(corner, c_cum, vp);
  EXPECT_LT(v_with_lead, v_no_lead - 0.15);
  EXPECT_GE(v_with_lead, vp.min_vel);
}

TEST(PursuitGeometryTest, LookaheadVelocityProfileGoalStopEnforcesSmoothBrakingToEndVel)
{
  LookaheadVelocityProfileParams vp;
  vp.max_vel = 6.0;
  vp.min_vel = 1.1;
  vp.max_lat_accel = 3.15;
  vp.max_decel = 2.75;
  vp.horizon_m = 5.6;
  vp.enforce_end_stop = true;
  vp.goal_max_decel = 1.90;
  vp.end_vel = 0.35;
  vp.goal_stop_margin_m = 0.35;

  double prev_cap = 1e9;
  for (double len : {5.0, 3.0, 1.5, 0.6, 0.3}) {
    const auto path = makeStraightPath(0.0, 0.0, len, 0.0, 0.05);
    const auto cum = computeCumulativeArcLengths(path);
    const double cap = computeLookaheadVelocityLimit(path, cum, vp);
    EXPECT_LE(cap, prev_cap + 1e-6);
    prev_cap = cap;
  }
  EXPECT_NEAR(prev_cap, 0.35, 1e-6);

  // Even a 2-point final straight segment brakes cleanly to end_vel.
  const std::vector<Point2D> short_seg{{0.0, 0.0}, {0.20, 0.0}};
  const auto short_cum = computeCumulativeArcLengths(short_seg);
  EXPECT_NEAR(computeLookaheadVelocityLimit(short_seg, short_cum, vp), 0.35, 1e-6);
}

TEST(PursuitGeometryTest, ActiveReverseBrakingFiresOppositeMotionOnOverspeedAndIsSilentDuringAccelOrStop)
{
  ActiveReverseBrakeParams bp;
  bp.enabled = true;
  bp.kp = 3.0;
  bp.overspeed_deadband = 0.18;
  bp.min_meas_speed = 0.25;
  bp.max_reverse_vel = 4.5;
  bp.max_total_vel = 6.0;

  // (a) Forward acceleration: unchanged
  const auto accel = applyActiveReverseBraking({6.0, 0.0}, {2.0, 0.0}, bp);
  EXPECT_NEAR(accel.x, 6.0, 1e-6);
  EXPECT_NEAR(accel.y, 0.0, 1e-6);

  // (b) Finish / ramp overspeed: commands strong negative braking clamped at -max_reverse_vel
  const auto stop_brake = applyActiveReverseBraking({0.4, 0.0}, {4.0, 0.0}, bp);
  EXPECT_NEAR(stop_brake.x, -4.5, 1e-6);
  EXPECT_NEAR(stop_brake.y, 0.0, 1e-6);

  // (c) Hot 90-deg turn entry: preserves lateral velocity while reversing longitudinal overspeed
  const auto turn_brake = applyActiveReverseBraking({0.0, 1.2}, {3.0, 0.0}, bp);
  EXPECT_LT(turn_brake.x, -3.0);
  EXPECT_NEAR(turn_brake.y, 1.2, 1e-6);

  // (d) Near-stop: silent, never pushes backward from rest
  const auto near_stop = applyActiveReverseBraking({0.35, 0.0}, {0.15, 0.0}, bp);
  EXPECT_NEAR(near_stop.x, 0.35, 1e-6);
  EXPECT_NEAR(near_stop.y, 0.0, 1e-6);
}

TEST(PursuitGeometryTest, ShiftAndPrunePathForPoseLeadAdvancesStraightPathAndRespectsClampAndHairpinBound)
{
  // Straight path: 0.50 m forward lead shifts origin to x=0.50 -> remaining length ~4.50 m
  const auto straight = makeStraightPath(0.0, 0.0, 5.0, 0.0, 0.05);
  const auto shifted = shiftAndPrunePathForPoseLead(straight, {0.50, 0.0}, 0.70);
  ASSERT_GE(shifted.size(), 2u);
  EXPECT_NEAR(shifted.front().x, 0.0, 0.03);
  EXPECT_NEAR(shifted.front().y, 0.0, 1e-6);
  EXPECT_NEAR(computeCumulativeArcLengths(shifted).back(), 4.50, 0.05);

  // Huge lead offset clamps cleanly to max_lead_dist_m=0.70 -> remaining length ~4.30 m
  const auto clamped = shiftAndPrunePathForPoseLead(straight, {5.0, 0.0}, 0.70);
  ASSERT_GE(clamped.size(), 2u);
  EXPECT_NEAR(clamped.front().x, 0.0, 0.03);
  EXPECT_NEAR(computeCumulativeArcLengths(clamped).back(), 4.30, 0.05);

  // Tight U-turn hairpin (lane 1 at y=0, parallel return lane at y=0.30): bounded search never skips lane 1
  auto hairpin = makeStraightPath(0.0, 0.0, 1.5, 0.0, 0.05);
  auto leg_up = makeStraightPath(1.5, 0.0, 1.5, 0.30, 0.05);
  auto leg_back = makeStraightPath(1.5, 0.30, 0.0, 0.30, 0.05);
  hairpin.insert(hairpin.end(), leg_up.begin() + 1, leg_up.end());
  hairpin.insert(hairpin.end(), leg_back.begin() + 1, leg_back.end());
  const auto hp_shifted = shiftAndPrunePathForPoseLead(hairpin, {0.40, 0.0}, 0.70);
  ASSERT_GE(hp_shifted.size(), 2u);
  EXPECT_NEAR(hp_shifted.front().x, 0.0, 0.03);
  EXPECT_NEAR(hp_shifted.front().y, 0.0, 1e-6);
}
