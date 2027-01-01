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

#include "voxel_clearance/clearance_grid.hpp"

using namespace voxel_clearance;  // NOLINT

namespace
{

constexpr double kPi = 3.14159265358979323846;

void appendFlatSurface(
  std::vector<Point3D> & pts, double x0, double x1, double y0, double y1, double z,
  double step = 0.04)
{
  for (double x = x0; x <= x1 + 1e-6; x += step) {
    for (double y = y0; y <= y1 + 1e-6; y += step) {
      pts.push_back({x, y, z});
    }
  }
}

void appendRampX(
  std::vector<Point3D> & pts, double x0, double x1, double y0, double y1, double z0,
  double angle_deg, double step = 0.04)
{
  const double slope = std::tan(angle_deg * kPi / 180.0);
  for (double x = x0; x <= x1 + 1e-6; x += step) {
    const double z = z0 + (x - x0) * slope;
    for (double y = y0; y <= y1 + 1e-6; y += step) {
      pts.push_back({x, y, z});
    }
  }
}

void appendVerticalWallY(
  std::vector<Point3D> & pts, double x_wall, double y0, double y1, double z0, double z1,
  double step_y = 0.04, double step_z = 0.04)
{
  for (double y = y0; y <= y1 + 1e-6; y += step_y) {
    for (double z = z0; z <= z1 + 1e-6; z += step_z) {
      pts.push_back({x_wall, y, z});
    }
  }
}

}  // namespace

TEST(ClearanceGridTest, FlatGroundVerticalWallAndHighCeiling)
{
  ClearanceParams params;
  params.robot_height_high = 0.55;
  params.robot_height_low = 0.55;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.5, 3.0, -1.0, 1.0, 0.0);
  // High ceiling at z = 1.8 m (well above robot_height_high)
  appendFlatSurface(pts, 0.8, 2.0, -0.8, 0.8, 1.8);
  // Vertical wall at x = 2.55 m
  appendVerticalWallY(pts, 2.55, -0.8, 0.8, 0.0, 1.2);

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(2.55, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, Ramp14And23DegOccludedCrestProducesZeroFalseObstacles)
{
  // Reproduces the exact failure observed at the top crest of the 14 deg ramp (and steeper 23 deg):
  // LiDAR sees the ramp up to the crest at x = 3.5 m, while the flat platform beyond x > 3.5 m
  // is occluded by grazing angle (no points beyond x = 3.5 m).
  for (double angle_deg : {14.0, 23.0}) {
    ClearanceParams params;
    params.max_traversable_slope_deg = 28.0;
    params.max_step_height = 0.10;
    ClearanceGrid grid(params);
    grid.updateRobotPose(0.0, 0.0, 0.0);

    std::vector<Point3D> pts;
    appendFlatSurface(pts, 0.4, 1.0, -0.8, 0.8, 0.0);
    appendRampX(pts, 1.0, 3.5, -0.8, 0.8, 0.0, angle_deg);
    // Only the very crest lip (5 cm strip) of the upper flat platform is visible
    const double z_top = 2.5 * std::tan(angle_deg * kPi / 180.0);
    appendFlatSurface(pts, 3.5, 3.55, -0.8, 0.8, z_top);

    grid.insertPoints(pts, 1.0);
    grid.classify(1.0);

    for (double x = 0.65; x <= 3.45; x += 0.10) {
      EXPECT_EQ(grid.queryCell(x, 0.05), CellClass::FREE)
        << "False obstacle at x=" << x << " on " << angle_deg << " deg ramp/crest";
    }
  }
}

TEST(ClearanceGridTest, VerticalCurbAndSteep35DegSlopeAreHardObstacles)
{
  ClearanceParams params;
  params.max_traversable_slope_deg = 28.0;
  params.max_step_height = 0.10;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  // 15 cm vertical curb starting at x = 1.5 m (no vertical face points, only horizontal top!)
  appendFlatSurface(pts, 0.5, 1.48, -0.6, 0.6, 0.0);
  appendFlatSurface(pts, 1.52, 2.2, -0.6, 0.6, 0.15);

  // Separate 35 deg unclimbable slope on the negative x side
  appendRampX(pts, -3.0, -1.0, -0.6, 0.6, 0.0, 35.0);

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  // Floor right before the curb stays FREE (no inward wall thickening)
  EXPECT_EQ(grid.queryCell(1.35, 0.05), CellClass::FREE);
  // Raised curb edge is HARD_OBSTACLE
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::HARD_OBSTACLE);
  // Sustained 35 deg slope is HARD_OBSTACLE
  EXPECT_EQ(grid.queryCell(-2.05, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, Ramp11DegWithHorizontalOverheadBarAnd10mmMargin)
{
  // 11 deg ramp with a flat horizontal bar (~1/3 robot length = 0.2 m) above x in [2.0, 2.2].
  // Low height = 0.533 m, High height = 0.725 m (delta = 0.19179 m).
  // At 11 deg, required vertical clearance in low state = 0.533 / cos(11 deg) + 0.005 = 0.5480 m.
  ClearanceParams params;
  params.robot_height_high = 0.725;
  params.robot_height_low = 0.533;
  params.clearance_margin_high = 0.05;
  params.clearance_margin_low = 0.005;
  params.low_clearance_latch_time = 5.0;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  const double slope = std::tan(11.0 * kPi / 180.0);
  const double z_ground_upper_edge = (2.2 - 1.0) * slope;
  const double z_bar_passable = z_ground_upper_edge + (0.533 / std::cos(11.0 * kPi / 180.0)) + 0.010;

  std::vector<Point3D> pts;
  appendRampX(pts, 1.0, 3.5, -0.8, 0.8, 0.0, 11.0);
  // Horizontal bar at constant world altitude z_bar_passable
  appendFlatSurface(pts, 2.0, 2.2, -0.6, 0.6, z_bar_passable);

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  // Ramp before and after the bar is FREE
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(2.85, 0.05), CellClass::FREE);
  // Both lower and tightest upper edge under the horizontal bar are LOW_CLEARANCE
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(2.15, 0.05), CellClass::LOW_CLEARANCE);

  // Blind-spot latch: even after points decay (t = 4.0 > decay_time=2.0), LOW_CLEARANCE stays latched (< 1+5=6.0)
  grid.classify(4.0);
  EXPECT_EQ(grid.queryCell(2.15, 0.05), CellClass::LOW_CLEARANCE);

  // Lowering the bar by 20 mm (below low-state tilted height) -> must become HARD_OBSTACLE
  grid.reset();
  grid.updateRobotPose(0.0, 0.0, 0.0);
  std::vector<Point3D> too_low_pts;
  appendRampX(too_low_pts, 1.0, 3.5, -0.8, 0.8, 0.0, 11.0);
  appendFlatSurface(too_low_pts, 2.0, 2.2, -0.6, 0.6, z_bar_passable - 0.020);
  grid.insertPoints(too_low_pts, 10.0);
  grid.classify(10.0);
  EXPECT_EQ(grid.queryCell(2.15, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, HighElevationAndNegativeDownhillWorkWithoutClipping)
{
  ClearanceParams params;
  ClearanceGrid grid(params);

  // Summit at z = 3.20 m (matching switchback_ramps P5)
  grid.updateRobotPose(2.0, 11.0, 3.20);
  std::vector<Point3D> high_pts;
  appendFlatSurface(high_pts, 1.0, 3.5, 10.2, 12.2, 3.20);
  appendVerticalWallY(high_pts, 3.55, 10.4, 12.0, 3.20, 4.40);
  grid.insertPoints(high_pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(2.65, 11.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(3.55, 11.05), CellClass::HARD_OBSTACLE);

  // Negative elevation downhill at z = -1.50 m
  grid.reset();
  grid.updateRobotPose(0.0, 0.0, -1.50);
  std::vector<Point3D> low_pts;
  appendFlatSurface(low_pts, 0.5, 2.5, -0.6, 0.6, -1.50);
  appendVerticalWallY(low_pts, 2.05, -0.6, 0.6, -1.50, -0.30);
  grid.insertPoints(low_pts, 2.0);
  grid.classify(2.0);
  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, FreezePreventsTransientPointsDuringStationaryLift)
{
  ClearanceParams params;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> initial_pts;
  appendFlatSurface(initial_pts, 0.5, 2.0, -0.6, 0.6, 0.0);
  grid.insertPoints(initial_pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::FREE);

  // Freeze during stationary lift and inject smeared bogus wall points -> must be ignored
  grid.setFrozen(true);
  std::vector<Point3D> smeared_pts;
  appendVerticalWallY(smeared_pts, 1.25, -0.5, 0.5, 0.0, 1.0);
  grid.insertPoints(smeared_pts, 2.0);
  grid.classify(2.0);
  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::FREE);
}

TEST(ClearanceGridTest, IsolatedSingleNoiseCellOnRoadIsDespeckled)
{
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.despeckle_isolated_obstacles = true;
  params.min_obstacle_confirm_frames = 1;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.5, 2.5, -0.8, 0.8, 0.0, 0.05);
  // Single isolated stray spike inside one 0.15 m road cell (surrounded by FREE floor)
  pts.push_back({1.55, 0.05, 0.35});
  pts.push_back({1.55, 0.05, 0.45});
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
}

TEST(ClearanceGridTest, TemporalConfirmationSuppressesOneFrameGlitch)
{
  ClearanceParams params;
  params.min_obstacle_confirm_frames = 2;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.5, 3.0, -0.8, 0.8, 0.0);
  appendVerticalWallY(pts, 2.25, -0.6, 0.6, 0.0, 1.0);
  grid.insertPoints(pts, 1.0);

  // Frame 1: not yet confirmed -> suppressed so slam_toolbox ignores 1-frame glitches
  grid.classify(1.0);
  EXPECT_NE(grid.queryCell(2.25, 0.05), CellClass::HARD_OBSTACLE);

  // Frame 2: real persistent wall confirmed -> HARD_OBSTACLE
  grid.classify(1.1);
  EXPECT_EQ(grid.queryCell(2.25, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, NarrowTunnelWallCentroidsPreserveClearWidth)
{
  // 0.533 m clear tunnel (walls at y = ±0.2665 m) on coarse 0.15 m voxels:
  // Cell centers would be at y = ±0.225 m (0.45 m gap, 8.3 cm narrower!).
  // Exact elevated-point centroid export must keep exported wall y near ±0.2665 m!
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.min_obstacle_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.5, 2.5, -0.25, 0.25, 0.0, 0.05);
  for (double x = 0.6; x <= 2.4; x += 0.05) {
    for (double z = 0.0; z <= 0.54; z += 0.04) {
      pts.push_back({x, +0.2665, z});
      pts.push_back({x, -0.2665, z});
    }
  }
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  double min_pos_y = 10.0;
  double max_neg_y = -10.0;
  for (const auto & c : grid.classifiedCells()) {
    if (c.classification == CellClass::HARD_OBSTACLE && c.x >= 0.8 && c.x <= 2.2) {
      if (c.y > 0.0) {
        min_pos_y = std::min(min_pos_y, c.y);
      } else {
        max_neg_y = std::max(max_neg_y, c.y);
      }
    }
  }
  EXPECT_NEAR(min_pos_y, +0.2665, 0.015);
  EXPECT_NEAR(max_neg_y, -0.2665, 0.015);
  EXPECT_GE(min_pos_y - max_neg_y, 0.51);
}

TEST(ClearanceGridTest, SuspendedDoorwayHeaderWithoutFloorPointsIsLowClearanceNotWall)
{
  // Regression for dumbbell_world doorway headers (a_east_header / b_west_header: z in [0.544, 2.50])
  // and tunnel ceiling (c_roof: z = 0.50..0.54) when floor points in that exact 0.15m cell are missing:
  // must classify as LOW_CLEARANCE (empty air underneath!), NEVER HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.robot_height_high = 0.55;
  params.robot_height_low = 0.44;
  params.clearance_margin_high = 0.05;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  // Floor on both sides of doorway x = 1.50 (leave gap at x in [1.43, 1.57] with ZERO floor points!)
  appendFlatSurface(pts, 0.50, 1.40, -0.40, 0.40, 0.0, 0.05);
  appendFlatSurface(pts, 1.60, 2.50, -0.40, 0.40, 0.0, 0.05);
  // 1) Thick vertical doorway header at x = 1.50, y = 0.0, z in [0.50, 2.00] (NO floor points in cell!)
  for (double z = 0.50; z <= 2.00; z += 0.05) {
    pts.push_back({1.50, 0.00, z});
    pts.push_back({1.50, 0.05, z});
  }
  // 2) Thin ceiling slab at x = 1.80, y = 0.0, z = 0.51 (remove floor points at x=1.80 cell -> only ceiling)
  pts.erase(
    std::remove_if(
      pts.begin(), pts.end(),
      [](const Point3D & p) { return p.x >= 1.72 && p.x <= 1.88 && std::abs(p.y) <= 0.12; }),
    pts.end());
  pts.push_back({1.80, 0.00, 0.51});
  pts.push_back({1.80, 0.02, 0.52});
  // 2b) Sparse-ring split doorway header at x = 2.10, y = 0.0 (gap 0.15m > cluster_z_gap 0.08m
  // between bottom ring z=0.57 and upper rings z=0.72..1.20, with NO floor points in cell):
  // Pass 1 splits into clusters[0]={0.57} and clusters[1]={0.72..1.20}; must NOT become HARD_OBSTACLE!
  pts.erase(
    std::remove_if(
      pts.begin(), pts.end(),
      [](const Point3D & p) { return p.x >= 2.02 && p.x <= 2.18 && std::abs(p.y) <= 0.12; }),
    pts.end());
  pts.push_back({2.10, 0.00, 0.57});
  pts.push_back({2.10, 0.00, 0.72});
  pts.push_back({2.10, 0.00, 0.88});
  pts.push_back({2.10, 0.00, 1.05});
  // 3) Real doorway jamb at x = 1.50, y = 0.2665 (connected to room wall at y = 0.40, z in [0, 2.0])
  // sharing cell y in [0.15, 0.30] with overhead doorway header points at y = 0.17 (z in [0.54, 2.0]):
  // MUST remain HARD_OBSTACLE AND export centroid near y = 0.2665 (not pulled inward by header!)
  for (double z = 0.00; z <= 2.00; z += 0.05) {
    pts.push_back({1.50, 0.2665, z});
    pts.push_back({1.50, 0.40, z});
    if (z >= 0.54) {
      pts.push_back({1.50, 0.17, z});
      pts.push_back({1.50, 0.20, z});
    }
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.80, 0.00), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(2.10, 0.00), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.50, 0.2665), CellClass::HARD_OBSTACLE);
  bool found_jamb = false;
  for (const auto & c : grid.classifiedCells()) {
    if (c.classification == CellClass::HARD_OBSTACLE &&
        std::abs(c.x - 1.50) < 0.08 && c.y > 0.14 && c.y < 0.31)
    {
      found_jamb = true;
      EXPECT_NEAR(c.y, 0.2665, 0.015);
    }
  }
  EXPECT_TRUE(found_jamb);
}

TEST(ClearanceGridTest, NewSentryDualHeightClassifiesLowTunnelAndImpassableBar)
{
  // New lifting sentry: TOP=0.468m (+0.032 margin -> 0.50m), BOTTOM=0.276m (+0.024 -> 0.30m)
  // 0.35m tunnel ceiling must classify as LOW_CLEARANCE; 0.25m bar must be HARD_OBSTACLE;
  // 0.886m side walls must preserve >= 0.85m clear width.
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.276;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.024;
  params.min_obstacle_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.5, 3.0, -0.42, 0.42, 0.0, 0.05);
  // 0.886 m side walls at y = +-0.443 m
  for (double x = 0.8; x <= 2.6; x += 0.05) {
    for (double z = 0.0; z <= 1.2; z += 0.04) {
      pts.push_back({x, +0.443, z});
      pts.push_back({x, -0.443, z});
    }
  }
  // 0.35 m tunnel ceiling at x in [1.0, 2.0] -> LOW_CLEARANCE
  for (double x = 1.0; x <= 2.0; x += 0.05) {
    for (double y = -0.35; y <= 0.35; y += 0.05) {
      pts.push_back({x, y, 0.35});
      pts.push_back({x, y, 0.42});
    }
  }
  // 0.25 m impassable bar at x = 2.40 -> HARD_OBSTACLE
  for (double y = -0.35; y <= 0.35; y += 0.05) {
    pts.push_back({2.40, y, 0.25});
    pts.push_back({2.40, y, 0.29});
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(2.40, 0.00), CellClass::HARD_OBSTACLE);
  double min_pos_y = 10.0;
  double max_neg_y = -10.0;
  for (const auto & c : grid.classifiedCells()) {
    if (c.classification == CellClass::HARD_OBSTACLE && c.x >= 1.0 && c.x <= 2.0) {
      if (c.y > 0.0) {
        min_pos_y = std::min(min_pos_y, c.y);
      } else {
        max_neg_y = std::max(max_neg_y, c.y);
      }
    }
  }
  EXPECT_GE(min_pos_y - max_neg_y, 0.85);
}

TEST(ClearanceGridTest, HorizontalMid360RayHorizonDistinguishesHeaderFromSolidWallInBlindSpot)
{
  // Horizontal Mid-360 at z=0.403m (-7 deg bottom ring) has floor blind spot up to 3.28 m ahead.
  // At d=1.50 m, z_ray_min = 0.403 - 1.50*tan(7 deg) = 0.219 m:
  // - Suspended 0.35 m doorway header (z in [0.35, 2.50]) has empty air underneath (> 0.219 + 0.05)
  //   -> must classify as LOW_CLEARANCE even with zero floor points nearby!
  // - Solid floor-standing wall at d=1.50 m hits down to z=0.22 m -> must remain HARD_OBSTACLE!
  // - Solid floor-standing wall at d=0.50 m (z_ray_min=0.342 m, hits z=[0.34, 1.50]) -> HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.250;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.020;
  params.min_obstacle_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.40322);

  std::vector<Point3D> pts;
  // Suspended doorway header at x=1.50, y=0.0 (no nearby floor points!)
  for (double z = 0.35; z <= 2.20; z += 0.05) {
    pts.push_back({1.50, 0.00, z});
  }
  // Solid wall at x=1.50, y=+0.60 (horizontal -7 deg ray reaches down to z=0.22 m)
  for (double z = 0.22; z <= 2.20; z += 0.05) {
    pts.push_back({1.50, 0.60, z});
  }
  // Very close solid wall at x=-0.50, y=0.0 (FOV bottom clips it at z=0.34 m)
  for (double z = 0.34; z <= 1.80; z += 0.05) {
    pts.push_back({-0.50, 0.00, z});
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.50, 0.60), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(-0.50, 0.00), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, FarOuterWallAndCloseFovClippedWallNeverBecomeLowClearance)
{
  // Regression for false LOW_CLEARANCE cells on dumbbell_world outer room walls:
  // 1) Far solid wall at d = 5.5 m whose lowest surviving ring is z = 0.29 m (nearby floor at z=0)
  // 2) Close solid wall at d = 0.50 m clipped by -7 deg FOV at z = 0.34 m (WITH nearby floor!)
  // Both MUST remain HARD_OBSTACLE, while a genuine 0.35 m doorway header at d = 3.3 m is LOW_CLEARANCE.
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.250;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.020;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.max_suspended_overhead_range = 4.2;
  params.despeckle_isolated_obstacles = false;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.40322);

  std::vector<Point3D> pts;
  // Floor near all three test faces
  appendFlatSurface(pts, -0.35, 3.15, -0.4, 0.4, 0.0, 0.05);
  appendFlatSurface(pts, 4.80, 5.35, -0.4, 0.4, 0.0, 0.05);
  // 1) Far solid outer wall at x = 5.50 m (missing rings below 0.29 m)
  for (double z = 0.29; z <= 2.20; z += 0.05) {
    pts.push_back({5.50, 0.00, z});
  }
  // 2) Close solid wall at x = -0.50 m clipped by -7 deg FOV at z = 0.34 m (floor exists at -0.35!)
  for (double z = 0.34; z <= 2.00; z += 0.05) {
    pts.push_back({-0.50, 0.00, z});
  }
  // 3) Genuine suspended 0.35 m doorway header at x = 3.30 m
  for (double z = 0.35; z <= 2.20; z += 0.05) {
    pts.push_back({3.30, 0.00, z});
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(5.50, 0.00), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(-0.50, 0.00), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(3.30, 0.00), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, LowClearanceTemporalConfirmationAndHardObstacleClearsLatch)
{
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.250;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.020;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 2;
  params.low_clearance_latch_time = 3.0;
  params.despeckle_isolated_obstacles = false;
  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.40322);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.8, 2.2, -0.4, 0.4, 0.0, 0.05);
  pts.push_back({1.50, 0.00, 0.35});
  pts.push_back({1.50, 0.00, 0.40});
  grid.insertPoints(pts, 1.0);

  // Frame 1: not yet confirmed -> must NOT latch LOW_CLEARANCE on 1-frame glitch
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::FREE);

  // Frame 2: confirmed -> LOW_CLEARANCE and latched
  grid.classify(1.1);
  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::LOW_CLEARANCE);

  // Later solid wall hit (z = 0.12 m) -> confirmed HARD_OBSTACLE clears the stale latch
  grid.insertPoints({{1.50, 0.00, 0.12}, {1.50, 0.00, 0.18}, {1.50, 0.00, 0.24}}, 1.5);
  grid.classify(1.5);
  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::HARD_OBSTACLE);
  // After all bins decay (t = 3.5 > 1.5 + decay_time=2.0), cleared latch must NOT resurrect LOW_CLEARANCE
  grid.classify(3.6);
  EXPECT_EQ(grid.queryCell(1.50, 0.00), CellClass::UNKNOWN);
}

TEST(ClearanceGridTest, CloseTopHeightApproachPreservesLatchedDoorwayHeaderAndFarGroundPlusWallStaysHard)
{
  // 1) Approach 0.35 m doorway header at x = 3.30 from x = 0.0 (TOP height, lidar_z = 0.403 m)
  //    then stop at x = 2.63 (d = 0.67 m, where z_ray_min = 0.321 m -> within 5 cm of 0.35 m):
  //    already-latched doorway header must STAY LOW_CLEARANCE (never seal /map with HARD_OBSTACLE!).
  // 2) Far solid outer wall at x = 5.50 WITH ground point at z=0 and tall wall face z=[0.30, 2.20]
  //    must stay HARD_OBSTACLE (never pass Test C as LOW_CLEARANCE!).
  ClearanceParams params;
  params.xy_resolution = 0.15;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.250;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.020;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.max_suspended_overhead_range = 4.2;
  params.low_clearance_latch_time = 3.0;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.40322);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.50, 3.10, -0.4, 0.4, 0.0, 0.05);
  appendFlatSurface(pts, 5.00, 5.60, -0.4, 0.4, 0.0, 0.05);
  // Genuine 0.35 m doorway header at x = 3.30
  for (double z = 0.35; z <= 2.20; z += 0.05) {
    pts.push_back({3.30, 0.00, z});
  }
  // Far solid outer wall at x = 5.50 (with ground points already in the same cell!)
  for (double z = 0.30; z <= 2.20; z += 0.05) {
    pts.push_back({5.50, 0.00, z});
  }
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(3.30, 0.00), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(5.50, 0.00), CellClass::HARD_OBSTACLE);

  // Move robot to x = 2.63 (d = 0.67 m from header) at TOP height and re-observe header at z >= 0.35
  grid.updateRobotPose(2.63, 0.0, 0.0, 0.40322);
  std::vector<Point3D> close_pts;
  for (double z = 0.35; z <= 2.20; z += 0.05) {
    close_pts.push_back({3.30, 0.00, z});
  }
  grid.insertPoints(close_pts, 2.0);
  grid.classify(2.0);
  EXPECT_EQ(grid.queryCell(3.30, 0.00), CellClass::LOW_CLEARANCE);

  // Move robot to far west side of Room A (x = -2.20, d = 5.50 m > max_suspended_overhead_range = 4.2 m):
  // already-confirmed doorway header at x = 3.30 must NOT revert to HARD_OBSTACLE and seal /map!
  grid.updateRobotPose(-2.20, 0.0, 0.0, 0.40322);
  std::vector<Point3D> far_pts;
  for (double z = 0.35; z <= 2.20; z += 0.05) {
    far_pts.push_back({3.30, 0.00, z});
  }
  grid.insertPoints(far_pts, 6.0);
  grid.classify(6.0);
  EXPECT_NE(grid.queryCell(3.30, 0.00), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, CompetitionHighlandCurbAndLowGantryAndElevenDegRamp)
{
  // Models RMUC 2027 exact tunnel geometry:
  //  - Inner trench lane (y in [5.60, 6.35]): floor z = 0.141 m, inner gantry beam at x=-0.95 (z=0.40..0.56, gap=0.259 m)
  //  - Dividing highland curb (y in [6.40, 6.50]): top z = 0.461 m (only 0.12 m above outer floor, 0.32 m above inner floor!)
  //  - Outer highland lane (y in [6.55, 7.30]): floor z = 0.318 m, outer gantry beam at x=+0.05 (z=0.56..0.58, gap=0.242 m)
  //  - Inner east ramp (x in [-0.20, +0.80], y in [5.60, 6.35]): 11.8 deg ramp z = 0.141 -> 0.341 m
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.22;
  params.max_traversable_slope_deg = 30.0;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.220;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.008;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(-2.8, 5.9, 0.141, 0.40322);

  std::vector<Point3D> pts;
  // West open inner floor x in [-2.5, -1.45], y in [5.60, 6.48], z = 0.141 (up to 0.20 m ledge at y=6.50)
  appendFlatSurface(pts, -2.5, -1.45, 5.60, 6.48, 0.141, 0.04);
  // Inner lane floor between curbs x in [-1.45, -0.2], y in [5.60, 6.37], z = 0.141
  appendFlatSurface(pts, -1.45, -0.2, 5.60, 6.37, 0.141, 0.04);
  // Inner east 11.8 deg ramp x in [-0.2, 0.8], y in [5.60, 6.35], z = 0.141 + 0.20 * (x + 0.2)
  for (double x = -0.2; x <= 0.8; x += 0.04) {
    const double z = 0.141 + 0.20 * (x + 0.2);
    for (double y = 5.60; y <= 6.35; y += 0.04) {
      pts.push_back({x, y, z});
    }
  }
  // Outer highland floor x in [-2.5, 1.5], y in [6.55, 7.30], z = 0.318
  appendFlatSurface(pts, -2.5, 1.5, 6.55, 7.30, 0.318, 0.04);
  // Dividing highland curb x in [-1.4, 1.2], y in [6.42, 6.48], z = 0.461 (top only, simulating sparse side)
  appendFlatSurface(pts, -1.4, 1.2, 6.42, 6.48, 0.461, 0.03);
  // Inner gantry beam x in [-1.10, -0.80], y in [5.65, 6.30], z in [0.400, 0.560] (gap = 0.259 m)
  for (double x = -1.10; x <= -0.80; x += 0.05) {
    for (double y = 5.65; y <= 6.30; y += 0.05) {
      pts.push_back({x, y, 0.400});
      pts.push_back({x, y, 0.560});
    }
  }
  // Outer gantry beam x in [-0.10, +0.20], y in [6.60, 7.25], z in [0.560, 0.581] (gap = 0.242 m)
  for (double x = -0.10; x <= 0.20; x += 0.05) {
    for (double y = 6.60; y <= 7.25; y += 0.05) {
      pts.push_back({x, y, 0.560});
      pts.push_back({x, y, 0.581});
    }
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  // 1) Dividing highland curb MUST stay HARD_OBSTACLE (must NOT borrow inner trench z=0.141!)
  EXPECT_EQ(grid.queryCell(-0.50, 6.45), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(0.50, 6.45), CellClass::HARD_OBSTACLE);
  // 2) Both 0.259 m inner beam and 0.242 m outer beam MUST be LOW_CLEARANCE
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(0.05, 6.95), CellClass::LOW_CLEARANCE);
  // 3) 11.8 deg ramp inside inner lane MUST be FREE
  EXPECT_EQ(grid.queryCell(0.10, 5.95), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(0.40, 5.95), CellClass::FREE);

  // 4) One-sided 0.20 m highland ledge (0.141 -> 0.341) AND 0.36 m solid south retaining wall
  //    (z = 0.501 top only, no floor underneath) MUST stay HARD_OBSTACLE, never LOW_CLEARANCE!
  std::vector<Point3D> ledge_pts;
  // South retaining wall top (y in [5.42, 5.54], z = 0.501) backed by highland slope (y in [5.0, 5.38], z = 0.38)
  appendFlatSurface(ledge_pts, -1.5, 0.5, 5.42, 5.54, 0.501, 0.03);
  appendFlatSurface(ledge_pts, -1.5, 0.5, 5.00, 5.38, 0.380, 0.04);
  grid.insertPoints(ledge_pts, 1.1);
  grid.classify(1.1);
  EXPECT_EQ(grid.queryCell(-0.50, 5.48), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(-2.00, 6.55), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, GroundMemoryPreservesCurbsAndOuterBeamAfterFloorEntersBlindSpot)
{
  // Simulates horizontal Mid-360 3.28 m floor blind spot:
  // t=1.0: robot far away sees floor z=0.318 across outer lane x in [0.0, 3.0], y in [0.6, 1.5].
  // t=4.0 (> decay_time=1.5s): floor bins decay, robot approaches at x=-0.5; only 0.14 m curb
  // (z=0.46) and 0.242 m outer beam (z=0.56..0.58) are observed.
  // 15 s static ground memory must keep curb HARD_OBSTACLE and beam LOW_CLEARANCE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.ground_memory_time = 15.0;
  params.max_ground_thickness = 0.22;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.468;
  params.robot_height_low = 0.220;
  params.clearance_margin_high = 0.032;
  params.clearance_margin_low = 0.008;
  params.lidar_min_vert_angle_deg = -25.0;
  params.lidar_beam_pitch_step_deg = 0.6;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(-2.5, 1.0, 0.318, 0.40322);
  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 0.0, 3.0, 0.60, 1.50, 0.318, 0.04);
  grid.insertPoints(floor_pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(1.05, 1.05), CellClass::FREE);

  // Move closer; floor points are now in blind spot (t=4.0 > 1.0 + 1.5s)
  grid.updateRobotPose(-0.3, 1.0, 0.318, 0.40322);
  std::vector<Point3D> near_pts;
  // South curb at y=0.55, z=0.46 (0.142 m above remembered floor)
  appendFlatSurface(near_pts, 0.2, 2.0, 0.52, 0.58, 0.460, 0.03);
  // Outer gantry beam at x in [0.95, 1.25], y in [0.65, 1.45], z in [0.560, 0.581] (gap=0.242 m)
  for (double x = 0.95; x <= 1.25; x += 0.05) {
    for (double y = 0.65; y <= 1.45; y += 0.05) {
      near_pts.push_back({x, y, 0.560});
      near_pts.push_back({x, y, 0.581});
    }
  }
  grid.insertPoints(near_pts, 4.0);
  grid.classify(4.0);
  EXPECT_EQ(grid.queryCell(1.05, 0.55), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.10, 1.05), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, LoweredRobotDoesNotMarkHighlandCurbAsLowClearance)
{
  // Regression for RMUC 2027 east ramp north curb (x in [1.0, 1.3], y in [6.31, 6.45], z = 0.461)
  // resting on the east highland terrace (z = 0.341, curb height = 0.120 m) viewed from a lowered
  // robot (BOTTOM, lidar_z = 0.2136 m) on the inner tunnel floor (base_z = 0.141 m):
  // the highland curb MUST remain HARD_OBSTACLE while the real inner gantry beam (z = 0.400..0.560
  // over z = 0.141 floor) MUST classify as LOW_CLEARANCE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.215;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.008;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(-0.20, 5.98, 0.141, 0.2136);

  std::vector<Point3D> pts;
  // Inner flat floor z = 0.141 around beam
  appendFlatSurface(pts, -1.40, -0.25, 5.65, 6.30, 0.141, 0.04);
  // East highland terrace floor z = 0.341 adjacent to east curb
  appendFlatSurface(pts, 0.75, 1.50, 5.65, 6.29, 0.341, 0.04);
  // Solid 0.12 m north dividing curb sitting on top of the z = 0.341 highland (top z = 0.461)
  appendFlatSurface(pts, 0.85, 1.40, 6.32, 6.45, 0.461, 0.03);
  // Real inner gantry beam x in [-1.10, -0.80], z in [0.400, 0.560]
  for (double x = -1.10; x <= -0.80; x += 0.05) {
    for (double y = 5.65; y <= 6.25; y += 0.05) {
      pts.push_back({x, y, 0.400});
      pts.push_back({x, y, 0.560});
    }
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.05, 6.35), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.15, 6.35), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.25, 6.35), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, DownhillRampViewDetectsThickGantryBeamViaSpanningBridge)
{
  // Regression for first-time E->W descent on the 11.8 deg east ramp (base_z = 0.30 m, TOP
  // lidar_z = 0.3048 m): looking downhill at the thick inner gantry beam (x in [-1.10, -0.80],
  // z in [0.400, 0.560] over z = 0.141 inner floor) with live traversable floor on BOTH front
  // and back sides along the viewing ray MUST classify the beam center as LOW_CLEARANCE!
  // Meanwhile a close floor-standing solid wall at x = +0.90 (no floor behind it) stays HARD_OBSTACLE.
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.215;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.008;
  params.lidar_min_vert_angle_deg = -7.0;
  params.lidar_beam_pitch_step_deg = 0.6;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.40, 5.98, 0.300, 0.3048);

  std::vector<Point3D> pts;
  // Live inner floor on BOTH sides of the gantry beam (x in [-1.60, -1.20] and [-0.70, -0.25])
  appendFlatSurface(pts, -1.60, -1.20, 5.65, 6.30, 0.141, 0.04);
  appendFlatSurface(pts, -0.70, -0.25, 5.65, 6.30, 0.141, 0.04);
  // Thick inner gantry beam (cluster0_thick = true, thickness 0.16 m > 0.12 m, no floor points inside)
  for (double x = -1.05; x <= -0.85; x += 0.05) {
    for (double y = 5.70; y <= 6.25; y += 0.05) {
      for (double z = 0.400; z <= 0.560; z += 0.04) {
        pts.push_back({x, y, z});
      }
    }
  }
  // Close FOV-clipped solid wall behind robot at x = +0.90 (no floor behind x > 0.90!)
  appendFlatSurface(pts, 0.55, 0.80, 5.65, 6.30, 0.341, 0.04);
  for (double z = 0.55; z <= 0.95; z += 0.05) {
    pts.push_back({0.95, 5.98, z});
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(-0.95, 5.85), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(-0.95, 6.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(0.95, 5.95), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, ConfirmedBeamSurvivesCloseRangeTopViewAndClearsOnRealBlocker)
{
  // 1) Confirm inner beam at (-0.95, 5.95) with floor z = 0.141 and beam bottom z = 0.400.
  // 2) After latch expires (t = 25.0 > 18.0), view it closely at TOP from (-0.50, 5.98) (d = 0.45 m)
  //    AND from east highland (+1.00, 5.98, base_z = 0.341) with only thin beam points (z = 0.40..0.44):
  //    confirmed beam MUST STAY LOW_CLEARANCE and never be wiped out by flat -7 deg ray horizon!
  // 3) Place a real solid blocker (z = 0.18..0.34) directly under the beam -> MUST flip to HARD_OBSTACLE
  //    and clear the confirmation latch!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.ground_memory_time = 60.0;
  params.low_clearance_latch_time = 18.0;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.215;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.008;
  params.lidar_min_vert_angle_deg = -7.0;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(-2.0, 5.98, 0.141, 0.3048);
  std::vector<Point3D> init_pts;
  appendFlatSurface(init_pts, -1.40, -0.50, 5.65, 6.30, 0.141, 0.04);
  for (double z = 0.400; z <= 0.560; z += 0.04) {
    init_pts.push_back({-0.95, 5.95, z});
  }
  grid.insertPoints(init_pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::LOW_CLEARANCE);

  // t = 25.0 (> latch 18.0): robot on east highland (base_z = 0.341), thin beam hits only (0.40..0.44)
  grid.updateRobotPose(1.00, 5.98, 0.341, 0.3048);
  grid.insertPoints({{-0.95, 5.95, 0.400}, {-0.95, 5.95, 0.440}}, 25.0);
  grid.classify(25.0);
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::LOW_CLEARANCE);

  // t = 27.0: robot close at TOP (-0.50, 5.98, d = 0.45 m, z_ray_min + 0.05 > 0.400)
  grid.updateRobotPose(-0.50, 5.98, 0.141, 0.3048);
  grid.insertPoints({{-0.95, 5.95, 0.400}, {-0.95, 5.95, 0.440}}, 27.0);
  grid.classify(27.0);
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::LOW_CLEARANCE);

  // t = 29.0: real floor-standing blocker inserted under the beam -> HARD_OBSTACLE & latch cleared!
  grid.insertPoints({{-0.95, 5.95, 0.180}, {-0.95, 5.95, 0.260}, {-0.95, 5.95, 0.340}}, 29.0);
  grid.classify(29.0);
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::HARD_OBSTACLE);
  // After bins decay, cleared latch must NOT resurrect LOW_CLEARANCE
  grid.classify(32.0);
  EXPECT_EQ(grid.queryCell(-0.95, 5.95), CellClass::UNKNOWN);
}

TEST(ClearanceGridTest, SparseSolidWallSingleMidPointAndCliffEdgeNeverBecomeLowClearance)
{
  // Regression for false LOW_CLEARANCE on solid arena walls & highland step edges:
  // 1) Solid wall at 3.5 m with floor z=0.0, single 1-pt wall ring at z=0.12 (below min_overhead_points=2),
  //    and 2-pt wall ring at z=0.24 -> MUST NOT skip z=0.12 to classify as LOW_CLEARANCE!
  // 2) 10 cm cliff-edge cell straddling lower floor z=0.141 and dividing curb top z=0.461 next to
  //    adjacent highland floor z=0.318 -> MUST classify as HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.cluster_z_gap = 0.08;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.min_ground_points = 1;
  params.min_overhead_points = 2;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.215;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.008;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(-2.5, 5.95, 0.141, 0.3048);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, -2.0, -0.5, 5.60, 6.35, 0.141, 0.04);
  appendFlatSurface(pts, -2.0, -0.5, 6.55, 7.20, 0.318, 0.04);
  // 1) Sparse solid wall at (-0.85, 5.85) with floor 0.141, SINGLE mid-wall point 0.261 (+0.12 m),
  //    and 2 upper wall points at 0.381 (+0.24 m)
  pts.push_back({-0.85, 5.85, 0.261});
  pts.push_back({-0.85, 5.85, 0.381});
  pts.push_back({-0.85, 5.85, 0.391});
  // 2) Cliff-edge cell (-1.35, 6.45) straddling lower floor 0.141 and curb top 0.461 next to highland 0.318
  pts.push_back({-1.35, 6.45, 0.141});
  pts.push_back({-1.35, 6.45, 0.461});
  pts.push_back({-1.35, 6.45, 0.465});

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(-0.85, 5.85), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(-1.35, 6.45), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, OdometryZDriftOverFlatGroundMemoryNeverCreatesFalseLowClearance)
{
  // Map-agnostic regression: when odometry Z drifts upward by +0.22 m over a few seconds after
  // flat floor cells were stored in ground_memory, re-observing the same flat floor at the new
  // drifted Z must NEVER mark open floor cells as step obstacles or false LOW_CLEARANCE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.ground_memory_time = 60.0;
  params.low_clearance_latch_time = 18.0;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  // t = 1.0: robot observes flat road at odom z = -0.15 m
  grid.updateRobotPose(0.0, 0.0, -0.15, 0.3048);
  std::vector<Point3D> pts_t1;
  appendFlatSurface(pts_t1, -2.0, 2.0, -2.0, 2.0, -0.15, 0.05);
  grid.insertPoints(pts_t1, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::FREE);

  // t = 5.0 (bins from t=1.0 decayed > 1.5s, but ground_memory at -0.15 is still alive!):
  // odometry Z drifted upward by +0.22 m so robot base_z and live floor are now at z = +0.07 m!
  grid.updateRobotPose(0.5, 0.0, 0.07, 0.3048);
  std::vector<Point3D> pts_t5;
  appendFlatSurface(pts_t5, 0.5, 2.0, -1.0, 1.0, 0.07, 0.05);
  grid.insertPoints(pts_t5, 5.0);
  grid.classify(5.0);

  int false_lc = 0;
  for (const auto & c : grid.classifiedCells()) {
    if (c.classification == CellClass::LOW_CLEARANCE) {
      false_lc++;
    }
  }
  EXPECT_EQ(false_lc, 0);
  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::FREE);
}

TEST(ClearanceGridTest, StrictHollowOnlyRejectsSolidSlopeKeepsMultiRowBeamAndHonorsMask)
{
  // Map-agnostic regression for strict hollow-only mode + painted tunnel mask:
  // 1) With allow_floorless_header_guess=false:
  //    - Floor-less solid slope/wall at (2.05, 2.05) with NO ground behind it MUST be HARD_OBSTACLE.
  //    - Multi-row thick gantry beam at x in {1.05, 1.15}, y=0.05 with live floor on BOTH front
  //      and back along viewing ray MUST classify BOTH rows as LOW_CLEARANCE (front beam row must
  //      NOT occlude 2nd beam row into HARD_OBSTACLE!).
  // 2) With a painted tunnel mask covering (1.55, 0.05):
  //    - Overhead beam cluster (>= base_z + h_req_low) inside painted mask stays LOW_CLEARANCE.
  //    - Real floor-band blocker (< base_z + h_req_low) inside painted mask stays HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.05, 0.141, 0.3048);

  std::vector<Point3D> pts;
  // Live floor on BOTH front (x=0.3..0.95) and back (x=1.25..1.90) of multi-row beam
  appendFlatSurface(pts, 0.30, 0.95, -0.30, 0.40, 0.141, 0.04);
  appendFlatSurface(pts, 1.25, 1.90, -0.30, 0.40, 0.141, 0.04);
  // 2-row thick hanging beam (x=1.05 and x=1.15, z=0.39..0.55)
  for (double x : {1.05, 1.15}) {
    for (double y = -0.15; y <= 0.25; y += 0.10) {
      for (double z = 0.395; z <= 0.555; z += 0.04) {
        pts.push_back({x, y, z});
      }
    }
  }
  // Floor-less solid elevated ramp/wall at (2.05, 2.05) with NO ground under or behind it
  for (double z = 0.395; z <= 0.555; z += 0.04) {
    pts.push_back({2.05, 2.05, z});
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(2.05, 2.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.15, 0.05), CellClass::LOW_CLEARANCE);

  // Now test user-painted tunnel mask at x in [2.30, 2.70], y in [-0.20, 0.30]
  auto mask_fn = [](double x, double y) {
    return x >= 2.30 && x <= 2.70 && y >= -0.20 && y <= 0.30;
  };
  std::vector<Point3D> mask_pts;
  // Pure overhead cluster at (2.45, 0.05) with z=0.395..0.555 (no floor points at all) -> LOW_CLEARANCE
  for (double z = 0.395; z <= 0.555; z += 0.04) {
    mask_pts.push_back({2.45, 0.05, z});
  }
  // Real floor-band blocker at (2.55, 0.05) with z=0.18..0.34 (< 0.141 + 0.210) -> HARD_OBSTACLE!
  for (double z = 0.18; z <= 0.34; z += 0.04) {
    mask_pts.push_back({2.55, 0.05, z});
  }
  grid.insertPoints(mask_pts, 1.1);
  grid.classify(1.1, mask_fn);

  EXPECT_EQ(grid.queryCell(2.45, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(2.55, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, OpticalRayPassThroughDetectsBlindSpotBeamAndRejectsSolidWall)
{
  // Map-agnostic 3D ray-pass-through proof inside a -7 deg horizontal LiDAR forward blind spot:
  // Robot at (0, 0.05), base_z = 0.141, lidar_z = 0.3048 (z_lidar = 0.4458).
  // ZERO floor points exist within 2.4 m of the robot!
  // 1) Hanging 2-row beam at x in {1.05, 1.15}, y=0.05, z=0.395..0.555 WITH fresh floor hits
  //    behind it at x=2.65..3.05, z=0.141 -> ray passes at z=0.326 <= 0.395-0.025 -> BOTH rows LOW_CLEARANCE!
  // 2) Close solid wall at (0.55, 1.05) clipped by -7 deg FOV at z=0.395..0.555 with NO fresh
  //    lower points behind it -> MUST stay HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.05, 0.141, 0.3048);

  std::vector<Point3D> pts;
  // Floor ONLY at x >= 2.55 (simulating -7 deg 2.48 m forward blind spot!)
  appendFlatSurface(pts, 2.55, 3.50, -0.40, 0.50, 0.141, 0.04);
  // 2-row thick hanging beam + 3rd thin underside row inside blind spot (no floor within 1.3 m!)
  for (double x : {1.05, 1.15}) {
    for (double z = 0.395; z <= 0.555; z += 0.04) {
      pts.push_back({x, 0.05, z});
    }
  }
  for (double z : {0.395, 0.415}) {
    pts.push_back({1.25, 0.05, z});
  }
  // Solid wall with no fresh ray passing underneath it
  for (double z = 0.395; z <= 0.555; z += 0.04) {
    pts.push_back({0.55, 1.05, z});
  }
  // Close solid wall clipped right at -7 deg bottom ring (dis=0.70, z_ray_min=0.360) even with
  // distant floor points further along the ray (must stay HARD_OBSTACLE!)
  for (double z = 0.365; z <= 0.555; z += 0.04) {
    pts.push_back({0.65, -0.25, z});
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.15, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(0.55, 1.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(0.65, -0.25), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, StaleZDriftTailUnderFreshBeamHitsDoesNotDestroyLowClearance)
{
  // Reproduces stationary lifter-stroke Point-LIO Z rebound (+4.5 cm within decay_time=1.5s):
  // t=1.0: lowered robot at base_z=-0.239 (lidar_z_offset=0.214 -> lo_z=-0.025) sees beam at z=[+0.02,+0.18].
  // t=2.0: Point-LIO lo_z rebounds to +0.025 (base_z=-0.189), beam now measured freshly at z=[+0.07,+0.23].
  // Stale t=1.0 bin at z=+0.02 (0.209 m above rebounded base_z < h_req_low=0.210) MUST be pruned
  // as a Z-drift ghost tail beneath active fresh hits, keeping the beam LOW_CLEARANCE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.05, -0.239, 0.2136);
  std::vector<Point3D> pts_t1;
  for (double z = 0.020; z <= 0.180; z += 0.03) {
    pts_t1.push_back({0.85, 0.05, z});
  }
  grid.insertPoints(pts_t1, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(0.85, 0.05), CellClass::LOW_CLEARANCE);

  // t=2.0: Point-LIO lo_z rebounds +5.0 cm -> base_z=-0.189, beam fresh hits at z=[+0.070, +0.230]
  grid.updateRobotPose(0.0, 0.05, -0.189, 0.2136);
  std::vector<Point3D> pts_t2;
  for (double z = 0.070; z <= 0.230; z += 0.03) {
    pts_t2.push_back({0.85, 0.05, z});
  }
  grid.insertPoints(pts_t2, 2.0);
  grid.classify(2.0);
  EXPECT_EQ(grid.queryCell(0.85, 0.05), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, DownwardOdometryZDriftAgainstStaleFloorMemoryKeepsLoweredBeamLowClearance)
{
  // Exact regression for Point-LIO downward Z drift (-6.5 cm) after lowering to BOTTOM:
  // t=1.0: robot sees tunnel floor at z=-0.176 (written into 15s ground memory).
  // t=5.0: robot lowers to BOTTOM and Point-LIO base_z drifts down to -0.241 (lo_z=-0.027);
  //        beam sits at z=[0.000, 0.200] (true clearance = 0.241 m >= 0.210 m).
  // Stale floor memory (-0.176, within max_step_height=0.09 m of base_z=-0.241) MUST NOT pull
  // local_ground_z up to -0.176 (fake 0.176 m clearance) and turn the beam into HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.ground_memory_time = 15.0;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.05, -0.176, 0.3048);
  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 0.40, 1.30, -0.25, 0.35, -0.176, 0.04);
  grid.insertPoints(floor_pts, 1.0);
  grid.classify(1.0);

  // t=5.0 (> decay_time, < ground_memory_time): lowered at base_z=-0.241, beam at z=[0.00, 0.20]
  grid.updateRobotPose(0.0, 0.05, -0.241, 0.2136);
  std::vector<Point3D> beam_pts;
  for (double z = 0.000; z <= 0.200; z += 0.03) {
    beam_pts.push_back({0.85, 0.05, z});
    beam_pts.push_back({0.95, 0.05, z});
  }
  grid.insertPoints(beam_pts, 5.0);
  grid.classify(5.0);
  EXPECT_EQ(grid.queryCell(0.85, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(0.95, 0.05), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, SparseRadialRaysOverDriftedGroundMemoryNeverCreateFalseObstacles)
{
  // Regression for Screenshot 1 radial red-sea burst:
  // t=1.0: flat arena floor z=-0.15 m recorded into 60 s ground_memory over r=0.5..6.5 m.
  // t=15.0: Point-LIO odom Z drifted +0.18 m (floor now z=+0.03 m); sparse radial Mid-360 rays
  //         (spaced 0.30 m apart so live_smooth_neighbors < 2!) hit r=1.5..6.0 m — BOTH when robot
  //         is on the same flat floor (base_z=+0.03) AND when descending a +0.20 m ramp (base_z=+0.23).
  // Must produce ZERO false HARD_OBSTACLE or LOW_CLEARANCE cells!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.ground_memory_time = 60.0;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, -0.15, 0.3048);
  std::vector<Point3D> init_pts;
  appendFlatSurface(init_pts, 0.5, 6.5, -3.0, 3.0, -0.15, 0.05);
  grid.insertPoints(init_pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.lastStats().total_hard, 0u);

  // t=15.0 (> decay_time, < 60 s ground_memory_time): sparse radial floor points at drifted z=+0.03
  std::vector<Point3D> sparse_rays;
  for (double y = -2.4; y <= 2.4; y += 0.30) {
    for (double x = 1.55; x <= 6.05; x += 0.30) {
      sparse_rays.push_back({x, y, 0.03});
    }
  }
  grid.updateRobotPose(0.0, 0.0, 0.03, 0.3048);
  grid.insertPoints(sparse_rays, 15.0);
  grid.classify(15.0);
  EXPECT_EQ(grid.lastStats().hard_step_mem, 0u);
  EXPECT_EQ(grid.lastStats().total_hard, 0u);

  // Even while robot stands +0.20 m higher on a ramp (base_z=+0.23) looking onto z=+0.03 floor:
  grid.updateRobotPose(0.0, 0.0, 0.23, 0.3048);
  grid.classify(15.1);
  EXPECT_EQ(grid.lastStats().hard_step_mem, 0u);
  EXPECT_EQ(grid.lastStats().total_hard, 0u);
}

TEST(ClearanceGridTest, WideHighlandTerraceBehindTunnelWallAndRampNeverTriggersElevatedSlab)
{
  // Regression for RMUC 2027 enemy/red tunnel entrance & exit (slab=464..625 false red cells):
  // Robot on low tunnel floor (base_z = 0.0) views:
  //  1) Wide flat +0.22 m highland terrace behind a solid tunnel wall at y=+0.45 (r=1.0..3.0 m)
  //  2) Wide flat +0.20 m midfield terrace beyond a 1.0 m 11.8 deg ramp (x=-3.0..-1.5)
  //  3) Genuine narrow 0.20 m thin gantry beam overhead at x in [1.0, 1.2], y in [-0.3, 0.3], z=0.25
  //  4) Genuine narrow 0.10 m FOV-clipped solid wall top at x=1.85, y=-0.45, z=0.28
  // Highland & midfield terraces MUST stay FREE while gantry beam -> LOW_CLEARANCE and wall top -> HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3048);

  std::vector<Point3D> pts;
  // Tunnel lane floor z=0.0 at x in [-0.5, 2.2], y in [-0.35, 0.35] (skip under beam x in [0.98, 1.22])
  appendFlatSurface(pts, -0.50, 0.92, -0.35, 0.35, 0.0, 0.04);
  appendFlatSurface(pts, 1.28, 2.20, -0.35, 0.35, 0.0, 0.04);
  // Solid tunnel side wall at y = +0.45, z in [0.0, 0.50]
  for (double x = -0.5; x <= 2.2; x += 0.04) {
    for (double z = 0.0; z <= 0.50; z += 0.04) {
      pts.push_back({x, 0.45, z});
    }
  }
  // 1) Wide flat +0.22 m highland terrace behind tunnel wall (y in [0.60, 2.50], x in [-0.5, 2.0])
  appendFlatSurface(pts, -0.50, 2.00, 0.60, 2.50, 0.22, 0.04);
  // 2) 11.8 deg ramp (x=-1.5..-0.5) rising to wide +0.20 m midfield terrace (x=-3.0..-1.5)
  for (double x = -1.50; x <= -0.50; x += 0.04) {
    const double z = 0.20 * (-0.50 - x);
    for (double y = -0.35; y <= 0.35; y += 0.04) {
      pts.push_back({x, y, z});
    }
  }
  appendFlatSurface(pts, -3.00, -1.50, -1.00, 1.00, 0.20, 0.04);
  // 3) Narrow 0.20 m thin gantry beam at x in [1.02, 1.18], y in [-0.30, 0.30], z=0.25
  appendFlatSurface(pts, 1.02, 1.18, -0.30, 0.30, 0.25, 0.04);
  // 4) Narrow 0.10 m FOV-clipped wall top at x=1.85, y=-0.45, z=0.28 (no lower points)
  appendFlatSurface(pts, 1.82, 1.88, -0.80, -0.42, 0.28, 0.03);

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  // Wide highland terrace behind wall and midfield terrace behind ramp MUST stay FREE!
  EXPECT_EQ(grid.queryCell(0.55, 1.25), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.05, 1.55), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(-2.25, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(-2.55, 0.45), CellClass::FREE);
  // Narrow gantry beam still caught -> LOW_CLEARANCE, narrow FOV-clipped wall top -> HARD_OBSTACLE!
  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.85, -0.55), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, DownwardZDriftThinFloorGhostTailIsPruned)
{
  // When Point-LIO Z drifts DOWN by -0.12 m within decay_time=1.5 s, stale floor bins (+0.12 m
  // above fresh thin floor) must be pruned symmetrically so flat ground never triggers cluster0_thick
  // or ovhL false HARD_OBSTACLE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3048);
  std::vector<Point3D> pts_t1;
  appendFlatSurface(pts_t1, 0.8, 2.2, -0.6, 0.6, 0.0, 0.04);
  grid.insertPoints(pts_t1, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);

  // t=1.6 (age=0.6 s > 0.40 s, still < decay_time=1.5 s): floor shifts DOWN -0.12 m
  grid.updateRobotPose(0.0, 0.0, -0.12, 0.3048);
  std::vector<Point3D> pts_t2;
  appendFlatSurface(pts_t2, 0.8, 2.2, -0.6, 0.6, -0.12, 0.04);
  grid.insertPoints(pts_t2, 1.6);
  grid.classify(1.6);
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.lastStats().total_hard, 0u);
}

TEST(ClearanceGridTest, VerticalCliffEdgeWithBlindGapStaysHardWhileHighlandInteriorStaysFree)
{
  // Regression for RMUC 2027 0.20 m vertical highland cliff (e.g. y=+6.48 at red tunnel mouth)
  // when a 0.30 m floor blind gap separates lower floor from the elevated cliff edge:
  // continuous-descent check must NEVER leap across the blind gap / 0.20 m drop to mark the cliff
  // edge FREE, while the flat highland interior 0.30 m back from the cliff stays FREE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3048);

  std::vector<Point3D> pts;
  // Lower floor z=0.0 up to y=0.65; 0.35 m blind gap in y in [0.65, 1.00]; 0.20 m highland cliff
  // starting sharply at y=1.00..2.50, z=0.20!
  appendFlatSurface(pts, -1.5, 1.5, -0.5, 0.65, 0.0, 0.04);
  appendFlatSurface(pts, -1.5, 1.5, 1.02, 2.50, 0.20, 0.04);

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);
  // Cliff edge at y=1.05 MUST stay HARD_OBSTACLE (never mistaken for a descending ramp!)
  EXPECT_EQ(grid.queryCell(0.05, 1.05), CellClass::HARD_OBSTACLE);
  // Flat highland interior well behind the cliff (y=1.55) stays FREE (zero red sea on highland!)
  EXPECT_EQ(grid.queryCell(0.05, 1.55), CellClass::FREE);
}

TEST(ClearanceGridTest, DownhillRampViewWithOccludedFrontFloorDetectsBeamViaRayPassThrough)
{
  // Regression for RMUC 2027 enemy tunnel downhill approach from highland (-2.52, -5.92, base_z=0.341):
  // The 11.8 deg ramp crest occludes the sunken tunnel floor immediately in front of the gantry
  // beam (x in [0.80, 1.10], z in [0.401, 0.562] over z=0.141 sunken floor), leaving live floor
  // ONLY behind the beam (x in [1.25, 3.00], z=0.141). Optical ray-pass-through MUST anchor
  // against the lower live tunnel floor (0.141) instead of highland base_z (0.341) and classify
  // all beam rows as LOW_CLEARANCE!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.lidar_min_vert_angle_deg = -7.0;
  params.max_suspended_overhead_range = 3.8;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(-2.52, -5.92, 0.341, 0.3048);

  std::vector<Point3D> pts;
  // Live sunken tunnel floor ONLY behind the beam (x in [1.25, 3.00], y in [-6.30, -5.60], z=0.141)
  appendFlatSurface(pts, 1.25, 3.00, -6.30, -5.60, 0.141, 0.05);
  // 3-row thick gantry beam at x in {0.85, 0.95, 1.05}, y in [-6.25, -5.65], z in [0.401, 0.562]
  for (double x : {0.85, 0.95, 1.05}) {
    for (double y = -6.25; y <= -5.65; y += 0.10) {
      for (double z = 0.401; z <= 0.562; z += 0.04) {
        pts.push_back({x, y, z});
      }
    }
  }

  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(0.85, -5.85), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(0.95, -5.85), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.05, -5.85), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, TunnelMaskDownhillSunkenTunnelResolvesLowClearanceCloseAndUnknownFar)
{
  // Prior-map painted tunnel mask over a sunken tunnel (floor z=0.141, beam z=0.401..0.562)
  // viewed downhill from an elevated highland (base_z=0.341) at an oblique angle where the
  // highland parapet wall separates the highland floor (y=-5.35, z=0.341) from the tunnel:
  // 1) At close range (<= 3.8 m), mask MUST find the unobstructed sunken tunnel floor (0.141)
  //    and classify ALL beam cells as LOW_CLEARANCE (even edge rows where ray-pass-through is
  //    occluded!).
  // 2) At far range (> 3.8 m), mask MUST emit UNKNOWN (never HARD_OBSTACLE to seal the static
  //    map, and never LOW_CLEARANCE so clear_negative_intensity cannot erase over-painted walls!).
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.lidar_min_vert_angle_deg = -7.0;
  params.max_suspended_overhead_range = 3.8;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  auto mask_fn = [](double x, double y) {
    return x >= 0.70 && x <= 1.20 && y >= -6.30 && y <= -5.60;
  };

  auto buildScene = []() {
    std::vector<Point3D> pts;
    // Highland floor north of parapet wall (y in [-5.35, -4.60], z=0.341)
    appendFlatSurface(pts, -1.0, 2.0, -5.35, -4.60, 0.341, 0.05);
    // Solid parapet wall at y=-5.55, x in [-0.50, 1.50], z in [0.141, 0.501]
    for (double x = -0.50; x <= 1.50; x += 0.05) {
      for (double z = 0.141; z <= 0.501; z += 0.04) {
        pts.push_back({x, -5.55, z});
      }
    }
    // Live sunken tunnel floor behind beam (x in [1.45, 2.50], y in [-6.30, -5.65], z=0.141)
    appendFlatSurface(pts, 1.45, 2.50, -6.30, -5.65, 0.141, 0.05);
    // Thick enemy tunnel gantry beam at x in {0.85, 0.95, 1.05}, y in [-6.25, -5.65], z=0.401..0.562
    for (double x : {0.85, 0.95, 1.05}) {
      for (double y = -6.25; y <= -5.65; y += 0.10) {
        for (double z = 0.401; z <= 0.562; z += 0.04) {
          pts.push_back({x, y, z});
        }
      }
    }
    return pts;
  };

  // 1) Close oblique highland position (-1.90, -5.05, base_z=0.341, dist ~ 2.98 m <= 3.8 m)
  {
    ClearanceGrid grid(params);
    grid.updateRobotPose(-1.90, -5.05, 0.341, 0.3048);
    grid.insertPoints(buildScene(), 1.0);
    grid.classify(1.0, mask_fn);
    EXPECT_EQ(grid.queryCell(0.85, -5.65), CellClass::LOW_CLEARANCE);
    EXPECT_EQ(grid.queryCell(0.95, -5.95), CellClass::LOW_CLEARANCE);
    EXPECT_EQ(grid.queryCell(1.05, -6.25), CellClass::LOW_CLEARANCE);
    // Solid parapet wall right next to mask MUST stay HARD_OBSTACLE
    EXPECT_EQ(grid.queryCell(0.95, -5.55), CellClass::HARD_OBSTACLE);
  }

  // 2) Far highland position (-4.50, -5.05, base_z=0.341, dist ~ 5.5 m > 3.8 m)
  {
    ClearanceGrid grid(params);
    grid.updateRobotPose(-4.50, -5.05, 0.341, 0.3048);
    grid.insertPoints(buildScene(), 1.0);
    grid.classify(1.0, mask_fn);
    EXPECT_EQ(grid.queryCell(0.85, -5.65), CellClass::UNKNOWN);
    EXPECT_EQ(grid.queryCell(0.95, -5.95), CellClass::UNKNOWN);
    EXPECT_EQ(grid.queryCell(1.05, -6.25), CellClass::UNKNOWN);
    // Verify UNKNOWN cells are NOT exported in classifiedCells() (so neither obstacle nor -1.0 clear)
    for (const auto & c : grid.classifiedCells()) {
      if (mask_fn(c.x, c.y)) {
        EXPECT_NE(c.classification, CellClass::HARD_OBSTACLE);
        EXPECT_NE(c.classification, CellClass::LOW_CLEARANCE);
      }
    }
  }
}

TEST(ClearanceGridTest, TunnelMaskSunkenTunnelStillBlocksFloorStandingRobotAsHardObstacle)
{
  // Safety invariant: an enemy robot standing inside a painted sunken tunnel (floor z=0.141,
  // chassis hits z=0.16..0.46) MUST remain HARD_OBSTACLE even when viewed downhill from highland!
  // Also verify an obstacle on an elevated ramp (z=0.29) inside a painted mask NEVER borrows
  // lower ground (z=0.14) beyond the ramp!
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.max_suspended_overhead_range = 3.8;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  auto mask_fn = [](double x, double y) {
    return x >= 0.70 && x <= 1.20 && y >= -6.30 && y <= -5.60;
  };

  // Case A: Enemy robot standing on sunken tunnel floor z=0.141
  {
    ClearanceGrid grid(params);
    grid.updateRobotPose(-1.90, -5.95, 0.341, 0.3048);
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.35, 2.50, -6.30, -5.60, 0.141, 0.05);
    // Floor-standing enemy robot at (0.95, -5.95), z=0.16..0.48
    for (double z = 0.16; z <= 0.48; z += 0.04) {
      pts.push_back({0.95, -5.95, z});
    }
    grid.insertPoints(pts, 1.0);
    grid.classify(1.0, mask_fn);
    EXPECT_EQ(grid.queryCell(0.95, -5.95), CellClass::HARD_OBSTACLE);
  }

  // Case B: Obstacle standing on an elevated ramp (z=0.29) inside a masked ramp tunnel, with
  // lower flat ground (z=0.14) just 0.50 m away: closest ring is ramp (z=0.29), so clearance is
  // 0.38 - 0.29 = 0.09 < 0.21 -> MUST stay HARD_OBSTACLE!
  {
    ClearanceGrid grid(params);
    grid.updateRobotPose(-1.00, -5.95, 0.341, 0.3048);
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 0.65, 1.25, -6.25, -5.65, 0.29, 0.05);  // elevated ramp around (0.95, -5.95)
    appendFlatSurface(pts, 1.55, 2.35, -6.25, -5.65, 0.14, 0.05);  // lower flat floor 0.60 m away
    // Remove ramp points directly under the obstacle cell (0.95, -5.95) and place chassis z=0.38..0.58
    pts.erase(
      std::remove_if(pts.begin(), pts.end(), [](const Point3D & p) {
        return p.x >= 0.90 && p.x < 1.00 && p.y >= -6.00 && p.y < -5.90;
      }),
      pts.end());
    for (double z = 0.38; z <= 0.58; z += 0.04) {
      pts.push_back({0.95, -5.95, z});
    }
    grid.insertPoints(pts, 1.0);
    grid.classify(1.0, mask_fn);
    EXPECT_EQ(grid.queryCell(0.95, -5.95), CellClass::HARD_OBSTACLE);
  }
}

TEST(ClearanceGridTest, TunnelMaskOverpaintedSideWallNeverClearsStaticMapAtFarRange)
{
  // Safety invariant: if operator accidentally paints tunnel_mask_map 1-2 cells onto a solid
  // tunnel side wall, at close range (<= 3.8 m) the wall base hits keep it HARD_OBSTACLE, and
  // at far range (> 3.8 m) where the wall base is occluded by a highland, it MUST NOT emit
  // LOW_CLEARANCE (which would erase the static wall via clear_negative_intensity=true!).
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.max_suspended_overhead_range = 3.8;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  // Mask accidentally overlaps solid side wall at y=-6.35!
  auto overpainted_mask = [](double x, double y) {
    return x >= 0.70 && x <= 1.20 && y >= -6.45 && y <= -5.50;
  };

  // Close range: wall hits go down to floor z=0.16 -> HARD_OBSTACLE
  {
    ClearanceGrid grid(params);
    grid.updateRobotPose(-1.50, -5.95, 0.341, 0.3048);
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.35, 2.30, -6.25, -5.65, 0.141, 0.05);
    for (double z = 0.16; z <= 0.56; z += 0.04) {
      pts.push_back({0.95, -6.35, z});
    }
    grid.insertPoints(pts, 1.0);
    grid.classify(1.0, overpainted_mask);
    EXPECT_EQ(grid.queryCell(0.95, -6.35), CellClass::HARD_OBSTACLE);
  }

  // Far range (5.5 m): lower half of side wall occluded (only z=0.38..0.56 hits), MUST NOT be LOW_CLEARANCE!
  {
    ClearanceGrid grid(params);
    grid.updateRobotPose(-4.50, -5.95, 0.341, 0.3048);
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.35, 2.30, -6.25, -5.65, 0.141, 0.05);
    for (double z = 0.38; z <= 0.56; z += 0.04) {
      pts.push_back({0.95, -6.35, z});
    }
    grid.insertPoints(pts, 1.0);
    grid.classify(1.0, overpainted_mask);
    EXPECT_NE(grid.queryCell(0.95, -6.35), CellClass::LOW_CLEARANCE);
  }
}

TEST(ClearanceGridTest, MiddlePostureCloseBeamWithNoiseStaysLowClearanceWhileSolidWallBlocked)
{
  // Reproduces stage1_outpost_v7 Leg 3: robot lowered to MIDDLE (lidar_z_offset=0.2592 m) at
  // dis_robot=0.55 m facing a 0.285 m red outpost beam whose noisy minimum dips to +0.242 m
  // (-1.7 cm below the horizontal lidar plane, yet +4.8 cm above the -7 deg lower FOV ray
  // z_ray_min = 0.2592 - 0.55*tan(7deg) = 0.1917 m). Beam must classify LOW_CLEARANCE, while
  // a solid wall clipped by the -7 deg ray horizon at +0.195 m must stay HARD_OBSTACLE.
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.lidar_min_vert_angle_deg = -7.0;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.2592);
  std::vector<Point3D> pts;
  for (double z = 0.242; z <= 0.440; z += 0.02) {
    pts.push_back({0.55, 0.05, z});
  }
  for (double z = 0.195; z <= 0.440; z += 0.02) {
    pts.push_back({0.55, -0.55, z});
  }
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);
  EXPECT_EQ(grid.queryCell(0.55, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(0.55, -0.55), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, IsLiveRequiresFreshChassisBandHitsNotHighBeamsOrStaleZDrift)
{
  // Verifies clearance_wall_cloud live flag (used by tunnel_align front-obstacle braking):
  //  1) Floor-less high beam (>= base_z + 0.24 m) at TOP -> HARD_OBSTACLE with is_live=false.
  //  2) Stale Z-drift ghost bin (age 0.9 s at +0.11 m) + fresh beam (+0.26 m) -> is_live=false.
  //  3) Fresh ground-level enemy robot / wall hits (+0.08..+0.16 m) -> is_live=true.
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  auto findIsLive = [](const ClearanceGrid & g, int wix, int wiy, bool & found) {
    found = false;
    for (const auto & c : g.classifiedCells()) {
      if (c.world_ix == wix && c.world_iy == wiy && c.classification == CellClass::HARD_OBSTACLE) {
        found = true;
        return c.is_live;
      }
    }
    return false;
  };

  // Case (1): standalone high beam with floor only in front (x <= 0.55) so spanning-bridge &
  // ray-pass-through cannot resolve it at TOP -> stays HARD_OBSTACLE with is_live=false.
  {
    ClearanceGrid grid1(params);
    grid1.updateRobotPose(0.0, 0.0, 0.0, 0.3048);
    std::vector<Point3D> beam_only;
    appendFlatSurface(beam_only, 0.35, 0.55, -0.35, 0.35, 0.0, 0.05);
    for (double z = 0.24; z <= 0.42; z += 0.03) {
      beam_only.push_back({0.65, 0.05, z});
    }
    grid1.insertPoints(beam_only, 1.0);
    grid1.classify(1.0);
    bool f1 = false;
    const bool live_high_beam = findIsLive(grid1, 6, 0, f1);
    EXPECT_TRUE(f1);
    EXPECT_FALSE(live_high_beam);
  }

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3048);

  // t=1.0: insert stale Z-drift ghost hits at (0.65, 0.45) in z=[0.10, 0.14]
  std::vector<Point3D> stale_pts = {
    {0.65, 0.45, 0.10}, {0.65, 0.45, 0.12}, {0.65, 0.45, 0.14}
  };
  grid.insertPoints(stale_pts, 1.0);

  // t=1.9: live floor + (2) fresh beam over stale ghost at (0.65, 0.45),
  //        (3) fresh low enemy robot at (0.65, -0.45)
  std::vector<Point3D> live_pts;
  appendFlatSurface(live_pts, 0.35, 0.85, -0.65, 0.65, 0.0, 0.05);
  for (double z = 0.24; z <= 0.42; z += 0.03) {
    live_pts.push_back({0.65, 0.45, z});
  }
  for (double z = 0.08; z <= 0.36; z += 0.03) {
    live_pts.push_back({0.65, -0.45, z});
  }
  grid.insertPoints(live_pts, 1.9);
  grid.classify(1.9);

  bool f2 = false, f3 = false;
  const bool live_stale_ghost = findIsLive(grid, 6, 4, f2);
  const bool live_enemy_robot = findIsLive(grid, 6, -5, f3);
  EXPECT_TRUE(f2);
  EXPECT_FALSE(live_stale_ghost);
  EXPECT_TRUE(f3);
  EXPECT_TRUE(live_enemy_robot);
}

TEST(ClearanceGridTest, SameColumnOverheadHardObstacleWipesLatchOnlyForRealLowBlocker)
{
  // Pass 5 regression: when a previously confirmed LOW_CLEARANCE cell has same-column ground +
  // overhead, real_floor_blocker must check overhead_min_z - surface_z (NOT cluster0_min_z!).
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.low_clearance_latch_time = 10.0;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.2136);
  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.40, 1.20, -0.30, 0.30, 0.0, 0.05);
  for (double z = 0.26; z <= 0.40; z += 0.03) {
    pts.push_back({0.85, 0.05, z});
  }
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);
  ASSERT_EQ(grid.queryCell(0.85, 0.05), CellClass::LOW_CLEARANCE);

  // Now a real enemy robot enters the tunnel cell (fresh hits at z=0.10..0.16 < 0.210):
  // MUST become HARD_OBSTACLE and clear the LOW_CLEARANCE latch!
  std::vector<Point3D> blocker = {
    {0.85, 0.05, 0.10}, {0.85, 0.05, 0.13}, {0.85, 0.05, 0.16}
  };
  grid.insertPoints(blocker, 1.2);
  grid.classify(1.2);
  EXPECT_EQ(grid.queryCell(0.85, 0.05), CellClass::HARD_OBSTACLE);
  // After all bins decay (t=3.0, still < latch_until=11.0), cleared latch must stay UNKNOWN.
  grid.classify(3.0);
  EXPECT_EQ(grid.queryCell(0.85, 0.05), CellClass::UNKNOWN);
}

TEST(ClearanceGridTest, PointLioLargeZJumpShiftsGridFrameWithoutRedSea)
{
  // Reproduces stage2_prior_v6 Leg 3: Point-LIO Z drops -0.51 m during stationary LOWER_CHASSIS
  // (-0.34 -> -0.85) and then rebounds +0.93 m (-0.85 -> +0.08) in 1.5 s.
  // Vertical frame synchronization must keep flat floor FREE (zero red sea) and preserve the
  // confirmed LOW_CLEARANCE overhead beam, while normal 20-deg uphill driving never triggers shift.
  ClearanceParams params;
  params.xy_resolution = 0.10;
  params.z_resolution = 0.02;
  params.decay_time = 1.5;
  params.ground_memory_time = 60.0;
  params.max_ground_thickness = 0.12;
  params.max_step_height = 0.09;
  params.robot_height_high = 0.330;
  params.robot_height_low = 0.205;
  params.clearance_margin_high = 0.030;
  params.clearance_margin_low = 0.005;
  params.min_obstacle_confirm_frames = 1;
  params.min_low_clearance_confirm_frames = 1;
  params.despeckle_isolated_obstacles = false;
  params.allow_floorless_header_guess = false;

  ClearanceGrid grid(params);
  grid.updateRobotPose(0.0, 0.0, -0.34, 0.3048);
  std::vector<Point3D> pts_t1;
  appendFlatSurface(pts_t1, 0.45, 2.20, -0.55, 0.55, -0.34, 0.05);
  for (double z = -0.07; z <= 0.12; z += 0.03) {
    pts_t1.push_back({1.05, 0.05, z});
  }
  grid.insertPoints(pts_t1, 1.0);
  grid.classify(1.0);
  ASSERT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  ASSERT_EQ(grid.queryCell(1.05, 0.05), CellClass::LOW_CLEARANCE);

  // Stationary lift freeze -> unfreeze after -0.51 m Point-LIO Z drop
  grid.setFrozen(true);
  grid.setFrozen(false);
  grid.updateRobotPose(0.0, 0.0, -0.85, 0.2226);
  std::vector<Point3D> pts_t2;
  appendFlatSurface(pts_t2, 0.45, 2.20, -0.55, 0.55, -0.85, 0.05);
  for (double z = -0.58; z <= -0.39; z += 0.03) {
    pts_t2.push_back({1.05, 0.05, z});
  }
  grid.insertPoints(pts_t2, 1.8);
  grid.classify(1.8);
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::LOW_CLEARANCE);

  // Violent +0.93 m Z rebound while nearly stationary -> zero false HARD_OBSTACLE on flat floor!
  grid.updateRobotPose(0.03, 0.0, +0.08, 0.2226);
  std::vector<Point3D> pts_t3;
  appendFlatSurface(pts_t3, 0.45, 2.20, -0.55, 0.55, +0.08, 0.05);
  for (double z = +0.35; z <= +0.54; z += 0.03) {
    pts_t3.push_back({1.05, 0.05, z});
  }
  grid.insertPoints(pts_t3, 2.2);
  grid.classify(2.2);
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.85, 0.25), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.lastStats().total_hard, 0U);
}

TEST(ClearanceGridTest, SingleHitDecayRejectsIsolatedFlyingPixelWhileKeepingRealObstacles)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 5.0;
  p.decay_time = 1.5;
  p.single_hit_decay_time = 0.22;
  p.cluster_z_gap = 0.08;
  p.min_ground_points = 1;
  p.min_obstacle_confirm_frames = 4;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  // Build flat ground patch around (1.5, 0.0) with >=2 pts/cell
  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.0, 2.2, -0.5, 0.5, 0.0, 0.05);
  grid.insertPoints(floor_pts, 1.0);
  grid.insertPoints(floor_pts, 1.05);

  // Inject:
  // 1) Isolated 1-point flying pixel at (1.55, 0.05, +0.14) — should expire after 0.22 s (< 4 frames)
  // 2) Isolated 1-point below-floor ghost at (1.75, 0.05, -0.25) — should expire after 0.22 s
  // 3) Same-scan double-counted flying pixel (velodyne_points + registered_scan, dt=0.01 s) at
  //    (1.35, 0.05, +0.15) — must ALSO expire after 0.22 s!
  // 4) Cross-scan re-observed 2-hit obstacle bin (dt=0.08 s) at (1.55, 0.35, +0.16) — MUST confirm
  // 5) Vertically spanned 1-pt/bin thin vehicle/wall at (1.95, 0.05, +0.12/+0.16/+0.20) — MUST confirm
  grid.insertPoints({{1.55, 0.35, 0.16}}, 0.97);
  grid.insertPoints({{1.35, 0.05, 0.15}}, 1.04);
  std::vector<Point3D> init_pts = {
    {1.55, 0.05, 0.14},
    {1.75, 0.05, -0.25},
    {1.35, 0.05, 0.15},
    {1.55, 0.35, 0.16},
    {1.95, 0.05, 0.12},
    {1.95, 0.05, 0.16},
    {1.95, 0.05, 0.20},
  };
  grid.insertPoints(init_pts, 1.05);

  for (double t : {1.05, 1.15, 1.25, 1.35, 1.45}) {
    grid.insertPoints(floor_pts, t);
    grid.classify(t);
    // Isolated 1-hit & same-scan double-counted flying pixels must NEVER confirm HARD_OBSTACLE!
    EXPECT_NE(grid.queryCell(1.55, 0.05), CellClass::HARD_OBSTACLE) << "at t=" << t;
    EXPECT_NE(grid.queryCell(1.75, 0.05), CellClass::HARD_OBSTACLE) << "at t=" << t;
    EXPECT_NE(grid.queryCell(1.35, 0.05), CellClass::HARD_OBSTACLE) << "at t=" << t;
  }
  // Both real obstacles (cross-scan 2-hit bin & vertically clustered body) MUST confirm HARD_OBSTACLE!
  EXPECT_EQ(grid.queryCell(1.55, 0.35), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.95, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, SensorBlindRadiusRejectsOffCenterDomeGhostsWhileKeepingTunnelWalls)
{
  // Off-center dual Mid-360 mounts sit ~0.207 m from base_footprint (outside 0.34 m self-filter
  // when glass-dome reflections reach 0.15 m around the optical center -> 0.357 m from center!).
  // sensor_blind_radius=0.16 m MUST strip dome ghosts around both optical centers while leaving
  // the real 0.795 m tunnel wall (y = +/-0.40 m, 0.193 m from tilted dome) completely intact!
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 5.0;
  p.self_filter_half_x = 0.34;
  p.self_filter_half_y = 0.34;
  p.sensor_blind_radius = 0.16;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);
  const std::vector<Point3D> sensors = {
    {0.0768, -0.1900, 0.3003},
    {-0.0544, +0.2068, 0.3030},
  };

  std::vector<Point3D> pts;
  appendFlatSurface(pts, -0.6, 0.6, -0.6, 0.6, 0.0, 0.05);
  // Dense dome-ghost returns at 0.145 m outward from tilted optical center -> y = +0.352 m
  // (outside self_filter_half_y=0.34 m, inside spin_clear_half_width=0.40 m!).
  for (int i = 0; i < 8; ++i) {
    pts.push_back({-0.05, +0.352, 0.28 + 0.01 * i});
  }
  // Real 0.795 m tunnel wall at y = +0.42 m (0.213 m from tilted optical center -> MUST keep!).
  for (double z = 0.05; z <= 0.40; z += 0.03) {
    pts.push_back({-0.05, +0.42, z});
  }

  grid.insertPoints(pts, 1.0, &sensors);
  grid.classify(1.0);
  EXPECT_NE(grid.queryCell(-0.05, +0.35), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(-0.05, +0.42), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, TransientSingleScanBurstNeverConfirmsWithDistinctScanGate)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.transient_obstacle_decay_time = 0.30;
  p.transient_decay_max_range = 5.5;
  p.persistent_obstacle_hits = 10;
  p.min_obstacle_confirm_frames = 4;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 0.8, 3.0, -1.0, 1.0, 0.0, 0.05);
  for (int i = 0; i < 4; ++i) {
    grid.insertPoints(floor_pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
  }

  // Single 1-scan thick noise burst at t=1.5 across 2x2 cells, then no further hits.
  std::vector<Point3D> burst = floor_pts;
  for (double x : {1.85, 1.95}) {
    for (double y : {-0.05, 0.05}) {
      for (double z = 0.05; z <= 0.35; z += 0.05) {
        burst.push_back({x, y, z});
      }
    }
  }
  grid.insertPoints(burst, 1.5);
  for (int k = 0; k < 6; ++k) {
    const double t = 1.5 + 0.1 * k;
    if (k > 0) {
      grid.insertPoints(floor_pts, t);
    }
    grid.classify(t);
    EXPECT_NE(grid.queryCell(1.85, 0.05), CellClass::HARD_OBSTACLE) << "Confirmed at t=" << t;
  }
}

TEST(ClearanceGridTest, TransientNearObstacleDecaysFastWhilePersistentWallRetainsFullDecay)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.transient_obstacle_decay_time = 0.30;
  p.transient_decay_max_range = 5.5;
  p.persistent_obstacle_hits = 10;
  p.min_obstacle_confirm_frames = 4;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 0.6, 3.2, -1.2, 1.2, 0.0, 0.05);

  // Build persistent static wall at x=2.55 (12 distinct scans) and young transient blob at x=1.65 (4 scans).
  for (int i = 0; i < 12; ++i) {
    const double t = 1.0 + 0.1 * i;
    std::vector<Point3D> scan = floor_pts;
    for (double y = -0.35; y <= 0.35; y += 0.10) {
      for (double z = 0.05; z <= 0.45; z += 0.05) {
        scan.push_back({2.55, y, z});
      }
    }
    if (i >= 8) {
      for (double y = -0.15; y <= 0.15; y += 0.10) {
        for (double z = 0.05; z <= 0.35; z += 0.05) {
          scan.push_back({1.65, y, z});
        }
      }
    }
    grid.insertPoints(scan, t);
    grid.classify(t);
  }
  ASSERT_EQ(grid.queryCell(2.55, 0.05), CellClass::HARD_OBSTACLE);
  ASSERT_EQ(grid.queryCell(1.65, 0.05), CellClass::HARD_OBSTACLE);

  // 0.40 s later (last obstacle scan at t=2.1 -> age=0.40s > 0.30s, < 1.5s):
  // Young transient near-field blob MUST clear; persistent static wall MUST remain HARD_OBSTACLE!
  grid.insertPoints(floor_pts, 2.5);
  grid.classify(2.5);
  EXPECT_EQ(grid.queryCell(1.65, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(2.55, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, ExactTwoCellOpenIslandDespeckledWithoutErodingThreeCellRobot)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.persistent_obstacle_hits = 10;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = true;
  p.despeckle_two_cell_open_islands = true;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 0.8, 3.2, -1.2, 1.2, 0.0, 0.05);
  for (int i = 0; i < 4; ++i) {
    grid.insertPoints(floor_pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
  }

  std::vector<Point3D> scan = floor_pts;
  // Exact 2-cell open-floor micro-island at (1.55, 0.55) & (1.65, 0.55) -> MUST despeckle!
  for (double x : {1.55, 1.65}) {
    for (double z = 0.05; z <= 0.35; z += 0.05) {
      scan.push_back({x, 0.55, z});
    }
  }
  // 3-cell narrow robot front face (with skirt gap, !cluster0_thick) at y=-0.55, x=1.55..1.75 -> MUST preserve ALL 3!
  for (double x : {1.55, 1.65, 1.75}) {
    scan.push_back({x, -0.55, 0.14});
    scan.push_back({x, -0.55, 0.16});
  }
  grid.insertPoints(scan, 1.5);
  grid.classify(1.5);
  EXPECT_EQ(grid.queryCell(1.55, 0.55), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.65, 0.55), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.55, -0.55), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.65, -0.55), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.75, -0.55), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, FrozenGridPreservesTransientBinsDuringLift)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.transient_obstacle_decay_time = 0.30;
  p.transient_decay_max_range = 5.5;
  p.persistent_obstacle_hits = 10;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  std::vector<Point3D> scan;
  appendFlatSurface(scan, 0.8, 3.0, -1.0, 1.0, 0.0, 0.05);
  for (double y = -0.25; y <= 0.25; y += 0.10) {
    for (double z = 0.05; z <= 0.35; z += 0.05) {
      scan.push_back({1.85, y, z});
    }
  }
  grid.insertPoints(scan, 1.0);
  grid.classify(1.0);
  ASSERT_EQ(grid.queryCell(1.85, 0.05), CellClass::HARD_OBSTACLE);

  // Freeze during 1.0 s lift stroke: young obstacle MUST NOT decay while frozen!
  grid.setFrozen(true);
  grid.classify(2.0);
  EXPECT_EQ(grid.queryCell(1.85, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, ZShiftEpochPurgesDoubleFloorGhostWallImmediatelyOnFreshScan)
{
  // Reproduces post-lift / Point-LIO non-lift Z-jump (+16 cm) double-floor fake-wall burst:
  // Pre-epoch floor at z=0.0 MUST be purged immediately when fresh post-epoch floor at z=+0.16
  // arrives, keeping the entire floor FREE while preserving real post-epoch walls & latched tunnels!
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.z_shift_stale_grace_sec = 0.25;
  p.low_clearance_latch_time = 18.0;
  p.max_ground_thickness = 0.135;
  p.max_step_height = 0.10;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 1;
  p.min_low_clearance_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;
  p.allow_floorless_header_guess = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  // Pre-epoch scan at t=1.0: flat floor z=0.0 + latched LOW_CLEARANCE tunnel beam at (2.45, 0.05).
  std::vector<Point3D> pre_scan;
  appendFlatSurface(pre_scan, 0.5, 3.0, -1.0, 1.0, 0.0, 0.05);
  for (double z = 0.25; z <= 0.42; z += 0.03) {
    pre_scan.push_back({2.45, 0.05, z});
  }
  grid.insertPoints(pre_scan, 1.0);
  grid.classify(1.0);
  ASSERT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  ASSERT_EQ(grid.queryCell(2.45, 0.05), CellClass::LOW_CLEARANCE);

  // Z-reference jumps +0.16 m (below shiftVerticalFrame moving threshold, e.g. post-lift / Z-jump).
  grid.markZShiftEpoch(1.05, true);
  grid.updateRobotPose(0.20, 0.0, 0.16, 0.30);

  // Fresh post-epoch scan at t=1.10 (only 0.10 s after pre-epoch!): floor at z=+0.16 + real wall at x=1.95.
  std::vector<Point3D> post_scan;
  appendFlatSurface(post_scan, 0.5, 3.0, -1.0, 1.0, 0.16, 0.05);
  for (double y = -0.35; y <= 0.35; y += 0.10) {
    for (double z = 0.20; z <= 0.56; z += 0.04) {
      post_scan.push_back({1.95, y, z});
    }
  }
  grid.insertPoints(post_scan, 1.10);
  grid.classify(1.10);

  // Flat floor MUST remain FREE (ZERO double-floor fake wall!), real wall MUST remain HARD_OBSTACLE,
  // and confirmed tunnel beam MUST stay latched LOW_CLEARANCE!
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.25, -0.35), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.95, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(2.45, 0.05), CellClass::LOW_CLEARANCE);
}

TEST(ClearanceGridTest, ZShiftEpochExpiresUntouchedStaleFloorAndInvalidatesPreJumpGroundMemory)
{
  // Ensures untouched pre-epoch floor cells expire after z_shift_stale_grace_sec (0.25 s) AND
  // invalidated pre-jump ground memory (z=0.0) never turns adjacent post-jump floor (z=+0.16)
  // into st_mem fake walls!
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.z_shift_stale_grace_sec = 0.25;
  p.max_step_height = 0.10;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  std::vector<Point3D> pre_scan;
  appendFlatSurface(pre_scan, 0.5, 2.5, -0.8, 0.8, 0.0, 0.05);
  grid.insertPoints(pre_scan, 1.0);
  grid.classify(1.0);
  ASSERT_EQ(grid.queryCell(0.85, 0.05), CellClass::FREE);
  ASSERT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);

  grid.markZShiftEpoch(1.05, true);
  grid.updateRobotPose(0.20, 0.0, 0.16, 0.30);

  // Only rescan x in [1.2, 2.5] at z=+0.16 (leaving x in [0.5, 1.1] untouched in blind spot!).
  std::vector<Point3D> partial_post;
  appendFlatSurface(partial_post, 1.2, 2.5, -0.8, 0.8, 0.16, 0.05);
  grid.insertPoints(partial_post, 1.35);
  grid.classify(1.35);  // now_sec - epoch = 0.30 s > 0.25 s grace

  // Untouched pre-epoch cell (0.85, 0.05) expired cleanly; boundary post-jump floor (1.25, 0.05)
  // MUST be FREE (NOT turned into st_mem HARD_OBSTACLE by old z=0.0 ground memory!).
  EXPECT_EQ(grid.queryCell(0.85, 0.05), CellClass::UNKNOWN);
  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
}

TEST(ClearanceGridTest, MappingCloudHoldsStaticWallWithinRangeWithoutAffectingNavCells)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.mapping_max_range = 3.5;
  p.mapping_wall_hold_sec = 6.0;
  p.max_step_height = 0.10;
  p.min_obstacle_confirm_frames = 2;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  auto addWallScan = [&](double t) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 0.5, 5.0, -0.6, 0.6, 0.0, 0.05);
    // Near wall at x = 2.0 (inside mapping_max_range = 3.5 m)
    for (double y = -0.35; y <= 0.35; y += 0.10) {
      for (double z = 0.04; z <= 0.24; z += 0.04) {
        pts.push_back({2.05, y, z});
      }
    }
    // Far wall at x = 4.5 (outside mapping_max_range = 3.5 m)
    for (double y = -0.35; y <= 0.35; y += 0.10) {
      for (double z = 0.04; z <= 0.40; z += 0.04) {
        pts.push_back({4.55, y, z});
      }
    }
    grid.insertPoints(pts, t);
    grid.classify(t, nullptr, /*emit_mapping_cells=*/true);
  };

  addWallScan(1.0);
  addWallScan(1.5);

  auto hasMappingAt = [&](double tx) {
    for (const auto & mc : grid.mappingCells()) {
      if (std::abs(mc.x - tx) <= 0.12 && std::abs(mc.y) <= 0.12) {
        return true;
      }
    }
    return false;
  };

  // Both walls are HARD_OBSTACLE for nav; only the near wall enters mappingCells().
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(4.55, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_TRUE(hasMappingAt(2.05));
  EXPECT_FALSE(hasMappingAt(4.55));

  // When emit_mapping_cells=false, mappingCells() must stay empty.
  grid.classify(1.5, nullptr, /*emit_mapping_cells=*/false);
  EXPECT_TRUE(grid.mappingCells().empty());

  // After nav decay_time (1.5 s) expires with no hits, nav clears x=2.05 while mapping holds it.
  grid.classify(4.0, nullptr, /*emit_mapping_cells=*/true);
  EXPECT_NE(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_TRUE(hasMappingAt(2.05));

  // After mapping_wall_hold_sec (6.0 s) expires, mapping releases it too.
  grid.classify(8.0, nullptr, /*emit_mapping_cells=*/true);
  EXPECT_FALSE(hasMappingAt(2.05));
}

TEST(ClearanceGridTest, MappingCloudClearsWhenDynamicObstacleMovesAwayAndFloorAppears)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.0;
  p.mapping_max_range = 3.5;
  p.mapping_wall_hold_sec = 6.0;
  p.max_step_height = 0.10;
  p.min_obstacle_confirm_frames = 2;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.30);

  auto insertObstacleFrame = [&](double t) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 0.5, 3.0, -0.6, 0.6, 0.0, 0.05);
    for (double y = -0.25; y <= 0.25; y += 0.10) {
      for (double z = 0.04; z <= 0.40; z += 0.04) {
        pts.push_back({2.05, y, z});
      }
    }
    grid.insertPoints(pts, t);
    grid.classify(t, nullptr, /*emit_mapping_cells=*/true);
  };

  insertObstacleFrame(1.0);
  insertObstacleFrame(1.2);
  auto hasMappingAt205 = [&]() {
    for (const auto & mc : grid.mappingCells()) {
      if (std::abs(mc.x - 2.05) <= 0.12 && std::abs(mc.y) <= 0.12) {
        return true;
      }
    }
    return false;
  };
  ASSERT_TRUE(hasMappingAt205());

  // Obstacle leaves; pure open floor at z=0.0 is observed for 4 frames after obstacle decay.
  for (int k = 0; k < 4; ++k) {
    const double t = 2.5 + 0.15 * k;
    std::vector<Point3D> floor_only;
    appendFlatSurface(floor_only, 0.5, 3.0, -0.6, 0.6, 0.0, 0.05);
    grid.insertPoints(floor_only, t);
    grid.classify(t, nullptr, /*emit_mapping_cells=*/true);
  }
  EXPECT_FALSE(hasMappingAt205());
}

TEST(ClearanceGridTest, LoweredLidarOpticalProofRejectsWallOccludedBehindTunnelWall)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.allow_floorless_header_guess = false;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  // Robot lowered at BOTTOM (lidar_z_offset = 0.218 m < 0.26 m)
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.218);

  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.4, 0.9, -0.6, 0.6, 0.0, 0.05);
  // Solid floor-standing tunnel wall at x = 1.05 m (z = 0.02..0.38 m)
  for (double y = -0.35; y <= 0.35; y += 0.10) {
    for (double z = 0.02; z <= 0.38; z += 0.04) {
      pts.push_back({1.05, y, z});
    }
  }
  // Occluded solid outer wall top at x = 1.25 m (no visible floor hits beneath z = 0.24 m)
  for (double y = -0.35; y <= 0.35; y += 0.10) {
    for (double z = 0.24; z <= 0.40; z += 0.04) {
      pts.push_back({1.25, y, z});
    }
  }
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(1.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.25, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, RealTunnelBeamStillConfirmsAfterCleanFloorSeenFirstAndStaleLatchClearsWhenEmpty)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.low_clearance_latch_time = 18.0;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 1;
  p.min_low_clearance_confirm_frames = 3;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.open_sky_clear_frames = 5;
  p.despeckle_isolated_obstacles = true;
  p.despeckle_two_cell_open_islands = true;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  // Observe clean open floor at x=2.0 m for 5 frames in TOP posture FIRST.
  // Must NOT permanently poison real tunnel cells!
  for (int i = 0; i < 5; ++i) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.5, 2.5, -0.5, 0.5, 0.0, 0.05);
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
  }
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);

  // Now scan a 0.80 m wide real tunnel with flanking solid walls (y = +-0.45) and 0.25 m beam
  // across y in [-0.35, +0.35] on 3 distinct scans.
  for (int i = 0; i < 3; ++i) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.5, 2.5, -0.5, 0.5, 0.0, 0.05);
    for (int yi = -3; yi <= 4; ++yi) {
      const double y = -0.05 + 0.10 * yi;
      pts.push_back({2.05, y, 0.25});
      pts.push_back({2.05, y, 0.30});
      pts.push_back({2.05, y, 0.35});
    }
    for (double z = 0.05; z <= 0.42; z += 0.05) {
      pts.push_back({2.05, -0.45, z});
      pts.push_back({2.05, 0.45, z});
    }
    grid.insertPoints(pts, 1.5 + 0.1 * i);
    grid.classify(1.5 + 0.1 * i);
  }
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(2.05, -0.15), CellClass::LOW_CLEARANCE);

  // While overhead bins remain live (t = 3.2 <= 1.7 + 1.5), latch holds.
  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.5, 2.5, -0.5, 0.5, 0.0, 0.05);
  grid.insertPoints(floor_pts, 3.2);
  grid.classify(3.2);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::LOW_CLEARANCE);

  // After beam bins decay (t > 1.7 + 1.5 = 3.2), 5 pure clean-floor frames clear the stale latch
  // well before low_clearance_latch_time = 18.0 s.
  for (int i = 0; i < 5; ++i) {
    grid.insertPoints(floor_pts, 3.3 + 0.1 * i);
    grid.classify(3.3 + 0.1 * i);
  }
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);
}

TEST(ClearanceGridTest, IsolatedDynamicRobotOverhangAndSingleScanGrazeNeverConfirmLowClearance)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.low_clearance_latch_time = 18.0;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 2;
  p.min_low_clearance_confirm_frames = 3;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.open_sky_clear_frames = 5;
  p.despeckle_isolated_obstacles = true;
  p.despeckle_two_cell_open_islands = true;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.5, 2.5, -0.5, 0.5, 0.0, 0.05);

  // (a) 2-cell dynamic robot turret/armor overhang scanned over clean floor for 4 frames
  // becomes HARD_OBSTACLE, NEVER LOW_CLEARANCE.
  for (int i = 0; i < 4; ++i) {
    std::vector<Point3D> pts = floor_pts;
    for (int j = 0; j < 4; ++j) {
      pts.push_back({2.05, 0.05, 0.25 + 0.02 * j});
      pts.push_back({2.05, 0.15, 0.25 + 0.02 * j});
    }
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
  }
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(2.05, 0.15), CellClass::HARD_OBSTACLE);

  // (b) 5-cell wide single-scan grazing burst at t=1.0 followed by floor-only scans at t=1.1..1.4
  // must NEVER confirm LOW_CLEARANCE.
  grid.reset();
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);
  {
    std::vector<Point3D> pts = floor_pts;
    for (int yi = -2; yi <= 2; ++yi) {
      const double y = 0.05 + 0.10 * yi;
      pts.push_back({2.05, y, 0.25});
      pts.push_back({2.05, y, 0.31});
    }
    grid.insertPoints(pts, 1.0);
    grid.classify(1.0);
    EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);
  }
  for (int i = 1; i <= 4; ++i) {
    grid.insertPoints(floor_pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
    EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);
  }

  // (c) 5-cell-wide spinning robot chassis with 5-cell-wide cantilevered turret rim immediately
  // adjacent plus a 1-cell protruding barrel tip: ALL overhang & tip cells become HARD_OBSTACLE,
  // NEVER LOW_CLEARANCE.
  grid.reset();
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);
  for (int i = 0; i < 4; ++i) {
    std::vector<Point3D> pts = floor_pts;
    for (int yi = -1; yi <= 3; ++yi) {
      const double y = -0.05 + 0.10 * yi;
      for (double z = 0.04; z <= 0.34; z += 0.06) {
        pts.push_back({2.15, y, z});
      }
      for (int j = 0; j < 4; ++j) {
        pts.push_back({2.05, y, 0.25 + 0.02 * j});
      }
    }
    for (int j = 0; j < 4; ++j) {
      pts.push_back({1.95, 0.05, 0.25 + 0.02 * j});
    }
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
  }
  for (int yi = -1; yi <= 3; ++yi) {
    const double y = -0.05 + 0.10 * yi;
    EXPECT_EQ(grid.queryCell(2.05, y), CellClass::HARD_OBSTACLE);
  }
  EXPECT_EQ(grid.queryCell(1.95, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, TallNearFieldDynamicBodyConfirmsInTwoFramesWhileThinNoiseTakesFour)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.max_ground_thickness = 0.135;
  p.min_obstacle_confirm_frames = 4;
  p.min_tall_obstacle_confirm_frames = 2;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  auto pushFrame = [&](double t) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.2, 2.8, -0.8, 0.8, 0.0, 0.05);
    // Tall dense robot body at (2.05, 0.05): span 0.30 m >= 0.22 m, 6 pts >= 4
    for (int j = 0; j < 6; ++j) {
      pts.push_back({2.05, 0.05, 0.04 + 0.06 * j});
    }
    // Thin low noise/curb-like blob at (2.05, -0.45): span 0.16 m < 0.22 m
    pts.push_back({2.05, -0.45, 0.04});
    pts.push_back({2.05, -0.45, 0.12});
    pts.push_back({2.05, -0.45, 0.20});
    grid.insertPoints(pts, t);
    grid.classify(t);
  };

  pushFrame(1.0);
  EXPECT_NE(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_NE(grid.queryCell(2.05, -0.45), CellClass::HARD_OBSTACLE);

  pushFrame(1.1);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_NE(grid.queryCell(2.05, -0.45), CellClass::HARD_OBSTACLE);

  pushFrame(1.2);
  pushFrame(1.3);
  EXPECT_EQ(grid.queryCell(2.05, -0.45), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, DepartedPersistentDynamicObstacleClearsQuicklyWhenCleanFloorReturns)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.transient_obstacle_decay_time = 0.30;
  p.persistent_obstacle_hits = 5;
  p.min_obstacle_confirm_frames = 2;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  // Establish ground memory first
  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.5, 2.5, -0.5, 0.5, 0.0, 0.05);
  grid.insertPoints(floor_pts, 0.9);
  grid.classify(0.9);

  // Stationary robot sits at (2.05, 0.05) for 6 scans (> persistent_obstacle_hits=5)
  for (int i = 0; i < 6; ++i) {
    std::vector<Point3D> pts = floor_pts;
    for (int j = 0; j < 5; ++j) {
      pts.push_back({2.05, 0.05, 0.06 + 0.06 * j});
    }
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i);
  }
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);

  // Robot drives away; only clean flat floor hits (2.05, 0.05) for 0.40s (> 0.30s, << 1.50s)
  for (int i = 0; i < 4; ++i) {
    grid.insertPoints(floor_pts, 1.6 + 0.1 * i);
    grid.classify(1.6 + 0.1 * i);
  }
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);
}

TEST(ClearanceGridTest, PriorOpenFloorMultiCellVehicleConfirmsInOneFrameWhileNoiseAndNearWallStillTakeFour)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.max_ground_thickness = 0.135;
  p.min_obstacle_confirm_frames = 4;
  p.min_tall_obstacle_confirm_frames = 2;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;
  p.prior_open_floor_fast_dynamic = true;

  auto is_open_floor = [](double x, double y) {
    return x >= 1.5 && x <= 2.6 && y >= -0.6 && y <= 0.6;
  };

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  auto pushFrame = [&](double t) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.2, 3.0, -1.5, 1.5, 0.0, 0.05);
    // 1) 3-cell tall dense vehicle strictly inside prior open floor at (2.05, -0.05..0.15)
    for (int yi = -1; yi <= 1; ++yi) {
      for (int j = 0; j < 5; ++j) {
        pts.push_back({2.05, 0.05 + 0.10 * yi, 0.05 + 0.07 * j});
      }
    }
    // 2) Single-cell tall outlier inside prior open floor at (2.05, -0.45)
    for (int j = 0; j < 5; ++j) {
      pts.push_back({2.05, -0.45, 0.05 + 0.07 * j});
    }
    // 3) 3-cell tall body outside prior open floor (near static wall) at (2.05, 1.05..1.25)
    for (int yi = -1; yi <= 1; ++yi) {
      for (int j = 0; j < 5; ++j) {
        pts.push_back({2.05, 1.15 + 0.10 * yi, 0.05 + 0.07 * j});
      }
    }
    grid.insertPoints(pts, t);
    grid.classify(t, nullptr, false, is_open_floor);
  };

  // Frame 1: multi-cell vehicle in prior open floor confirms immediately!
  // Single-cell outlier & near-wall body do NOT confirm yet.
  pushFrame(1.0);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_NE(grid.queryCell(2.05, -0.45), CellClass::HARD_OBSTACLE);
  EXPECT_NE(grid.queryCell(2.05, 1.15), CellClass::HARD_OBSTACLE);

  // Frame 2: single-cell outlier & near-wall body confirm on tall 2-frame gate (without prior-open-floor).
  pushFrame(1.1);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(2.05, -0.45), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(2.05, 1.15), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, PriorOpenFloorDepartedVehicleClearsInTwoScansWithoutSingleGapFlicker)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.transient_obstacle_decay_time = 0.30;
  p.persistent_obstacle_hits = 5;
  p.min_obstacle_confirm_frames = 2;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;
  p.prior_open_floor_fast_dynamic = true;

  auto is_open_floor = [](double x, double y) {
    return x >= 1.5 && x <= 2.5 && y >= -0.5 && y <= 0.5;
  };

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.2, 2.8, -1.5, 1.5, 0.0, 0.05);

  // Build persistent vehicle inside prior open floor AND static wall outside prior open floor.
  for (int i = 0; i < 6; ++i) {
    std::vector<Point3D> pts = floor_pts;
    for (int yi = -1; yi <= 1; ++yi) {
      for (int j = 0; j < 5; ++j) {
        pts.push_back({2.05, 0.05 + 0.10 * yi, 0.06 + 0.06 * j});
        pts.push_back({2.05, 1.15 + 0.10 * yi, 0.06 + 0.06 * j});
      }
    }
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i, nullptr, false, is_open_floor);
  }
  ASSERT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  ASSERT_EQ(grid.queryCell(2.05, 1.15), CellClass::HARD_OBSTACLE);

  // First clean-floor scan (age = 0.10s, single-scan Mid-360 petal miss): MUST stay HARD_OBSTACLE!
  grid.insertPoints(floor_pts, 1.6);
  grid.classify(1.6, nullptr, false, is_open_floor);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(2.05, 1.15), CellClass::HARD_OBSTACLE);

  // Second consecutive clean-floor scan (age = 0.20s << transient_obstacle_decay_time 0.30s):
  // Open-floor vehicle clears cleanly; static wall outside open floor stays HARD_OBSTACLE!
  grid.insertPoints(floor_pts, 1.7);
  grid.classify(1.7, nullptr, false, is_open_floor);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::FREE);
  EXPECT_EQ(grid.queryCell(2.05, 1.15), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, PriorOpenFloorVehicleOverhangNeverConfirmsLowClearanceWhileFlankedTunnelDoes)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 8.0;
  p.decay_time = 1.5;
  p.low_clearance_latch_time = 18.0;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 2;
  p.min_low_clearance_confirm_frames = 3;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.max_suspended_overhead_range = 6.0;
  p.despeckle_isolated_obstacles = true;
  p.despeckle_two_cell_open_islands = true;

  // Open arena with a 0.90 m flanked tunnel (walls at |y| >= 0.45 for x in [1.8, 2.6],
  // eroded open floor |y| < 0.20 inside tunnel and wide open floor everywhere around x in [3.5, 5.0]).
  auto is_open_floor = [](double x, double y) {
    if (x >= 1.7 && x <= 2.7) {
      return std::abs(y) < 0.20;
    }
    return x >= 0.5 && x <= 5.5 && std::abs(y) <= 2.5;
  };

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.5, 2.9, -0.8, 0.8, 0.0, 0.05);
  appendFlatSurface(floor_pts, 3.5, 4.7, -0.8, 0.8, 0.0, 0.05);

  for (int i = 0; i < 4; ++i) {
    std::vector<Point3D> pts = floor_pts;
    // Real flanked tunnel beam at x in [2.05, 2.35], y in [-0.15, 0.15], z in [0.25, 0.31]
    for (double x = 2.05; x <= 2.36; x += 0.10) {
      for (double y = -0.15; y <= 0.16; y += 0.10) {
        for (int j = 0; j < 4; ++j) {
          pts.push_back({x, y, 0.25 + 0.02 * j});
        }
      }
    }
    // Wide 4x4 open-field vehicle turret overhang at x in [3.85, 4.15], y in [-0.15, 0.15]
    for (double x = 3.85; x <= 4.16; x += 0.10) {
      for (double y = -0.15; y <= 0.16; y += 0.10) {
        for (int j = 0; j < 4; ++j) {
          pts.push_back({x, y, 0.25 + 0.02 * j});
        }
      }
    }
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i, nullptr, false, is_open_floor);
  }

  for (double x = 2.05; x <= 2.36; x += 0.10) {
    for (double y = -0.15; y <= 0.16; y += 0.10) {
      EXPECT_EQ(grid.queryCell(x, y), CellClass::LOW_CLEARANCE);
    }
  }
  for (double x = 3.85; x <= 4.16; x += 0.10) {
    for (double y = -0.15; y <= 0.16; y += 0.10) {
      EXPECT_EQ(grid.queryCell(x, y), CellClass::HARD_OBSTACLE);
    }
  }
}

TEST(ClearanceGridTest, PriorOpenFloorUnmappedStaticTunnelWithLiveWallConfirmsWhileVehicleRimRejects)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 8.0;
  p.decay_time = 1.5;
  p.low_clearance_latch_time = 18.0;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 4;
  p.min_low_clearance_confirm_frames = 3;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.max_suspended_overhead_range = 6.0;
  p.despeckle_isolated_obstacles = true;
  p.despeckle_two_cell_open_islands = true;

  // Simulate a SLAM-built prior 2D map where thin wooden tunnel walls were NOT stamped into the
  // PGM, so `is_prior_open_floor` returns true across the entire test region.
  auto is_open_floor = [](double x, double y) {
    return x >= 0.5 && x <= 5.5 && std::abs(y) <= 2.5;
  };

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.3003);

  std::vector<Point3D> floor_pts;
  appendFlatSurface(floor_pts, 1.4, 4.6, -1.2, 1.2, 0.0, 0.05);

  // Feed 8 scans (0.8 s):
  // 1) Unmapped static wooden tunnel at x in [2.05, 2.35], y in [-0.15, 0.25] (z=0.28 m beam)
  //    flanked by a real static wooden side wall at y = +0.45, x in [1.95, 2.45] (z=0.05..0.40 m).
  // 2) Stationary compact enemy vehicle at x in [3.85, 4.05], y in [-0.05, 0.15] (solid chassis)
  //    with a 1-cell overhanging turret rim at x = 3.75, y in [-0.05, 0.15] (z=0.26 m).
  for (int i = 0; i < 8; ++i) {
    std::vector<Point3D> pts = floor_pts;
    // Unmapped static tunnel roof
    for (double x = 2.05; x <= 2.36; x += 0.10) {
      for (double y = -0.15; y <= 0.26; y += 0.10) {
        for (int j = 0; j < 4; ++j) {
          pts.push_back({x, y, 0.27 + 0.02 * j});
        }
      }
    }
    // Live static wooden side wall flanking the tunnel
    for (double x = 1.95; x <= 2.46; x += 0.10) {
      for (double z = 0.05; z <= 0.41; z += 0.05) {
        pts.push_back({x, 0.45, z});
      }
    }
    // Stationary enemy vehicle solid chassis + 1-cell overhanging turret rim
    for (double x = 3.85; x <= 4.06; x += 0.10) {
      for (double y = -0.05; y <= 0.16; y += 0.10) {
        for (double z = 0.05; z <= 0.35; z += 0.05) {
          pts.push_back({x, y, z});
        }
      }
    }
    for (double y = -0.05; y <= 0.16; y += 0.10) {
      for (int j = 0; j < 4; ++j) {
        pts.push_back({3.75, y, 0.26 + 0.02 * j});
      }
    }
    grid.insertPoints(pts, 1.0 + 0.1 * i);
    grid.classify(1.0 + 0.1 * i, nullptr, false, is_open_floor);
  }

  // Real unmapped static tunnel opening MUST confirm as LOW_CLEARANCE once its side wall confirms.
  for (double x = 2.05; x <= 2.36; x += 0.10) {
    for (double y = -0.15; y <= 0.26; y += 0.10) {
      EXPECT_EQ(grid.queryCell(x, y), CellClass::LOW_CLEARANCE);
    }
  }
  // Stationary enemy vehicle overhang rim MUST remain HARD_OBSTACLE.
  for (double y = -0.05; y <= 0.16; y += 0.10) {
    EXPECT_EQ(grid.queryCell(3.75, y), CellClass::HARD_OBSTACLE);
  }
}

TEST(ClearanceGridTest, SubFloorMirrorReflectionDoesNotCorruptFlatFloorOrNeighbors)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.max_ground_thickness = 0.135;
  p.max_step_height = 0.10;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 1;
  p.min_low_clearance_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  // (a) Same-column sub-floor mirror ghost at -0.14 m under flat floor 0.0 m stays FREE.
  // (b) Isolated 1-point sub-floor ghost at -0.18 m does NOT turn 8 surrounding floor cells red.
  {
    ClearanceGrid grid(p);
    grid.updateRobotPose(0.0, 0.0, 0.0, 0.2434);
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.0, 2.5, -1.0, 1.0, 0.0, 0.05);
    // (a) Sub-floor ghost under valid floor cell (1.55, 0.05) (2 pts < floor pts in same cell)
    pts.push_back({1.55, 0.05, -0.14});
    pts.push_back({1.55, 0.05, -0.14});
    // (b) Isolated 1-point sub-floor ghost cell at (2.05, 0.05) (no floor point in that cell)
    std::vector<Point3D> filtered;
    for (const auto & pt : pts) {
      if (std::abs(pt.x - 2.05) < 0.05 && std::abs(pt.y - 0.05) < 0.05) {
        continue;
      }
      filtered.push_back(pt);
    }
    filtered.push_back({2.05, 0.05, -0.18});

    grid.insertPoints(filtered, 1.0);
    grid.classify(1.0);

    EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::FREE);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        EXPECT_EQ(grid.queryCell(2.05 + 0.10 * dx, 0.05 + 0.10 * dy), CellClass::FREE);
      }
    }
  }

  // (c) Genuine sunken tunnel (floor = 0.0, beam = +0.24, robot on +0.22 m highland -> gap = 0.24 >= h_req_low)
  //     MUST NOT be pruned and still classifies as LOW_CLEARANCE (not FREE).
  {
    ClearanceGrid grid(p);
    grid.updateRobotPose(0.0, 0.0, 0.22, 0.2434);
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.2, 2.4, -0.6, 0.6, 0.0, 0.05);
    for (double x = 1.65; x <= 1.96; x += 0.10) {
      for (double y = -0.25; y <= 0.26; y += 0.10) {
        for (int k = 0; k < 4; ++k) {
          pts.push_back({x, y, 0.24 + 0.01 * k});
        }
      }
    }
    grid.insertPoints(pts, 1.0);
    grid.classify(1.0);
    EXPECT_EQ(grid.queryCell(1.75, 0.05), CellClass::LOW_CLEARANCE);
  }
}

TEST(ClearanceGridTest, PriorOpenFloorFastConfirmFramesConfigurable)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.max_ground_thickness = 0.135;
  p.min_obstacle_confirm_frames = 5;
  p.min_tall_obstacle_confirm_frames = 3;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.04;
  p.despeckle_isolated_obstacles = false;
  p.prior_open_floor_fast_dynamic = true;
  p.prior_open_floor_fast_confirm_frames = 2;

  auto is_open_floor = [](double x, double y) {
    return x >= 1.5 && x <= 2.6 && y >= -0.6 && y <= 0.6;
  };

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.2434);

  auto pushFrame = [&](double t) {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 1.2, 3.0, -1.5, 1.5, 0.0, 0.05);
    for (int yi = -1; yi <= 1; ++yi) {
      for (int j = 0; j < 5; ++j) {
        pts.push_back({2.05, 0.05 + 0.10 * yi, 0.05 + 0.07 * j});
      }
    }
    grid.insertPoints(pts, t);
    grid.classify(t, nullptr, false, is_open_floor);
  };

  // Frame 1: held back by prior_open_floor_fast_confirm_frames = 2
  pushFrame(1.0);
  EXPECT_NE(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);

  // Frame 2: confirmed cleanly (earlier than min_tall_obstacle_confirm_frames = 3)
  pushFrame(1.1);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, RealRobotTopOffsetDoesNotTriggerLoweredOpticalProof)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.max_ground_thickness = 0.135;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;
  p.min_obstacle_confirm_frames = 1;
  p.min_low_clearance_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;
  p.allow_floorless_header_guess = false;
  p.lidar_z_offset_high = 0.2434;

  auto buildWall = []() {
    std::vector<Point3D> pts;
    appendFlatSurface(pts, 0.35, 0.95, -0.45, 0.45, 0.0, 0.05);
    // Floor-less close wall starting at +0.26 m (above both 0.2434 and 0.1540)
    for (double y = -0.15; y <= 0.16; y += 0.10) {
      for (int k = 0; k < 4; ++k) {
        pts.push_back({1.25, y, 0.26 + 0.04 * k});
      }
    }
    return pts;
  };

  // At real-robot TOP (0.2434 == lidar_z_offset_high) -> MUST stay HARD_OBSTACLE
  {
    ClearanceGrid grid_top(p);
    grid_top.updateRobotPose(0.0, 0.0, 0.0, 0.2434);
    grid_top.insertPoints(buildWall(), 1.0);
    grid_top.classify(1.0);
    EXPECT_EQ(grid_top.queryCell(1.25, 0.05), CellClass::HARD_OBSTACLE);
  }
  // At real-robot BOTTOM (0.1540 < 0.2434 - 0.03) -> upward optical proof marks LOW_CLEARANCE
  {
    ClearanceGrid grid_bot(p);
    grid_bot.updateRobotPose(0.0, 0.0, 0.0, 0.1540);
    grid_bot.insertPoints(buildWall(), 1.0);
    grid_bot.classify(1.0);
    EXPECT_EQ(grid_bot.queryCell(1.25, 0.05), CellClass::LOW_CLEARANCE);
  }
}

TEST(ClearanceGridTest, SteepSlopeHardObstacleConfirmsWithDistinctScanConfirm)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.max_ground_thickness = 0.135;
  p.max_traversable_slope_deg = 30.0;
  p.max_step_height = 0.10;
  p.min_obstacle_confirm_frames = 2;
  p.require_distinct_scan_confirm = true;
  p.confirm_min_scan_dt = 0.065;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.2434);

  auto pushSteepRamp = [&](double t) {
    std::vector<Point3D> pts;
    // Uniform 40 deg ramp over x in [1.0, 2.2], y in [-0.6, 0.6]
    const double tan40 = std::tan(40.0 * M_PI / 180.0);
    for (double x = 1.0; x <= 2.2; x += 0.05) {
      for (double y = -0.6; y <= 0.6; y += 0.05) {
        pts.push_back({x, y, (x - 1.0) * tan40});
      }
    }
    grid.insertPoints(pts, t);
    grid.classify(t);
  };

  pushSteepRamp(1.0);
  pushSteepRamp(1.1);
  EXPECT_EQ(grid.queryCell(1.55, 0.05), CellClass::HARD_OBSTACLE);
}

TEST(ClearanceGridTest, SameScanExtraCloudOffsetExpiresUnderSingleHitDecay)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 6.0;
  p.decay_time = 1.5;
  p.single_hit_decay_time = 0.22;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.2434);

  // Same physical scan inserted at t0+0.05 (extra_cloud) and t0+0.10 (registered_scan)
  grid.insertPoints({{2.05, 0.05, 0.30}}, 1.05);
  grid.insertPoints({{2.05, 0.05, 0.30}}, 1.10);
  grid.classify(1.40);
  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::UNKNOWN);
}

TEST(ClearanceGridTest, HighIndoorCeilingFloorlessBecomesUnknownNotHardObstacle)
{
  ClearanceParams p;
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 10.0;
  p.decay_time = 2.0;
  p.max_rel_z = 3.5;
  p.ceiling_ignore_rel_z = 1.15;
  p.max_suspended_overhead_range = 3.8;
  p.allow_floorless_header_guess = false;
  p.min_obstacle_confirm_frames = 1;
  p.min_low_clearance_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;
  p.robot_height_high = 0.330;
  p.robot_height_low = 0.205;
  p.clearance_margin_high = 0.030;
  p.clearance_margin_low = 0.005;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, 0.2434);

  // First scan: build ground memory around (2.0, -0.5) at z = 0.0
  {
    std::vector<Point3D> init_pts;
    appendFlatSurface(init_pts, 1.5, 2.5, -1.0, 0.0, 0.0);
    grid.insertPoints(init_pts, 0.0);
    grid.classify(0.0);
  }

  // Later scan (after floor decayed in (2.0, -0.5) so only ground memory remains):
  // - open floor around robot and beneath a low tunnel beam at x in [1.0, 1.3], y in [-0.3, 0.3]
  // - real floor-standing wall at x = 3.05, y in [-0.4, 0.4], z in [0.0, 1.0]
  // - floor-less flat & thick ceiling patches at r = 2.0 m (with and without ground memory)
  // - floor-less flat & thick ceiling patches at r = 5.0 m (> max_suspended_overhead_range)
  std::vector<Point3D> pts;
  appendFlatSurface(pts, 0.5, 3.2, -0.4, 0.4, 0.0);
  // Real low tunnel beam at z = 0.26 m above floor z = 0.0
  appendFlatSurface(pts, 1.0, 1.3, -0.3, 0.3, 0.26);
  // Real floor-standing wall
  appendVerticalWallY(pts, 3.05, -0.4, 0.4, 0.0, 1.0);
  // Ceiling patch WITH ground memory (r ~= 2.0 m): flat + thick
  appendFlatSurface(pts, 1.8, 2.2, -0.8, -0.5, 3.02);
  appendVerticalWallY(pts, 2.05, -0.8, -0.5, 2.90, 3.15);
  // Ceiling patch WITHOUT ground memory (r ~= 2.0 m): flat + thick
  appendFlatSurface(pts, 1.8, 2.2, 0.8, 1.2, 3.02);
  appendVerticalWallY(pts, 2.05, 0.8, 1.2, 2.90, 3.15);
  // Far ceiling patch (> max_suspended_overhead_range = 3.8 m): flat + thick
  appendFlatSurface(pts, 4.8, 5.2, -0.3, 0.3, 3.02);
  appendVerticalWallY(pts, 5.05, -0.3, 0.3, 2.90, 3.15);

  grid.insertPoints(pts, 3.0);
  grid.classify(3.0);

  EXPECT_EQ(grid.queryCell(3.05, 0.05), CellClass::HARD_OBSTACLE);
  EXPECT_EQ(grid.queryCell(1.15, 0.05), CellClass::LOW_CLEARANCE);
  EXPECT_EQ(grid.queryCell(1.85, -0.65), CellClass::UNKNOWN);
  EXPECT_EQ(grid.queryCell(2.05, -0.65), CellClass::UNKNOWN);
  EXPECT_EQ(grid.queryCell(1.85, 0.95), CellClass::UNKNOWN);
  EXPECT_EQ(grid.queryCell(2.05, 0.95), CellClass::UNKNOWN);
  EXPECT_EQ(grid.queryCell(4.85, 0.05), CellClass::UNKNOWN);
  EXPECT_EQ(grid.queryCell(5.05, 0.05), CellClass::UNKNOWN);
}

TEST(ClearanceGridTest, HighIndoorCeilingGuardDisabledByDefaultKeepsLegacyBehavior)
{
  ClearanceParams p;
  EXPECT_DOUBLE_EQ(p.ceiling_ignore_rel_z, 0.0);
  p.xy_resolution = 0.10;
  p.z_resolution = 0.02;
  p.grid_radius = 10.0;
  p.max_rel_z = 3.5;
  p.max_suspended_overhead_range = 3.8;
  p.allow_floorless_header_guess = false;
  p.min_obstacle_confirm_frames = 1;
  p.despeckle_isolated_obstacles = false;

  ClearanceGrid grid(p);
  grid.updateRobotPose(0.0, 0.0, 0.0, p.lidar_z_offset_high);

  std::vector<Point3D> pts;
  appendVerticalWallY(pts, 2.05, -0.4, 0.4, 1.50, 2.00);
  grid.insertPoints(pts, 1.0);
  grid.classify(1.0);

  EXPECT_EQ(grid.queryCell(2.05, 0.05), CellClass::HARD_OBSTACLE);
}
