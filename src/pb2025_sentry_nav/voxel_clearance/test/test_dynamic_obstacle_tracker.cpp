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

#include "voxel_clearance/dynamic_obstacle_tracker.hpp"

using voxel_clearance::CellClass;
using voxel_clearance::ClassifiedCell;
using voxel_clearance::DynamicObstacleTracker;
using voxel_clearance::DynamicTrackerParams;

namespace
{

constexpr double kRes = 0.10;

std::vector<ClassifiedCell> makeRobotCells(double cx, double cy, int half_w = 2, int half_h = 2)
{
  std::vector<ClassifiedCell> out;
  const int cix = static_cast<int>(std::floor(cx / kRes));
  const int ciy = static_cast<int>(std::floor(cy / kRes));
  for (int dy = -half_h; dy <= half_h; ++dy) {
    for (int dx = -half_w; dx <= half_w; ++dx) {
      ClassifiedCell c;
      c.world_ix = cix + dx;
      c.world_iy = ciy + dy;
      c.x = (static_cast<double>(c.world_ix) + 0.5) * kRes;
      c.y = (static_cast<double>(c.world_iy) + 0.5) * kRes;
      c.is_live = true;
      c.is_dynamic_candidate = true;
      c.classification = CellClass::HARD_OBSTACLE;
      out.push_back(c);
    }
  }
  return out;
}

std::vector<ClassifiedCell> makeFrontArcCells(
  double cx, double cy, double robot_x, double robot_y, double radius_m)
{
  std::vector<ClassifiedCell> out;
  const double base_ang = std::atan2(robot_y - cy, robot_x - cx);
  // Sample front hemisphere facing ego robot, intentionally skewed asymmetrically to one side.
  for (int k = -4; k <= 2; ++k) {
    const double ang = base_ang + 0.22 * static_cast<double>(k);
    const double px = cx + radius_m * std::cos(ang);
    const double py = cy + radius_m * std::sin(ang);
    ClassifiedCell c;
    c.world_ix = static_cast<int>(std::floor(px / kRes));
    c.world_iy = static_cast<int>(std::floor(py / kRes));
    c.x = (static_cast<double>(c.world_ix) + 0.5) * kRes;
    c.y = (static_cast<double>(c.world_iy) + 0.5) * kRes;
    c.is_live = true;
    c.is_dynamic_candidate = true;
    c.classification = CellClass::HARD_OBSTACLE;
    out.push_back(c);
  }
  return out;
}

}  // namespace

TEST(DynamicObstacleTrackerTest, SpinningStationaryRobotWobbleProducesZeroPrediction)
{
  DynamicObstacleTracker tracker;
  for (int i = 0; i < 15; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double ang = 3.14 * t;
    const double cx = 2.0 + 0.08 * std::cos(ang);
    const double cy = 0.0 + 0.08 * std::sin(ang);
    const auto cells = makeRobotCells(cx, cy, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
    EXPECT_TRUE(tracker.softCells().empty()) << "frame=" << i;
    for (const auto & tr : tracker.tracks()) {
      EXPECT_FALSE(tr.prediction_valid) << "frame=" << i;
    }
  }
}

TEST(DynamicObstacleTrackerTest, SlowCreepingRobotBelowDeadbandProducesZeroPrediction)
{
  DynamicObstacleTracker tracker;
  for (int i = 0; i < 12; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double cx = 2.5 - 0.20 * (0.1 * i);  // 0.20 m/s < 0.35 m/s deadband
    const auto cells = makeRobotCells(cx, 0.0, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
    EXPECT_TRUE(tracker.softCells().empty());
    for (const auto & tr : tracker.tracks()) {
      EXPECT_FALSE(tr.prediction_valid);
    }
  }
}

TEST(DynamicObstacleTrackerTest, CrowdedMergedTwoRobotClusterSuppressesPrediction)
{
  DynamicObstacleTracker tracker;
  // First establish a normal approaching track for 7 frames.
  for (int i = 0; i < 7; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double cx = 3.0 - 0.8 * (0.1 * i);
    const auto cells = makeRobotCells(cx, 0.0, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
  }
  ASSERT_FALSE(tracker.tracks().empty());

  // Now two robots merge into a 1.10 m wide cluster (> max_cluster_extent_m 0.90 m).
  const auto merged_cells = makeRobotCells(2.4, 0.0, 5, 2);
  tracker.update(1.7, 0.0, 0.0, 0.0, 0.0, merged_cells);
  EXPECT_GE(tracker.lastStats().rejected_merged, 1U);
  EXPECT_TRUE(tracker.softCells().empty());
  for (const auto & tr : tracker.tracks()) {
    EXPECT_FALSE(tr.prediction_valid);
  }
}

TEST(DynamicObstacleTrackerTest, RecedingFarRobotIsSuppressedByTtcGate)
{
  DynamicObstacleTracker tracker;
  for (int i = 0; i < 8; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double cx = 2.2 + 1.2 * (0.1 * i);  // receding straight away at 1.2 m/s
    const auto cells = makeRobotCells(cx, 0.0, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
  }
  EXPECT_GE(tracker.lastStats().suppressed_receding, 1U);
  EXPECT_TRUE(tracker.softCells().empty());
}

TEST(DynamicObstacleTrackerTest, OncomingMovingRobotEmitsBoundedSoftCostRibbonExcludingSelfAndWalls)
{
  DynamicObstacleTracker tracker;
  auto allow_cell = [](double x, double y) {
    // Disallow wall band y > 0.25 to verify ribbon never leaks onto walls.
    return (x >= 0.0) && (y <= 0.25);
  };
  for (int i = 0; i < 8; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double cx = 3.2 - 1.0 * (0.1 * i);  // approaching at 1.0 m/s
    const auto cells = makeRobotCells(cx, 0.0, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells, allow_cell);
  }
  ASSERT_EQ(tracker.tracks().size(), 1U);
  const auto & tr = tracker.tracks().front();
  EXPECT_TRUE(tr.prediction_valid);
  EXPECT_NEAR(tr.vx, -1.0, 0.15);
  EXPECT_NEAR(tr.vy, 0.0, 0.15);

  ASSERT_FALSE(tracker.softCells().empty());
  bool found_ahead = false;
  for (const auto & sc : tracker.softCells()) {
    EXPECT_GE(sc.cost, 90);
    EXPECT_LE(sc.cost, 215);
    EXPECT_LT(sc.cost, 253);
    EXPECT_GE(std::hypot(sc.x, sc.y), 0.42 - 1e-6);
    EXPECT_TRUE(allow_cell(sc.x, sc.y));
    if (sc.x < tr.x - 0.15) {
      found_ahead = true;
    }
  }
  EXPECT_TRUE(found_ahead);
}

TEST(DynamicObstacleTrackerTest, FixedRadiusRayOffsetRecoversStableChassisCenterFromFrontArc)
{
  DynamicObstacleTracker tracker;
  const auto cells = makeFrontArcCells(2.0, 0.0, 0.0, 0.0, 0.26);
  tracker.update(1.0, 0.0, 0.0, 0.0, 0.0, cells);
  ASSERT_EQ(tracker.tracks().size(), 1U);
  const auto & tr = tracker.tracks().front();
  EXPECT_NEAR(tr.x, 2.0, 0.06);
  EXPECT_NEAR(tr.y, 0.0, 0.06);
}

TEST(DynamicObstacleTrackerTest, FastSpinner6RadSProducesZeroPrediction)
{
  DynamicObstacleTracker tracker;
  for (int i = 0; i < 20; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double ang = 6.0 * t;
    const double cx = 2.0 + 0.09 * std::cos(ang);
    const double cy = 0.0 + 0.09 * std::sin(ang);
    const int half = (i % 2 == 0) ? 2 : 3;
    const auto cells = makeRobotCells(cx, cy, half, half);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
    EXPECT_TRUE(tracker.softCells().empty()) << "frame=" << i;
    for (const auto & tr : tracker.tracks()) {
      EXPECT_FALSE(tr.prediction_valid) << "frame=" << i;
    }
  }
}

TEST(DynamicObstacleTrackerTest, HighSpeedHeadOn28MpsLocksQuicklyAndEmitsLongRibbon)
{
  DynamicObstacleTracker tracker;
  int locked_frame = -1;
  int initial_id = -1;
  // Simulate 10 Hz scans from x=5.0 moving at -2.8 m/s, with one dropped frame at t=1.5 (gap 0.20 s).
  const std::vector<double> times = {1.0, 1.1, 1.2, 1.3, 1.4, 1.6, 1.7, 1.8};
  for (size_t i = 0; i < times.size(); ++i) {
    const double t = times[i];
    const double cx = 5.0 - 2.8 * (t - 1.0);
    const auto cells = makeRobotCells(cx, 0.0, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
    ASSERT_EQ(tracker.tracks().size(), 1U) << "frame=" << i << " t=" << t;
    const auto & tr = tracker.tracks().front();
    if (i == 0U) {
      initial_id = tr.id;
    } else {
      EXPECT_EQ(tr.id, initial_id) << "track dropped at t=" << t;
    }
    if (tr.prediction_valid && locked_frame < 0) {
      locked_frame = static_cast<int>(i);
    }
  }
  ASSERT_GE(locked_frame, 0);
  EXPECT_LE(locked_frame, 4);
  ASSERT_EQ(tracker.tracks().size(), 1U);
  const auto & tr = tracker.tracks().front();
  EXPECT_TRUE(tr.prediction_valid);
  EXPECT_NEAR(tr.vx, -2.8, 0.35);
  EXPECT_NEAR(tr.vy, 0.0, 0.20);
  ASSERT_FALSE(tracker.softCells().empty());
  double min_soft_x = tr.x;
  for (const auto & sc : tracker.softCells()) {
    EXPECT_LE(sc.cost, 215);
    EXPECT_LT(sc.cost, 253);
    min_soft_x = std::min(min_soft_x, sc.x);
  }
  EXPECT_GE(tr.x - min_soft_x, 1.8);
}

TEST(DynamicObstacleTrackerTest, FastSpinnerShortBurstWobbleProducesZeroPrediction)
{
  DynamicObstacleTracker tracker;
  for (int i = 0; i < 20; ++i) {
    const double t = 1.0 + 0.1 * i;
    const double ang = 6.0 * t;
    const double cx = 2.0 + 0.10 * std::cos(ang);
    const double cy = 0.0 + 0.10 * std::sin(ang);
    const auto cells = makeRobotCells(cx, cy, 2, 2);
    tracker.update(t, 0.0, 0.0, 0.0, 0.0, cells);
    EXPECT_TRUE(tracker.softCells().empty()) << "frame=" << i;
    for (const auto & tr : tracker.tracks()) {
      EXPECT_FALSE(tr.prediction_valid) << "frame=" << i;
    }
  }
}
