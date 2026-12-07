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
#include <cstdint>
#include <vector>

#include "dynamic_voxel_filter.hpp"

namespace point_lio_dyn
{
namespace
{

std::vector<Eigen::Vector3d> makeRoomStaticScan(double cx = 0.0, double cy = 0.0)
{
  std::vector<Eigen::Vector3d> pts;
  // Floor at z = -0.30 m
  for (double x = cx - 4.0; x <= cx + 4.01; x += 0.25) {
    for (double y = cy - 4.0; y <= cy + 4.01; y += 0.25) {
      pts.emplace_back(x, y, -0.30);
    }
  }
  // 4 perimeter walls at +/- 4.0 m, z in [-0.20, 0.80]
  for (double s = -4.0; s <= 4.01; s += 0.20) {
    for (double z = -0.20; z <= 0.81; z += 0.20) {
      pts.emplace_back(cx + 4.0, cy + s, z);
      pts.emplace_back(cx - 4.0, cy + s, z);
      pts.emplace_back(cx + s, cy + 4.0, z);
      pts.emplace_back(cx + s, cy - 4.0, z);
    }
  }
  return pts;
}

void appendRobotBox(
  std::vector<Eigen::Vector3d> & pts,
  double cx, double cy, double z_min, double z_max, double step = 0.12)
{
  for (double x = cx - 0.30; x <= cx + 0.301; x += step) {
    for (double y = cy - 0.30; y <= cy + 0.301; y += step) {
      for (double z = z_min; z <= z_max + 1e-4; z += step) {
        const bool surf =
          std::abs(x - (cx - 0.30)) < step * 0.6 ||
          std::abs(x - (cx + 0.30)) < step * 0.6 ||
          std::abs(y - (cy - 0.30)) < step * 0.6 ||
          std::abs(y - (cy + 0.30)) < step * 0.6 ||
          std::abs(z - z_max) < step * 0.6;
        if (surf) {
          pts.emplace_back(x, y, z);
        }
      }
    }
  }
}

TEST(DynamicVoxelFilterTest, DetectsMovingEnemyRobotOnFirstEntryWithZeroWallLoss)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  DynamicVoxelFilter filter(params);

  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  const auto static_room = makeRoomStaticScan();
  std::vector<std::uint8_t> mask;

  // 4 clean static frames establish confirmed ever_free interior space
  for (int f = 0; f < 4; ++f) {
    const auto st = filter.classifyAndUpdate(origin, static_room, 0.1 * f, false, mask);
    EXPECT_TRUE(st.applied);
    EXPECT_FALSE(st.fallback_triggered);
    EXPECT_EQ(st.dynamic_points, 0U);
  }

  // Frame 4: enemy robot enters open space at (2.0, 0.0), z in [-0.10, 0.35]
  auto scan_with_enemy = static_room;
  const std::size_t static_n = scan_with_enemy.size();
  appendRobotBox(scan_with_enemy, 2.0, 0.0, -0.10, 0.35, 0.12);
  const std::size_t enemy_n = scan_with_enemy.size() - static_n;
  ASSERT_GT(enemy_n, 30U);

  // Fast O(1) point-by-point query already catches the enemy center before post-EKF update
  EXPECT_TRUE(filter.isPointActiveFree(2.0, 0.0, 0.15, origin.z(), 0.4));
  EXPECT_FALSE(filter.isPointActiveFree(4.0, 0.0, 0.15, origin.z(), 0.4));

  const auto st = filter.classifyAndUpdate(origin, scan_with_enemy, 0.4, false, mask);
  EXPECT_FALSE(st.fallback_triggered);
  EXPECT_GE(st.confirmed_clusters, 1U);

  std::size_t static_fp = 0;
  for (std::size_t i = 0; i < static_n; ++i) {
    if (mask[i]) {
      ++static_fp;
    }
  }
  std::size_t enemy_tp = 0;
  for (std::size_t i = static_n; i < scan_with_enemy.size(); ++i) {
    if (mask[i]) {
      ++enemy_tp;
    }
  }
  EXPECT_EQ(static_fp, 0U);
  EXPECT_GT(static_cast<double>(enemy_tp) / static_cast<double>(enemy_n), 0.90);
}

TEST(DynamicVoxelFilterTest, KeepsStoppedEnemyRobotMaskedDuringDynamicHoldWindow)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  params.free_ttl_sec = 2.0;
  params.dynamic_hold_sec = 8.0;
  DynamicVoxelFilter filter(params);

  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  const auto static_room = makeRoomStaticScan();
  std::vector<std::uint8_t> mask;

  for (int f = 0; f < 4; ++f) {
    filter.classifyAndUpdate(origin, static_room, 0.1 * f, false, mask);
  }

  auto scan_with_enemy = static_room;
  const std::size_t static_n = scan_with_enemy.size();
  appendRobotBox(scan_with_enemy, 2.0, 0.0, -0.05, 0.35, 0.12);
  const std::size_t enemy_n = scan_with_enemy.size() - static_n;

  // Enemy stops at (2.0, 0.0) for 5.0 seconds (> free_ttl_sec=2.0, < dynamic_hold_sec=8.0)
  for (int k = 0; k < 50; ++k) {
    const double t = 0.5 + 0.1 * k;
    const auto st = filter.classifyAndUpdate(origin, scan_with_enemy, t, false, mask);
    EXPECT_FALSE(st.fallback_triggered);
    EXPECT_GT(static_cast<double>(st.dynamic_points) / static_cast<double>(enemy_n), 0.85);
  }
}

TEST(DynamicVoxelFilterTest, ZeroFalsePositivesInNarrowTunnelWithDualLidarParallax)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  DynamicVoxelFilter filter(params);

  // Narrow 0.80 m tunnel (y = +/- 0.40 m, x in [-2, 4], ceiling z = 0.20, floor z = -0.30)
  std::vector<Eigen::Vector3d> tunnel;
  for (double x = -2.0; x <= 4.01; x += 0.18) {
    for (double y = -0.40; y <= 0.41; y += 0.18) {
      tunnel.emplace_back(x, y, -0.30);
      tunnel.emplace_back(x, y, 0.20);
    }
    for (double z = -0.30; z <= 0.21; z += 0.16) {
      tunnel.emplace_back(x, -0.40, z);
      tunnel.emplace_back(x, 0.40, z);
    }
  }
  // End wall at x = 4.0
  for (double y = -0.40; y <= 0.41; y += 0.15) {
    for (double z = -0.30; z <= 0.21; z += 0.15) {
      tunnel.emplace_back(4.0, y, z);
    }
  }

  std::vector<std::uint8_t> mask;
  // Simulate robot driving through tunnel while alternating +/- 0.18 m lateral parallax jitter
  // (modeling 0.374 m dual-Mid360 baseline offset)
  for (int f = 0; f < 15; ++f) {
    const double rx = -1.0 + 0.12 * f;
    const double ry_jitter = (f % 2 == 0) ? 0.14 : -0.14;
    const auto st = filter.classifyAndUpdate(
      Eigen::Vector3d(rx, ry_jitter, 0.0), tunnel, 0.1 * f, false, mask);
    EXPECT_EQ(st.dynamic_points, 0U) << "False positive on narrow tunnel wall at frame " << f;
  }
}

TEST(DynamicVoxelFilterTest, ZeroFalsePositivesOnElevenDegRampAndLifterStroke)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  DynamicVoxelFilter filter(params);

  const double slope = std::tan(11.8 * M_PI / 180.0);
  std::vector<Eigen::Vector3d> ramp;
  for (double x = -2.0; x <= 6.01; x += 0.20) {
    const double z_fl = (x > 0.0) ? (-0.30 + x * slope) : -0.30;
    for (double y = -1.5; y <= 1.51; y += 0.20) {
      ramp.emplace_back(x, y, z_fl);
    }
    for (double z = z_fl; z <= z_fl + 0.80; z += 0.20) {
      ramp.emplace_back(x, -1.5, z);
      ramp.emplace_back(x, 1.5, z);
    }
  }

  std::vector<std::uint8_t> mask;
  for (int f = 0; f < 12; ++f) {
    const double rx = 0.2 * f;
    const double rz = rx * slope - ((f >= 5 && f <= 8) ? 0.0912 : 0.0);
    const bool lifting = (f == 5 || f == 9);
    const auto st = filter.classifyAndUpdate(
      Eigen::Vector3d(rx, 0.0, rz), ramp, 0.1 * f, lifting, mask);
    EXPECT_EQ(st.dynamic_points, 0U) << "False positive on ramp/lifter at frame " << f;
  }
}

TEST(DynamicVoxelFilterTest, RollingWindowAndTtlPreventFalseRemovalAfterDriftReturn)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  params.free_ttl_sec = 4.0;
  DynamicVoxelFilter filter(params);

  const auto static_room = makeRoomStaticScan(0.0, 0.0);
  std::vector<std::uint8_t> mask;

  // Build ever_free at t = 0..0.3 s around (0, 0)
  for (int f = 0; f < 4; ++f) {
    filter.classifyAndUpdate(Eigen::Vector3d(0.0, 0.0, 0.0), static_room, 0.1 * f, false, mask);
  }
  ASSERT_TRUE(filter.isPointActiveFree(2.0, 0.0, 0.15, 0.0, 0.4));

  // Drive away > 12 m and return 20 s later (> free_ttl_sec) with 0.40 m drifted walls
  const auto far_room = makeRoomStaticScan(15.0, 0.0);
  filter.classifyAndUpdate(Eigen::Vector3d(15.0, 0.0, 0.0), far_room, 10.0, false, mask);

  auto drifted_room = makeRoomStaticScan(0.40, 0.0);
  const auto st = filter.classifyAndUpdate(
    Eigen::Vector3d(0.40, 0.0, 0.0), drifted_room, 20.0, false, mask);
  EXPECT_EQ(st.dynamic_points, 0U);
}

TEST(DynamicVoxelFilterTest, EnemyBrushingStaticWallDoesNotSwallowWall)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  params.static_wall_lock_hits = 4;
  DynamicVoxelFilter filter(params);

  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  const auto static_room = makeRoomStaticScan();
  const std::size_t static_n = static_room.size();
  std::vector<std::uint8_t> mask;

  // 5 static frames lock the wall at x = 4.0 m (static_occ_hits = 5 >= 4)
  for (int f = 0; f < 5; ++f) {
    filter.classifyAndUpdate(origin, static_room, 0.1 * f, false, mask);
  }

  // Enemy robot brushes right against x = 4.0 wall (center at x = 3.55 -> x in [3.25, 3.85])
  auto scan = static_room;
  appendRobotBox(scan, 3.55, 0.0, -0.05, 0.35, 0.12);
  const auto st = filter.classifyAndUpdate(origin, scan, 0.5, false, mask);
  EXPECT_FALSE(st.fallback_triggered);
  EXPECT_GT(st.dynamic_points, 15U);

  std::size_t wall_fp = 0;
  for (std::size_t i = 0; i < static_n; ++i) {
    if (mask[i]) {
      ++wall_fp;
    }
  }
  EXPECT_EQ(wall_fp, 0U);
}

TEST(DynamicVoxelFilterTest, EkfSkipMinRelZProtectsLowFloorPlanes)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  params.min_rel_z_m = -0.18;
  params.ekf_skip_min_rel_z_m = -0.08;
  DynamicVoxelFilter filter(params);

  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  const auto static_room = makeRoomStaticScan();
  std::vector<std::uint8_t> mask;
  for (int f = 0; f < 4; ++f) {
    filter.classifyAndUpdate(origin, static_room, 0.1 * f, false, mask);
  }

  // A voxel at z = -0.12 m (between min_rel_z=-0.18 and ekf_skip_min_rel_z=-0.08) may be free,
  // yet EKF skip MUST protect it while still skipping upper robot body points at z = +0.15 m.
  EXPECT_FALSE(filter.isPointActiveFreeForEkf(2.0, 0.0, -0.12, 0.0, 0.4));
  ASSERT_TRUE(filter.isPointActiveFree(2.0, 0.0, 0.15, 0.0, 0.4));
  EXPECT_TRUE(filter.isPointActiveFreeForEkf(2.0, 0.0, 0.15, 0.0, 0.4));
}

TEST(DynamicVoxelFilterTest, NonLiftZJumpResetsFreeGridAndSettlesEkf)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  params.z_jump_reset_thresh_m = 0.12;
  params.z_jump_settle_frames = 3;
  DynamicVoxelFilter filter(params);

  const auto static_room = makeRoomStaticScan();
  std::vector<std::uint8_t> mask;
  for (int f = 0; f < 4; ++f) {
    filter.classifyAndUpdate(Eigen::Vector3d(0.0, 0.0, 0.0), static_room, 0.1 * f, false, mask);
  }
  ASSERT_TRUE(filter.isPointActiveFree(2.0, 0.0, 0.15, 0.0, 0.4));

  // Physical lift stroke (suppress_z_jump_reset=true) does NOT wipe the grid
  const auto lift_st = filter.classifyAndUpdate(
    Eigen::Vector3d(0.0, 0.0, -0.15), static_room, 0.4, true, mask, true);
  EXPECT_FALSE(lift_st.z_jump_reset);
  EXPECT_TRUE(filter.ekfSkipAllowed());

  // Abrupt non-lift Z jump (+0.35 m) resets ever_free and pauses EKF skip for 3 settle frames
  const auto jump_st = filter.classifyAndUpdate(
    Eigen::Vector3d(0.0, 0.0, 0.20), static_room, 0.5, false, mask, false);
  EXPECT_TRUE(jump_st.z_jump_reset);
  EXPECT_TRUE(jump_st.fallback_triggered);
  EXPECT_EQ(jump_st.dynamic_points, 0U);
  EXPECT_FALSE(filter.ekfSkipAllowed());
  EXPECT_FALSE(filter.isPointActiveFree(2.0, 0.0, 0.15, 0.20, 0.5));

  for (int s = 0; s < 3; ++s) {
    filter.classifyAndUpdate(Eigen::Vector3d(0.0, 0.0, 0.20), static_room, 0.6 + 0.1 * s, false, mask);
  }
  EXPECT_TRUE(filter.ekfSkipAllowed());
}

TEST(DynamicVoxelFilterTest, PauseFreePromotionPreventsRampEverFree)
{
  DynamicVoxelFilterParams params;
  params.enable = true;
  params.min_free_hits = 3;
  DynamicVoxelFilter filter(params);

  const Eigen::Vector3d origin(0.0, 0.0, 0.0);
  const auto static_room = makeRoomStaticScan();
  std::vector<std::uint8_t> mask;
  for (int f = 0; f < 6; ++f) {
    filter.classifyAndUpdate(origin, static_room, 0.1 * f, /*pause_free_promotion=*/true, mask);
  }
  EXPECT_FALSE(filter.isPointActiveFree(2.0, 0.0, 0.15, 0.0, 0.6));
}

}  // namespace
}  // namespace point_lio_dyn
