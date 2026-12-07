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
#include <memory>

#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp_relocalization/prior_map_dynamic_filter.hpp"

namespace small_gicp_relocalization
{
namespace
{

pcl::PointCloud<pcl::PointCovariance>::Ptr makeStaticArenaCloud()
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  auto addPt = [&](float x, float y, float z) {
    pcl::PointCovariance p;
    p.getVector4fMap() = Eigen::Vector4f(x, y, z, 1.0f);
    p.cov.setZero();
    cloud->points.push_back(p);
  };

  // Floor grid (x in [-4, 4], y in [-4, 4], z = -0.30 m relative to sensor)
  for (float x = -4.0f; x <= 4.01f; x += 0.15f) {
    for (float y = -4.0f; y <= 4.01f; y += 0.15f) {
      addPt(x, y, -0.30f);
    }
  }
  // Static perimeter walls (4 sides, z in [-0.25, 0.80])
  for (float s = -4.0f; s <= 4.01f; s += 0.12f) {
    for (float z = -0.25f; z <= 0.81f; z += 0.12f) {
      addPt(4.0f, s, z);
      addPt(-4.0f, s, z);
      addPt(s, 4.0f, z);
      addPt(s, -4.0f, z);
    }
  }
  cloud->width = static_cast<std::uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

void appendBoxPoints(
  pcl::PointCloud<pcl::PointCovariance> & cloud,
  float cx, float cy, float half_x, float half_y,
  float z_min, float z_max, float step)
{
  for (float x = cx - half_x; x <= cx + half_x + 1e-4f; x += step) {
    for (float y = cy - half_y; y <= cy + half_y + 1e-4f; y += step) {
      for (float z = z_min; z <= z_max + 1e-4f; z += step) {
        const bool on_surface =
          (std::abs(x - (cx - half_x)) < step * 0.6f ||
           std::abs(x - (cx + half_x)) < step * 0.6f ||
           std::abs(y - (cy - half_y)) < step * 0.6f ||
           std::abs(y - (cy + half_y)) < step * 0.6f ||
           std::abs(z - z_max) < step * 0.6f);
        if (!on_surface) {
          continue;
        }
        pcl::PointCovariance p;
        p.getVector4fMap() = Eigen::Vector4f(x, y, z, 1.0f);
        p.cov.setZero();
        cloud.points.push_back(p);
      }
    }
  }
  cloud.width = static_cast<std::uint32_t>(cloud.points.size());
  cloud.height = 1;
  cloud.is_dense = true;
}

TEST(PriorMapDynamicFilterTest, StripsCloseEnemyRobotAndSkirtWhilePreservingStaticArena)
{
  auto prior = makeStaticArenaCloud();
  small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> tree(
    prior, small_gicp::KdTreeBuilderOMP(2));

  auto scan = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>(*prior);
  const std::size_t static_n = scan->size();

  // Enemy robot (0.60 x 0.60 x 0.50 m) standing at (1.8, 0.2) from z=-0.22 (just above floor) to +0.28
  appendBoxPoints(*scan, 1.8f, 0.2f, 0.30f, 0.30f, -0.22f, 0.28f, 0.10f);
  const std::size_t enemy_n = scan->size() - static_n;
  ASSERT_GT(enemy_n, 40U);

  PriorMapDynamicFilterParams params;
  params.enable = true;
  params.num_threads = 2;
  PriorMapDynamicFilter filter(params);

  const auto res = filter.filter(scan, tree, Eigen::Isometry3d::Identity(), false, true);
  EXPECT_TRUE(res.applied);
  EXPECT_FALSE(res.fallback_triggered);
  EXPECT_EQ(res.confirmed_clusters, 1U);
  EXPECT_EQ(res.rejected_large_clusters, 0U);
  ASSERT_NE(res.dynamic_cloud_map, nullptr);

  // Nearly all enemy robot points (> 85%, including lower skirt above ground_protect_z_m) stripped
  const double recall = static_cast<double>(res.dynamic_points) / static_cast<double>(enemy_n);
  EXPECT_GT(recall, 0.85);
  // Zero static walls or floor removed (floor sits within 0.00 m <= ground_protect_z_m)
  EXPECT_GE(res.static_points, static_n);
  EXPECT_EQ(res.dynamic_cloud_map->size(), res.dynamic_points);
}

TEST(PriorMapDynamicFilterTest, ZeroFalsePositivesInNarrowTunnelAndElevenDegRamp)
{
  auto prior = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  auto addPt = [&](float x, float y, float z) {
    pcl::PointCovariance p;
    p.getVector4fMap() = Eigen::Vector4f(x, y, z, 1.0f);
    p.cov.setZero();
    prior->points.push_back(p);
  };

  // Narrow 0.80 m tunnel (y = +/-0.40 m, x in [-2, 2]) + 11.8 deg ramp (x in [2, 6])
  const float slope = std::tan(11.8f * static_cast<float>(M_PI) / 180.0f);
  for (float x = -2.0f; x <= 6.0f; x += 0.12f) {
    const float z_floor = (x > 2.0f) ? (-0.30f + (x - 2.0f) * slope) : -0.30f;
    for (float y = -0.40f; y <= 0.41f; y += 0.12f) {
      addPt(x, y, z_floor);
    }
    if (x <= 2.0f) {
      for (float z = -0.30f; z <= 0.45f; z += 0.12f) {
        addPt(x, -0.40f, z);
        addPt(x, 0.40f, z);
      }
      // Low 0.35 m tunnel ceiling
      for (float y = -0.40f; y <= 0.41f; y += 0.12f) {
        addPt(x, y, 0.05f);
      }
    }
  }
  prior->width = static_cast<std::uint32_t>(prior->points.size());
  prior->height = 1;
  prior->is_dense = true;

  small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> tree(
    prior, small_gicp::KdTreeBuilderOMP(2));

  // Small 5 cm prediction perturbation should produce ZERO dynamic removals
  Eigen::Isometry3d pred = Eigen::Isometry3d::Identity();
  pred.translation() << 0.05, -0.04, 0.02;

  PriorMapDynamicFilterParams params;
  params.enable = true;
  params.num_threads = 2;
  PriorMapDynamicFilter filter(params);

  const auto res = filter.filter(prior, tree, pred, false, false);
  EXPECT_TRUE(res.applied);
  EXPECT_FALSE(res.fallback_triggered);
  EXPECT_EQ(res.dynamic_points, 0U);
  EXPECT_EQ(res.static_points, prior->size());
}

TEST(PriorMapDynamicFilterTest, RejectsShiftedStaticWallAndTriggersFallbackOnLargePoseDrift)
{
  auto prior = makeStaticArenaCloud();
  small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> tree(
    prior, small_gicp::KdTreeBuilderOMP(2));

  // Simulate 0.80 m localization drift: whole arena walls are shifted by 0.80 m
  Eigen::Isometry3d drifted_pred = Eigen::Isometry3d::Identity();
  drifted_pred.translation() << 0.80, 0.0, 0.0;

  PriorMapDynamicFilterParams params;
  params.enable = true;
  params.max_cluster_diameter_m = 2.5;
  params.num_threads = 2;
  PriorMapDynamicFilter filter(params);

  const auto res = filter.filter(prior, tree, drifted_pred, false, false);
  EXPECT_TRUE(res.applied);
  // Shifted perimeter walls are 8 m long (> max_cluster_diameter_m = 2.5 m) so rejected!
  EXPECT_GE(res.rejected_large_clusters, 1U);
  EXPECT_EQ(res.dynamic_points, 0U);
  EXPECT_EQ(res.static_points, prior->size());
}

TEST(PriorMapDynamicFilterTest, TriggersRatioSafetyFallbackWhenTooManyDynamicPoints)
{
  auto prior = makeStaticArenaCloud();
  small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> tree(
    prior, small_gicp::KdTreeBuilderOMP(2));

  // Construct a scan where > 50% of points are in compact non-map clusters
  auto scan = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  for (std::size_t i = 0; i < 150 && i < prior->size(); ++i) {
    scan->points.push_back(prior->points[i]);
  }
  // 2 dense robot clusters totaling > 200 points (> 50% of scan)
  appendBoxPoints(*scan, 1.5f, 0.0f, 0.35f, 0.35f, 0.05f, 0.55f, 0.08f);
  appendBoxPoints(*scan, -1.5f, 0.0f, 0.35f, 0.35f, 0.05f, 0.55f, 0.08f);

  PriorMapDynamicFilterParams params;
  params.enable = true;
  params.max_dynamic_ratio = 0.45;
  params.num_threads = 2;
  PriorMapDynamicFilter filter(params);

  const auto res = filter.filter(scan, tree, Eigen::Isometry3d::Identity(), false, false);
  EXPECT_TRUE(res.applied);
  EXPECT_TRUE(res.fallback_triggered);
  EXPECT_EQ(res.static_points, scan->size());
  EXPECT_EQ(res.dynamic_points, 0U);
}

TEST(PriorMapDynamicFilterTest, BypassFlagAndDisabledModePreserveInputUnchanged)
{
  auto prior = makeStaticArenaCloud();
  small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> tree(
    prior, small_gicp::KdTreeBuilderOMP(2));

  auto scan = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>(*prior);
  appendBoxPoints(*scan, 1.8f, 0.2f, 0.30f, 0.30f, 0.05f, 0.55f, 0.10f);

  PriorMapDynamicFilterParams params;
  params.enable = true;
  PriorMapDynamicFilter filter(params);

  const auto bypass_res = filter.filter(scan, tree, Eigen::Isometry3d::Identity(), true, true);
  EXPECT_FALSE(bypass_res.applied);
  EXPECT_EQ(bypass_res.static_points, scan->size());
  EXPECT_EQ(bypass_res.dynamic_points, 0U);

  params.enable = false;
  filter.setParams(params);
  const auto off_res = filter.filter(scan, tree, Eigen::Isometry3d::Identity(), false, true);
  EXPECT_FALSE(off_res.applied);
  EXPECT_EQ(off_res.static_points, scan->size());
}

TEST(PriorMapDynamicFilterTest, IgnoresIsolatedNoiseSpecklesAndHighOverheadTrusses)
{
  auto prior = makeStaticArenaCloud();
  small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> tree(
    prior, small_gicp::KdTreeBuilderOMP(2));

  auto scan = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>(*prior);
  auto addPt = [&](float x, float y, float z) {
    pcl::PointCovariance p;
    p.getVector4fMap() = Eigen::Vector4f(x, y, z, 1.0f);
    p.cov.setZero();
    scan->points.push_back(p);
  };
  // 2 isolated noise speckles (< min_cluster_points = 3)
  addPt(0.0f, 0.0f, 0.40f);
  addPt(2.0f, -2.0f, 0.35f);
  // High overhead truss at z = 1.6 m (> max_rel_z_m = 1.0 m)
  appendBoxPoints(*scan, 0.5f, 0.5f, 0.30f, 0.30f, 1.50f, 1.80f, 0.10f);

  PriorMapDynamicFilterParams params;
  params.enable = true;
  params.min_cluster_points = 3;
  params.max_rel_z_m = 1.00;
  params.num_threads = 2;
  PriorMapDynamicFilter filter(params);

  const auto res = filter.filter(scan, tree, Eigen::Isometry3d::Identity(), false, false);
  EXPECT_TRUE(res.applied);
  EXPECT_EQ(res.confirmed_clusters, 0U);
  EXPECT_EQ(res.dynamic_points, 0U);
  EXPECT_EQ(res.static_points, scan->size());
}

}  // namespace
}  // namespace small_gicp_relocalization
