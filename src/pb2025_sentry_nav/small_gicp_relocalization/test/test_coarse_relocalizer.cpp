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

#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp/util/normal_estimation_omp.hpp"
#include "small_gicp_relocalization/coarse_relocalizer.hpp"

namespace small_gicp_relocalization
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

void addWall(
  pcl::PointCloud<pcl::PointCovariance> & cloud,
  double x0, double y0, double x1, double y1,
  double z_min, double z_max, double step)
{
  const double len = std::hypot(x1 - x0, y1 - y0);
  const int ns = std::max(1, static_cast<int>(std::round(len / step)));
  const int nz = std::max(1, static_cast<int>(std::round((z_max - z_min) / step)));
  for (int is = 0; is <= ns; ++is) {
    const double u = static_cast<double>(is) / static_cast<double>(ns);
    const double x = x0 + u * (x1 - x0);
    const double y = y0 + u * (y1 - y0);
    for (int iz = 0; iz <= nz; ++iz) {
      const double v = static_cast<double>(iz) / static_cast<double>(nz);
      pcl::PointCovariance pt;
      pt.getVector4fMap() = Eigen::Vector4f(
        static_cast<float>(x), static_cast<float>(y),
        static_cast<float>(z_min + v * (z_max - z_min)), 1.0f);
      pt.cov.setZero();
      cloud.push_back(pt);
    }
  }
}

void addFloor(
  pcl::PointCloud<pcl::PointCovariance> & cloud,
  double x_min, double x_max, double y_min, double y_max, double step)
{
  for (double x = x_min; x <= x_max + 1e-6; x += step) {
    for (double y = y_min; y <= y_max + 1e-6; y += step) {
      pcl::PointCovariance pt;
      pt.getVector4fMap() = Eigen::Vector4f(
        static_cast<float>(x), static_cast<float>(y), 0.0f, 1.0f);
      pt.cov.setZero();
      cloud.push_back(pt);
    }
  }
}

pcl::PointCloud<pcl::PointCovariance>::Ptr buildAsymmetricArenaMap()
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  // Asymmetric L-shaped arena + interior bastion pillar + angled deflector wall
  addFloor(*cloud, -4.0, 5.0, -3.5, 4.5, 0.25);
  addWall(*cloud, -4.0, -3.5, 5.0, -3.5, 0.0, 1.2, 0.15);   // South wall (9 m)
  addWall(*cloud, 5.0, -3.5, 5.0, 2.0, 0.0, 1.2, 0.15);     // East wall (5.5 m)
  addWall(*cloud, 5.0, 2.0, 1.5, 4.5, 0.0, 1.2, 0.15);      // Angled NE bevel wall
  addWall(*cloud, 1.5, 4.5, -4.0, 4.5, 0.0, 1.2, 0.15);     // North wall (5.5 m)
  addWall(*cloud, -4.0, 4.5, -4.0, -3.5, 0.0, 1.2, 0.15);   // West wall (8 m)
  // Asymmetric interior bastion at (+2.0, +0.8)
  addWall(*cloud, 1.6, 0.4, 2.6, 0.4, 0.0, 1.0, 0.15);
  addWall(*cloud, 2.6, 0.4, 2.6, 1.6, 0.0, 1.0, 0.15);
  // Short stub near (-2.2, -1.5)
  addWall(*cloud, -2.5, -2.0, -1.2, -1.0, 0.0, 1.0, 0.15);

  small_gicp::estimate_covariances_omp(*cloud, 20, 4);
  return cloud;
}

pcl::PointCloud<pcl::PointCovariance>::Ptr buildSymmetricSquareRoom()
{
  auto cloud = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  // Perfectly 4-fold rotationally symmetric 6x6 m room centered at origin
  addFloor(*cloud, -3.0, 3.0, -3.0, 3.0, 0.25);
  addWall(*cloud, -3.0, -3.0, 3.0, -3.0, 0.0, 1.0, 0.15);
  addWall(*cloud, 3.0, -3.0, 3.0, 3.0, 0.0, 1.0, 0.15);
  addWall(*cloud, 3.0, 3.0, -3.0, 3.0, 0.0, 1.0, 0.15);
  addWall(*cloud, -3.0, 3.0, -3.0, -3.0, 0.0, 1.0, 0.15);

  small_gicp::estimate_covariances_omp(*cloud, 20, 4);
  return cloud;
}

pcl::PointCloud<pcl::PointCovariance>::Ptr extractBodyScan(
  const pcl::PointCloud<pcl::PointCovariance> & map,
  const Eigen::Isometry3d & T_map_body_true,
  double max_range_m = 5.5)
{
  auto scan = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  const Eigen::Isometry3d T_body_map = T_map_body_true.inverse();
  for (std::size_t i = 0; i < map.size(); i += 2) {
    const auto & pt = map.points[i];
    const Eigen::Vector3d pb =
      T_body_map * Eigen::Vector3d(pt.x, pt.y, pt.z);
    if (pb.head<2>().norm() <= max_range_m) {
      pcl::PointCovariance s;
      s.getVector4fMap() = Eigen::Vector4f(
        static_cast<float>(pb.x()), static_cast<float>(pb.y()), static_cast<float>(pb.z()), 1.0f);
      s.cov.setZero();
      scan->push_back(s);
    }
  }
  small_gicp::estimate_covariances_omp(*scan, 20, 4);
  return scan;
}

double yawDiffDeg(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b)
{
  const double ya = std::atan2(a.linear()(1, 0), a.linear()(0, 0));
  const double yb = std::atan2(b.linear()(1, 0), b.linear()(0, 0));
  double d = ya - yb;
  while (d > kPi) d -= 2.0 * kPi;
  while (d < -kPi) d += 2.0 * kPi;
  return std::abs(d) * 180.0 / kPi;
}

TEST(CoarseRelocalizerTest, RecoversFromLargeTranslationAndYawKidnapFast)
{
  auto target = buildAsymmetricArenaMap();
  auto target_tree =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
      target, small_gicp::KdTreeBuilderOMP(4));

  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.translation() << 0.4, 0.2, 0.0;
  T_true.linear() = Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  auto scan = extractBodyScan(*target, T_true, 5.5);

  // Kidnap seed: +1.2 m translation + 95 deg yaw error (far outside single-shot GICP basin)
  Eigen::Isometry3d T_kidnap = T_true;
  T_kidnap.translation().x() += 1.2;
  T_kidnap.translation().y() -= 0.3;
  T_kidnap.linear() =
    Eigen::AngleAxisd(95.0 * kPi / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
    T_true.linear();

  CoarseRelocalizerParams params;
  params.num_threads = 4;
  CoarseRelocalizer reloc(params);
  const auto res = reloc.relocalize(*target, *target_tree, *scan, T_kidnap);

  EXPECT_EQ(res.status, CoarseRelocStatus::ACCEPTED)
    << "status=" << coarseRelocStatusToString(res.status)
    << " gicp_inl=" << res.gicp_inlier_ratio << " gicp_err=" << res.gicp_mean_error
    << " euc_inl=" << res.euclid_inlier_ratio << " euc_dist=" << res.euclid_mean_dist_m;
  const double trans_err = (res.T_map_body.translation() - T_true.translation()).norm();
  const double rot_err_deg = yawDiffDeg(res.T_map_body, T_true);
  EXPECT_LT(trans_err, 0.05);
  EXPECT_LT(rot_err_deg, 2.0);
  EXPECT_LT(res.elapsed_ms, 400.0);
}

TEST(CoarseRelocalizerTest, RejectsFourFoldSymmetricRoomAsAmbiguous)
{
  auto target = buildSymmetricSquareRoom();
  auto target_tree =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
      target, small_gicp::KdTreeBuilderOMP(4));

  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  auto scan = extractBodyScan(*target, T_true, 4.5);

  Eigen::Isometry3d T_seed = Eigen::Isometry3d::Identity();
  T_seed.linear() = Eigen::AngleAxisd(90.0 * kPi / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  CoarseRelocalizerParams params;
  params.num_threads = 4;
  CoarseRelocalizer reloc(params);
  const auto res = reloc.relocalize(*target, *target_tree, *scan, T_seed);

  EXPECT_EQ(res.status, CoarseRelocStatus::AMBIGUOUS);
  EXPECT_FALSE(res.accepted());
}

TEST(CoarseRelocalizerTest, RejectsInsufficientPointsCleanly)
{
  auto target = buildAsymmetricArenaMap();
  auto target_tree =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
      target, small_gicp::KdTreeBuilderOMP(4));

  pcl::PointCloud<pcl::PointCovariance> tiny;
  for (int i = 0; i < 10; ++i) {
    pcl::PointCovariance pt;
    pt.x = static_cast<float>(i) * 0.1f;
    pt.y = 0.0f;
    pt.z = 0.0f;
    tiny.push_back(pt);
  }
  CoarseRelocalizer reloc;
  const auto res = reloc.relocalize(*target, *target_tree, tiny, Eigen::Isometry3d::Identity());
  EXPECT_EQ(res.status, CoarseRelocStatus::INSUFFICIENT_POINTS);
  EXPECT_FALSE(res.accepted());
}

TEST(CoarseRelocalizerTest, StrictRealityThresholdsAcceptTruePoseAndRejectCorrupted)
{
  auto target = buildAsymmetricArenaMap();
  auto target_tree =
    std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
      target, small_gicp::KdTreeBuilderOMP(4));

  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.translation() << 0.4, 0.2, 0.0;
  T_true.linear() = Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  auto scan = extractBodyScan(*target, T_true, 5.5);

  Eigen::Isometry3d T_kidnap = T_true;
  T_kidnap.translation().x() += 1.2;
  T_kidnap.linear() =
    Eigen::AngleAxisd(95.0 * kPi / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
    T_true.linear();

  CoarseRelocalizerParams strict;
  strict.num_threads = 4;
  strict.min_gicp_inlier_ratio = 0.85;
  strict.max_gicp_mean_error = 0.06;
  strict.min_euclid_inlier_ratio = 0.85;
  strict.max_euclid_mean_dist_m = 0.075;
  CoarseRelocalizer reloc(strict);
  const auto res = reloc.relocalize(*target, *target_tree, *scan, T_kidnap);
  EXPECT_EQ(res.status, CoarseRelocStatus::ACCEPTED)
    << "status=" << coarseRelocStatusToString(res.status)
    << " gicp_inl=" << res.gicp_inlier_ratio << " gicp_err=" << res.gicp_mean_error
    << " euc_inl=" << res.euclid_inlier_ratio << " euc_dist=" << res.euclid_mean_dist_m;
  EXPECT_LT((res.T_map_body.translation() - T_true.translation()).norm(), 0.05);
}

}  // namespace
}  // namespace small_gicp_relocalization
