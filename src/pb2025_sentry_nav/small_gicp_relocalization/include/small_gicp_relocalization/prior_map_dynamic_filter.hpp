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

#ifndef SMALL_GICP_RELOCALIZATION__PRIOR_MAP_DYNAMIC_FILTER_HPP_
#define SMALL_GICP_RELOCALIZATION__PRIOR_MAP_DYNAMIC_FILTER_HPP_

#include <cstddef>
#include <memory>

#include "Eigen/Geometry"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/pcl/pcl_point.hpp"

namespace small_gicp_relocalization
{

struct PriorMapDynamicFilterParams
{
  bool enable = false;
  double dist_thresh_m = 0.35;          // Residual distance to static prior map
  double min_rel_z_m = -0.35;           // Source Z band relative to sensor origin
  double max_rel_z_m = 1.00;
  double cluster_cell_m = 0.20;         // 2D XY hash grid cell size for clustering
  int min_cluster_points = 3;           // Reject isolated noise points
  double max_cluster_diameter_m = 2.5;  // Protect shifted static walls from false removal
  double cluster_xy_margin_m = 0.15;    // Dilate confirmed robot footprint to strip lower skirts
  double ground_protect_z_m = 0.12;     // Keep floor points sitting close to prior map
  double max_dynamic_ratio = 0.45;      // Safety fallback if > 45% flagged (large pose error)
  int min_static_points = 120;          // Safety fallback if remaining static cloud too sparse
  int num_threads = 4;
};

struct PriorMapDynamicFilterResult
{
  bool applied = false;
  bool fallback_triggered = false;
  std::size_t input_points = 0;
  std::size_t static_points = 0;
  std::size_t dynamic_points = 0;
  std::size_t confirmed_clusters = 0;
  std::size_t rejected_large_clusters = 0;
  pcl::PointCloud<pcl::PointCovariance>::Ptr static_cloud;
  pcl::PointCloud<pcl::PointXYZ>::Ptr dynamic_cloud_map;
};

class PriorMapDynamicFilter
{
public:
  explicit PriorMapDynamicFilter(const PriorMapDynamicFilterParams & params = {});

  void setParams(const PriorMapDynamicFilterParams & params);
  const PriorMapDynamicFilterParams & params() const { return params_; }

  PriorMapDynamicFilterResult filter(
    const pcl::PointCloud<pcl::PointCovariance>::Ptr & source,
    const small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> & target_tree,
    const Eigen::Isometry3d & T_map_source,
    bool bypass = false,
    bool build_dynamic_cloud = false,
    const Eigen::Vector3d & sensor_origin_source = Eigen::Vector3d::Zero()) const;

private:
  PriorMapDynamicFilterParams params_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__PRIOR_MAP_DYNAMIC_FILTER_HPP_
