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

#include "small_gicp_relocalization/prior_map_dynamic_filter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "small_gicp/pcl/pcl_point_traits.hpp"

namespace small_gicp_relocalization
{
namespace
{

struct CellKey
{
  std::int32_t x = 0;
  std::int32_t y = 0;

  bool operator==(const CellKey & other) const noexcept { return x == other.x && y == other.y; }
};

struct CellKeyHash
{
  std::size_t operator()(const CellKey & k) const noexcept
  {
    const std::uint64_t ux = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x));
    const std::uint64_t uy = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y));
    return std::hash<std::uint64_t>{}((ux << 32U) ^ uy);
  }
};

struct ClusterBox
{
  double min_x = 0.0;
  double max_x = 0.0;
  double min_y = 0.0;
  double max_y = 0.0;
};

inline CellKey toCell(double x, double y, double inv_cell)
{
  return CellKey{
    static_cast<std::int32_t>(std::floor(x * inv_cell)),
    static_cast<std::int32_t>(std::floor(y * inv_cell))};
}

}  // namespace

PriorMapDynamicFilter::PriorMapDynamicFilter(const PriorMapDynamicFilterParams & params)
: params_(params)
{
}

void PriorMapDynamicFilter::setParams(const PriorMapDynamicFilterParams & params)
{
  params_ = params;
}

PriorMapDynamicFilterResult PriorMapDynamicFilter::filter(
  const pcl::PointCloud<pcl::PointCovariance>::Ptr & source,
  const small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> & target_tree,
  const Eigen::Isometry3d & T_map_source,
  bool bypass,
  bool build_dynamic_cloud,
  const Eigen::Vector3d & sensor_origin_source) const
{
  PriorMapDynamicFilterResult out;
  out.static_cloud = source;
  if (!source || source->empty()) {
    return out;
  }

  const std::size_t n = source->points.size();
  out.input_points = n;
  out.static_points = n;

  if (!params_.enable || bypass) {
    return out;
  }

  out.applied = true;

  const double dist_thresh_sq =
    std::max(0.05, params_.dist_thresh_m) * std::max(0.05, params_.dist_thresh_m);
  const double ground_protect_sq =
    std::max(0.02, params_.ground_protect_z_m) * std::max(0.02, params_.ground_protect_z_m);
  const double cell_size = std::max(0.05, params_.cluster_cell_m);
  const double inv_cell = 1.0 / cell_size;
  const double margin_m = std::max(0.0, params_.cluster_xy_margin_m);
  const int dilate_cells = static_cast<int>(std::ceil(margin_m * inv_cell));
  const int min_cluster_pts = std::max(1, params_.min_cluster_points);
  const double max_diam = std::max(0.2, params_.max_cluster_diameter_m);
  const double max_ratio = std::clamp(params_.max_dynamic_ratio, 0.05, 0.95);
  const std::size_t min_static = static_cast<std::size_t>(std::max(1, params_.min_static_points));
  const double min_rel_z = params_.min_rel_z_m;
  const double max_rel_z = params_.max_rel_z_m;
  const double sensor_z = sensor_origin_source.z();

  const Eigen::Matrix3d R = T_map_source.linear();
  const Eigen::Vector3d t = T_map_source.translation();

  std::vector<Eigen::Vector3d> map_pts(n);
  std::vector<double> nn_sq_dists(n, 0.0);
  std::vector<std::uint8_t> in_z_band(n, 0);
  std::vector<std::uint8_t> is_candidate(n, 0);

  const int n_threads = std::max(1, params_.num_threads);
#pragma omp parallel for num_threads(n_threads) schedule(static)
  for (std::size_t i = 0; i < n; ++i) {
    const auto & pt = source->points[i];
    const Eigen::Vector3d p_src(
      static_cast<double>(pt.x), static_cast<double>(pt.y), static_cast<double>(pt.z));
    const Eigen::Vector3d p_map = R * p_src + t;
    map_pts[i] = p_map;

    const double rel_z = p_src.z() - sensor_z;
    if (rel_z < min_rel_z || rel_z > max_rel_z) {
      continue;
    }
    in_z_band[i] = 1;

    std::size_t nn_idx = 0;
    double sq_dist = std::numeric_limits<double>::infinity();
    const Eigen::Vector4d q(p_map.x(), p_map.y(), p_map.z(), 1.0);
    small_gicp::KnnSetting knn_setting;
    knn_setting.max_sq_dist =
      std::nextafter(std::max(dist_thresh_sq, ground_protect_sq), std::numeric_limits<double>::infinity());
    const std::size_t found =
      target_tree.nearest_neighbor_search(q, &nn_idx, &sq_dist, knn_setting);
    nn_sq_dists[i] = (found > 0) ? sq_dist : std::numeric_limits<double>::infinity();
    if (found == 0 || sq_dist > dist_thresh_sq) {
      is_candidate[i] = 1;
    }
  }

  // Pass 2: Group residual candidates on a 2D XY grid (8-connected BFS)
  std::unordered_map<CellKey, std::vector<std::size_t>, CellKeyHash> cand_grid;
  cand_grid.reserve(n / 4 + 16);
  for (std::size_t i = 0; i < n; ++i) {
    if (is_candidate[i]) {
      cand_grid[toCell(map_pts[i].x(), map_pts[i].y(), inv_cell)].push_back(i);
    }
  }

  if (cand_grid.empty()) {
    return out;
  }

  std::vector<std::uint8_t> is_dynamic(n, 0);
  std::unordered_set<CellKey, CellKeyHash> dilated_cells;
  std::vector<ClusterBox> confirmed_boxes;
  std::unordered_set<CellKey, CellKeyHash> visited;
  visited.reserve(cand_grid.size());

  for (const auto & kv : cand_grid) {
    if (visited.count(kv.first) > 0) {
      continue;
    }

    std::queue<CellKey> q;
    std::vector<CellKey> comp_cells;
    std::vector<std::size_t> comp_pts;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    visited.insert(kv.first);
    q.push(kv.first);

    while (!q.empty()) {
      const CellKey cur = q.front();
      q.pop();
      comp_cells.push_back(cur);

      const auto it_cur = cand_grid.find(cur);
      if (it_cur != cand_grid.end()) {
        for (const std::size_t pt_idx : it_cur->second) {
          comp_pts.push_back(pt_idx);
          const double px = map_pts[pt_idx].x();
          const double py = map_pts[pt_idx].y();
          min_x = std::min(min_x, px);
          max_x = std::max(max_x, px);
          min_y = std::min(min_y, py);
          max_y = std::max(max_y, py);
        }
      }

      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const CellKey nb{cur.x + dx, cur.y + dy};
          if (cand_grid.count(nb) > 0 && visited.count(nb) == 0) {
            visited.insert(nb);
            q.push(nb);
          }
        }
      }
    }

    if (static_cast<int>(comp_pts.size()) < min_cluster_pts) {
      continue;
    }

    const double diam = std::hypot(max_x - min_x, max_y - min_y);
    if (diam > max_diam) {
      ++out.rejected_large_clusters;
      continue;
    }

    ++out.confirmed_clusters;
    for (const std::size_t pt_idx : comp_pts) {
      is_dynamic[pt_idx] = 1;
    }

    if (margin_m > 0.0) {
      confirmed_boxes.push_back(
        ClusterBox{min_x - margin_m, max_x + margin_m, min_y - margin_m, max_y + margin_m});
      for (const CellKey & c : comp_cells) {
        for (int dx = -dilate_cells; dx <= dilate_cells; ++dx) {
          for (int dy = -dilate_cells; dy <= dilate_cells; ++dy) {
            dilated_cells.insert(CellKey{c.x + dx, c.y + dy});
          }
        }
      }
    }
  }

  if (out.confirmed_clusters == 0) {
    return out;
  }

  // Pass 3: Strip lower bumper/skirt points inside dilated dynamic cluster footprints while
  // protecting static floor/wall points sitting within ground_protect_z_m of the prior map.
  if (!dilated_cells.empty()) {
    for (std::size_t i = 0; i < n; ++i) {
      if (is_dynamic[i] || !in_z_band[i]) {
        continue;
      }
      if (nn_sq_dists[i] <= ground_protect_sq) {
        continue;
      }
      const double px = map_pts[i].x();
      const double py = map_pts[i].y();
      const CellKey c = toCell(px, py, inv_cell);
      if (dilated_cells.count(c) == 0) {
        continue;
      }
      for (const auto & box : confirmed_boxes) {
        if (px >= box.min_x && px <= box.max_x && py >= box.min_y && py <= box.max_y) {
          is_dynamic[i] = 1;
          break;
        }
      }
    }
  }

  std::size_t dyn_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (is_dynamic[i]) {
      ++dyn_cnt;
    }
  }

  if (dyn_cnt == 0) {
    return out;
  }

  const std::size_t stat_cnt = n - dyn_cnt;
  const double dyn_ratio = static_cast<double>(dyn_cnt) / static_cast<double>(n);
  if (dyn_ratio > max_ratio || stat_cnt < min_static) {
    out.fallback_triggered = true;
    out.static_cloud = source;
    out.static_points = n;
    out.dynamic_points = 0;
    return out;
  }

  auto filtered = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  filtered->points.reserve(stat_cnt);
  pcl::PointCloud<pcl::PointXYZ>::Ptr dyn_cloud;
  if (build_dynamic_cloud) {
    dyn_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    dyn_cloud->points.reserve(dyn_cnt);
  }

  for (std::size_t i = 0; i < n; ++i) {
    if (!is_dynamic[i]) {
      filtered->points.push_back(source->points[i]);
    } else if (dyn_cloud) {
      pcl::PointXYZ p;
      p.x = static_cast<float>(map_pts[i].x());
      p.y = static_cast<float>(map_pts[i].y());
      p.z = static_cast<float>(map_pts[i].z());
      dyn_cloud->points.push_back(p);
    }
  }

  filtered->width = static_cast<std::uint32_t>(filtered->points.size());
  filtered->height = 1;
  filtered->is_dense = true;

  if (dyn_cloud) {
    dyn_cloud->width = static_cast<std::uint32_t>(dyn_cloud->points.size());
    dyn_cloud->height = 1;
    dyn_cloud->is_dense = true;
  }

  out.static_cloud = std::move(filtered);
  out.dynamic_cloud_map = std::move(dyn_cloud);
  out.static_points = stat_cnt;
  out.dynamic_points = dyn_cnt;
  return out;
}

}  // namespace small_gicp_relocalization
