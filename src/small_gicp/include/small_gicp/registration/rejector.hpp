// SPDX-FileCopyrightText: Copyright 2024 Kenji Koide
// SPDX-License-Identifier: MIT
#pragma once

#include <cmath>
#include <limits>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace small_gicp {

/// @brief Null correspondence rejector. This class accepts all input correspondences.
struct NullRejector {
  template <typename TargetPointCloud, typename SourcePointCloud>
  bool operator()(const TargetPointCloud& target, const SourcePointCloud& source, const Eigen::Isometry3d& T, size_t target_index, size_t source_index, double sq_dist) const {
    return false;
  }

  double max_search_dist_sq() const { return std::numeric_limits<double>::max(); }
};

/// @brief Rejecting correspondences with large distances.
struct DistanceRejector {
  DistanceRejector() : max_dist_sq(1.0) {}

  template <typename TargetPointCloud, typename SourcePointCloud>
  bool operator()(const TargetPointCloud& target, const SourcePointCloud& source, const Eigen::Isometry3d& T, size_t target_index, size_t source_index, double sq_dist) const {
    return sq_dist > max_dist_sq;
  }

  // Slight ULP bump so exact boundary points (sq_dist == max_dist_sq) are still returned and
  // evaluated identically to unbounded search while pruning all farther KdTree branches.
  double max_search_dist_sq() const {
    return std::nextafter(max_dist_sq, std::numeric_limits<double>::infinity());
  }

  double max_dist_sq;  ///< Maximum squared distance between corresponding points
};

}  // namespace small_gicp
