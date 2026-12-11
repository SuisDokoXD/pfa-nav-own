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

#ifndef POINT_LIO__VOXEL_PCD_ACCUMULATOR_HPP_
#define POINT_LIO__VOXEL_PCD_ACCUMULATOR_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_set>

namespace point_lio_map
{

struct VoxelPcdAccumulatorParams
{
  // <= 0 disables voxel deduplication (preserves raw legacy append behavior).
  double voxel_leaf_size = 0.05;
  // Z range filter (in camera_init frame); disabled when min_z >= max_z.
  double min_z = -100.0;
  double max_z = 100.0;
  // Optional hard cap on accumulated points (0 = unlimited).
  std::size_t max_points = 0;
};

/// O(1)-per-point online voxel deduplicator and Z-cropper for Point-LIO PCD saving.
/// Prevents unbounded memory/file growth (150+ MB raw duplicates and 3..18 m ceiling
/// skybox bloat) during multi-minute SLAM mapping while preserving full geometric detail.
class VoxelPcdAccumulator
{
public:
  VoxelPcdAccumulator() = default;

  void configure(const VoxelPcdAccumulatorParams & params)
  {
    params_ = params;
    inv_leaf_ = (params_.voxel_leaf_size > 1e-4) ? (1.0 / params_.voxel_leaf_size) : 0.0;
    z_filter_enabled_ = (params_.min_z < params_.max_z);
  }

  void clear()
  {
    occupied_voxels_.clear();
    total_input_points_ = 0;
    total_kept_points_ = 0;
    total_z_filtered_ = 0;
    total_dedup_skipped_ = 0;
  }

  template <typename CloudT>
  std::size_t append(const CloudT & src, CloudT & dst)
  {
    std::size_t added = 0;
    const bool dedup = (inv_leaf_ > 0.0);
    for (const auto & pt : src.points) {
      ++total_input_points_;
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      if (z_filter_enabled_ && (pt.z < params_.min_z || pt.z > params_.max_z)) {
        ++total_z_filtered_;
        continue;
      }
      if (params_.max_points > 0 && dst.points.size() >= params_.max_points) {
        break;
      }
      if (dedup) {
        const std::int64_t ix = static_cast<std::int64_t>(std::floor(pt.x * inv_leaf_));
        const std::int64_t iy = static_cast<std::int64_t>(std::floor(pt.y * inv_leaf_));
        const std::int64_t iz = static_cast<std::int64_t>(std::floor(pt.z * inv_leaf_));
        const std::uint64_t key = packKey(ix, iy, iz);
        if (!occupied_voxels_.emplace(key).second) {
          ++total_dedup_skipped_;
          continue;
        }
      }
      dst.points.push_back(pt);
      ++added;
      ++total_kept_points_;
    }
    dst.width = static_cast<std::uint32_t>(dst.points.size());
    dst.height = 1;
    dst.is_dense = true;
    return added;
  }

  std::size_t voxelCount() const { return occupied_voxels_.size(); }
  std::size_t totalInputPoints() const { return total_input_points_; }
  std::size_t totalKeptPoints() const { return total_kept_points_; }
  std::size_t totalZFiltered() const { return total_z_filtered_; }
  std::size_t totalDedupSkipped() const { return total_dedup_skipped_; }
  const VoxelPcdAccumulatorParams & params() const { return params_; }

private:
  static std::uint64_t packKey(std::int64_t ix, std::int64_t iy, std::int64_t iz)
  {
    // 21 signed bits per axis: [-1048576, +1048575] -> +/-52 km at 0.05 m leaf size.
    constexpr std::int64_t kBias = 1LL << 20;
    constexpr std::uint64_t kMask = (1ULL << 21) - 1ULL;
    const std::uint64_t ux = static_cast<std::uint64_t>(ix + kBias) & kMask;
    const std::uint64_t uy = static_cast<std::uint64_t>(iy + kBias) & kMask;
    const std::uint64_t uz = static_cast<std::uint64_t>(iz + kBias) & kMask;
    return (ux << 42) | (uy << 21) | uz;
  }

  VoxelPcdAccumulatorParams params_;
  double inv_leaf_ = 20.0;
  bool z_filter_enabled_ = false;
  std::unordered_set<std::uint64_t> occupied_voxels_;
  std::size_t total_input_points_ = 0;
  std::size_t total_kept_points_ = 0;
  std::size_t total_z_filtered_ = 0;
  std::size_t total_dedup_skipped_ = 0;
};

}  // namespace point_lio_map

#endif  // POINT_LIO__VOXEL_PCD_ACCUMULATOR_HPP_
