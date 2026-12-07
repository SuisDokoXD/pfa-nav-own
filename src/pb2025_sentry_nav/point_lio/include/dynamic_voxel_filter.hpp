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

#ifndef POINT_LIO__DYNAMIC_VOXEL_FILTER_HPP_
#define POINT_LIO__DYNAMIC_VOXEL_FILTER_HPP_

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace point_lio_dyn
{

struct DynamicVoxelFilterParams
{
  bool enable = false;
  double voxel_size_m = 0.20;
  int grid_nx = 128;                   // Rounded up to power-of-2 (>= 16): 25.6 m X window
  int grid_ny = 128;                   // Rounded up to power-of-2 (>= 16): 25.6 m Y window
  int grid_nz = 16;                    // Rounded up to power-of-2 (>= 8): 3.2 m Z window
  double min_rel_z_m = -0.18;          // Above flat floor (sensor @ 0.300 m TOP / 0.218 m BOTTOM)
  double max_rel_z_m = 0.85;           // Covers all RM robots while ignoring high trusses/ceilings
  double ekf_skip_min_rel_z_m = -1e6;  // Optional higher floor cutoff for EKF skip only (protects Z planes)
  double z_jump_reset_thresh_m = 0.0;  // Non-lift |dZ| per frame to clear ever_free (<=0 disables)
  int z_jump_settle_frames = 5;        // Pause EKF dynamic skip for N frames after Z-jump reset
  double ray_min_start_range_m = 0.85; // Protects near-field dual-LiDAR baseline parallax
  double ray_end_margin_m = 0.40;      // Stop rays 40 cm short of hit point
  double max_ray_range_m = 8.5;        // Max ray-march distance for free-space evidence
  int min_free_hits = 3;               // Scans required to confirm a voxel as ever_free
  double occ_guard_sec = 1.5;          // Suppress free promotion if any 26-neighbor was static-occ
  double free_ttl_sec = 4.0;           // Free-space TTL to stay immune to long-term LIO drift
  double dynamic_hold_sec = 10.0;      // Keep stopped dynamic object masked while present
  int static_wall_lock_hits = 3;       // Halt cluster expansion at static walls/floors (>= min_free_hits)
  int min_cluster_points = 2;          // Reject 1-point noise speckles
  double max_cluster_xy_extent_m = 2.2;// Max robot cluster XY diameter before reverting to seeds
  double max_dynamic_ratio = 0.45;     // Frame-level safety fallback if > 45% flagged
  int min_static_points = 80;          // Frame-level safety fallback if too few static points
};

struct DynamicFrameStats
{
  bool applied = false;
  bool fallback_triggered = false;
  bool z_jump_reset = false;
  std::size_t input_points = 0;
  std::size_t dynamic_points = 0;
  std::size_t static_points = 0;
  std::size_t seed_points = 0;
  std::size_t confirmed_clusters = 0;
};

class DynamicVoxelFilter
{
public:
  explicit DynamicVoxelFilter(const DynamicVoxelFilterParams & params = {});

  void setParams(const DynamicVoxelFilterParams & params);
  const DynamicVoxelFilterParams & params() const { return params_; }
  void reset();

  // Fast O(1) per-point queries for Point-LIO's point-by-point EKF update (h_model).
  bool isPointActiveFree(
    double wx, double wy, double wz, double sensor_z, double now_sec) const;
  bool isPointActiveFreeForEkf(
    double wx, double wy, double wz, double sensor_z, double now_sec) const;
  bool ekfSkipAllowed() const noexcept { return ekf_settle_remaining_ == 0; }

  // Zero-allocation post-EKF full-frame classification (seed + 26-connected BFS cluster expansion
  // + safety fallback) followed by static-occupancy 26-neighbor stamping and 3D DDA ray-marching.
  // When suppress_z_jump_reset is true (e.g. physical lifter stroke), sensor Z motion does not
  // trigger an abrupt Z-jump reset.
  DynamicFrameStats classifyAndUpdate(
    const Eigen::Vector3d & sensor_origin_world,
    const std::vector<Eigen::Vector3d> & points_world,
    double now_sec,
    bool pause_free_promotion,
    std::vector<std::uint8_t> & out_dynamic_mask,
    bool suppress_z_jump_reset = false);

private:
  struct GridCoord
  {
    std::int32_t x = 0;
    std::int32_t y = 0;
    std::int32_t z = 0;
  };

  struct VoxelCell
  {
    std::int32_t gx = INT32_MIN;
    std::int32_t gy = 0;
    std::int32_t gz = 0;
    double last_free_time = -1e9;
    double last_static_occ_time = -1e9;
    double last_static_near_time = -1e9;  // Pre-dilated 26-neighbor static occupancy timestamp
    double last_dyn_time = -1e9;
    std::uint32_t last_free_seq = 0;
    std::uint32_t last_occ_seq = 0;
    std::uint32_t head_seq = 0;
    std::uint32_t seed_seq = 0;
    std::uint32_t visit_seq = 0;
    std::int32_t head_pt_idx = -1;
    std::uint16_t free_hits = 0;
    std::uint16_t static_occ_hits = 0;
    bool ever_free = false;
  };

  inline std::size_t flatIndex(std::int32_t gx, std::int32_t gy, std::int32_t gz) const noexcept
  {
    const std::size_t ix = static_cast<std::size_t>(gx & mask_x_);
    const std::size_t iy = static_cast<std::size_t>(gy & mask_y_);
    const std::size_t iz = static_cast<std::size_t>(gz & mask_z_);
    return ((iz << shift_y_) | iy) << shift_x_ | ix;
  }

  inline bool inWindow(std::int32_t gx, std::int32_t gy, std::int32_t gz) const noexcept
  {
    return has_center_ &&
           (std::abs(gx - center_gx_) <= half_nx_) &&
           (std::abs(gy - center_gy_) <= half_ny_) &&
           (std::abs(gz - center_gz_) <= half_nz_);
  }

  inline const VoxelCell * findCell(
    std::int32_t gx, std::int32_t gy, std::int32_t gz) const noexcept
  {
    if (!inWindow(gx, gy, gz) || grid_.empty()) {
      return nullptr;
    }
    const VoxelCell & c = grid_[flatIndex(gx, gy, gz)];
    return (c.gx == gx && c.gy == gy && c.gz == gz) ? &c : nullptr;
  }

  inline VoxelCell & getOrResetCell(std::int32_t gx, std::int32_t gy, std::int32_t gz) noexcept
  {
    VoxelCell & c = grid_[flatIndex(gx, gy, gz)];
    if (c.gx != gx || c.gy != gy || c.gz != gz) {
      c = VoxelCell{};
      c.gx = gx;
      c.gy = gy;
      c.gz = gz;
    }
    return c;
  }

  inline bool isCellActiveFree(const VoxelCell & cell, double now_sec) const noexcept;
  void stampStaticOccNeighbors(
    std::int32_t gx, std::int32_t gy, std::int32_t gz, double now_sec) noexcept;
  void rayMarchFreeSpace(
    const Eigen::Vector3d & origin, const Eigen::Vector3d & hit_pt, double now_sec) noexcept;

  DynamicVoxelFilterParams params_;
  double inv_voxel_size_ = 5.0;
  int nx_ = 128;
  int ny_ = 128;
  int nz_ = 16;
  std::int32_t mask_x_ = 127;
  std::int32_t mask_y_ = 127;
  std::int32_t mask_z_ = 15;
  int shift_x_ = 7;
  int shift_y_ = 7;
  int half_nx_ = 62;
  int half_ny_ = 62;
  int half_nz_ = 6;

  bool has_center_ = false;
  bool has_prev_sensor_z_ = false;
  double prev_sensor_z_ = 0.0;
  int ekf_settle_remaining_ = 0;
  std::int32_t center_gx_ = 0;
  std::int32_t center_gy_ = 0;
  std::int32_t center_gz_ = 0;
  std::uint32_t frame_seq_ = 0;

  std::vector<VoxelCell> grid_;

  // Reusable per-frame scratch buffers (zero heap allocations in steady state)
  std::vector<std::int32_t> next_pt_idx_;
  std::vector<GridCoord> seed_coords_;
  std::vector<GridCoord> bfs_queue_;
  std::vector<std::size_t> comp_pts_;
  std::vector<std::size_t> comp_seed_pts_;
  std::vector<std::size_t> ray_endpoint_indices_;
};

}  // namespace point_lio_dyn

#endif  // POINT_LIO__DYNAMIC_VOXEL_FILTER_HPP_
