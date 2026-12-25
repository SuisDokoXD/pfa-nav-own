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

#include "dynamic_voxel_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace point_lio_dyn
{
namespace
{

int nextPow2(int v, int min_v)
{
  int p = min_v;
  while (p < v && p < 1024) {
    p <<= 1;
  }
  return p;
}

int log2Pow2(int p)
{
  int s = 0;
  while ((p >> s) > 1) {
    ++s;
  }
  return s;
}

}  // namespace

DynamicVoxelFilter::DynamicVoxelFilter(const DynamicVoxelFilterParams & params)
{
  setParams(params);
}

void DynamicVoxelFilter::setParams(const DynamicVoxelFilterParams & params)
{
  params_ = params;
  const double vs = std::max(0.05, params_.voxel_size_m);
  params_.voxel_size_m = vs;
  inv_voxel_size_ = 1.0 / vs;
  nx_ = nextPow2(params_.grid_nx, 16);
  ny_ = nextPow2(params_.grid_ny, 16);
  nz_ = nextPow2(params_.grid_nz, 8);
  mask_x_ = static_cast<std::int32_t>(nx_ - 1);
  mask_y_ = static_cast<std::int32_t>(ny_ - 1);
  mask_z_ = static_cast<std::int32_t>(nz_ - 1);
  shift_x_ = log2Pow2(nx_);
  shift_y_ = log2Pow2(ny_);
  // Leave a 2-voxel border so 26-neighbor writes never alias across the ring boundary
  half_nx_ = std::max(1, (nx_ / 2) - 2);
  half_ny_ = std::max(1, (ny_ / 2) - 2);
  half_nz_ = std::max(1, (nz_ / 2) - 2);
  reset();
}

void DynamicVoxelFilter::reset()
{
  grid_.assign(
    static_cast<std::size_t>(nx_) * static_cast<std::size_t>(ny_) * static_cast<std::size_t>(nz_),
    VoxelCell{});
  has_center_ = false;
  has_prev_sensor_z_ = false;
  prev_sensor_z_ = 0.0;
  ekf_settle_remaining_ = 0;
  center_gx_ = 0;
  center_gy_ = 0;
  center_gz_ = 0;
  frame_seq_ = 0;
  next_pt_idx_.reserve(4096);
  seed_coords_.reserve(256);
  bfs_queue_.reserve(512);
  comp_pts_.reserve(512);
  comp_seed_pts_.reserve(256);
  ray_endpoint_indices_.reserve(2048);
}

inline bool DynamicVoxelFilter::isCellActiveFree(
  const VoxelCell & cell, double now_sec) const noexcept
{
  if (!cell.ever_free) {
    return false;
  }
  const double free_age = now_sec - cell.last_free_time;
  const bool fresh_free =
    (cell.last_free_time > -1e8) && (free_age >= -0.1) && (free_age <= params_.free_ttl_sec);
  const double dyn_age = now_sec - cell.last_dyn_time;
  const bool held_dyn =
    (cell.last_dyn_time > -1e8) && (dyn_age >= -0.1) && (dyn_age <= params_.dynamic_hold_sec);
  return fresh_free || held_dyn;
}

bool DynamicVoxelFilter::isPointActiveFree(
  double wx, double wy, double wz, double sensor_z, double now_sec) const
{
  if (
    !params_.enable || !has_center_ || !std::isfinite(wx) || !std::isfinite(wy) ||
    !std::isfinite(wz) || !std::isfinite(sensor_z) || !std::isfinite(now_sec))
  {
    return false;
  }
  const double rel_z = wz - sensor_z;
  if (rel_z < params_.min_rel_z_m || rel_z > params_.max_rel_z_m) {
    return false;
  }
  const std::int32_t gx = static_cast<std::int32_t>(std::floor(wx * inv_voxel_size_));
  const std::int32_t gy = static_cast<std::int32_t>(std::floor(wy * inv_voxel_size_));
  const std::int32_t gz = static_cast<std::int32_t>(std::floor(wz * inv_voxel_size_));
  const VoxelCell * cell = findCell(gx, gy, gz);
  return (cell != nullptr) && isCellActiveFree(*cell, now_sec);
}

bool DynamicVoxelFilter::isPointActiveFreeForEkf(
  double wx, double wy, double wz, double sensor_z, double now_sec) const
{
  if (ekf_settle_remaining_ > 0) {
    return false;
  }
  const double rel_z = wz - sensor_z;
  if (rel_z < params_.ekf_skip_min_rel_z_m) {
    return false;
  }
  return isPointActiveFree(wx, wy, wz, sensor_z, now_sec);
}

void DynamicVoxelFilter::stampStaticOccNeighbors(
  std::int32_t gx, std::int32_t gy, std::int32_t gz, double now_sec) noexcept
{
  for (int dz = -1; dz <= 1; ++dz) {
    const std::int32_t nz = gz + dz;
    if (std::abs(nz - center_gz_) > half_nz_) {
      continue;
    }
    for (int dy = -1; dy <= 1; ++dy) {
      const std::int32_t ny = gy + dy;
      if (std::abs(ny - center_gy_) > half_ny_) {
        continue;
      }
      for (int dx = -1; dx <= 1; ++dx) {
        const std::int32_t nx = gx + dx;
        if (std::abs(nx - center_gx_) > half_nx_) {
          continue;
        }
        VoxelCell & nb = getOrResetCell(nx, ny, nz);
        nb.last_static_near_time = now_sec;
      }
    }
  }
}

void DynamicVoxelFilter::rayMarchFreeSpace(
  const Eigen::Vector3d & origin, const Eigen::Vector3d & hit_pt, double now_sec) noexcept
{
  const double dx = hit_pt.x() - origin.x();
  const double dy = hit_pt.y() - origin.y();
  const double dz = hit_pt.z() - origin.z();
  const double dist_sq = dx * dx + dy * dy + dz * dz;
  const double r_start = std::max(0.1, params_.ray_min_start_range_m);
  const double r_margin = std::max(0.05, params_.ray_end_margin_m);
  const double min_dist = r_start + r_margin;
  if (dist_sq <= min_dist * min_dist) {
    return;
  }

  const double dist = std::sqrt(dist_sq);
  const double r_end = std::min(dist - r_margin, params_.max_ray_range_m);
  if (r_end <= r_start) {
    return;
  }

  const double inv_dist = 1.0 / dist;
  const double dir_x = dx * inv_dist;
  const double dir_y = dy * inv_dist;
  const double dir_z = dz * inv_dist;

  const double p0x = origin.x() + dir_x * r_start;
  const double p0y = origin.y() + dir_y * r_start;
  const double p0z = origin.z() + dir_z * r_start;
  const double march_len = r_end - r_start;
  const double vs = params_.voxel_size_m;
  const double guard = std::max(0.0, params_.occ_guard_sec);
  const int min_free = std::max(1, params_.min_free_hits);

  std::int32_t gx = static_cast<std::int32_t>(std::floor(p0x * inv_voxel_size_));
  std::int32_t gy = static_cast<std::int32_t>(std::floor(p0y * inv_voxel_size_));
  std::int32_t gz = static_cast<std::int32_t>(std::floor(p0z * inv_voxel_size_));

  const int step_x = (dir_x >= 0.0) ? 1 : -1;
  const int step_y = (dir_y >= 0.0) ? 1 : -1;
  const int step_z = (dir_z >= 0.0) ? 1 : -1;

  auto initAxis = [&](double pos, double d, std::int32_t g, int step, double & t_max, double & t_delta) {
    if (std::abs(d) < 1e-9) {
      t_max = std::numeric_limits<double>::infinity();
      t_delta = std::numeric_limits<double>::infinity();
      return;
    }
    const double next_b = (step > 0) ? (static_cast<double>(g + 1) * vs) : (static_cast<double>(g) * vs);
    t_max = (next_b - pos) / d;
    t_delta = vs / std::abs(d);
  };

  double t_max_x = 0.0, t_delta_x = 0.0;
  double t_max_y = 0.0, t_delta_y = 0.0;
  double t_max_z = 0.0, t_delta_z = 0.0;
  initAxis(p0x, dir_x, gx, step_x, t_max_x, t_delta_x);
  initAxis(p0y, dir_y, gy, step_y, t_max_y, t_delta_y);
  initAxis(p0z, dir_z, gz, step_z, t_max_z, t_delta_z);

  const int max_steps = static_cast<int>(std::ceil(march_len * inv_voxel_size_ * 3.0)) + 4;
  double t_cur = 0.0;
  const std::uint32_t seq = frame_seq_;

  for (int s = 0; s < max_steps && t_cur <= march_len; ++s) {
    if (inWindow(gx, gy, gz)) {
      VoxelCell & cell = getOrResetCell(gx, gy, gz);
      if (cell.last_free_seq != seq) {
        cell.last_free_seq = seq;
        // O(1) check against pre-dilated 26-neighbor static occupancy timestamp
        const double occ_age = now_sec - cell.last_static_near_time;
        if (cell.last_static_near_time <= -1e8 || occ_age < -0.1 || occ_age > guard) {
          if (cell.free_hits < 60000U) {
            ++cell.free_hits;
          }
          cell.last_free_time = now_sec;
          if (static_cast<int>(cell.free_hits) >= min_free) {
            cell.ever_free = true;
          }
        }
      }
    }

    if (t_max_x <= t_max_y && t_max_x <= t_max_z) {
      t_cur = t_max_x;
      t_max_x += t_delta_x;
      gx += step_x;
    } else if (t_max_y <= t_max_z) {
      t_cur = t_max_y;
      t_max_y += t_delta_y;
      gy += step_y;
    } else {
      t_cur = t_max_z;
      t_max_z += t_delta_z;
      gz += step_z;
    }
  }
}

DynamicFrameStats DynamicVoxelFilter::classifyAndUpdate(
  const Eigen::Vector3d & sensor_origin_world,
  const std::vector<Eigen::Vector3d> & points_world,
  double now_sec,
  bool pause_free_promotion,
  std::vector<std::uint8_t> & out_dynamic_mask,
  bool suppress_z_jump_reset)
{
  const std::size_t n = points_world.size();
  out_dynamic_mask.assign(n, 0);

  DynamicFrameStats stats;
  stats.input_points = n;
  stats.static_points = n;

  if (!params_.enable || n == 0) {
    return stats;
  }

  stats.applied = true;

  // Non-lift abrupt Z-jump detector: break positive feedback loop where a Point-LIO vertical jump
  // shifts static floor/ramp/ceiling points into old ever_free voxels and gets them skipped!
  const double cur_z = sensor_origin_world.z();
  if (std::isfinite(cur_z)) {
    if (!suppress_z_jump_reset && has_prev_sensor_z_ && params_.z_jump_reset_thresh_m > 0.0 &&
        std::abs(cur_z - prev_sensor_z_) > params_.z_jump_reset_thresh_m)
    {
      reset();
      has_prev_sensor_z_ = true;
      prev_sensor_z_ = cur_z;
      ekf_settle_remaining_ = std::max(0, params_.z_jump_settle_frames);
      stats.z_jump_reset = true;
      stats.fallback_triggered = true;
      // Anchor new window and seed static occupancy at the post-jump height without ray-marching.
      frame_seq_ = 1;
      center_gx_ = static_cast<std::int32_t>(std::floor(sensor_origin_world.x() * inv_voxel_size_));
      center_gy_ = static_cast<std::int32_t>(std::floor(sensor_origin_world.y() * inv_voxel_size_));
      center_gz_ = static_cast<std::int32_t>(std::floor(cur_z * inv_voxel_size_));
      has_center_ = true;
      for (std::size_t i = 0; i < n; ++i) {
        const Eigen::Vector3d & p = points_world[i];
        if (!p.allFinite()) {
          continue;
        }
        const std::int32_t gx = static_cast<std::int32_t>(std::floor(p.x() * inv_voxel_size_));
        const std::int32_t gy = static_cast<std::int32_t>(std::floor(p.y() * inv_voxel_size_));
        const std::int32_t gz = static_cast<std::int32_t>(std::floor(p.z() * inv_voxel_size_));
        if (!inWindow(gx, gy, gz)) {
          continue;
        }
        VoxelCell & cell = getOrResetCell(gx, gy, gz);
        if (cell.last_occ_seq != frame_seq_) {
          cell.last_occ_seq = frame_seq_;
          cell.last_static_occ_time = now_sec;
          cell.static_occ_hits = 1;
          stampStaticOccNeighbors(gx, gy, gz, now_sec);
        }
      }
      return stats;
    }
    has_prev_sensor_z_ = true;
    prev_sensor_z_ = cur_z;
  }
  if (ekf_settle_remaining_ > 0) {
    --ekf_settle_remaining_;
  }
  ++frame_seq_;
  if (frame_seq_ == 0) {
    // Handle rare 32-bit wraparound cleanly by resetting sequence stamps
    for (auto & c : grid_) {
      c.last_free_seq = 0;
      c.last_occ_seq = 0;
      c.head_seq = 0;
      c.seed_seq = 0;
      c.visit_seq = 0;
    }
    frame_seq_ = 1;
  }
  const std::uint32_t seq = frame_seq_;

  center_gx_ = static_cast<std::int32_t>(std::floor(sensor_origin_world.x() * inv_voxel_size_));
  center_gy_ = static_cast<std::int32_t>(std::floor(sensor_origin_world.y() * inv_voxel_size_));
  center_gz_ = static_cast<std::int32_t>(std::floor(sensor_origin_world.z() * inv_voxel_size_));
  has_center_ = true;

  // Step A: Zero-allocation intrusive linked-list bucketing + ever_free seed discovery
  next_pt_idx_.assign(n, -1);
  seed_coords_.clear();
  const double sensor_z = sensor_origin_world.z();
  const double min_rz = params_.min_rel_z_m;
  const double max_rz = params_.max_rel_z_m;

  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d & p = points_world[i];
    if (!p.allFinite()) {
      continue;
    }
    const double rel_z = p.z() - sensor_z;
    if (rel_z < min_rz || rel_z > max_rz) {
      continue;
    }
    const std::int32_t gx = static_cast<std::int32_t>(std::floor(p.x() * inv_voxel_size_));
    const std::int32_t gy = static_cast<std::int32_t>(std::floor(p.y() * inv_voxel_size_));
    const std::int32_t gz = static_cast<std::int32_t>(std::floor(p.z() * inv_voxel_size_));
    if (!inWindow(gx, gy, gz)) {
      continue;
    }
    VoxelCell & cell = getOrResetCell(gx, gy, gz);
    if (cell.head_seq != seq) {
      cell.head_seq = seq;
      cell.head_pt_idx = static_cast<std::int32_t>(i);
    } else {
      next_pt_idx_[i] = cell.head_pt_idx;
      cell.head_pt_idx = static_cast<std::int32_t>(i);
    }

    if (isCellActiveFree(cell, now_sec)) {
      ++stats.seed_points;
      if (cell.seed_seq != seq) {
        cell.seed_seq = seq;
        seed_coords_.push_back(GridCoord{gx, gy, gz});
      }
    }
  }

  // Zero-allocation 26-connected BFS cluster expansion from dynamic seeds
  const int wall_lock_hits = std::max(1, params_.static_wall_lock_hits);
  const int min_cluster_pts = std::max(1, params_.min_cluster_points);
  const double max_extent = std::max(0.3, params_.max_cluster_xy_extent_m);

  for (const GridCoord & seed : seed_coords_) {
    VoxelCell * seed_cell = &grid_[flatIndex(seed.x, seed.y, seed.z)];
    if (seed_cell->visit_seq == seq) {
      continue;
    }

    bfs_queue_.clear();
    comp_pts_.clear();
    comp_seed_pts_.clear();
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();

    seed_cell->visit_seq = seq;
    bfs_queue_.push_back(seed);
    std::size_t q_head = 0;

    while (q_head < bfs_queue_.size()) {
      const GridCoord cur = bfs_queue_[q_head++];
      const VoxelCell & cur_cell = grid_[flatIndex(cur.x, cur.y, cur.z)];
      const bool cur_is_seed = (cur_cell.seed_seq == seq);

      for (std::int32_t pi = cur_cell.head_pt_idx; pi >= 0; pi = next_pt_idx_[static_cast<std::size_t>(pi)]) {
        const std::size_t idx = static_cast<std::size_t>(pi);
        comp_pts_.push_back(idx);
        if (cur_is_seed) {
          comp_seed_pts_.push_back(idx);
        }
        const Eigen::Vector3d & p = points_world[idx];
        min_x = std::min(min_x, p.x());
        max_x = std::max(max_x, p.x());
        min_y = std::min(min_y, p.y());
        max_y = std::max(max_y, p.y());
      }

      for (int dz = -1; dz <= 1; ++dz) {
        const std::int32_t nz = cur.z + dz;
        if (std::abs(nz - center_gz_) > half_nz_) {
          continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
          const std::int32_t ny = cur.y + dy;
          if (std::abs(ny - center_gy_) > half_ny_) {
            continue;
          }
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0 && dz == 0) {
              continue;
            }
            const std::int32_t nx = cur.x + dx;
            if (std::abs(nx - center_gx_) > half_nx_) {
              continue;
            }
            VoxelCell & nb = grid_[flatIndex(nx, ny, nz)];
            if (nb.gx != nx || nb.gy != ny || nb.gz != nz) {
              continue;
            }
            if (nb.head_seq != seq || nb.visit_seq == seq) {
              continue;
            }
            if (!isCellActiveFree(nb, now_sec) &&
                static_cast<int>(nb.static_occ_hits) >= wall_lock_hits)
            {
              continue;
            }
            nb.visit_seq = seq;
            bfs_queue_.push_back(GridCoord{nx, ny, nz});
          }
        }
      }
    }

    if (static_cast<int>(comp_pts_.size()) < min_cluster_pts) {
      continue;
    }

    const double xy_extent = std::hypot(max_x - min_x, max_y - min_y);
    ++stats.confirmed_clusters;
    if (xy_extent <= max_extent) {
      for (const std::size_t idx : comp_pts_) {
        out_dynamic_mask[idx] = 1;
      }
    } else {
      for (const std::size_t idx : comp_seed_pts_) {
        out_dynamic_mask[idx] = 1;
      }
    }
  }

  // Step B: Frame-level safety ratio & minimum static points fallback
  std::size_t dyn_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (out_dynamic_mask[i]) {
      ++dyn_cnt;
    }
  }
  const std::size_t stat_cnt = n - dyn_cnt;
  const double dyn_ratio = static_cast<double>(dyn_cnt) / static_cast<double>(n);
  if (dyn_cnt > 0 &&
      (dyn_ratio > std::clamp(params_.max_dynamic_ratio, 0.05, 0.95) ||
       stat_cnt < static_cast<std::size_t>(std::max(1, params_.min_static_points))))
  {
    stats.fallback_triggered = true;
    out_dynamic_mask.assign(n, 0);
    dyn_cnt = 0;
  }

  stats.dynamic_points = dyn_cnt;
  stats.static_points = n - dyn_cnt;

  // Refresh dynamic hold timestamp on ever_free voxels hosting confirmed dynamic points
  for (std::size_t i = 0; i < n; ++i) {
    if (!out_dynamic_mask[i]) {
      continue;
    }
    const Eigen::Vector3d & p = points_world[i];
    const std::int32_t gx = static_cast<std::int32_t>(std::floor(p.x() * inv_voxel_size_));
    const std::int32_t gy = static_cast<std::int32_t>(std::floor(p.y() * inv_voxel_size_));
    const std::int32_t gz = static_cast<std::int32_t>(std::floor(p.z() * inv_voxel_size_));
    if (!inWindow(gx, gy, gz)) {
      continue;
    }
    VoxelCell & cell = getOrResetCell(gx, gy, gz);
    if (cell.ever_free) {
      cell.last_dyn_time = now_sec;
    }
  }

  // Step C: Update static occupancy & pre-dilate 26-neighbor static guard timestamps.
  // Deduplicate ray endpoints per unique voxel to cut redundant DDA work.
  ray_endpoint_indices_.clear();
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d & p = points_world[i];
    if (!p.allFinite()) {
      continue;
    }
    const std::int32_t gx = static_cast<std::int32_t>(std::floor(p.x() * inv_voxel_size_));
    const std::int32_t gy = static_cast<std::int32_t>(std::floor(p.y() * inv_voxel_size_));
    const std::int32_t gz = static_cast<std::int32_t>(std::floor(p.z() * inv_voxel_size_));

    if (!inWindow(gx, gy, gz)) {
      // Distant wall/hit beyond local window still casts a valid free-space ray through window!
      if (!out_dynamic_mask[i]) {
        const double rel_z = p.z() - sensor_z;
        if (rel_z >= min_rz - 0.5 && rel_z <= max_rz + 1.5) {
          ray_endpoint_indices_.push_back(i);
        }
      }
      continue;
    }

    if (out_dynamic_mask[i]) {
      continue;
    }

    VoxelCell & cell = getOrResetCell(gx, gy, gz);
    if (cell.last_occ_seq != seq) {
      cell.last_occ_seq = seq;
      cell.last_static_occ_time = now_sec;
      if (cell.static_occ_hits < 60000U) {
        ++cell.static_occ_hits;
      }
      if (cell.ever_free && !isCellActiveFree(cell, now_sec) &&
          static_cast<int>(cell.static_occ_hits) >= wall_lock_hits)
      {
        cell.ever_free = false;
        cell.free_hits = 0;
      }
      stampStaticOccNeighbors(gx, gy, gz, now_sec);
      ray_endpoint_indices_.push_back(i);
    }
  }

  // Step D: 3D DDA ray-marching from unique static voxel endpoints (paused during lifter strokes)
  if (!pause_free_promotion) {
    for (const std::size_t idx : ray_endpoint_indices_) {
      rayMarchFreeSpace(sensor_origin_world, points_world[idx], now_sec);
    }
  }

  return stats;
}

}  // namespace point_lio_dyn
