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

#include "voxel_clearance/clearance_grid.hpp"

#include <algorithm>
#include <cmath>

namespace voxel_clearance
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

inline int countTrailingZeros64(uint64_t v)
{
#if defined(__GNUC__) || defined(__clang__)
  return __builtin_ctzll(v);
#else
  int c = 0;
  while ((v & 1ULL) == 0ULL) {
    v >>= 1;
    ++c;
  }
  return c;
#endif
}

}  // namespace

ClearanceGrid::ClearanceGrid(const ClearanceParams & params)
{
  setParams(params);
}

void ClearanceGrid::reset()
{
  for (int sy = 0; sy < grid_width_; ++sy) {
    const size_t row_off = static_cast<size_t>(sy * row_words_);
    const size_t col_base = static_cast<size_t>(sy * grid_width_);
    for (int w = 0; w < row_words_; ++w) {
      uint64_t bits = row_bits_[row_off + static_cast<size_t>(w)];
      row_bits_[row_off + static_cast<size_t>(w)] = 0ULL;
      while (bits != 0ULL) {
        const int b = countTrailingZeros64(bits);
        bits &= (bits - 1ULL);
        const int sx = (w << 6) + b;
        columns_[col_base + static_cast<size_t>(sx)] = Column{};
      }
    }
  }
  classified_cells_.clear();
  mapping_cells_.clear();
  has_z_ref_ = false;
  z_ref_base_z_ = 0.0;
  z_ref_accum_dxy_ = 0.0;
  z_shift_epoch_stamp_ = -1e9;
  z_shift_invalidate_ground_mem_ = false;
}

void ClearanceGrid::markZShiftEpoch(double epoch_stamp_sec, bool invalidate_ground_memory)
{
  if (epoch_stamp_sec > z_shift_epoch_stamp_) {
    z_shift_epoch_stamp_ = epoch_stamp_sec;
    z_shift_invalidate_ground_mem_ = invalidate_ground_memory;
  } else if (invalidate_ground_memory && epoch_stamp_sec >= z_shift_epoch_stamp_ - 1e-3) {
    z_shift_invalidate_ground_mem_ = true;
  }
}

void ClearanceGrid::setParams(const ClearanceParams & params)
{
  const bool realloc_needed =
    columns_.empty() ||
    std::abs(params.xy_resolution - params_.xy_resolution) > 1e-9 ||
    std::abs(params.grid_radius - params_.grid_radius) > 1e-9;

  params_ = params;
  params_.xy_resolution = std::max(params_.xy_resolution, 0.02);
  params_.z_resolution = std::max(params_.z_resolution, 0.005);
  params_.grid_radius = std::max(params_.grid_radius, params_.xy_resolution * 4.0);

  inv_xy_res_ = 1.0 / params_.xy_resolution;
  inv_z_res_ = 1.0 / params_.z_resolution;
  grid_radius_sq_ = params_.grid_radius * params_.grid_radius;
  max_slope_rad_ = params_.max_traversable_slope_deg * kPi / 180.0;
  tan_max_slope_ = std::tan(max_slope_rad_);
  tan_min_vert_angle_ = std::tan(std::abs(params_.lidar_min_vert_angle_deg) * kPi / 180.0);
  tan_beam_pitch_step_ = std::tan(params_.lidar_beam_pitch_step_deg * kPi / 180.0);
  for (int dy = -2; dy <= 2; ++dy) {
    for (int dx = -2; dx <= 2; ++dx) {
      const double dd = params_.xy_resolution * std::sqrt(static_cast<double>(dx * dx + dy * dy));
      dist_5x5_[dy + 2][dx + 2] = dd;
      allowed_step_5x5_[dy + 2][dx + 2] =
        std::max(params_.max_step_height, dd * tan_max_slope_ + 0.025);
    }
  }

  if (realloc_needed) {
    half_width_ = static_cast<int>(std::ceil(params_.grid_radius / params_.xy_resolution));
    grid_width_ = 2 * half_width_ + 1;
    row_words_ = (grid_width_ + 63) >> 6;
    const size_t total_slots = static_cast<size_t>(grid_width_ * grid_width_);
    columns_.assign(total_slots, Column{});
    row_bits_.assign(static_cast<size_t>(grid_width_ * row_words_), 0ULL);
    active_cols_buf_.reserve(4096);
    to_clear_buf_.reserve(256);
    to_revert_lc_buf_.reserve(256);
    clusters_buf_.reserve(8);
    classified_cells_.clear();
    if (pose_initialized_) {
      center_ix_ = worldToGrid(robot_x_);
      center_iy_ = worldToGrid(robot_y_);
      center_slot_x_ = wrapIndex(center_ix_);
      center_slot_y_ = wrapIndex(center_iy_);
    }
  }
}

void ClearanceGrid::shiftVerticalFrame(double dz)
{
  const int d_iz = static_cast<int>(std::lround(dz * inv_z_res_));
  for (int sy = 0; sy < grid_width_; ++sy) {
    const size_t row_off = static_cast<size_t>(sy * row_words_);
    const size_t col_base = static_cast<size_t>(sy * grid_width_);
    for (int w = 0; w < row_words_; ++w) {
      uint64_t bits = row_bits_[row_off + static_cast<size_t>(w)];
      while (bits != 0ULL) {
        const int b = countTrailingZeros64(bits);
        bits &= (bits - 1ULL);
        const int sx = (w << 6) + b;
        Column & col = columns_[col_base + static_cast<size_t>(sx)];
        if (!col.initialized) {
          continue;
        }
        for (auto & bin : col.bins) {
          bin.iz += d_iz;
          bin.min_z += dz;
          bin.max_z += dz;
        }
        if (col.last_ground_stamp > -1e8) {
          col.last_ground_z += dz;
        }
      }
    }
  }
}

void ClearanceGrid::updateRobotPose(
  double robot_x, double robot_y, double base_z, double lidar_z_offset)
{
  if (pose_initialized_) {
    const double step_dxy = std::hypot(robot_x - robot_x_, robot_y - robot_y_);
    if (!has_z_ref_) {
      z_ref_base_z_ = base_z_;
      z_ref_accum_dxy_ = 0.0;
      has_z_ref_ = true;
    }
    z_ref_accum_dxy_ += step_dxy;
    const double dz_ref = base_z - z_ref_base_z_;
    // Even on a 33 deg ramp, horizontal travel dxy cannot change true terrain Z by > 0.65 * dxy.
    // A larger vertical step (e.g. Point-LIO Z drop/rebound during a stationary lift or ramp stall)
    // is a pure vertical frame shift: shift existing bins & ground memory in lockstep to prevent
    // flat floors from turning into a 1,000-cell false obstacle sea while keeping low beams intact.
    const double max_phys_dz = 0.65 * z_ref_accum_dxy_ + 0.08;
    if (std::abs(dz_ref) > max_phys_dz) {
      shiftVerticalFrame(dz_ref);
      z_ref_base_z_ = base_z;
      z_ref_accum_dxy_ = 0.0;
    } else if (z_ref_accum_dxy_ >= 0.25) {
      z_ref_base_z_ = base_z;
      z_ref_accum_dxy_ = 0.0;
    }
  } else {
    has_z_ref_ = true;
    z_ref_base_z_ = base_z;
    z_ref_accum_dxy_ = 0.0;
  }
  robot_x_ = robot_x;
  robot_y_ = robot_y;
  base_z_ = base_z;
  if (lidar_z_offset > 0.0) {
    lidar_z_offset_ = lidar_z_offset;
  }
  center_ix_ = worldToGrid(robot_x_);
  center_iy_ = worldToGrid(robot_y_);
  center_slot_x_ = wrapIndex(center_ix_);
  center_slot_y_ = wrapIndex(center_iy_);
  pose_initialized_ = true;
}

int ClearanceGrid::worldToGrid(double v) const
{
  return static_cast<int>(std::floor(v / params_.xy_resolution));
}

int ClearanceGrid::wrapIndex(int idx) const
{
  const int m = idx % grid_width_;
  return (m < 0) ? (m + grid_width_) : m;
}

void ClearanceGrid::resetColumnPreservingBins(Column & col, int world_ix, int world_iy)
{
  col.bins.clear();
  col.world_ix = world_ix;
  col.world_iy = world_iy;
  col.initialized = true;
  col.low_clearance_latch_until = -1.0;
  col.latched_clearance_m = -1.0;
  col.mapping_wall_until = -1.0;
  col.mapping_wall_x = 0.0;
  col.mapping_wall_y = 0.0;
  col.mapping_wall_z = 0.0;
  col.confirmed_low_clearance = false;
  col.fast_prior_dynamic = false;
  col.last_ground_z = 0.0;
  col.last_ground_stamp = -1e9;
  col.last_confirm_obs_stamp = -1e9;
  col.last_confirm_low_stamp = -1e9;
  col.consecutive_hard_frames = 0;
  col.consecutive_low_frames = 0;
  col.confirmed_obs_hits = 0;
  col.cluster0_points = 0;
  col.cluster0_height_span = 0.0;
  col.pure_free_frames = 0;
  col.active = false;
  col.has_ground = false;
  col.has_ground_memory = false;
  col.is_traversable_ground = false;
  col.is_step_obstacle = false;
  col.hard_reason = 0;
  col.has_overhead = false;
  col.overhead_thick = false;
  col.cluster0_thick = false;
  col.cluster0_min_z = 0.0;
  col.cluster0_last_stamp = -1e9;
  col.surface_z = 0.0;
  col.overhead_min_z = 0.0;
  col.overhead_last_stamp = -1e9;
  col.slope_rad = 0.0;
  col.classification = CellClass::UNKNOWN;
}

ClearanceGrid::Column * ClearanceGrid::getOrCreateColumn(int world_ix, int world_iy)
{
  const int dx = world_ix - center_ix_;
  const int dy = world_iy - center_iy_;
  if (std::abs(dx) > half_width_ || std::abs(dy) > half_width_) {
    return nullptr;
  }
  int sx = center_slot_x_ + dx;
  if (sx < 0) {
    sx += grid_width_;
  } else if (sx >= grid_width_) {
    sx -= grid_width_;
  }
  int sy = center_slot_y_ + dy;
  if (sy < 0) {
    sy += grid_width_;
  } else if (sy >= grid_width_) {
    sy -= grid_width_;
  }
  const size_t slot = static_cast<size_t>(sy * grid_width_ + sx);
  Column & col = columns_[slot];
  if (!col.initialized || col.world_ix != world_ix || col.world_iy != world_iy) {
    resetColumnPreservingBins(col, world_ix, world_iy);
  }
  row_bits_[static_cast<size_t>(sy * row_words_ + (sx >> 6))] |= (1ULL << (sx & 63));
  return &col;
}

const ClearanceGrid::Column * ClearanceGrid::findColumn(int world_ix, int world_iy) const
{
  const int dx = world_ix - center_ix_;
  const int dy = world_iy - center_iy_;
  if (std::abs(dx) > half_width_ || std::abs(dy) > half_width_) {
    return nullptr;
  }
  int sx = center_slot_x_ + dx;
  if (sx < 0) {
    sx += grid_width_;
  } else if (sx >= grid_width_) {
    sx -= grid_width_;
  }
  int sy = center_slot_y_ + dy;
  if (sy < 0) {
    sy += grid_width_;
  } else if (sy >= grid_width_) {
    sy -= grid_width_;
  }
  const Column & col = columns_[static_cast<size_t>(sy * grid_width_ + sx)];
  if (!col.initialized || col.world_ix != world_ix || col.world_iy != world_iy) {
    return nullptr;
  }
  return &col;
}

ClearanceGrid::Column * ClearanceGrid::findColumn(int world_ix, int world_iy)
{
  return const_cast<Column *>(
    static_cast<const ClearanceGrid *>(this)->findColumn(world_ix, world_iy));
}

void ClearanceGrid::insertPoints(
  const std::vector<Point3D> & points, double stamp_sec,
  const std::vector<Point3D> * sensor_origins)
{
  if (frozen_ || !pose_initialized_) {
    return;
  }

  const double self_max_z =
    base_z_ + std::max(params_.robot_height_high, params_.robot_height_low) +
    params_.self_filter_max_z_margin;
  const double self_min_z = base_z_ + params_.self_filter_min_z;
  const double skirt_r2 = 0.38 * 0.38;
  const double sensor_blind_r2 =
    (params_.sensor_blind_radius > 0.0 && sensor_origins != nullptr && !sensor_origins->empty())
    ? (params_.sensor_blind_radius * params_.sensor_blind_radius)
    : -1.0;
  const bool neg_dis_ratio = (params_.dis_ratio_z < 0.0);

  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }

    const double dx = p.x - robot_x_;
    const double dy = p.y - robot_y_;
    const double r2 = dx * dx + dy * dy;
    if (r2 > grid_radius_sq_) {
      continue;
    }

    // 2-tier robot self-filter:
    //  1) Full-height inner box (gimbal + lifter) within self_filter_half_x/y;
    //  2) Low chassis-skirt ring (r <= 0.38 m, rel_z in [0.045, 0.135] m) to reject spinning
    //     dongbu wheel carriers (r_max = 0.360 m, z <= 0.113 m) while preserving 0.795 m tunnel walls!
    const double rel_z = p.z - base_z_;
    if (std::abs(dx) <= params_.self_filter_half_x &&
        std::abs(dy) <= params_.self_filter_half_y &&
        p.z >= self_min_z && p.z <= self_max_z)
    {
      continue;
    }
    if (r2 <= skirt_r2 && rel_z >= 0.045 && rel_z <= 0.135) {
      continue;
    }
    if (sensor_blind_r2 > 0.0) {
      bool in_sensor_blind = false;
      for (const auto & s : *sensor_origins) {
        const double sdx = p.x - s.x;
        const double sdy = p.y - s.y;
        const double sdz = p.z - s.z;
        if (sdx * sdx + sdy * sdy + sdz * sdz <= sensor_blind_r2) {
          in_sensor_blind = true;
          break;
        }
      }
      if (in_sensor_blind) {
        continue;
      }
    }

    // Slope-aware vertical crop relative to chassis base_z (skip sqrt when inside [min_rel_z, max_rel_z])
    if (neg_dis_ratio || rel_z < params_.min_rel_z || rel_z > params_.max_rel_z) {
      const double dis = std::sqrt(r2);
      if (rel_z < params_.min_rel_z - params_.dis_ratio_z * dis ||
          rel_z > params_.max_rel_z + params_.dis_ratio_z * dis)
      {
        continue;
      }
    }

    const int wix = worldToGrid(p.x);
    const int wiy = worldToGrid(p.y);
    Column * col = getOrCreateColumn(wix, wiy);
    if (!col) {
      continue;
    }

    const int iz = static_cast<int>(std::floor(p.z / params_.z_resolution));
    auto & bins = col->bins;
    auto it = bins.begin();
    if (bins.size() <= 8) {
      while (it != bins.end() && it->iz < iz) {
        ++it;
      }
    } else {
      it = std::lower_bound(
        bins.begin(), bins.end(), iz,
        [](const ZBin & bin, int target_iz) { return bin.iz < target_iz; });
    }

    if (it != bins.end() && it->iz == iz) {
      it->count += 1;
      it->sum_x += p.x;
      it->sum_y += p.y;
      if (p.z < it->min_z) {
        it->min_z = p.z;
      }
      if (p.z > it->max_z) {
        it->max_z = p.z;
      }
      if (stamp_sec < it->first_stamp) {
        it->first_stamp = stamp_sec;
      }
      if (stamp_sec > it->last_stamp) {
        it->last_stamp = stamp_sec;
      }
    } else {
      ZBin bin;
      bin.iz = iz;
      bin.count = 1;
      bin.sum_x = p.x;
      bin.sum_y = p.y;
      bin.min_z = p.z;
      bin.max_z = p.z;
      bin.first_stamp = stamp_sec;
      bin.last_stamp = stamp_sec;
      bins.insert(it, bin);
    }
  }
}

void ClearanceGrid::classify(
  double now_sec,
  const std::function<bool(double, double)> & is_tunnel_mask_cell,
  bool emit_mapping_cells,
  const std::function<bool(double, double)> & is_prior_open_floor)
{
  classified_cells_.clear();
  mapping_cells_.clear();
  if (!pose_initialized_) {
    return;
  }

  const double mapping_r2_max =
    (params_.mapping_max_range > 0.0) ? (params_.mapping_max_range * params_.mapping_max_range) : 1e18;
  const bool do_mapping_hold = (params_.mapping_wall_hold_sec > 0.0);

  // Pass 1: traverse L1-resident row bitset in exact row-major (world_iy, world_ix) order.
  // Zero sorting needed and guarantees sequential cache locality + deterministic Pass 2B order.
  active_cols_buf_.clear();
  const double h_req_low_gap = params_.robot_height_low + params_.clearance_margin_low;
  const double xy_res_p1 = params_.xy_resolution;
  const double transient_r2_max =
    params_.transient_decay_max_range * params_.transient_decay_max_range;
  if (z_shift_epoch_stamp_ > now_sec + 1.0) {
    z_shift_epoch_stamp_ = -1e9;
    z_shift_invalidate_ground_mem_ = false;
  }
  const bool has_z_epoch =
    (params_.z_shift_stale_grace_sec > 0.0) && (z_shift_epoch_stamp_ > -1e8);
  const bool epoch_grace_expired =
    has_z_epoch && ((now_sec - z_shift_epoch_stamp_) > params_.z_shift_stale_grace_sec);

  auto processColumnPass1 = [&](int sy, int sx, int w, int bit) {
    Column * col = &columns_[static_cast<size_t>(sy * grid_width_ + sx)];
    if (!col->initialized) {
      row_bits_[static_cast<size_t>(sy * row_words_ + w)] &= ~(1ULL << bit);
      return;
    }
    if (std::abs(col->world_ix - center_ix_) > half_width_ ||
        std::abs(col->world_iy - center_iy_) > half_width_)
    {
      return;
    }

    col->active = false;
    col->has_ground = false;
    col->has_ground_memory =
      (params_.ground_memory_time > 0.0) &&
      ((now_sec - col->last_ground_stamp) <= params_.ground_memory_time);
    col->is_traversable_ground = false;
    col->is_step_obstacle = false;
    col->fast_prior_dynamic = false;
    col->hard_reason = 0;
    col->has_overhead = false;
    col->overhead_thick = false;
    col->cluster0_thick = false;
    col->cluster0_min_z = 0.0;
    col->cluster0_last_stamp = -1e9;
    col->overhead_last_stamp = -1e9;
    col->cluster0_points = 0;
    col->cluster0_height_span = 0.0;
    col->slope_rad = 0.0;
    col->classification = CellClass::UNKNOWN;

    // Fused pass: decay expired bins AND gather fresh surface stats for Z-drift tail pruning
    // (skip decay/pruning while frozen so static map is preserved during lift).
    if (!frozen_ && !col->bins.empty()) {
      const bool do_decay = (params_.decay_time > 0.0);
      const double col_cx = (static_cast<double>(col->world_ix) + 0.5) * xy_res_p1;
      const double col_cy = (static_cast<double>(col->world_iy) + 0.5) * xy_res_p1;
      const double col_r2 =
        (col_cx - robot_x_) * (col_cx - robot_x_) + (col_cy - robot_y_) * (col_cy - robot_y_);
      const bool young_non_persistent =
        (params_.transient_obstacle_decay_time > 0.0) &&
        (!pose_initialized_ || col_r2 <= transient_r2_max) &&
        !col->confirmed_low_clearance &&
        (col->confirmed_obs_hits < params_.persistent_obstacle_hits);
      bool col_has_post_epoch_bin = false;
      if (has_z_epoch && !epoch_grace_expired) {
        for (const auto & bin : col->bins) {
          if (bin.last_stamp >= z_shift_epoch_stamp_) {
            col_has_post_epoch_bin = true;
            break;
          }
        }
      }
      const bool drop_pre_epoch_bins =
        has_z_epoch && (epoch_grace_expired || col_has_post_epoch_bin);
      if (drop_pre_epoch_bins && z_shift_invalidate_ground_mem_ &&
          col->has_ground_memory && !col->confirmed_low_clearance &&
          col->last_ground_stamp < z_shift_epoch_stamp_)
      {
        col->has_ground_memory = false;
        col->last_ground_stamp = -1e9;
      }
      double fresh_min_z = std::numeric_limits<double>::infinity();
      double fresh_max_z = -std::numeric_limits<double>::infinity();
      uint32_t fresh_pts = 0;
      double cur_min_z = std::numeric_limits<double>::infinity();
      double cur_max_z = -std::numeric_limits<double>::infinity();
      uint32_t cur_pts = 0;
      bool has_old_tail = false;

      size_t bw = 0;
      auto & bins = col->bins;
      for (size_t br = 0; br < bins.size(); ++br) {
        const double age = now_sec - bins[br].last_stamp;
        if (do_decay && age > params_.decay_time) {
          continue;
        }
        if (drop_pre_epoch_bins && bins[br].last_stamp < z_shift_epoch_stamp_) {
          continue;
        }
        if (young_non_persistent && age > params_.transient_obstacle_decay_time) {
          if (!col->has_ground_memory || bins[br].max_z > col->last_ground_z + 0.06) {
            continue;
          }
        }
        if (age <= 0.25) {
          if (bins[br].min_z < fresh_min_z) {
            fresh_min_z = bins[br].min_z;
          }
          if (bins[br].max_z > fresh_max_z) {
            fresh_max_z = bins[br].max_z;
          }
          fresh_pts += bins[br].count;
          if (age <= 0.16) {
            if (bins[br].min_z < cur_min_z) {
              cur_min_z = bins[br].min_z;
            }
            if (bins[br].max_z > cur_max_z) {
              cur_max_z = bins[br].max_z;
            }
            cur_pts += bins[br].count;
          }
        } else if (age > 0.35) {
          has_old_tail = true;
        }
        if (bw != br) {
          bins[bw] = bins[br];
        }
        ++bw;
      }
      bins.resize(bw);

      // Fast-prune stale elevated bins left by departed persistent dynamic robots as soon as
      // fresh flat ground returns at last_ground_z (never touches static walls lacking ground memory
      // or unconfirmed tunnel beams).
      if (!frozen_ && !col->confirmed_low_clearance && col->confirmed_obs_hits > 0 &&
          params_.transient_obstacle_decay_time > 0.0 &&
          fresh_pts >= 2 && std::isfinite(fresh_min_z) && std::isfinite(fresh_max_z) &&
          (fresh_max_z - fresh_min_z) <= 0.08 &&
          col->has_ground_memory && std::abs(fresh_min_z - col->last_ground_z) <= 0.08)
      {
        size_t pw = 0;
        for (size_t pr = 0; pr < bins.size(); ++pr) {
          const ZBin & bin = bins[pr];
          const double age = now_sec - bin.last_stamp;
          if (age > params_.transient_obstacle_decay_time && bin.min_z > fresh_max_z + 0.08) {
            continue;
          }
          if (pw != pr) {
            bins[pw] = bin;
          }
          ++pw;
        }
        bins.resize(pw);
      }

      // Prior-map 2-scan residual clear strictly inside eroded static open floor: require 2
      // consecutive clean-floor scans (age <= 0.16 s) with no elevated hits before dropping older
      // elevated bins (age > 0.16 s), preventing single-scan Mid-360 petal gaps from punching holes
      // in live spinning robots while still clearing departed robots well before decay_time.
      if (!frozen_ && params_.prior_open_floor_fast_dynamic && is_prior_open_floor &&
          !col->confirmed_low_clearance &&
          cur_pts >= 2 && std::isfinite(cur_min_z) && std::isfinite(cur_max_z) &&
          (cur_max_z - cur_min_z) <= 0.08 &&
          pose_initialized_ && std::abs(cur_min_z - base_z_) <= params_.max_step_height &&
          !(is_tunnel_mask_cell && is_tunnel_mask_cell(col_cx, col_cy)) &&
          is_prior_open_floor(col_cx, col_cy))
      {
        size_t pw = 0;
        for (size_t pr = 0; pr < bins.size(); ++pr) {
          const ZBin & bin = bins[pr];
          const double age = now_sec - bin.last_stamp;
          if (age > 0.16 && bin.min_z > cur_max_z + 0.04) {
            continue;
          }
          if (pw != pr) {
            bins[pw] = bin;
          }
          ++pw;
        }
        bins.resize(pw);
      }

      // Prune stale vertical Z-drift ghost tails clinging just beneath or above actively-scanned
      // fresh hits: during lifter strokes or slopes, Point-LIO odom Z can shift +/-5..20 cm within
      // decay_time, leaving older bins (age > 0.35..0.40 s) smeared below/above the fresh surface
      // and falsely triggering cluster0_thick or sub-beam ovhL obstacles. Genuine overhead beams
      // (>= 0.21 m above floor) and live walls (thick fresh bins) remain untouched.
      if (has_old_tail && bins.size() >= 2 && fresh_pts >= 2 &&
          std::isfinite(fresh_min_z) && std::isfinite(fresh_max_z))
      {
        const bool fresh_is_thin_surface = (fresh_max_z - fresh_min_z) <= 0.08;
        size_t tw = 0;
        for (size_t tr = 0; tr < bins.size(); ++tr) {
          const ZBin & bin = bins[tr];
          const double age = now_sec - bin.last_stamp;
          if (age > 0.35 && bin.max_z < fresh_min_z && (fresh_min_z - bin.min_z) <= 0.20) {
            continue;
          }
          if (fresh_is_thin_surface && age > 0.40 && bin.min_z > fresh_max_z &&
              (bin.max_z - fresh_max_z) <= 0.16)
          {
            continue;
          }
          if (tw != tr) {
            bins[tw] = bin;
          }
          ++tw;
        }
        bins.resize(tw);
      }

      // Fast-decay vertically isolated single-hit outlier bins (flying pixels / specular stray
      // hits) so 1-shot noise expires before temporal confirmation, while multi-hit bins and
      // vertically clustered walls/curbs/vehicles retain the full decay_time.
      if (params_.single_hit_decay_time > 0.0 && !bins.empty()) {
        size_t sw = 0;
        double orig_prev_max_z = -std::numeric_limits<double>::infinity();
        for (size_t sr = 0; sr < bins.size(); ++sr) {
          const ZBin cur = bins[sr];
          const bool has_prev =
            (sr > 0) && ((cur.min_z - orig_prev_max_z) <= params_.cluster_z_gap);
          const bool has_next =
            (sr + 1 < bins.size()) && ((bins[sr + 1].min_z - cur.max_z) <= params_.cluster_z_gap);
          orig_prev_max_z = cur.max_z;
          const double age = now_sec - cur.last_stamp;
          const bool single_scan_hit =
            (cur.count == 1U) ||
            (cur.count == 2U && (cur.last_stamp - cur.first_stamp) < 0.065);
          if (single_scan_hit && !has_prev && !has_next && age > params_.single_hit_decay_time) {
            continue;
          }
          if (sw != sr) {
            bins[sw] = cur;
          }
          ++sw;
        }
        bins.resize(sw);
      }
    }

    if (col->bins.empty()) {
      // Keep latched LOW_CLEARANCE even if currently in LiDAR blind spot
      if (now_sec <= col->low_clearance_latch_until) {
        col->active = true;
        col->classification = CellClass::LOW_CLEARANCE;
        active_cols_buf_.push_back(col);
      } else {
        col->consecutive_hard_frames = 0;
        col->consecutive_low_frames = 0;
        col->confirmed_obs_hits = 0;
        col->last_confirm_obs_stamp = -1e9;
        col->last_confirm_low_stamp = -1e9;
        if (has_z_epoch && z_shift_invalidate_ground_mem_ &&
            col->has_ground_memory && !col->confirmed_low_clearance &&
            col->last_ground_stamp < z_shift_epoch_stamp_)
        {
          col->has_ground_memory = false;
          col->last_ground_stamp = -1e9;
        }
        const bool keep_mapping_hold =
          emit_mapping_cells && do_mapping_hold && !col->confirmed_low_clearance &&
          (now_sec <= col->mapping_wall_until);
        if (keep_mapping_hold) {
          const double mdx = col->mapping_wall_x - robot_x_;
          const double mdy = col->mapping_wall_y - robot_y_;
          if (mdx * mdx + mdy * mdy <= mapping_r2_max) {
            mapping_cells_.push_back(MappingCell{
              col->world_ix, col->world_iy,
              col->mapping_wall_x, col->mapping_wall_y, col->mapping_wall_z});
          }
        }
        if (!col->has_ground_memory && !keep_mapping_hold) {
          row_bits_[static_cast<size_t>(sy * row_words_ + w)] &= ~(1ULL << bit);
        }
      }
      return;
    }

    // Group sorted Z-bins into contiguous vertical clusters (reusing clusters_buf_)
    clusters_buf_.clear();
    for (const auto & bin : col->bins) {
      if (clusters_buf_.empty() ||
          (bin.min_z - clusters_buf_.back().max_z) > params_.cluster_z_gap)
      {
        clusters_buf_.push_back({bin.min_z, bin.max_z, bin.last_stamp, bin.count});
      } else {
        if (bin.max_z > clusters_buf_.back().max_z) {
          clusters_buf_.back().max_z = bin.max_z;
        }
        if (bin.last_stamp > clusters_buf_.back().last_stamp) {
          clusters_buf_.back().last_stamp = bin.last_stamp;
        }
        clusters_buf_.back().total_points += bin.count;
      }
    }

    // Drop sparse sub-floor specular mirror reflections beneath a real standing-height floor
    // (preserving genuine sunken tunnels viewed from a highland where gap >= h_req_low_gap).
    while (pose_initialized_ && clusters_buf_.size() >= 2) {
      const auto & c0 = clusters_buf_[0];
      const auto & c1 = clusters_buf_[1];
      const bool sub_floor_ghost =
        (c0.max_z < base_z_ - 0.06) &&
        (c0.total_points <= 3U || c0.total_points < c1.total_points) &&
        (c1.min_z >= base_z_ - 0.05 && c1.max_z <= base_z_ + 0.06) &&
        ((c1.max_z - c1.min_z) <= 0.08) &&
        ((c1.min_z - c0.max_z) < h_req_low_gap);
      if (!sub_floor_ghost) {
        break;
      }
      clusters_buf_.erase(clusters_buf_.begin());
    }

    const auto & ground_cluster = clusters_buf_.front();
    if (static_cast<int>(ground_cluster.total_points) < params_.min_ground_points) {
      return;
    }

    col->active = true;
    col->cluster0_min_z = ground_cluster.min_z;
    col->cluster0_last_stamp = ground_cluster.last_stamp;
    active_cols_buf_.push_back(col);

    const double thickness = ground_cluster.max_z - ground_cluster.min_z;
    col->cluster0_points = static_cast<uint16_t>(std::min<uint32_t>(ground_cluster.total_points, 60000U));
    col->cluster0_height_span = thickness;
    if (thickness > params_.max_ground_thickness) {
      // Thick vertical face: could be a floor-standing wall OR a suspended doorway header
      // (e.g. z in [0.544, 2.50] with no floor points in this exact cell). Defer final verdict
      // to Pass 2 where neighboring ground height is known!
      col->cluster0_thick = true;
      col->hard_reason = 1;
      col->surface_z = ground_cluster.min_z;
      col->classification = CellClass::HARD_OBSTACLE;
      return;
    }

    // Valid ground surface candidate: midpoint is unbiased on tilted ramps
    col->has_ground = true;
    col->surface_z = 0.5 * (ground_cluster.min_z + ground_cluster.max_z);

    // Check for suspended overhead clusters above the ground cluster.
    // CRITICAL: Never skip over a lower mid-air cluster (even a single solid-wall point at
    // +0.12 m!) to match a higher ring at +0.24 m; a genuine floating ceiling has EMPTY AIR
    // below h_req_low, whereas any point inside (surface_z, surface_z + h_req_low) proves a wall!
    for (size_t k = 1; k < clusters_buf_.size(); ++k) {
      const double gap_above_ground = clusters_buf_[k].min_z - col->surface_z;
      if (gap_above_ground < h_req_low_gap ||
          static_cast<int>(clusters_buf_[k].total_points) >= params_.min_overhead_points)
      {
        col->has_overhead = true;
        col->overhead_min_z = clusters_buf_[k].min_z;
        col->overhead_last_stamp = clusters_buf_[k].last_stamp;
        col->overhead_thick =
          (clusters_buf_[k].max_z - clusters_buf_[k].min_z) > params_.max_ground_thickness;
        break;
      }
    }
  };

  int min_sx = center_slot_x_ - half_width_;
  if (min_sx < 0) {
    min_sx += grid_width_;
  }
  int min_sy = center_slot_y_ - half_width_;
  if (min_sy < 0) {
    min_sy += grid_width_;
  }
  const int split_w = min_sx >> 6;
  const int split_b = min_sx & 63;
  const uint64_t hi_mask = (~0ULL) << split_b;
  const uint64_t lo_mask = (split_b == 0) ? 0ULL : ((1ULL << split_b) - 1ULL);

  auto scanRow = [&](int sy) {
    const size_t row_off = static_cast<size_t>(sy * row_words_);
    // First half: sx in [min_sx, grid_width_ - 1]
    {
      uint64_t bits = row_bits_[row_off + static_cast<size_t>(split_w)] & hi_mask;
      while (bits != 0ULL) {
        const int b = countTrailingZeros64(bits);
        bits &= (bits - 1ULL);
        processColumnPass1(sy, (split_w << 6) + b, split_w, b);
      }
    }
    for (int w = split_w + 1; w < row_words_; ++w) {
      uint64_t bits = row_bits_[row_off + static_cast<size_t>(w)];
      while (bits != 0ULL) {
        const int b = countTrailingZeros64(bits);
        bits &= (bits - 1ULL);
        processColumnPass1(sy, (w << 6) + b, w, b);
      }
    }
    // Wrapped second half: sx in [0, min_sx - 1]
    for (int w = 0; w < split_w; ++w) {
      uint64_t bits = row_bits_[row_off + static_cast<size_t>(w)];
      while (bits != 0ULL) {
        const int b = countTrailingZeros64(bits);
        bits &= (bits - 1ULL);
        processColumnPass1(sy, (w << 6) + b, w, b);
      }
    }
    if (lo_mask != 0ULL) {
      uint64_t bits = row_bits_[row_off + static_cast<size_t>(split_w)] & lo_mask;
      while (bits != 0ULL) {
        const int b = countTrailingZeros64(bits);
        bits &= (bits - 1ULL);
        processColumnPass1(sy, (split_w << 6) + b, split_w, b);
      }
    }
  };

  for (int sy = min_sy; sy < grid_width_; ++sy) {
    scanRow(sy);
  }
  for (int sy = 0; sy < min_sy; ++sy) {
    scanRow(sy);
  }
  auto & active_cols = active_cols_buf_;

  // Pass 2A: 8-neighbor slope continuity + step/curb detection on ground candidates first,
  // so Pass 2B suspended-overhead checks ONLY anchor against genuine traversable road cells
  // (never against elevated curb tops) and use closest-ring max road Z so multi-elevation
  // highland curbs never borrow a lower trench floor 0.5 m away to look suspended!
  const double max_slope_rad = max_slope_rad_;
  const double res = params_.xy_resolution;
  const double res2 = res * res;
  const double min_idet_thresh = 1e-4 / (res2 * res2);
  const double h_req_low_2a = std::max(
    0.18, params_.robot_height_low + params_.clearance_margin_low - 0.035);
  const int r_step = (res < 0.14) ? 2 : 1;
  const int min_plane_n = std::max(3, params_.min_plane_fit_neighbors);
  constexpr double k35Sq = 3.5 * 3.5;
  constexpr double k18DegRad = 18.0 * kPi / 180.0;
  constexpr double k10DegRad = 10.0 * kPi / 180.0;

  for (Column * col : active_cols) {
    if (col->cluster0_thick || col->classification == CellClass::HARD_OBSTACLE || !col->has_ground) {
      continue;
    }

    const double cx = (static_cast<double>(col->world_ix) + 0.5) * res;
    const double cy = (static_cast<double>(col->world_iy) + 0.5) * res;
    const double rx_dx = cx - robot_x_;
    const double rx_dy = cy - robot_y_;
    const double dis_robot_2a_sq = rx_dx * rx_dx + rx_dy * rx_dy;

    if (pose_initialized_ && params_.ceiling_ignore_rel_z > 0.0) {
      const double ceil_floor_ref =
        col->has_ground_memory ? std::max(base_z_, col->last_ground_z) : base_z_;
      const bool same_elev_mem_ceil =
        col->has_ground_memory &&
        std::abs(col->surface_z - col->last_ground_z) <= params_.max_step_height;
      if (!same_elev_mem_ceil &&
          (col->cluster0_min_z - ceil_floor_ref) >= params_.ceiling_ignore_rel_z)
      {
        col->classification = CellClass::UNKNOWN;
        continue;
      }
    }

    // Already-confirmed LOW_CLEARANCE beam with thin hits hovering above its own remembered lower
    // floor (e.g. viewed downhill from an elevated highland): route straight to Pass 2B so it
    // preserves LOW_CLEARANCE instead of falling through Pass 2A as flat ground.
    if (col->confirmed_low_clearance && col->has_ground_memory &&
        (col->cluster0_min_z - col->last_ground_z) >= h_req_low_2a)
    {
      col->is_step_obstacle = true;
      col->hard_reason = 3;
      continue;
    }

    // Inline 3x3 normal-equation accumulators in integer grid coordinates (centered at surface_z)
    int p_cnt = 1;
    int i_xx = 0, i_xy = 0, i_x = 0, i_yy = 0, i_y = 0;
    double f_xz = 0.0, f_yz = 0.0, f_z = 0.0;

    int live_sharp_step_neighbors = 0;
    bool live_extreme_step_detected = false;
    int mem_sharp_step_neighbors = 0;
    bool mem_extreme_step_detected = false;
    double max_smooth_neighbor_tan = 0.0;
    // Only trust ground-memory step checks inside the close horizontal LiDAR floor blind spot
    // (<= 3.5 m) for genuinely raised candidates (> base_z_ + max_step_height) against recent
    // (<= 8 s) floor memory anchored to current base_z_! This keeps blind-spot curbs & beams sharp
    // while completely eliminating far-field / sparse-ray Z-drift red-sea explosions!
    const bool allow_mem_step =
      !pose_initialized_ ||
      (dis_robot_2a_sq <= k35Sq && (col->surface_z - base_z_) > params_.max_step_height);

    static constexpr int kOffsetsR2[12][2] = {
      {0, -2}, {-1, -1}, {0, -1}, {1, -1}, {-2, 0}, {-1, 0},
      {1, 0}, {2, 0}, {-1, 1}, {0, 1}, {1, 1}, {0, 2}};
    static constexpr int kOffsetsR1[8][2] = {
      {-1, -1}, {0, -1}, {1, -1}, {-1, 0}, {1, 0}, {-1, 1}, {0, 1}, {1, 1}};
    const int (*offsets)[2] = (r_step == 2) ? kOffsetsR2 : kOffsetsR1;
    const int n_offsets = (r_step == 2) ? 12 : 8;

    const int cdx_w = col->world_ix - center_ix_;
    const int cdy_w = col->world_iy - center_iy_;
    int csx = center_slot_x_ + cdx_w;
    if (csx < 0) {
      csx += grid_width_;
    } else if (csx >= grid_width_) {
      csx -= grid_width_;
    }
    int csy = center_slot_y_ + cdy_w;
    if (csy < 0) {
      csy += grid_width_;
    } else if (csy >= grid_width_) {
      csy -= grid_width_;
    }
    const bool interior =
      (std::abs(cdx_w) <= half_width_ - r_step) &&
      (std::abs(cdy_w) <= half_width_ - r_step) &&
      (csx >= r_step) && (csx < grid_width_ - r_step) &&
      (csy >= r_step) && (csy < grid_width_ - r_step);

    for (int oi = 0; oi < n_offsets; ++oi) {
      const int dx = offsets[oi][0];
      const int dy = offsets[oi][1];
      const int nwx = col->world_ix + dx;
      const int nwy = col->world_iy + dy;
      const Column * nb = nullptr;
      if (interior) {
        const Column * cand = col + dy * grid_width_ + dx;
        if (cand->initialized && cand->world_ix == nwx && cand->world_iy == nwy) {
          nb = cand;
        }
      } else {
        nb = findColumn(nwx, nwy);
      }
      if (!nb || (!nb->has_ground && !nb->has_ground_memory)) {
        continue;
      }
      // Always trust live surface_z over stale last_ground_z when neighbor has a live ground
      // observation — EXCEPT when neighbor's live cluster is a floating overhead slab strictly
      // above base_z_ whose remembered floor matches current base_z_ (e.g. a beam above a
      // blind-spot lane). This keeps both upward odometry Z drift immune AND blind-spot curbs sharp!
      const bool nb_mem_floor_below_slab =
        nb->has_ground && nb->has_ground_memory && pose_initialized_ &&
        (nb->surface_z - base_z_) > params_.max_step_height &&
        (nb->last_ground_z < nb->surface_z - params_.max_step_height) &&
        (std::abs(nb->last_ground_z - base_z_) <= params_.max_step_height);
      const bool nb_is_live = nb->has_ground && !nb_mem_floor_below_slab;
      if (!nb_is_live) {
        if (!allow_mem_step || (now_sec - nb->last_ground_stamp) > 20.0) {
          continue;
        }
        if (pose_initialized_ &&
            std::abs(nb->last_ground_z - base_z_) > params_.max_step_height)
        {
          continue;
        }
      }
      const double nb_z = nb_is_live ? nb->surface_z : nb->last_ground_z;
      const double signed_dz = col->surface_z - nb_z;
      const double dz = std::abs(signed_dz);
      const double dd = dist_5x5_[dy + 2][dx + 2];
      const double allowed_step = allowed_step_5x5_[dy + 2][dx + 2];

      // One-sided sharp step check scaled by neighbor distance so steep ramps (up to max_slope)
      // never trigger false steps across diagonal neighbors, while real 12cm+ curbs still trigger.
      if (signed_dz > allowed_step) {
        if (nb_is_live) {
          live_sharp_step_neighbors++;
          const bool sparse_sub_floor_ghost =
            pose_initialized_ &&
            (nb_z < base_z_ - params_.max_step_height) &&
            (nb->cluster0_points <= 2U);
          if (signed_dz > 1.5 * allowed_step && !sparse_sub_floor_ghost) {
            live_extreme_step_detected = true;
          }
        } else {
          mem_sharp_step_neighbors++;
          if (signed_dz > 1.5 * allowed_step) {
            mem_extreme_step_detected = true;
          }
        }
      } else if (dz <= allowed_step && nb_is_live && std::abs(dx) <= 1 && std::abs(dy) <= 1) {
        const double rel_nb_z = -signed_dz;
        ++p_cnt;
        i_xx += dx * dx;
        i_xy += dx * dy;
        i_x += dx;
        i_yy += dy * dy;
        i_y += dy;
        f_xz += static_cast<double>(dx) * rel_nb_z;
        f_yz += static_cast<double>(dy) * rel_nb_z;
        f_z += rel_nb_z;
        const double t = dz / dd;
        if (t > max_smooth_neighbor_tan) {
          max_smooth_neighbor_tan = t;
        }
      }
    }

    const bool step_from_live = live_extreme_step_detected || live_sharp_step_neighbors >= 2;
    const bool step_from_mem =
      allow_mem_step && (mem_extreme_step_detected || mem_sharp_step_neighbors >= 2);
    if (step_from_live || step_from_mem) {
      col->is_step_obstacle = true;
      col->hard_reason = step_from_live ? 2 : 3;
      continue;
    }

    double local_slope_rad = 0.0;
    bool plane_ok = false;
    if (p_cnt >= min_plane_n) {
      const int ic00 = i_yy * p_cnt - i_y * i_y;
      const int ic01 = -(i_xy * p_cnt - i_y * i_x);
      const int ic02 = i_xy * i_y - i_yy * i_x;
      const int idet = i_xx * ic00 + i_xy * ic01 + i_x * ic02;
      if (std::abs(static_cast<double>(idet)) >= min_idet_thresh) {
        const int ic11 = i_xx * p_cnt - i_x * i_x;
        const int ic21 = -(i_xx * i_y - i_x * i_xy);
        const double inv_det_res = inv_xy_res_ / static_cast<double>(idet);
        const double a = (ic00 * f_xz + ic01 * f_yz + ic02 * f_z) * inv_det_res;
        const double b = (ic01 * f_xz + ic11 * f_yz + ic21 * f_z) * inv_det_res;
        if (std::isfinite(a) && std::isfinite(b)) {
          local_slope_rad = std::atan(std::sqrt(a * a + b * b));
          plane_ok = true;
        }
      }
    }
    if (!plane_ok) {
      // Sparse neighborhood: use smooth neighbor slope only for tilt compensation,
      // do not raise false steep-slope obstacle from 2-3 sparse noisy points.
      local_slope_rad = std::min(std::atan(max_smooth_neighbor_tan), max_slope_rad);
    }
    col->slope_rad = local_slope_rad;

    if (plane_ok && local_slope_rad > max_slope_rad) {
      col->hard_reason = 5;
      col->classification = CellClass::HARD_OBSTACLE;
      continue;
    }

    // Disconnected elevated slab / FOV-clipped wall-top guard inside the close floor blind spot:
    // Catch narrow floating gantry beams (0.20..0.35 m deep) or FOV-clipped solid wall/cliff tops
    // sitting >= 0.18 m above base_z_, while NEVER turning wide flat highland/midfield terraces
    // behind tunnel walls or continuous uphill ramps into false step obstacles!
    const bool above_lowered_lidar =
      lidar_z_offset_ > 0.0 && lidar_z_offset_ < (params_.lidar_z_offset_high - 0.03) &&
      col->cluster0_min_z >= base_z_ + lidar_z_offset_ - 0.005;
    const bool same_elev_ground_mem =
      col->has_ground_memory &&
      std::abs(col->surface_z - col->last_ground_z) <= params_.max_step_height;
    if (pose_initialized_ && dis_robot_2a_sq <= k35Sq && !same_elev_ground_mem &&
        (col->cluster0_min_z - base_z_) >= 0.18 &&
        (local_slope_rad < k18DegRad || above_lowered_lidar))
    {
      const double dis_robot_2a = std::sqrt(dis_robot_2a_sq);
      bool is_legit_elevated_terrain = false;

      // 1) Wide 2D smooth terrace / ramp interior check (outside direct overhead blind spot
      //    r > 0.85 m): a cliff edge (y_span <= 3), thin wall top (1-2 cells), or 0.20..0.35 m
      //    gantry beam (2-3 cells) cannot fill a >= 4x4 smooth 2D patch (smooth_5x5 >= 15) at the
      //    candidate's own local slope, whereas wide highland/midfield interiors & ramps do.
      if (dis_robot_2a > 0.85) {
        const double terrace_tan =
          std::tan(std::min(max_slope_rad, local_slope_rad + k10DegRad));
        int smooth_5x5 = 0;
        int min_dx = 0, max_dx = 0, min_dy = 0, max_dy = 0;
        for (int dy = -2; dy <= 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
            if (!nb) {
              continue;
            }
            const double dd = dist_5x5_[dy + 2][dx + 2];
            const double allow = std::min(
              allowed_step_5x5_[dy + 2][dx + 2],
              dd * terrace_tan + 0.03);
            if (nb->has_ground && !nb->cluster0_thick &&
                std::abs(col->surface_z - nb->surface_z) <= allow)
            {
              smooth_5x5++;
              min_dx = std::min(min_dx, dx);
              max_dx = std::max(max_dx, dx);
              min_dy = std::min(min_dy, dy);
              max_dy = std::max(max_dy, dy);
            } else if ((nb->has_ground && nb->surface_z > col->surface_z + allow) ||
                       (nb->cluster0_thick && nb->cluster0_min_z >= col->surface_z - 0.04))
            {
              // A higher curb or wall standing on top of this terrace is NOT a drop-off/cliff edge
              min_dx = std::min(min_dx, dx);
              max_dx = std::max(max_dx, dx);
              min_dy = std::min(min_dy, dy);
              max_dy = std::max(max_dy, dy);
            }
          }
        }
        if (smooth_5x5 >= 12 && (max_dx - min_dx + 1) >= 4 && (max_dy - min_dy + 1) >= 4) {
          is_legit_elevated_terrain = true;
        }
      }

      // 2) Probe toward robot for EITHER a genuinely continuous step-by-step descending ramp
      //    (never leaping over a > 0.25 m blind gap or a > max_step_height vertical cliff drop!)
      //    OR an intervening solid floor-standing wall separating the robot from a highland behind it.
      if (!is_legit_elevated_terrain && dis_robot_2a > 0.25) {
        const double ux = (robot_x_ - cx) / dis_robot_2a;
        const double uy = (robot_y_ - cy) / dis_robot_2a;
        const double max_probe = std::min(2.2, dis_robot_2a - 0.25);
        double prev_z = col->surface_z;
        double prev_d = 0.0;
        bool ramp_continuous = true;
        for (double d = 0.10; d <= max_probe; d += res) {
          const int px = worldToGrid(cx + d * ux);
          const int py = worldToGrid(cy + d * uy);
          const Column * nb = findColumn(px, py);
          if (!nb) {
            if ((d - prev_d) > 0.25) {
              ramp_continuous = false;
            }
            continue;
          }
          // Solid floor-standing wall between robot and this elevated flat surface: it is terrain
          // on the far side of the wall (e.g. highland next to a tunnel), not a floating beam!
          if (dis_robot_2a > 0.85 && nb->cluster0_thick &&
              nb->cluster0_min_z < base_z_ + h_req_low_2a)
          {
            is_legit_elevated_terrain = true;
            break;
          }
          if (!ramp_continuous) {
            continue;
          }
          if (!nb->has_ground) {
            if ((d - prev_d) > 0.25) {
              ramp_continuous = false;
            }
            continue;
          }
          const double step_dd = std::max(res, d - prev_d);
          const double step_drop = prev_z - nb->surface_z;
          const double max_step_drop =
            std::max(params_.max_step_height, step_dd * tan_max_slope_ + 0.025);
          if (step_drop > max_step_drop || (d - prev_d) > 0.25) {
            // Vertical cliff drop or wide blind-spot discontinuity -> NOT a continuous ramp!
            ramp_continuous = false;
            continue;
          }
          if (step_drop >= -0.04) {
            prev_z = nb->surface_z;
            prev_d = d;
            const double total_drop = col->surface_z - prev_z;
            if (total_drop >= 0.045 && total_drop <= (d * tan_max_slope_ + 0.04)) {
              is_legit_elevated_terrain = true;
              break;
            }
          }
        }
      }

      if (!is_legit_elevated_terrain) {
        col->is_step_obstacle = true;
        col->hard_reason = 4;
        continue;
      }
    }

    col->is_traversable_ground = true;
  }

  // Pass 2B & 3: Suspended overhead disambiguation & dual-height clearance check (Test C)
  // Keep concentric ground search <= 0.45 m so a gantry beam sitting in front of an uphill 11.8 deg
  // ramp (0.8 m away) never borrows higher ramp floor as its local ground reference!
  const int r_ring1 = std::max(2, static_cast<int>(std::ceil(0.20 / res)));
  const int r_ring2 = std::max(r_ring1 + 1, static_cast<int>(std::ceil(0.45 / res)));
  const int ring_radii[2] = {r_ring1, r_ring2};
  const int r_span = std::max(4, static_cast<int>(std::ceil(0.85 / res)));

  for (Column * col : active_cols) {
    // Helper: detect a suspended overhead header or ceiling slab floating with empty air >= h_req_low
    // above nearby traversable ground cells (e.g. doorway headers or gantry beams when floor points
    // in that exact cell are sparse/occluded).
    auto tryClassifySuspendedOverhead = [&]() -> bool {
      const double cell_cx = (static_cast<double>(col->world_ix) + 0.5) * res;
      const double cell_cy = (static_cast<double>(col->world_iy) + 0.5) * res;
      const double cdx = cell_cx - robot_x_;
      const double cdy = cell_cy - robot_y_;
      const double dis_robot = std::sqrt(cdx * cdx + cdy * cdy);
      const double h_req_low = params_.robot_height_low + params_.clearance_margin_low;
      const double h_req_high = params_.robot_height_high + params_.clearance_margin_high;
      const bool already_latched =
        col->confirmed_low_clearance && (now_sec <= col->low_clearance_latch_until);
      // Allow 5 cm Z-drift hysteresis on already-confirmed LOW_CLEARANCE beams (e.g. Point-LIO Z
      // lag during the -0.192 m lifter drop or sloped beam chamfers) while still overturning to
      // HARD_OBSTACLE immediately for any genuine floor-standing barrier / robot (< 0.175 m).
      const double h_req_low_eff = already_latched ? std::max(0.18, h_req_low - 0.035) : h_req_low;

      // User-annotated prior-map tunnel cell (map-agnostic grid mask painted by operator):
      // Inside a painted tunnel cell, any obstacle whose lowest points sit >= h_req_low_eff above
      // the local tunnel floor is guaranteed to be the tunnel's own overhead beam/roof (NEVER a
      // floor-standing wall!), while genuine floor-band blockers (< h_req_low_eff, e.g. side walls
      // or enemy robots inside the tunnel) still fall through as HARD_OBSTACLE!
      if (is_tunnel_mask_cell && is_tunnel_mask_cell(cell_cx, cell_cy)) {
        double floor_z =
          col->has_ground_memory ? std::min(base_z_, col->last_ground_z) : base_z_;
        double clearance = col->cluster0_min_z - floor_z;

        // Sunken tunnel viewed downhill from a higher highland (base_z_ > tunnel floor):
        // expand ring-by-ring up to 2.0 m to find the CLOSEST unobstructed live/remembered
        // traversable ground strictly below floor_z (taking max_z at that closest ring so an
        // obstacle standing on an elevated ramp never borrows a lower pit beyond the ramp!).
        if (clearance < h_req_low_eff) {
          const int max_r = std::max(3, static_cast<int>(std::ceil(2.0 / res)));
          auto hasFloorWallBetween = [&](int dx, int dy) -> bool {
            const int steps = std::max(std::abs(dx), std::abs(dy));
            const double wall_ceiling = col->cluster0_min_z - 0.05;
            for (int k = 1; k < steps; ++k) {
              const int mx = col->world_ix + static_cast<int>(std::lround(
                static_cast<double>(dx * k) / static_cast<double>(steps)));
              const int my = col->world_iy + static_cast<int>(std::lround(
                static_cast<double>(dy * k) / static_cast<double>(steps)));
              const Column * mid = findColumn(mx, my);
              if (mid && mid->active && mid->cluster0_min_z < wall_ceiling &&
                  (mid->classification == CellClass::HARD_OBSTACLE || mid->cluster0_thick))
              {
                return true;
              }
            }
            return false;
          };
          for (int r = 1; r <= max_r; ++r) {
            double ring_max_z = -std::numeric_limits<double>::infinity();
            bool ring_found = false;
            for (int dy = -r; dy <= r; ++dy) {
              for (int dx = -r; dx <= r; ++dx) {
                if (std::max(std::abs(dx), std::abs(dy)) != r) {
                  continue;
                }
                const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
                if (!nb || (!nb->is_traversable_ground && !nb->has_ground_memory)) {
                  continue;
                }
                const double nb_z = nb->is_traversable_ground ? nb->surface_z : nb->last_ground_z;
                if (nb_z >= col->cluster0_min_z - 0.03) {
                  continue;
                }
                if (hasFloorWallBetween(dx, dy)) {
                  continue;
                }
                if (nb_z > ring_max_z) {
                  ring_max_z = nb_z;
                  ring_found = true;
                }
              }
            }
            if (ring_found) {
              if (ring_max_z < floor_z) {
                floor_z = ring_max_z;
                clearance = col->cluster0_min_z - floor_z;
              }
              break;
            }
          }
        }

        if (clearance >= h_req_low_eff) {
          // Beyond close-range wall-base visibility (> max_suspended_overhead_range), emit UNKNOWN
          // instead of LOW_CLEARANCE: keeps static white tunnels open for global planning while
          // NEVER letting clear_negative_intensity erase an accidentally over-painted black side wall!
          if (params_.max_suspended_overhead_range > 0.0 &&
              dis_robot > params_.max_suspended_overhead_range)
          {
            col->classification = CellClass::UNKNOWN;
            return true;
          }
          col->surface_z = floor_z;
          col->has_overhead = true;
          col->overhead_min_z = col->cluster0_min_z;
          col->overhead_last_stamp = col->cluster0_last_stamp;
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
        }
      }

      if (pose_initialized_ && params_.ceiling_ignore_rel_z > 0.0) {
        const double ceil_floor_ref =
          col->has_ground_memory ? std::max(base_z_, col->last_ground_z) : base_z_;
        if ((col->cluster0_min_z - ceil_floor_ref) >= params_.ceiling_ignore_rel_z) {
          bool grounded_on_high_terrain = false;
          for (int dy = -2; dy <= 2 && !grounded_on_high_terrain; ++dy) {
            for (int dx = -2; dx <= 2; ++dx) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
              if (nb && nb->is_traversable_ground &&
                  (col->cluster0_min_z - nb->surface_z) < h_req_low_eff)
              {
                grounded_on_high_terrain = true;
                break;
              }
            }
          }
          if (!grounded_on_high_terrain) {
            col->classification = CellClass::UNKNOWN;
            return true;
          }
        }
      }

      // Far solid walls (> max_suspended_overhead_range) routinely have sparse lower LiDAR rings
      // whose downward beams hit the floor before reaching the wall; never newly reclassify them
      // as suspended overhead headers. However, if this column was ALREADY confirmed as a passable
      // LOW_CLEARANCE header at close range and still shows no ground-level obstacle below h_req_low,
      // emit UNKNOWN instead of HARD_OBSTACLE so driving across the room never re-seals /map!
      if (params_.max_suspended_overhead_range > 0.0 &&
          dis_robot > params_.max_suspended_overhead_range)
      {
        const double ref_z =
          col->has_ground_memory ? std::min(base_z_, col->last_ground_z) : base_z_;
        if (col->confirmed_low_clearance && (col->cluster0_min_z - ref_z) >= h_req_low_eff) {
          col->classification = CellClass::UNKNOWN;
          return true;
        }
        return false;
      }

      // Helper: line-of-sight occlusion guard (solid floor-standing wall between robot and cell).
      // Only treat an intermediate column as an occluding solid wall when its points actually reach
      // into the floor band (< base_z_ + h_req_low_eff) — NEVER let the leading row of a hanging
      // tunnel beam (cluster0_min_z >= base_z_ + h_req_low_eff) occlude the beam row behind it!
      // Cached per column because up to 4 checks below invoke it on the exact same ray.
      int occluding_wall_cache = -1;
      auto hasOccludingWallAlongRay = [&]() -> bool {
        if (occluding_wall_cache >= 0) {
          return occluding_wall_cache != 0;
        }
        if (dis_robot <= 2.0 * res) {
          occluding_wall_cache = 0;
          return false;
        }
        const double ux = (cell_cx - robot_x_) / dis_robot;
        const double uy = (cell_cy - robot_y_) / dis_robot;
        for (double s = std::max(0.40, 2.0 * res); s <= dis_robot - 0.8 * res; s += res) {
          const int rix = worldToGrid(robot_x_ + s * ux);
          const int riy = worldToGrid(robot_y_ + s * uy);
          if (rix == col->world_ix && riy == col->world_iy) {
            break;
          }
          const Column * ray_col = findColumn(rix, riy);
          if (!ray_col || !ray_col->active) {
            continue;
          }
          const bool floor_band_wall =
            (ray_col->cluster0_min_z < base_z_ + h_req_low_eff) &&
            (ray_col->cluster0_min_z < col->cluster0_min_z - 0.05) &&
            (ray_col->classification == CellClass::HARD_OBSTACLE ||
             ray_col->is_step_obstacle || ray_col->cluster0_thick);
          if (floor_band_wall) {
            occluding_wall_cache = 1;
            return true;
          }
        }
        occluding_wall_cache = 0;
        return false;
      };

      // Direct 3D optical proof when lowered (lidar_z_offset_ < 0.26 m, looking upward at a hanging
      // beam/ceiling): if ALL points in this close column lie strictly above the lowered horizontal
      // LiDAR plane (base_z + lidar_z_offset + 1.5 cm) AND >= h_req_low_eff above the local road
      // surface (including any higher highland/terrace road within 0.30 m!), then <=0 deg rays
      // passed through empty air beneath it -> guaranteed overhead!
      // Guard against uphill ramps AND solid curbs resting on higher highland terraces (e.g. a
      // 0.12 m curb at z=0.461 on a z=0.341 terrace viewed from a z=0.141 lower tunnel floor!).
      const double lowered_z_ray_min =
        base_z_ + lidar_z_offset_ - dis_robot * tan_min_vert_angle_;
      const bool clear_of_lower_fov =
        (col->cluster0_min_z >= base_z_ + lidar_z_offset_ - 0.005) ||
        (dis_robot >= 0.40 &&
         col->cluster0_min_z >= base_z_ + lidar_z_offset_ - 0.025 &&
         col->cluster0_min_z >= lowered_z_ray_min + 0.030);
      if (lidar_z_offset_ > 0.0 && lidar_z_offset_ < (params_.lidar_z_offset_high - 0.03) &&
          dis_robot <= 2.5 && clear_of_lower_fov && !hasOccludingWallAlongRay() &&
          (col->cluster0_min_z - base_z_) >= h_req_low_eff)
      {
        bool connected_to_ramp_ground = false;
        double live_local_ground_z = base_z_;
        double mem_local_ground_z = base_z_;
        bool has_live_local_ground = false;
        const int r_local = std::max(2, static_cast<int>(std::ceil(0.30 / res)));
        const int r_local_sq = r_local * r_local;
        for (int dy = -r_local; dy <= r_local && !connected_to_ramp_ground; ++dy) {
          for (int dx = -r_local; dx <= r_local; ++dx) {
            if ((dx == 0 && dy == 0) || (dx * dx + dy * dy > r_local_sq)) {
              continue;
            }
            const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
            if (!nb || (!nb->is_traversable_ground && !nb->has_ground_memory)) {
              continue;
            }
            // Stale ground memory within +/-max_step_height of current base_z_ is the robot's own
            // floor from seconds ago before Point-LIO Z drifted; snap it to current base_z_ while
            // preserving genuine higher highland terraces (> base_z_ + max_step_height)!
            const double nb_z = nb->is_traversable_ground
              ? nb->surface_z
              : ((std::abs(nb->last_ground_z - base_z_) <= params_.max_step_height)
                 ? base_z_ : nb->last_ground_z);
            const int steps = std::max(std::abs(dx), std::abs(dy));
            if (steps >= 2) {
              bool blocked_by_wall = false;
              for (int k = 1; k < steps; ++k) {
                const int mx = col->world_ix + (dx * k) / steps;
                const int my = col->world_iy + (dy * k) / steps;
                const Column * mid = findColumn(mx, my);
                const bool mid_is_wall = mid && (
                  mid->classification == CellClass::HARD_OBSTACLE || mid->cluster0_thick ||
                  (mid->is_step_obstacle &&
                   (!mid->has_ground || std::abs(mid->surface_z - nb_z) > params_.max_step_height)));
                if (mid_is_wall) {
                  blocked_by_wall = true;
                  break;
                }
              }
              if (blocked_by_wall) {
                continue;
              }
            }
            const double dz_above_nb = col->cluster0_min_z - nb_z;
            if (nb->is_traversable_ground &&
                std::abs(dx) <= 2 && std::abs(dy) <= 2 &&
                dz_above_nb >= -0.04 && dz_above_nb <= params_.max_step_height + 0.04)
            {
              connected_to_ramp_ground = true;
              break;
            }
            if (nb_z < col->cluster0_min_z - 0.03) {
              if (nb->is_traversable_ground) {
                has_live_local_ground = true;
                if (nb_z > live_local_ground_z) {
                  live_local_ground_z = nb_z;
                }
              } else if (nb_z > mem_local_ground_z) {
                mem_local_ground_z = nb_z;
              }
            }
          }
        }
        const double local_ground_z = has_live_local_ground ? live_local_ground_z : mem_local_ground_z;
        const double clearance = col->cluster0_min_z - local_ground_z;
        if (!connected_to_ramp_ground && clearance >= h_req_low_eff) {
          col->surface_z = local_ground_z;
          col->has_overhead = true;
          col->overhead_min_z = col->cluster0_min_z;
          col->overhead_last_stamp = col->cluster0_last_stamp;
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
        }
      }

      // Already-confirmed LOW_CLEARANCE beam with static road-height memory (e.g. looking back
      // down an 11.8 deg ramp from a +0.20 m higher highland, or approaching closely at TOP where
      // a flat -7 deg horizon would clip the beam bottom): anchor against its remembered underlying
      // floor last_ground_z BEFORE thin-slab or ray-horizon rejection! Any real blocking robot/wall
      // (< last_ground_z + h_req_low_eff) still falls through and clears the latch as HARD_OBSTACLE.
      if (col->confirmed_low_clearance && col->has_ground_memory) {
        const double mem_z =
          (std::abs(col->last_ground_z - base_z_) <= params_.max_step_height)
          ? base_z_ : col->last_ground_z;
        const double ref_z = (base_z_ > mem_z && (col->cluster0_min_z - base_z_) >= h_req_low_eff)
          ? base_z_ : mem_z;
        if ((col->cluster0_min_z - ref_z) >= h_req_low_eff) {
          const double clearance = col->cluster0_min_z - ref_z;
          col->surface_z = ref_z;
          col->has_overhead = true;
          col->overhead_min_z = col->cluster0_min_z;
          col->overhead_last_stamp = col->cluster0_last_stamp;
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
        }
      }

      // Helper: spanning-bridge proof across 4 axes within r_span cells.
      // For thin elevated slabs (!cluster0_thick): accepts traversable ground / memory on both sides
      // within 0.14 m elevation.
      // For thick vertical faces (cluster0_thick, e.g. 0.16..0.19 m gantry beam viewed downhill
      // from an 11.8 deg ramp or closely at TOP): requires LIVE traversable ground on BOTH sides
      // along an axis aligned with the viewing ray (|dot| >= 0.55) AND clear line of sight —
      // optically impossible for any floor-standing solid wall or pillar!
      auto trySpanningBridge = [&](bool require_live_ray_aligned, double & out_ground_z) -> bool {
        // Reject any solid curb/parapet resting < h_req_low_eff above an immediately adjacent
        // traversable highland terrace (within <= 2 cells / 0.22 m, without jumping through a
        // solid dividing wall separating a lower tunnel lane from an adjacent higher terrace!).
        for (int dy = -2; dy <= 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            const int d2 = dx * dx + dy * dy;
            if (d2 == 0 || d2 > 5) {
              continue;
            }
            const Column * adj = findColumn(col->world_ix + dx, col->world_iy + dy);
            if (!adj || (!adj->is_traversable_ground && !adj->has_ground_memory)) {
              continue;
            }
            const double adj_z = adj->is_traversable_ground ? adj->surface_z : adj->last_ground_z;
            if (std::abs(dx) >= 2 || std::abs(dy) >= 2) {
              const Column * mid = findColumn(col->world_ix + dx / 2, col->world_iy + dy / 2);
              const bool mid_is_wall = mid && (
                mid->classification == CellClass::HARD_OBSTACLE || mid->cluster0_thick ||
                (mid->is_step_obstacle &&
                 (!mid->has_ground || std::abs(mid->surface_z - adj_z) > params_.max_step_height)));
              if (mid_is_wall) {
                continue;
              }
            }
            if (adj_z < col->cluster0_min_z - 0.03 &&
                (col->cluster0_min_z - adj_z) < h_req_low_eff)
            {
              return false;
            }
          }
        }
        static constexpr int kDirs[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
        static constexpr double kDirInvLen[4] = {1.0, 1.0, 0.7071067811865475, 0.7071067811865475};
        const double rux = (dis_robot > 1e-6) ? ((cell_cx - robot_x_) / dis_robot) : 1.0;
        const double ruy = (dis_robot > 1e-6) ? ((cell_cy - robot_y_) / dis_robot) : 0.0;
        bool spanning_bridge = false;
        double best_bridge_ground_z = -std::numeric_limits<double>::infinity();
        for (int di = 0; di < 4; ++di) {
          const auto & dir = kDirs[di];
          if (require_live_ray_aligned) {
            const double inv_len = kDirInvLen[di];
            const double dot_ray = std::abs(
              (static_cast<double>(dir[0]) * inv_len) * rux +
              (static_cast<double>(dir[1]) * inv_len) * ruy);
            if (dot_ray < 0.55) {
              continue;
            }
          }
          bool found_pos = false;
          bool found_neg = false;
          double z_pos = 0.0;
          double z_neg = 0.0;
          for (int step = 1; step <= r_span; ++step) {
            if (!found_pos) {
              const Column * nb =
                findColumn(col->world_ix + step * dir[0], col->world_iy + step * dir[1]);
              if (require_live_ray_aligned) {
                if (nb && nb->is_traversable_ground) {
                  found_pos = true;
                  z_pos = nb->surface_z;
                }
              } else {
                const bool nb_low_ref = nb && nb->confirmed_low_clearance &&
                  (now_sec <= nb->low_clearance_latch_until);
                if (nb && (nb->is_traversable_ground || nb->has_ground_memory || nb_low_ref)) {
                  found_pos = true;
                  z_pos = (nb->is_traversable_ground || nb_low_ref) ? nb->surface_z : nb->last_ground_z;
                }
              }
            }
            if (!found_neg) {
              const Column * nb =
                findColumn(col->world_ix - step * dir[0], col->world_iy - step * dir[1]);
              if (require_live_ray_aligned) {
                if (nb && nb->is_traversable_ground) {
                  found_neg = true;
                  z_neg = nb->surface_z;
                }
              } else {
                const bool nb_low_ref = nb && nb->confirmed_low_clearance &&
                  (now_sec <= nb->low_clearance_latch_until);
                if (nb && (nb->is_traversable_ground || nb->has_ground_memory || nb_low_ref)) {
                  found_neg = true;
                  z_neg = (nb->is_traversable_ground || nb_low_ref) ? nb->surface_z : nb->last_ground_z;
                }
              }
            }
            if (found_pos && found_neg) {
              break;
            }
          }
          if (found_pos && found_neg) {
            const double high_side_z = std::max(z_pos, z_neg);
            // A true tunnel bridge spans a continuous road (both sides within 0.14 m elevation),
            // never a retaining parapet separating a lower trench (z=0.14) from a highland (z=0.34).
            if (std::abs(z_pos - z_neg) <= 0.14 &&
                (col->cluster0_min_z - high_side_z) >= h_req_low_eff)
            {
              spanning_bridge = true;
              if (high_side_z > best_bridge_ground_z) {
                best_bridge_ground_z = high_side_z;
              }
            }
          }
        }
        if (spanning_bridge) {
          out_ground_z = best_bridge_ground_z;
        }
        return spanning_bridge;
      };

      // For a thick gantry beam viewed downhill (base_z_ higher than tunnel floor) or closely at
      // TOP: if live traversable floor is seen on BOTH front & back along the viewing ray (with no
      // occluding wall in between) and >= h_req_low_eff of air lies beneath it, classify directly!
      if (col->cluster0_thick && !hasOccludingWallAlongRay()) {
        double bridge_ground_z = 0.0;
        if (trySpanningBridge(true, bridge_ground_z)) {
          const double clearance = col->cluster0_min_z - bridge_ground_z;
          col->surface_z = bridge_ground_z;
          col->has_overhead = true;
          col->overhead_min_z = col->cluster0_min_z;
          col->overhead_last_stamp = col->cluster0_last_stamp;
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
        }
      }

      // Direct 3D optical ray-pass-through proof (map-agnostic ray-carving, runs for BOTH thick
      // beam faces AND thin underside/overhang slabs!):
      // Even inside a horizontal LiDAR's forward floor blind spot (e.g. -7 deg -> ~2.5 m with no
      // floor points directly under a hanging beam), a true floating beam lets current-frame rays
      // pass STRICTLY UNDERNEATH cluster0_min_z to hit floor/ramp/walls further along the exact
      // same azimuth ray: z_ray(col) = z_lidar + (dis_robot / s) * (z_behind - z_lidar).
      // Optically impossible through any solid wall, solid ramp, or solid highland!
      // Also require cluster0_min_z strictly above the horizontal LiDAR's lower FOV ray horizon
      // (z_ray_min + 0.02 m) so a close solid wall clipped by the -7 deg bottom ring can never
      // be spoofed by a secondary tilted LiDAR peaking around a corner.
      if (lidar_z_offset_ > 0.0 && dis_robot >= 0.35 &&
          dis_robot <= params_.max_suspended_overhead_range && !hasOccludingWallAlongRay())
      {
        const double z_lidar = base_z_ + lidar_z_offset_;
        const double z_ray_min = z_lidar - dis_robot * tan_min_vert_angle_;
        if (col->cluster0_min_z > z_ray_min + 0.02) {
          double adj_live_max_z = -std::numeric_limits<double>::infinity();
          bool has_adj_live_ground = false;
          bool curb_on_higher_terrace = false;
          for (int dy = -2; dy <= 2 && !curb_on_higher_terrace; ++dy) {
            for (int dx = -2; dx <= 2; ++dx) {
              const int d2 = dx * dx + dy * dy;
              if (d2 == 0 || d2 > 5) {
                continue;
              }
              const Column * adj = findColumn(col->world_ix + dx, col->world_iy + dy);
              if (!adj) {
                continue;
              }
              bool adj_flat_terrace = false;
              if ((d2 <= 2) && adj->active && adj->has_ground && !adj->cluster0_thick) {
                int flat_nb_cnt = 0;
                for (int ndy = -1; ndy <= 1 && flat_nb_cnt < 4; ++ndy) {
                  for (int ndx = -1; ndx <= 1 && flat_nb_cnt < 4; ++ndx) {
                    if (ndx == 0 && ndy == 0) {
                      continue;
                    }
                    const Column * nb2 = findColumn(adj->world_ix + ndx, adj->world_iy + ndy);
                    if (nb2 && nb2->active && nb2->has_ground && !nb2->cluster0_thick &&
                        std::abs(nb2->surface_z - adj->surface_z) <= 0.05)
                    {
                      flat_nb_cnt++;
                    }
                  }
                }
                adj_flat_terrace = (flat_nb_cnt >= 4);
              }
              if (!adj->is_traversable_ground && !adj->has_ground_memory && !adj_flat_terrace) {
                continue;
              }
              const double adj_z = adj->is_traversable_ground
                ? adj->surface_z
                : (adj->has_ground_memory
                   ? ((std::abs(adj->last_ground_z - base_z_) <= params_.max_step_height)
                      ? base_z_ : adj->last_ground_z)
                   : adj->cluster0_min_z);
              if (std::abs(dx) >= 2 || std::abs(dy) >= 2) {
                const Column * mid = findColumn(col->world_ix + dx / 2, col->world_iy + dy / 2);
                const bool mid_is_wall = mid && (
                  mid->cluster0_thick ||
                  (mid->classification == CellClass::HARD_OBSTACLE &&
                   std::abs(mid->cluster0_min_z - adj_z) > params_.max_step_height));
                if (mid_is_wall) {
                  continue;
                }
              }
              if (adj_z < col->cluster0_min_z - 0.03) {
                if ((col->cluster0_min_z - adj_z) < h_req_low_eff) {
                  curb_on_higher_terrace = true;
                  break;
                }
                if (adj->is_traversable_ground && adj_z > adj_live_max_z) {
                  adj_live_max_z = adj_z;
                  has_adj_live_ground = true;
                }
              }
            }
          }
          if (!curb_on_higher_terrace) {
            const double ux = (cell_cx - robot_x_) / dis_robot;
            const double uy = (cell_cy - robot_y_) / dis_robot;
            bool ray_passed_underneath = false;
            double passed_floor_z = has_adj_live_ground ? adj_live_max_z : base_z_;
            const double s_start = dis_robot + std::max(0.20, 2.0 * res);
            const double s_end = std::min(dis_robot + 5.0, params_.grid_radius - res);
            for (double s = s_start; s <= s_end; s += res) {
              const int bix = worldToGrid(robot_x_ + s * ux);
              const int biy = worldToGrid(robot_y_ + s * uy);
              if (bix == col->world_ix && biy == col->world_iy) {
                continue;
              }
              const Column * behind = findColumn(bix, biy);
              if (!behind || behind->bins.empty()) {
                continue;
              }
              // Require strictly fresh current-scan hit (<= 0.18 s) so motion parallax from older
              // robot positions can never fake a pass-through ray behind a solid wall corner!
              double fresh_min_z = std::numeric_limits<double>::infinity();
              for (const auto & bin : behind->bins) {
                if ((now_sec - bin.last_stamp) <= 0.18 && bin.min_z < fresh_min_z) {
                  fresh_min_z = bin.min_z;
                }
              }
              if (!std::isfinite(fresh_min_z)) {
                continue;
              }
              const double z_ray_at_col = z_lidar + (dis_robot / s) * (fresh_min_z - z_lidar);
              // Require z_ray_at_col >= z_ray_min - 0.025 (algebraic identity for any coaxial
              // horizontal LiDAR ray >= -7 deg) so off-center tilted-LiDAR parallax peeks around
              // solid diagonal wall corners can never spoof an under-beam pass-through ray!
              if (z_ray_at_col <= col->cluster0_min_z - 0.025 &&
                  z_ray_at_col >= z_ray_min - 0.025)
              {
                // When viewing downhill from a higher highland into a sunken tunnel (where the
                // ramp crest occludes floor immediately in front of the beam), anchor clearance
                // against the actual lower live tunnel floor that the ray just passed under the
                // beam to hit (never against the robot's own +0.20 m highland base_z_!).
                const double ref_z = has_adj_live_ground
                  ? adj_live_max_z
                  : (behind->is_traversable_ground ? std::min(base_z_, behind->surface_z) : base_z_);
                const double ray_clearance = col->cluster0_min_z - ref_z;
                if (ray_clearance >= h_req_low_eff && ray_clearance < h_req_high) {
                  passed_floor_z = ref_z;
                  ray_passed_underneath = true;
                  break;
                }
              }
              if (behind->active &&
                  behind->cluster0_min_z < std::min(base_z_ + h_req_low_eff, col->cluster0_min_z - 0.05) &&
                  (behind->classification == CellClass::HARD_OBSTACLE || behind->cluster0_thick))
              {
                break;
              }
            }
            if (ray_passed_underneath) {
              col->surface_z = passed_floor_z;
              col->has_overhead = true;
              col->overhead_min_z = col->cluster0_min_z;
              col->overhead_last_stamp = col->cluster0_last_stamp;
              col->classification = CellClass::LOW_CLEARANCE;
              return true;
            }
          }
        }
      }

      // For a single thin elevated horizontal slab (is_step_obstacle && !cluster0_thick):
      // A one-sided highland ledge (e.g. +0.20 m) or flat top of a solid 0.36 m retaining wall has
      // NO floor beneath it and NEVER has lower traversable road on BOTH opposite sides.
      // Only classify a floor-less thin elevated slab as suspended overhead if:
      //  (a) Spanning-bridge proof: traversable ground exists on BOTH opposite sides along one of
      //      the 4 axes within r_span cells AND cluster0_min_z - max(z_pos, z_neg) >= h_req_low; OR
      //  (b) Directly overhead inside close floor blind spot (dis_robot <= 0.85 m); OR
      //  (c) Already proven & actively latched LOW_CLEARANCE from when floor was visible underneath.
      if (col->is_step_obstacle && !col->cluster0_thick) {
        double best_bridge_ground_z = 0.0;
        if (trySpanningBridge(false, best_bridge_ground_z)) {
          const double clearance = col->cluster0_min_z - best_bridge_ground_z;
          col->surface_z = best_bridge_ground_z;
          col->has_overhead = true;
          col->overhead_min_z = col->cluster0_min_z;
          col->overhead_last_stamp = col->cluster0_last_stamp;
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
        }
        const bool close_blind_roof =
          (dis_robot <= 0.85) &&
          ((col->cluster0_min_z - base_z_) >= std::max(h_req_low_eff, dis_robot * 0.4663 + 0.10));
        if (!already_latched && !close_blind_roof) {
          return false;
        }
      }

      // In strict hollow-only mode, NEVER fall back to one-sided ring ground borrowing or
      // floor-less base_z_ guessing (which misclassifies solid ramps, highland ledges & solid walls
      // with zero hollow space beneath them as LOW_CLEARANCE!).
      if (!params_.allow_floorless_header_guess) {
        return false;
      }

      // Enforce horizontal LiDAR lower-FOV ray-horizon check when lidar_z_offset_ is known:
      // a close solid wall clipped by the -7 deg bottom ring has cluster0_min_z ~= z_ray_min and
      // must NOT be newly reclassified as a suspended header. However, if this cell was ALREADY
      // proven & latched as LOW_CLEARANCE from farther away AND still shows NO wall points below
      // base_z + h_req_low, preserve LOW_CLEARANCE instead of sealing /map!
      if (lidar_z_offset_ > 0.0) {
        const double z_ray_min = base_z_ + lidar_z_offset_ - dis_robot * tan_min_vert_angle_;
        const double ray_margin = (dis_robot >= 0.65) ? 0.02 : 0.05;
        if (col->cluster0_min_z <= z_ray_min + ray_margin) {
          const double ref_z =
            col->has_ground_memory ? std::min(base_z_, col->last_ground_z) : base_z_;
          if (!already_latched || (col->cluster0_min_z - ref_z) < h_req_low_eff) {
            return false;
          }
        }
      }

      // Line-of-sight occlusion guard: if a solid HARD_OBSTACLE wall stands strictly between the
      // robot and this floor-less column, the wall physically shadows the column's lower section so
      // empty air beneath cluster0_min_z is unobservable (prevents perimeter walls behind highland
      // curbs from falsely turning into LOW_CLEARANCE!).
      if (!already_latched && !col->has_ground_memory && hasOccludingWallAlongRay()) {
        return false;
      }

      // Closest-ring max traversable ground height (preferring live ground over stale memory so
      // long-term odometry Z drift never overrides current live road elevation):
      double ref_ground_z = -std::numeric_limits<double>::infinity();
      int nb_ground_cnt = 0;
      for (int r : ring_radii) {
        const int r2 = r * r;
        double live_ref_z = -std::numeric_limits<double>::infinity();
        int live_cnt = 0;
        double mem_ref_z = -std::numeric_limits<double>::infinity();
        int mem_cnt = 0;
        for (int dy = -r; dy <= r; ++dy) {
          for (int dx = -r; dx <= r; ++dx) {
            if ((dx == 0 && dy == 0) || (dx * dx + dy * dy > r2)) {
              continue;
            }
            const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
            if (!nb || (!nb->is_traversable_ground && !nb->has_ground_memory)) {
              continue;
            }
            // Never jump THROUGH a solid dividing wall cell to borrow ground elevation from a
            // different arena tier on the other side of the wall!
            if (std::abs(dx) >= 2 || std::abs(dy) >= 2) {
              const Column * mid = findColumn(col->world_ix + dx / 2, col->world_iy + dy / 2);
              if (mid && (mid->classification == CellClass::HARD_OBSTACLE ||
                          mid->is_step_obstacle || mid->cluster0_thick))
              {
                continue;
              }
            }
            const double nb_z = nb->is_traversable_ground ? nb->surface_z : nb->last_ground_z;
            // Ignore neighbors at/above the candidate itself (e.g. sibling ceiling cells)
            if (nb_z >= col->cluster0_min_z - 0.03) {
              continue;
            }
            // Beyond immediate adjacent ring (r > r_ring1), do not jump across a dividing wall
            // onto a higher elevation tier (> base_z_ + max_step_height) to anchor a low beam
            // hovering above the robot's own floor!
            if (r > r_ring1 && dis_robot <= 3.5 && nb_z > base_z_ + params_.max_step_height) {
              continue;
            }
            // When standing on a higher highland/terrace, a cliff edge physically shadows the base
            // of any solid perimeter/retaining wall standing in a lower gutter/pit (nb_z < base_z_
            // - max_step_height); never newly classify such shadowed solid walls as LOW_CLEARANCE.
            if (!already_latched && !col->has_ground_memory &&
                nb_z < base_z_ - params_.max_step_height)
            {
              continue;
            }
            if (nb->is_traversable_ground) {
              if (nb_z > live_ref_z) {
                live_ref_z = nb_z;
              }
              live_cnt++;
            } else {
              if (nb_z > mem_ref_z) {
                mem_ref_z = nb_z;
              }
              mem_cnt++;
            }
          }
        }
        if (live_cnt > 0) {
          ref_ground_z = live_ref_z;
          nb_ground_cnt = live_cnt;
          break;
        }
        if (mem_cnt > 0) {
          ref_ground_z = mem_ref_z;
          nb_ground_cnt = mem_cnt;
          break;
        }
      }
      // Near the robot's LiDAR blind-spot edge (<= 0.85m), floor points directly beneath a low
      // tunnel ceiling may be absent; use base_z_ only if strictly above max 25-deg ramp rise.
      if (nb_ground_cnt == 0 && dis_robot <= 0.85 &&
          (col->cluster0_min_z - base_z_) >= std::max(h_req_low_eff, dis_robot * 0.4663 + 0.10))
      {
        ref_ground_z = base_z_;
        nb_ground_cnt = 1;
      }
      // Horizontal Mid-360 ray-horizon disambiguation for forward floor blind spot (0.85..4.0 m):
      // ray-horizon check above already proved empty air >= 5 cm below cluster0_min_z; if it also
      // floats >= h_req_low_eff above base_z_, anchor against base_z_ when no floor cell is nearby.
      if (nb_ground_cnt == 0 && lidar_z_offset_ > 0.0 && dis_robot <= 4.0 &&
          (col->cluster0_min_z - base_z_) >= h_req_low_eff)
      {
        ref_ground_z = base_z_;
        nb_ground_cnt = 1;
      }
      if (nb_ground_cnt == 0) {
        return false;
      }
      const double clearance = col->cluster0_min_z - ref_ground_z;
      if (clearance < h_req_low_eff) {
        return false;
      }
      // For floor-less thick vertical faces when LiDAR geometry is known, require at least one
      // vertical ring gap above the extra-cloud floor cut so a solid wall whose lower beam hit
      // the floor is never misclassified as a suspended header.
      if (col->cluster0_thick && lidar_z_offset_ > 0.0 && params_.lidar_beam_pitch_step_deg > 0.0) {
        const double beam_step_z = dis_robot * tan_beam_pitch_step_;
        if (clearance <= params_.extra_cloud_floor_cut_m + beam_step_z) {
          return false;
        }
      }
      col->surface_z = ref_ground_z;
      col->has_overhead = true;
      col->overhead_min_z = col->cluster0_min_z;
      col->overhead_last_stamp = col->cluster0_last_stamp;
      if (clearance < h_req_high) {
        col->classification = CellClass::LOW_CLEARANCE;
      } else {
        col->classification = CellClass::FREE;
      }
      return true;
    };

    if (col->cluster0_thick) {
      tryClassifySuspendedOverhead();
      continue;
    }
    if (col->is_step_obstacle) {
      if (!tryClassifySuspendedOverhead()) {
        col->classification = CellClass::HARD_OBSTACLE;
      }
      continue;
    }
    if (col->classification == CellClass::HARD_OBSTACLE) {
      continue;
    }
    if (!col->has_ground || !col->is_traversable_ground) {
      // Latched blind-spot LOW_CLEARANCE column or ignored high-ceiling column (UNKNOWN)
      continue;
    }

    if (col->has_overhead) {
      const double cx = (static_cast<double>(col->world_ix) + 0.5) * res;
      const double cy = (static_cast<double>(col->world_iy) + 0.5) * res;
      // Test C: Overhead clearance with 1 / cos(alpha) ramp tilt compensation
      const double cos_alpha = std::max(0.5, std::cos(col->slope_rad));
      const double h_req_low = params_.robot_height_low / cos_alpha + params_.clearance_margin_low;
      const double h_req_high = params_.robot_height_high / cos_alpha + params_.clearance_margin_high;
      const double clearance = col->overhead_min_z - col->surface_z;
      const bool already_latched_c =
        col->confirmed_low_clearance && (now_sec <= col->low_clearance_latch_until);
      const double h_req_low_c =
        already_latched_c ? std::max(0.18, h_req_low - 0.035) : h_req_low;
      if (clearance < h_req_low_c) {
        // Every column reaching Test C already passed Pass 2A as continuous traversable ground
        // (is_traversable_ground == true). Any cluster strictly below h_req_low_c above that
        // ground is a genuine floor-standing wall/obstacle, NEVER a suspended ceiling!
        col->hard_reason = 6;
        col->classification = CellClass::HARD_OBSTACLE;
      } else if (clearance < h_req_high) {
        // Beyond max_suspended_overhead_range, sparse LiDAR rings on far 6-10 m walls can split
        // vertically by 0.25-0.45 m even when each ring cluster is thin (overhead_thick=false).
        // Never newly classify far columns as LOW_CLEARANCE; preserve already-confirmed tunnel
        // roofs as UNKNOWN so driving across the arena never re-seals /map.
        const double odx = cx - robot_x_;
        const double ody = cy - robot_y_;
        const double dis_robot = std::sqrt(odx * odx + ody * ody);
        bool far_sparse_wall = false;
        if (params_.max_suspended_overhead_range > 0.0 &&
            dis_robot > params_.max_suspended_overhead_range)
        {
          far_sparse_wall = true;
        } else if (col->overhead_thick && lidar_z_offset_ > 0.0 &&
                   params_.lidar_beam_pitch_step_deg > 0.0)
        {
          const double beam_step_z = dis_robot * tan_beam_pitch_step_;
          if (clearance <= params_.extra_cloud_floor_cut_m + beam_step_z) {
            far_sparse_wall = true;
          }
        }
        // Cliff / dividing-curb straddling guard: a 10 cm voxel straddling a step from a lower
        // floor (z=0.141) to an adjacent higher highland terrace (z=0.318..0.341) or its 0.12 m
        // curb (z=0.461) has has_ground + has_overhead in the same cell, but its "overhead" sits
        // < h_req_low_c above the immediately adjacent higher terrace -> solid cliff/curb, NEVER
        // a floating tunnel ceiling!
        bool adjacent_terrace_curb = false;
        for (int dy = -2; dy <= 2 && !adjacent_terrace_curb; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            const int d2 = dx * dx + dy * dy;
            if (d2 == 0 || d2 > 5) {
              continue;
            }
            const Column * adj = findColumn(col->world_ix + dx, col->world_iy + dy);
            if (!adj || (!adj->is_traversable_ground && !adj->has_ground_memory)) {
              continue;
            }
            const double adj_z = adj->is_traversable_ground ? adj->surface_z : adj->last_ground_z;
            if (std::abs(dx) >= 2 || std::abs(dy) >= 2) {
              const Column * mid = findColumn(col->world_ix + dx / 2, col->world_iy + dy / 2);
              const bool mid_is_wall = mid && (
                mid->classification == CellClass::HARD_OBSTACLE || mid->cluster0_thick ||
                (mid->is_step_obstacle &&
                 (!mid->has_ground || std::abs(mid->surface_z - adj_z) > params_.max_step_height)));
              if (mid_is_wall) {
                continue;
              }
            }
            if (adj_z > col->surface_z + params_.max_step_height &&
                (col->overhead_min_z - adj_z) < h_req_low_c)
            {
              adjacent_terrace_curb = true;
              break;
            }
          }
        }
        if (is_tunnel_mask_cell && is_tunnel_mask_cell(cx, cy)) {
          col->classification = far_sparse_wall ? CellClass::UNKNOWN : CellClass::LOW_CLEARANCE;
        } else if (adjacent_terrace_curb) {
          col->hard_reason = 7;
          col->classification = CellClass::HARD_OBSTACLE;
        } else if (far_sparse_wall) {
          col->hard_reason = 7;
          col->classification =
            (col->confirmed_low_clearance && clearance >= h_req_low)
            ? CellClass::UNKNOWN
            : CellClass::HARD_OBSTACLE;
        } else {
          col->classification = CellClass::LOW_CLEARANCE;
        }
      } else {
        col->classification = CellClass::FREE;
      }
    } else if (now_sec <= col->low_clearance_latch_until) {
      col->classification = CellClass::LOW_CLEARANCE;
    } else {
      col->classification = CellClass::FREE;
    }
  }

  // Pass 4: Despeckle isolated 1-cell HARD_OBSTACLE road noise (prevent slam_toolbox
  // occupancy_threshold=0.015 from stamping transient single-cell speckles into /map).
  if (params_.despeckle_isolated_obstacles) {
    to_clear_buf_.clear();
    for (Column * col : active_cols) {
      if (col->classification != CellClass::HARD_OBSTACLE) {
        continue;
      }
      int hard_neighbors = 0;
      int free_neighbors = 0;
      const Column * sole_hard_nb = nullptr;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
          if (!nb || !nb->active) {
            continue;
          }
          if (nb->classification == CellClass::HARD_OBSTACLE) {
            hard_neighbors++;
            sole_hard_nb = nb;
          } else if (nb->classification == CellClass::FREE) {
            free_neighbors++;
          }
        }
      }
      bool is_exact_two_cell_pair = false;
      if (hard_neighbors == 1 && free_neighbors >= 5 && sole_hard_nb != nullptr) {
        int nb_hard = 0;
        int nb_free = 0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const Column * nb2 = findColumn(sole_hard_nb->world_ix + dx, sole_hard_nb->world_iy + dy);
            if (!nb2 || !nb2->active) {
              continue;
            }
            if (nb2->classification == CellClass::HARD_OBSTACLE) {
              nb_hard++;
            } else if (nb2->classification == CellClass::FREE) {
              nb_free++;
            }
          }
        }
        is_exact_two_cell_pair = (nb_hard == 1 && nb_free >= 5);
      }
      const bool clear_two_cell_island =
        params_.despeckle_two_cell_open_islands && is_exact_two_cell_pair &&
        col->pure_free_frames >= 3 &&
        col->confirmed_obs_hits < params_.persistent_obstacle_hits &&
        sole_hard_nb->pure_free_frames >= 3 &&
        sole_hard_nb->confirmed_obs_hits < params_.persistent_obstacle_hits;
      if ((hard_neighbors == 0 && free_neighbors >= 2) ||
          (is_exact_two_cell_pair && !col->cluster0_thick) ||
          clear_two_cell_island)
      {
        to_clear_buf_.push_back(col);
      }
    }
    for (Column * col : to_clear_buf_) {
      col->classification = CellClass::FREE;
    }

    // Pass 4b: Suppress isolated 1-cell unlatched LOW_CLEARANCE fringe specks hugging solid walls/curbs,
    // isolated 1- or 2-cell dynamic robot overhang islands in open space, and multi-cell cantilevered
    // robot turret/barrel rims that lack a wall-free interior LOW_CLEARANCE core (a genuine passable
    // 0.70-0.86 m tunnel header has >= 2 adjacent wall-free interior cells supporting any edge cells).
    to_revert_lc_buf_.clear();
    auto hasHardNeighbor = [&](const Column * c) -> bool {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const Column * nb = findColumn(c->world_ix + dx, c->world_iy + dy);
          if (nb && nb->active && nb->classification == CellClass::HARD_OBSTACLE) {
            return true;
          }
        }
      }
      return false;
    };
    auto isInteriorCoreLc = [&](const Column * c) -> bool {
      if (!c || !c->active || c->classification != CellClass::LOW_CLEARANCE) {
        return false;
      }
      if (c->confirmed_low_clearance) {
        return true;
      }
      if (hasHardNeighbor(c)) {
        return false;
      }
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const Column * n = findColumn(c->world_ix + dx, c->world_iy + dy);
          if (n && n->active && n->classification == CellClass::LOW_CLEARANCE &&
              (n->confirmed_low_clearance || !hasHardNeighbor(n)))
          {
            return true;
          }
        }
      }
      return false;
    };
    for (Column * col : active_cols) {
      if (col->classification != CellClass::LOW_CLEARANCE || col->confirmed_low_clearance) {
        continue;
      }
      const double cx = (static_cast<double>(col->world_ix) + 0.5) * res;
      const double cy = (static_cast<double>(col->world_iy) + 0.5) * res;
      if (is_tunnel_mask_cell && is_tunnel_mask_cell(cx, cy)) {
        continue;
      }
      if (is_prior_open_floor) {
        static constexpr int kWallDirs[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
        static constexpr double kWallDirLen[4] = {
          1.0, 1.0, 1.4142135623730951, 1.4142135623730951};
        const int r_wall = std::max(3, static_cast<int>(std::ceil(0.85 / res)));
        bool has_bilateral_prior_walls = false;
        for (int di = 0; di < 4 && !has_bilateral_prior_walls; ++di) {
          const int dx = kWallDirs[di][0];
          const int dy = kWallDirs[di][1];
          const double step_len = res * kWallDirLen[di];
          bool wall_pos = false;
          bool wall_neg = false;
          for (int step = 1; step <= r_wall; ++step) {
            const double dist = static_cast<double>(step) * step_len;
            if (dist > 0.85 + 1e-6) {
              break;
            }
            if (!wall_pos && !is_prior_open_floor(cx + step * dx * res, cy + step * dy * res)) {
              wall_pos = true;
            }
            if (!wall_neg && !is_prior_open_floor(cx - step * dx * res, cy - step * dy * res)) {
              wall_neg = true;
            }
            if (wall_pos && wall_neg) {
              has_bilateral_prior_walls = true;
              break;
            }
          }
        }
        bool has_live_static_wall = false;
        if (!has_bilateral_prior_walls) {
          // Real SLAM-built 2D maps (e.g. wooden test tunnels or thin plywood arches) can omit
          // tunnel side walls from the static PGM so `is_prior_open_floor` stays true there.
          // Accept static hollow beams flanked within 0.85 m by a confirmed multi-cell live
          // HARD_OBSTACLE wall (>= min_obstacle_confirm_frames distinct scans, excluding transient
          // moving vehicles); floating open-field overhangs without any wall and 1-cell vehicle
          // turret rims remain rejected (the latter by `isInteriorCoreLc` below).
          const int min_static_wall_hits = std::max(2, params_.min_obstacle_confirm_frames);
          static constexpr int kLiveDirs[8][2] = {
            {1, 0}, {0, 1}, {1, 1}, {1, -1}, {2, 1}, {1, 2}, {2, -1}, {1, -2}};
          static constexpr double kLiveDirLen[8] = {
            1.0, 1.0, 1.4142135623730951, 1.4142135623730951,
            2.23606797749979, 2.23606797749979, 2.23606797749979, 2.23606797749979};
          auto isConfirmedWallCell = [&](const Column * w) -> bool {
            if (!w || !w->active || w->classification != CellClass::HARD_OBSTACLE ||
                w->confirmed_obs_hits < min_static_wall_hits)
            {
              return false;
            }
            for (int wdy = -1; wdy <= 1; ++wdy) {
              for (int wdx = -1; wdx <= 1; ++wdx) {
                if (wdx == 0 && wdy == 0) {
                  continue;
                }
                const Column * wn = findColumn(w->world_ix + wdx, w->world_iy + wdy);
                if (wn && wn->active && wn->classification == CellClass::HARD_OBSTACLE) {
                  return true;
                }
              }
            }
            return false;
          };
          for (int di = 0; di < 8 && !has_live_static_wall; ++di) {
            const int dx = kLiveDirs[di][0];
            const int dy = kLiveDirs[di][1];
            const double step_len = res * kLiveDirLen[di];
            for (int step = 1; step <= r_wall; ++step) {
              const double dist = static_cast<double>(step) * step_len;
              if (dist > 0.85 + 1e-6) {
                break;
              }
              if (isConfirmedWallCell(
                    findColumn(col->world_ix + step * dx, col->world_iy + step * dy)) ||
                  isConfirmedWallCell(
                    findColumn(col->world_ix - step * dx, col->world_iy - step * dy)))
              {
                has_live_static_wall = true;
                break;
              }
            }
          }
        }
        if (!has_bilateral_prior_walls && !has_live_static_wall) {
          to_revert_lc_buf_.push_back(col);
          continue;
        }
      }
      int lc_neighbors = 0;
      int hard_neighbors = 0;
      int confirmed_lc_neighbors = 0;
      const Column * sole_lc_nb = nullptr;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
          if (!nb || !nb->active) {
            continue;
          }
          if (nb->classification == CellClass::LOW_CLEARANCE) {
            lc_neighbors++;
            sole_lc_nb = nb;
            if (nb->confirmed_low_clearance) {
              confirmed_lc_neighbors++;
            }
          } else if (nb->classification == CellClass::HARD_OBSTACLE) {
            hard_neighbors++;
          }
        }
      }
      bool is_isolated_lc_island = false;
      bool lacks_core_support = false;
      if (params_.despeckle_two_cell_open_islands && confirmed_lc_neighbors == 0) {
        if (lc_neighbors == 0) {
          is_isolated_lc_island = true;
        } else if (lc_neighbors == 1 && sole_lc_nb != nullptr) {
          int nb_lc_neighbors = 0;
          int nb_confirmed_lc = 0;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const Column * nb2 = findColumn(sole_lc_nb->world_ix + dx, sole_lc_nb->world_iy + dy);
              if (!nb2 || !nb2->active) {
                continue;
              }
              if (nb2->classification == CellClass::LOW_CLEARANCE) {
                nb_lc_neighbors++;
                if (nb2->confirmed_low_clearance) {
                  nb_confirmed_lc++;
                }
              }
            }
          }
          is_isolated_lc_island = (nb_lc_neighbors == 1 && nb_confirmed_lc == 0);
        }
        bool has_core_support = isInteriorCoreLc(col);
        if (!has_core_support) {
          for (int dy = -1; dy <= 1 && !has_core_support; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
              if (nb && nb->active && nb->classification == CellClass::LOW_CLEARANCE &&
                  isInteriorCoreLc(nb))
              {
                has_core_support = true;
                break;
              }
            }
          }
        }
        lacks_core_support = !has_core_support;
      }
      if ((lc_neighbors <= 1 && hard_neighbors >= 2) || is_isolated_lc_island || lacks_core_support) {
        to_revert_lc_buf_.push_back(col);
      }
    }
    for (Column * col : to_revert_lc_buf_) {
      col->classification = CellClass::HARD_OBSTACLE;
    }
  }

  // Pass 4c: Prior-map 1-frame confirmation for dense >= 3-cell thick tall bodies strictly inside
  // eroded static open floor (single-cell specks & cells near walls still take multi-frame confirm).
  if (params_.prior_open_floor_fast_dynamic && is_prior_open_floor) {
    auto is_dyn_body_col = [&](const Column * c) -> bool {
      if (!c || !c->active || c->classification != CellClass::HARD_OBSTACLE || c->bins.empty()) {
        return false;
      }
      uint64_t fresh_elev_pts = 0;
      double max_elev_z = -std::numeric_limits<double>::infinity();
      for (const auto & b : c->bins) {
        if ((now_sec - b.last_stamp) <= 0.18 &&
            b.max_z >= base_z_ + 0.06 && b.min_z < base_z_ + 0.55)
        {
          fresh_elev_pts += b.count;
          if (b.max_z > max_elev_z) {
            max_elev_z = b.max_z;
          }
        }
      }
      if (fresh_elev_pts < 2U || max_elev_z < base_z_ + 0.14) {
        return false;
      }
      return c->cluster0_thick || c->is_step_obstacle || c->has_overhead;
    };
    for (Column * col : active_cols) {
      if (!is_dyn_body_col(col)) {
        continue;
      }
      const double cx = (static_cast<double>(col->world_ix) + 0.5) * res;
      const double cy = (static_cast<double>(col->world_iy) + 0.5) * res;
      const double dx = cx - robot_x_;
      const double dy = cy - robot_y_;
      if (pose_initialized_ && (dx * dx + dy * dy) > 5.8 * 5.8) {
        continue;
      }
      if (!is_prior_open_floor(cx, cy)) {
        continue;
      }
      int body_nb = 0;
      for (int ody = -1; ody <= 1 && body_nb < 2; ++ody) {
        for (int odx = -1; odx <= 1; ++odx) {
          if (odx == 0 && ody == 0) {
            continue;
          }
          const Column * nb = findColumn(col->world_ix + odx, col->world_iy + ody);
          if (is_dyn_body_col(nb)) {
            ++body_nb;
            if (body_nb >= 2) {
              break;
            }
          }
        }
      }
      if (body_nb >= 2) {
        col->fast_prior_dynamic = true;
      }
    }
  }

  // Pass 5: Temporal confirmation for HARD_OBSTACLE and LOW_CLEARANCE to prevent 1-frame glitches
  // from getting stamped into /map or latched for seconds into low_clearance_map.
  const int min_confirm = std::max(1, params_.min_obstacle_confirm_frames);
  const int min_low_confirm = std::max(1, params_.min_low_clearance_confirm_frames);
  const double h_req_low_clear = params_.robot_height_low + params_.clearance_margin_low;
  for (Column * col : active_cols) {
    const double c_dx = (static_cast<double>(col->world_ix) + 0.5) * res - robot_x_;
    const double c_dy = (static_cast<double>(col->world_iy) + 0.5) * res - robot_y_;
    const double c_r2 = c_dx * c_dx + c_dy * c_dy;
    if (col->classification == CellClass::HARD_OBSTACLE) {
      col->consecutive_low_frames = 0;
      col->last_confirm_low_stamp = -1e9;
      if (col->last_confirm_obs_stamp > now_sec + 0.5) {
        col->last_confirm_obs_stamp = -1e9;
      }
      double latest_obs_stamp = -std::numeric_limits<double>::infinity();
      const bool has_same_col_floor_p5 =
        col->has_ground && !col->is_step_obstacle && (col->hard_reason != 5);
      for (const auto & bin : col->bins) {
        if (has_same_col_floor_p5) {
          if (bin.max_z <= col->surface_z + 0.06) {
            continue;
          }
        } else {
          if (col->cluster0_thick && col->has_ground_memory &&
              bin.max_z <= col->last_ground_z + 0.06)
          {
            continue;
          }
          if (bin.max_z < col->cluster0_min_z - 0.01) {
            continue;
          }
        }
        if (bin.last_stamp > latest_obs_stamp) {
          latest_obs_stamp = bin.last_stamp;
        }
      }
      const bool new_distinct_scan =
        std::isfinite(latest_obs_stamp) &&
        (latest_obs_stamp > col->last_confirm_obs_stamp + params_.confirm_min_scan_dt);
      if (params_.require_distinct_scan_confirm) {
        if (new_distinct_scan) {
          col->last_confirm_obs_stamp = latest_obs_stamp;
          col->consecutive_hard_frames += 1;
          if (col->confirmed_obs_hits < 60000) {
            col->confirmed_obs_hits += 1;
          }
        } else if (!frozen_ && col->consecutive_hard_frames < min_confirm) {
          const double unconf_timeout =
            (params_.transient_obstacle_decay_time > 0.0) ?
            std::max(0.25, params_.transient_obstacle_decay_time) : 0.35;
          if (!std::isfinite(latest_obs_stamp) || (now_sec - latest_obs_stamp) > unconf_timeout) {
            col->consecutive_hard_frames = 0;
            col->confirmed_obs_hits = 0;
            col->last_confirm_obs_stamp = -1e9;
          }
        }
      } else {
        col->consecutive_hard_frames += 1;
        if (new_distinct_scan) {
          col->last_confirm_obs_stamp = latest_obs_stamp;
          if (col->confirmed_obs_hits < 60000) {
            col->confirmed_obs_hits += 1;
          }
        }
      }
      if (col->consecutive_hard_frames >= 12) {
        col->pure_free_frames = 0;
      }
      int eff_min_confirm = min_confirm;
      if (col->fast_prior_dynamic) {
        eff_min_confirm = std::min(min_confirm, std::max(1, params_.prior_open_floor_fast_confirm_frames));
      } else if (
        params_.min_tall_obstacle_confirm_frames > 0 &&
        col->cluster0_thick && col->cluster0_height_span >= 0.22 &&
        col->cluster0_points >= 4 && (!pose_initialized_ || c_r2 <= 3.5 * 3.5))
      {
        eff_min_confirm = std::min(min_confirm, params_.min_tall_obstacle_confirm_frames);
      }
      if (col->consecutive_hard_frames < eff_min_confirm) {
        col->classification = col->has_ground ? CellClass::FREE : CellClass::UNKNOWN;
      } else {
        // Clear confirmed_low_clearance when a genuine floor-band blocker (< ref_floor_z + h_req_low)
        // or non-ground-memorized solid wall is confirmed; never wipe a proven tunnel beam solely
        // because an elevated ramp/FOV view saw only the high beam points (>= ref_floor_z + h_req_low)
        // or because a same-column ground+overhead cell used cluster0_min_z (the floor itself!).
        const bool has_same_col_floor = col->has_ground && !col->is_step_obstacle;
        const double obs_min_z =
          (has_same_col_floor && col->has_overhead) ? col->overhead_min_z : col->cluster0_min_z;
        const double ref_floor_z = has_same_col_floor ? col->surface_z : col->last_ground_z;
        const bool real_floor_blocker =
          (!has_same_col_floor && !col->has_ground_memory) ||
          ((obs_min_z - ref_floor_z) < h_req_low_clear);
        if (real_floor_blocker) {
          col->low_clearance_latch_until = -1.0;
          col->confirmed_low_clearance = false;
        }
      }
    } else if (col->classification == CellClass::LOW_CLEARANCE) {
      col->consecutive_hard_frames = 0;
      col->confirmed_obs_hits = 0;
      col->last_confirm_obs_stamp = -1e9;
      if (col->has_overhead) {
        col->pure_free_frames = 0;
        if (col->last_confirm_low_stamp > now_sec + 0.5) {
          col->last_confirm_low_stamp = -1e9;
        }
        if (params_.require_distinct_scan_confirm) {
          const bool new_distinct_low_scan =
            std::isfinite(col->overhead_last_stamp) &&
            (col->overhead_last_stamp > col->last_confirm_low_stamp + params_.confirm_min_scan_dt);
          if (new_distinct_low_scan) {
            col->last_confirm_low_stamp = col->overhead_last_stamp;
            col->consecutive_low_frames += 1;
          } else if (!frozen_ && col->consecutive_low_frames < min_low_confirm) {
            if (!std::isfinite(col->overhead_last_stamp) ||
                (now_sec - col->overhead_last_stamp) > 0.35)
            {
              col->consecutive_low_frames = 0;
              col->last_confirm_low_stamp = -1e9;
            }
          }
        } else {
          col->consecutive_low_frames += 1;
        }
        if (col->consecutive_low_frames >= min_low_confirm) {
          col->low_clearance_latch_until = now_sec + params_.low_clearance_latch_time;
          col->latched_clearance_m = col->overhead_min_z - col->surface_z;
          col->confirmed_low_clearance = true;
          col->mapping_wall_until = -1.0;
          col->pure_free_frames = 0;
          col->last_ground_z = col->surface_z;
          col->last_ground_stamp = now_sec;
        } else if (now_sec > col->low_clearance_latch_until) {
          col->classification = col->has_ground ? CellClass::FREE : CellClass::UNKNOWN;
        }
      } else {
        // Active latch with NO remaining overhead hits: clear only the stale latch if pure clean
        // open floor is observed repeatedly from TOP posture at mid-range (never bans the cell!).
        const double cell_x = (static_cast<double>(col->world_ix) + 0.5) * res;
        const double cell_y = (static_cast<double>(col->world_iy) + 0.5) * res;
        if (!frozen_ && params_.open_sky_clear_frames > 0 &&
            lidar_z_offset_ > params_.robot_height_low + 0.02 &&
            col->is_traversable_ground && !col->cluster0_thick && col->slope_rad <= 0.18 &&
            (!pose_initialized_ || (c_r2 >= 1.00 * 1.00 && c_r2 <= 2.80 * 2.80)) &&
            !(is_tunnel_mask_cell && is_tunnel_mask_cell(cell_x, cell_y)))
        {
          bool clean_floor = !col->bins.empty();
          for (const auto & bin : col->bins) {
            if (bin.max_z > col->surface_z + 0.08) {
              clean_floor = false;
              break;
            }
          }
          if (clean_floor) {
            if (col->pure_free_frames < 60000U) {
              ++col->pure_free_frames;
            }
            if (col->pure_free_frames >= static_cast<uint16_t>(params_.open_sky_clear_frames)) {
              col->low_clearance_latch_until = -1.0;
              col->confirmed_low_clearance = false;
              col->consecutive_low_frames = 0;
              col->last_confirm_low_stamp = -1e9;
              col->classification = CellClass::FREE;
            }
          }
        }
      }
    } else {
      col->consecutive_hard_frames = 0;
      col->consecutive_low_frames = 0;
      col->confirmed_obs_hits = 0;
      col->last_confirm_obs_stamp = -1e9;
      col->last_confirm_low_stamp = -1e9;
      // Persist verified traversable road elevation in static ground memory so close-range
      // horizontal LiDAR floor blind spots (<= 3.28 m) still resolve 0.12 m curbs and low beams.
      if (col->is_traversable_ground && col->classification == CellClass::FREE && !col->has_overhead) {
        col->last_ground_z = col->surface_z;
        col->last_ground_stamp = now_sec;
        if (!col->cluster0_thick && col->slope_rad <= 0.18) {
          bool clean_floor = !col->bins.empty();
          for (const auto & bin : col->bins) {
            if (bin.max_z > col->surface_z + 0.08) {
              clean_floor = false;
              break;
            }
          }
          if (clean_floor && col->pure_free_frames < 60000U) {
            ++col->pure_free_frames;
          }
          if (col->pure_free_frames >= 3U) {
            col->mapping_wall_until = -1.0;
          }
        }
      }
    }
  }

  // Export classified cells
  last_stats_ = ClassifyStats{};
  classified_cells_.reserve(active_cols.size());
  const double wall_z_max_off =
    std::max(0.32, params_.robot_height_low + params_.clearance_margin_low);
  for (Column * col : active_cols) {
    if (col->classification == CellClass::UNKNOWN) {
      if (emit_mapping_cells && do_mapping_hold && !col->confirmed_low_clearance &&
          col->pure_free_frames < 3U && (now_sec <= col->mapping_wall_until))
      {
        const double mdx = col->mapping_wall_x - robot_x_;
        const double mdy = col->mapping_wall_y - robot_y_;
        if (mdx * mdx + mdy * mdy <= mapping_r2_max) {
          mapping_cells_.push_back(MappingCell{
            col->world_ix, col->world_iy,
            col->mapping_wall_x, col->mapping_wall_y, col->mapping_wall_z});
        }
      }
      continue;
    }
    const double cell_x = (static_cast<double>(col->world_ix) + 0.5) * res;
    const double cell_y = (static_cast<double>(col->world_iy) + 0.5) * res;
    if (col->classification == CellClass::HARD_OBSTACLE) {
      last_stats_.total_hard++;
      const double edx = cell_x - robot_x_;
      const double edy = cell_y - robot_y_;
      if (edx * edx + edy * edy <= 16.0) {
        last_stats_.near_hard++;
      } else {
        last_stats_.far_hard++;
      }
      switch (col->hard_reason) {
        case 1: last_stats_.hard_thick++; break;
        case 2: last_stats_.hard_step_live++; break;
        case 3: last_stats_.hard_step_mem++; break;
        case 4: last_stats_.hard_elev_slab++; break;
        case 5: last_stats_.hard_slope++; break;
        case 6: last_stats_.hard_overhead_low++; break;
        case 7: last_stats_.hard_far_overhead++; break;
        default: break;
      }
    } else if (col->classification == CellClass::LOW_CLEARANCE) {
      last_stats_.low_clearance++;
    } else if (col->classification == CellClass::FREE) {
      last_stats_.free_cells++;
    }
    ClassifiedCell out;
    out.world_ix = col->world_ix;
    out.world_iy = col->world_iy;
    out.x = cell_x;
    out.y = cell_y;
    // For HARD_OBSTACLE cells, export the exact XY centroid of chassis-band obstacle points
    // ([floor_z + 0.06, floor_z + h_req_low]) so neither voxel quantization nor overhead beams
    // inside jamb cells shrink narrow 0.795 m competition tunnels inward in /map or wall fitting!
    uint64_t fresh_dyn_pts = 0;
    if (col->classification == CellClass::HARD_OBSTACLE && !col->bins.empty()) {
      double low_sx = 0.0;
      double low_sy = 0.0;
      uint64_t low_cnt = 0;
      double obs_sx = 0.0;
      double obs_sy = 0.0;
      uint64_t obs_cnt = 0;
      double all_sx = 0.0;
      double all_sy = 0.0;
      uint64_t all_cnt = 0;
      const bool has_same_col_floor = col->has_ground && !col->is_step_obstacle;
      double live_floor_z = base_z_;
      if (has_same_col_floor) {
        live_floor_z = col->surface_z;
      } else {
        // Anchor chassis-band freshness to the closest live traversable ground neighbor (<= 0.22 m)
        // so descending toward a sunken tunnel beam or recovering from a post-lift Point-LIO Z
        // rebound evaluates the obstacle height in the current Z frame rather than stale memory.
        double best_nb_z = -std::numeric_limits<double>::infinity();
        int best_d2 = 999;
        for (int dy = -2; dy <= 2; ++dy) {
          for (int dx = -2; dx <= 2; ++dx) {
            const int d2 = dx * dx + dy * dy;
            if (d2 == 0 || d2 > 5 || d2 > best_d2) {
              continue;
            }
            const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
            if (!nb || !nb->is_traversable_ground) {
              continue;
            }
            if (d2 < best_d2 || nb->surface_z > best_nb_z) {
              best_d2 = d2;
              best_nb_z = nb->surface_z;
            }
          }
        }
        if (std::isfinite(best_nb_z)) {
          live_floor_z = best_nb_z;
        } else if (col->has_ground_memory && std::abs(col->last_ground_z - base_z_) <= 0.25) {
          live_floor_z = std::min(base_z_, col->last_ground_z);
        }
      }
      const double live_obs_min_z = live_floor_z + 0.055;
      const double live_obs_max_z = live_floor_z + std::max(0.14, h_req_low_clear - 0.020);
      uint64_t fresh_low_pts = 0;
      const double dyn_obs_max_z = live_floor_z + 0.55;
      const double floor_z = col->has_ground
        ? std::min(col->surface_z, col->bins.front().min_z)
        : col->bins.front().min_z;
      const double wall_z_thresh = floor_z + 0.06;
      const double wall_z_max = floor_z + wall_z_max_off;
      for (const auto & b : col->bins) {
        const double bin_age = now_sec - b.last_stamp;
        if (bin_age <= 0.40 &&
            b.max_z >= live_obs_min_z && b.min_z < live_obs_max_z)
        {
          fresh_low_pts += b.count;
        }
        if (bin_age <= 0.18 &&
            b.max_z >= live_obs_min_z && b.min_z < dyn_obs_max_z)
        {
          fresh_dyn_pts += b.count;
        }
        all_sx += b.sum_x;
        all_sy += b.sum_y;
        all_cnt += b.count;
        if (b.min_z >= wall_z_thresh) {
          obs_sx += b.sum_x;
          obs_sy += b.sum_y;
          obs_cnt += b.count;
          if (b.max_z <= wall_z_max) {
            low_sx += b.sum_x;
            low_sy += b.sum_y;
            low_cnt += b.count;
          }
        }
      }
      // Require >= 2 fresh (<= 0.40 s) points strictly inside the chassis collision band
      // [floor + 0.055, floor + h_req_low - 0.020) so neither pure high overhead beams nor stale
      // pre-lift Z-drift ghost bins masquerade as live front blockers inside narrow tunnels,
      // while genuine ground-level obstacles (enemy robots, walls, curbs) flag live immediately.
      out.is_live = (fresh_low_pts >= 2U);
      if (low_cnt > 0) {
        out.x = low_sx / static_cast<double>(low_cnt);
        out.y = low_sy / static_cast<double>(low_cnt);
      } else if (obs_cnt > 0) {
        out.x = obs_sx / static_cast<double>(obs_cnt);
        out.y = obs_sy / static_cast<double>(obs_cnt);
      } else if (all_cnt > 0) {
        out.x = all_sx / static_cast<double>(all_cnt);
        out.y = all_sy / static_cast<double>(all_cnt);
      }
    }
    out.surface_z = col->surface_z;
    out.slope_rad = col->slope_rad;
    if (col->has_overhead) {
      out.clearance_m = col->overhead_min_z - col->surface_z;
    } else if (col->classification == CellClass::LOW_CLEARANCE) {
      out.clearance_m = col->latched_clearance_m;
    }
    out.classification = col->classification;
    out.is_dynamic_candidate =
      (out.classification == CellClass::HARD_OBSTACLE) && (fresh_dyn_pts >= 2U) &&
      static_cast<bool>(is_prior_open_floor) && is_prior_open_floor(cell_x, cell_y);
    if (col->classification == CellClass::HARD_OBSTACLE) {
      if (do_mapping_hold) {
        col->mapping_wall_until = now_sec + params_.mapping_wall_hold_sec;
        col->mapping_wall_x = out.x;
        col->mapping_wall_y = out.y;
        col->mapping_wall_z = col->surface_z;
      }
      if (emit_mapping_cells) {
        const double mdx = out.x - robot_x_;
        const double mdy = out.y - robot_y_;
        if (mdx * mdx + mdy * mdy <= mapping_r2_max) {
          mapping_cells_.push_back(MappingCell{
            col->world_ix, col->world_iy, out.x, out.y, col->surface_z});
        }
      }
    } else if (
      emit_mapping_cells && do_mapping_hold &&
      col->classification != CellClass::LOW_CLEARANCE &&
      !col->confirmed_low_clearance && col->pure_free_frames < 3U &&
      (now_sec <= col->mapping_wall_until))
    {
      const double mdx = col->mapping_wall_x - robot_x_;
      const double mdy = col->mapping_wall_y - robot_y_;
      if (mdx * mdx + mdy * mdy <= mapping_r2_max) {
        mapping_cells_.push_back(MappingCell{
          col->world_ix, col->world_iy,
          col->mapping_wall_x, col->mapping_wall_y, col->mapping_wall_z});
      }
    }
    classified_cells_.push_back(out);
  }
}

CellClass ClearanceGrid::queryCell(double x, double y) const
{
  const Column * col = findColumn(worldToGrid(x), worldToGrid(y));
  if (!col || !col->active) {
    return CellClass::UNKNOWN;
  }
  return col->classification;
}

}  // namespace voxel_clearance
