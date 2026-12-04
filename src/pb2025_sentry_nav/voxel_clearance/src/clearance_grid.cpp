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

struct VerticalCluster
{
  double min_z = 0.0;
  double max_z = 0.0;
  uint32_t total_points = 0;
};

/// Fit plane z = a*(x-x0) + b*(y-y0) + c via 3x3 normal equations.
/// Returns true and sets slope_rad = atan(hypot(a, b)) when well-conditioned.
bool fitLocalPlaneSlope(
  const std::vector<Point3D> & samples, double x0, double y0, double & slope_rad)
{
  if (samples.size() < 3) {
    return false;
  }

  double s_xx = 0.0, s_xy = 0.0, s_x = 0.0;
  double s_yy = 0.0, s_y = 0.0;
  double s_xz = 0.0, s_yz = 0.0, s_z = 0.0;
  const double n = static_cast<double>(samples.size());

  for (const auto & p : samples) {
    const double dx = p.x - x0;
    const double dy = p.y - y0;
    s_xx += dx * dx;
    s_xy += dx * dy;
    s_x += dx;
    s_yy += dy * dy;
    s_y += dy;
    s_xz += dx * p.z;
    s_yz += dy * p.z;
    s_z += p.z;
  }

  // Symmetric 3x3 system:
  // [s_xx s_xy s_x] [a]   [s_xz]
  // [s_xy s_yy s_y] [b] = [s_yz]
  // [s_x  s_y  n  ] [c]   [s_z ]
  const double m00 = s_xx, m01 = s_xy, m02 = s_x;
  const double m10 = s_xy, m11 = s_yy, m12 = s_y;
  const double m20 = s_x, m21 = s_y, m22 = n;

  const double c00 = m11 * m22 - m12 * m21;
  const double c01 = -(m10 * m22 - m12 * m20);
  const double c02 = m10 * m21 - m11 * m20;
  const double det = m00 * c00 + m01 * c01 + m02 * c02;
  // Require well-conditioned 2D spread (reject near-collinear sparse points that amplify Z noise).
  if (std::abs(det) < 1e-4) {
    return false;
  }

  const double c10 = -(m01 * m22 - m02 * m21);
  const double c11 = m00 * m22 - m02 * m20;
  const double c12 = -(m00 * m21 - m01 * m20);

  const double a = (c00 * s_xz + c10 * s_yz + (m01 * m12 - m02 * m11) * s_z) / det;
  const double b = (c01 * s_xz + c11 * s_yz + (-(m00 * m12 - m02 * m10)) * s_z) / det;
  // Note: adjugate row 0 is (c00, c10, c20) where c20 = m01*m12 - m02*m11.
  //       adjugate row 1 is (c01, c11, c21) where c21 = -(m00*m12 - m02*m10).
  (void)c12;

  if (!std::isfinite(a) || !std::isfinite(b)) {
    return false;
  }
  slope_rad = std::atan(std::hypot(a, b));
  return true;
}

}  // namespace

ClearanceGrid::ClearanceGrid(const ClearanceParams & params)
{
  setParams(params);
}

void ClearanceGrid::reset()
{
  for (auto & col : columns_) {
    col = Column{};
  }
  classified_cells_.clear();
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

  if (realloc_needed) {
    half_width_ = static_cast<int>(std::ceil(params_.grid_radius / params_.xy_resolution));
    grid_width_ = 2 * half_width_ + 1;
    columns_.assign(static_cast<size_t>(grid_width_ * grid_width_), Column{});
    classified_cells_.clear();
  }
}

void ClearanceGrid::updateRobotPose(
  double robot_x, double robot_y, double base_z, double lidar_z_offset)
{
  robot_x_ = robot_x;
  robot_y_ = robot_y;
  base_z_ = base_z;
  if (lidar_z_offset > 0.0) {
    lidar_z_offset_ = lidar_z_offset;
  }
  center_ix_ = worldToGrid(robot_x_);
  center_iy_ = worldToGrid(robot_y_);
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

ClearanceGrid::Column * ClearanceGrid::getOrCreateColumn(int world_ix, int world_iy)
{
  if (std::abs(world_ix - center_ix_) > half_width_ ||
      std::abs(world_iy - center_iy_) > half_width_)
  {
    return nullptr;
  }
  const int sx = wrapIndex(world_ix);
  const int sy = wrapIndex(world_iy);
  Column & col = columns_[static_cast<size_t>(sy * grid_width_ + sx)];
  if (!col.initialized || col.world_ix != world_ix || col.world_iy != world_iy) {
    col = Column{};
    col.world_ix = world_ix;
    col.world_iy = world_iy;
    col.initialized = true;
  }
  return &col;
}

const ClearanceGrid::Column * ClearanceGrid::findColumn(int world_ix, int world_iy) const
{
  if (std::abs(world_ix - center_ix_) > half_width_ ||
      std::abs(world_iy - center_iy_) > half_width_)
  {
    return nullptr;
  }
  const int sx = wrapIndex(world_ix);
  const int sy = wrapIndex(world_iy);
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

void ClearanceGrid::insertPoints(const std::vector<Point3D> & points, double stamp_sec)
{
  if (frozen_ || !pose_initialized_) {
    return;
  }

  const double self_max_z =
    base_z_ + std::max(params_.robot_height_high, params_.robot_height_low) +
    params_.self_filter_max_z_margin;
  const double self_min_z = base_z_ + params_.self_filter_min_z;

  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      continue;
    }

    const double dx = p.x - robot_x_;
    const double dy = p.y - robot_y_;
    const double dis = std::hypot(dx, dy);
    if (dis > params_.grid_radius) {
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
    if (dis <= 0.38 && rel_z >= 0.045 && rel_z <= 0.135) {
      continue;
    }

    // Slope-aware vertical crop relative to chassis base_z
    if (rel_z < params_.min_rel_z - params_.dis_ratio_z * dis ||
        rel_z > params_.max_rel_z + params_.dis_ratio_z * dis)
    {
      continue;
    }

    const int wix = worldToGrid(p.x);
    const int wiy = worldToGrid(p.y);
    Column * col = getOrCreateColumn(wix, wiy);
    if (!col) {
      continue;
    }

    const int iz = static_cast<int>(std::floor(p.z / params_.z_resolution));
    auto it = std::lower_bound(
      col->bins.begin(), col->bins.end(), iz,
      [](const ZBin & bin, int target_iz) { return bin.iz < target_iz; });

    if (it != col->bins.end() && it->iz == iz) {
      it->count += 1;
      it->sum_x += p.x;
      it->sum_y += p.y;
      it->min_z = std::min(it->min_z, p.z);
      it->max_z = std::max(it->max_z, p.z);
      it->last_stamp = std::max(it->last_stamp, stamp_sec);
    } else {
      ZBin bin;
      bin.iz = iz;
      bin.count = 1;
      bin.sum_x = p.x;
      bin.sum_y = p.y;
      bin.min_z = p.z;
      bin.max_z = p.z;
      bin.last_stamp = stamp_sec;
      col->bins.insert(it, bin);
    }
  }
}

void ClearanceGrid::classify(
  double now_sec,
  const std::function<bool(double, double)> & is_tunnel_mask_cell)
{
  classified_cells_.clear();
  if (!pose_initialized_) {
    return;
  }

  const int min_ix = center_ix_ - half_width_;
  const int max_ix = center_ix_ + half_width_;
  const int min_iy = center_iy_ - half_width_;
  const int max_iy = center_iy_ + half_width_;

  // Pass 1: decay stale bins, vertical clustering, and single-column wall thickness test (Test A)
  std::vector<Column *> active_cols;
  active_cols.reserve(2048);

  for (int iy = min_iy; iy <= max_iy; ++iy) {
    for (int ix = min_ix; ix <= max_ix; ++ix) {
      Column * col = findColumn(ix, iy);
      if (!col) {
        continue;
      }

      col->active = false;
      col->has_ground = false;
      col->has_ground_memory =
        (params_.ground_memory_time > 0.0) &&
        ((now_sec - col->last_ground_stamp) <= params_.ground_memory_time);
      col->is_traversable_ground = false;
      col->is_step_obstacle = false;
      col->hard_reason = 0;
      col->has_overhead = false;
      col->overhead_thick = false;
      col->cluster0_thick = false;
      col->cluster0_min_z = 0.0;
      col->slope_rad = 0.0;
      col->classification = CellClass::UNKNOWN;

      // Decay expired bins (skip decay while frozen so static map is preserved during lift)
      if (!frozen_ && params_.decay_time > 0.0) {
        col->bins.erase(
          std::remove_if(
            col->bins.begin(), col->bins.end(),
            [&](const ZBin & bin) { return (now_sec - bin.last_stamp) > params_.decay_time; }),
          col->bins.end());
      }

      // Prune stale vertical Z-drift ghost tails clinging just beneath or above actively-scanned
      // fresh hits: during lifter strokes or slopes, Point-LIO odom Z can shift +/-5..15 cm within
      // decay_time, leaving older bins (age > 0.35..0.40 s) smeared below/above the fresh surface
      // and falsely triggering cluster0_thick or sub-beam ovhL obstacles. Genuine overhead beams
      // (>= 0.21 m above floor) and live walls (thick fresh bins) remain untouched.
      if (!frozen_ && col->bins.size() >= 2) {
        double fresh_min_z = std::numeric_limits<double>::infinity();
        double fresh_max_z = -std::numeric_limits<double>::infinity();
        uint32_t fresh_pts = 0;
        for (const auto & bin : col->bins) {
          if ((now_sec - bin.last_stamp) <= 0.25) {
            fresh_min_z = std::min(fresh_min_z, bin.min_z);
            fresh_max_z = std::max(fresh_max_z, bin.max_z);
            fresh_pts += bin.count;
          }
        }
        if (fresh_pts >= 2 && std::isfinite(fresh_min_z) && std::isfinite(fresh_max_z)) {
          const bool fresh_is_thin_surface = (fresh_max_z - fresh_min_z) <= 0.08;
          col->bins.erase(
            std::remove_if(
              col->bins.begin(), col->bins.end(),
              [&](const ZBin & bin) {
                const double age = now_sec - bin.last_stamp;
                if (age > 0.35 && bin.max_z < fresh_min_z && (fresh_min_z - bin.min_z) <= 0.17) {
                  return true;
                }
                if (fresh_is_thin_surface && age > 0.40 && bin.min_z > fresh_max_z &&
                    (bin.max_z - fresh_max_z) <= 0.16)
                {
                  return true;
                }
                return false;
              }),
            col->bins.end());
        }
      }

      if (col->bins.empty()) {
        // Keep latched LOW_CLEARANCE even if currently in LiDAR blind spot
        if (now_sec <= col->low_clearance_latch_until) {
          col->active = true;
          col->classification = CellClass::LOW_CLEARANCE;
          active_cols.push_back(col);
        }
        continue;
      }

      // Group sorted Z-bins into contiguous vertical clusters
      std::vector<VerticalCluster> clusters;
      clusters.reserve(4);
      for (const auto & bin : col->bins) {
        if (clusters.empty() || (bin.min_z - clusters.back().max_z) > params_.cluster_z_gap) {
          clusters.push_back({bin.min_z, bin.max_z, bin.count});
        } else {
          clusters.back().max_z = std::max(clusters.back().max_z, bin.max_z);
          clusters.back().total_points += bin.count;
        }
      }

      const auto & ground_cluster = clusters.front();
      if (static_cast<int>(ground_cluster.total_points) < params_.min_ground_points) {
        continue;
      }

      col->active = true;
      col->cluster0_min_z = ground_cluster.min_z;
      active_cols.push_back(col);

      const double thickness = ground_cluster.max_z - ground_cluster.min_z;
      if (thickness > params_.max_ground_thickness) {
        // Thick vertical face: could be a floor-standing wall OR a suspended doorway header
        // (e.g. z in [0.544, 2.50] with no floor points in this exact cell). Defer final verdict
        // to Pass 2 where neighboring ground height is known!
        col->cluster0_thick = true;
        col->hard_reason = 1;
        col->surface_z = ground_cluster.min_z;
        col->classification = CellClass::HARD_OBSTACLE;
        continue;
      }

      // Valid ground surface candidate: midpoint is unbiased on tilted ramps
      col->has_ground = true;
      col->surface_z = 0.5 * (ground_cluster.min_z + ground_cluster.max_z);

      // Check for suspended overhead clusters above the ground cluster.
      // CRITICAL: Never skip over a lower mid-air cluster (even a single solid-wall point at
      // +0.12 m!) to match a higher ring at +0.24 m; a genuine floating ceiling has EMPTY AIR
      // below h_req_low, whereas any point inside (surface_z, surface_z + h_req_low) proves a wall!
      const double h_req_low_gap = params_.robot_height_low + params_.clearance_margin_low;
      for (size_t k = 1; k < clusters.size(); ++k) {
        const double gap_above_ground = clusters[k].min_z - col->surface_z;
        if (gap_above_ground < h_req_low_gap ||
            static_cast<int>(clusters[k].total_points) >= params_.min_overhead_points)
        {
          col->has_overhead = true;
          col->overhead_min_z = clusters[k].min_z;
          col->overhead_thick =
            (clusters[k].max_z - clusters[k].min_z) > params_.max_ground_thickness;
          break;
        }
      }
    }
  }

  // Pass 2A: 8-neighbor slope continuity + step/curb detection on ground candidates first,
  // so Pass 2B suspended-overhead checks ONLY anchor against genuine traversable road cells
  // (never against elevated curb tops) and use closest-ring max road Z so multi-elevation
  // highland curbs never borrow a lower trench floor 0.5 m away to look suspended!
  const double max_slope_rad = params_.max_traversable_slope_deg * kPi / 180.0;
  const double res = params_.xy_resolution;

  std::vector<Point3D> plane_samples;
  plane_samples.reserve(9);

  for (Column * col : active_cols) {
    if (col->cluster0_thick || col->classification == CellClass::HARD_OBSTACLE || !col->has_ground) {
      continue;
    }

    const double cx = (static_cast<double>(col->world_ix) + 0.5) * res;
    const double cy = (static_cast<double>(col->world_iy) + 0.5) * res;
    const double dis_robot_2a = std::hypot(cx - robot_x_, cy - robot_y_);

    // Already-confirmed LOW_CLEARANCE beam with thin hits hovering above its own remembered lower
    // floor (e.g. viewed downhill from an elevated highland): route straight to Pass 2B so it
    // preserves LOW_CLEARANCE instead of falling through Pass 2A as flat ground.
    const double h_req_low_2a = std::max(
      0.18, params_.robot_height_low + params_.clearance_margin_low - 0.035);
    if (col->confirmed_low_clearance && col->has_ground_memory &&
        (col->cluster0_min_z - col->last_ground_z) >= h_req_low_2a)
    {
      col->is_step_obstacle = true;
      col->hard_reason = 3;
      continue;
    }

    plane_samples.clear();
    plane_samples.push_back({cx, cy, col->surface_z});

    int live_sharp_step_neighbors = 0;
    bool live_extreme_step_detected = false;
    int mem_sharp_step_neighbors = 0;
    bool mem_extreme_step_detected = false;
    int live_smooth_neighbors = 0;
    double max_smooth_neighbor_slope = 0.0;
    // On fine grids (res < 0.14 m), check up to 2 cells (<= 0.20 m, matching Point-LIO's 0.20 m
    // voxel spacing) so a single empty column across a 0.20..0.36 m vertical cliff/ledge never
    // blinds step detection!
    const int r_step = (res < 0.14) ? 2 : 1;
    const int r_step_sq = r_step * r_step;
    // Only trust ground-memory step checks inside the close horizontal LiDAR floor blind spot
    // (<= 3.5 m) for genuinely raised candidates (> base_z_ + max_step_height) against recent
    // (<= 8 s) floor memory anchored to current base_z_! This keeps blind-spot curbs & beams sharp
    // while completely eliminating far-field / sparse-ray Z-drift red-sea explosions!
    const bool allow_mem_step =
      !pose_initialized_ ||
      (dis_robot_2a <= 3.5 && (col->surface_z - base_z_) > params_.max_step_height);

    for (int dy = -r_step; dy <= r_step; ++dy) {
      for (int dx = -r_step; dx <= r_step; ++dx) {
        const int d2 = dx * dx + dy * dy;
        if (d2 == 0 || d2 > r_step_sq) {
          continue;
        }
        const Column * nb = findColumn(col->world_ix + dx, col->world_iy + dy);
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
        const double dd = res * std::sqrt(static_cast<double>(d2));
        const double allowed_step =
          std::max(params_.max_step_height, dd * std::tan(max_slope_rad) + 0.025);

        // One-sided sharp step check scaled by neighbor distance so steep ramps (up to max_slope)
        // never trigger false steps across diagonal neighbors, while real 12cm+ curbs still trigger.
        if (signed_dz > allowed_step) {
          if (nb_is_live) {
            live_sharp_step_neighbors++;
            if (signed_dz > 1.5 * allowed_step) {
              live_extreme_step_detected = true;
            }
          } else {
            mem_sharp_step_neighbors++;
            if (signed_dz > 1.5 * allowed_step) {
              mem_extreme_step_detected = true;
            }
          }
        } else if (dz <= allowed_step && nb_is_live && std::abs(dx) <= 1 && std::abs(dy) <= 1) {
          const double nbx = (static_cast<double>(nb->world_ix) + 0.5) * res;
          const double nby = (static_cast<double>(nb->world_iy) + 0.5) * res;
          plane_samples.push_back({nbx, nby, nb_z});
          live_smooth_neighbors++;
          max_smooth_neighbor_slope = std::max(max_smooth_neighbor_slope, std::atan2(dz, dd));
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
    const bool plane_ok =
      static_cast<int>(plane_samples.size()) >= params_.min_plane_fit_neighbors &&
      fitLocalPlaneSlope(plane_samples, cx, cy, local_slope_rad);
    if (!plane_ok) {
      // Sparse neighborhood: use smooth neighbor slope only for tilt compensation,
      // do not raise false steep-slope obstacle from 2-3 sparse noisy points.
      local_slope_rad = std::min(max_smooth_neighbor_slope, max_slope_rad);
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
      lidar_z_offset_ > 0.0 && lidar_z_offset_ < 0.26 &&
      col->cluster0_min_z >= base_z_ + lidar_z_offset_ - 0.005;
    const bool same_elev_ground_mem =
      col->has_ground_memory &&
      std::abs(col->surface_z - col->last_ground_z) <= params_.max_step_height;
    if (pose_initialized_ && dis_robot_2a <= 3.5 && !same_elev_ground_mem &&
        (col->cluster0_min_z - base_z_) >= 0.18 &&
        (local_slope_rad < (18.0 * kPi / 180.0) || above_lowered_lidar))
    {
      bool is_legit_elevated_terrain = false;

      // 1) Wide 2D smooth terrace / ramp interior check (outside direct overhead blind spot
      //    r > 0.85 m): a cliff edge (y_span <= 3), thin wall top (1-2 cells), or 0.20..0.35 m
      //    gantry beam (2-3 cells) cannot fill a >= 4x4 smooth 2D patch (smooth_5x5 >= 15) at the
      //    candidate's own local slope, whereas wide highland/midfield interiors & ramps do.
      if (dis_robot_2a > 0.85) {
        const double terrace_tan =
          std::tan(std::min(max_slope_rad, local_slope_rad + 10.0 * kPi / 180.0));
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
            const double dd = res * std::hypot(static_cast<double>(dx), static_cast<double>(dy));
            const double allow = std::min(
              std::max(params_.max_step_height, dd * std::tan(max_slope_rad) + 0.025),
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
            std::max(params_.max_step_height, step_dd * std::tan(max_slope_rad) + 0.025);
          if (step_drop > max_step_drop || (d - prev_d) > 0.25) {
            // Vertical cliff drop or wide blind-spot discontinuity -> NOT a continuous ramp!
            ramp_continuous = false;
            continue;
          }
          if (step_drop >= -0.04) {
            prev_z = nb->surface_z;
            prev_d = d;
            const double total_drop = col->surface_z - prev_z;
            if (total_drop >= 0.045 && total_drop <= (d * std::tan(max_slope_rad) + 0.04)) {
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
      const double dis_robot = std::hypot(cell_cx - robot_x_, cell_cy - robot_y_);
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
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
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

      // Direct 3D optical proof when lowered (lidar_z_offset_ < 0.26 m, looking upward at a hanging
      // beam/ceiling): if ALL points in this close column lie strictly above the lowered horizontal
      // LiDAR plane (base_z + lidar_z_offset + 1.5 cm) AND >= h_req_low_eff above the local road
      // surface (including any higher highland/terrace road within 0.30 m!), then <=0 deg rays
      // passed through empty air beneath it -> guaranteed overhead!
      // Guard against uphill ramps AND solid curbs resting on higher highland terraces (e.g. a
      // 0.12 m curb at z=0.461 on a z=0.341 terrace viewed from a z=0.141 lower tunnel floor!).
      if (lidar_z_offset_ > 0.0 && lidar_z_offset_ < 0.26 && dis_robot <= 2.5 &&
          col->cluster0_min_z >= base_z_ + lidar_z_offset_ - 0.005 &&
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
          col->classification = (clearance < h_req_high)
            ? CellClass::LOW_CLEARANCE : CellClass::FREE;
          return true;
        }
      }

      // Helper: line-of-sight occlusion guard (solid floor-standing wall between robot and cell).
      // Only treat an intermediate column as an occluding solid wall when its points actually reach
      // into the floor band (< base_z_ + h_req_low_eff) — NEVER let the leading row of a hanging
      // tunnel beam (cluster0_min_z >= base_z_ + h_req_low_eff) occlude the beam row behind it!
      auto hasOccludingWallAlongRay = [&]() -> bool {
        if (dis_robot <= 2.0 * res) {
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
            return true;
          }
        }
        return false;
      };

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
        const double rux = (dis_robot > 1e-6) ? ((cell_cx - robot_x_) / dis_robot) : 1.0;
        const double ruy = (dis_robot > 1e-6) ? ((cell_cy - robot_y_) / dis_robot) : 0.0;
        bool spanning_bridge = false;
        double best_bridge_ground_z = -std::numeric_limits<double>::infinity();
        for (const auto & dir : kDirs) {
          if (require_live_ray_aligned) {
            const double dlen = std::hypot(static_cast<double>(dir[0]), static_cast<double>(dir[1]));
            const double dot_ray = std::abs(
              (static_cast<double>(dir[0]) / dlen) * rux +
              (static_cast<double>(dir[1]) / dlen) * ruy);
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
        const double min_ray_tan =
          std::tan(std::abs(params_.lidar_min_vert_angle_deg) * kPi / 180.0);
        const double z_ray_min = z_lidar - dis_robot * min_ray_tan;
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
        const double min_ray_tan =
          std::tan(std::abs(params_.lidar_min_vert_angle_deg) * kPi / 180.0);
        const double z_ray_min = base_z_ + lidar_z_offset_ - dis_robot * min_ray_tan;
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
        const double beam_step_z =
          dis_robot * std::tan(params_.lidar_beam_pitch_step_deg * kPi / 180.0);
        if (clearance <= params_.extra_cloud_floor_cut_m + beam_step_z) {
          return false;
        }
      }
      col->surface_z = ref_ground_z;
      col->has_overhead = true;
      col->overhead_min_z = col->cluster0_min_z;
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
    if (!col->has_ground) {
      // Latched blind-spot LOW_CLEARANCE column
      continue;
    }

    const double cx = (static_cast<double>(col->world_ix) + 0.5) * res;
    const double cy = (static_cast<double>(col->world_iy) + 0.5) * res;
    const double local_slope_rad = col->slope_rad;

    // Test C: Overhead clearance with 1 / cos(alpha) ramp tilt compensation
    const double cos_alpha = std::max(0.5, std::cos(local_slope_rad));
    const double h_req_low = params_.robot_height_low / cos_alpha + params_.clearance_margin_low;
    const double h_req_high = params_.robot_height_high / cos_alpha + params_.clearance_margin_high;

    if (col->has_overhead) {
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
        const double dis_robot = std::hypot(cx - robot_x_, cy - robot_y_);
        bool far_sparse_wall = false;
        if (params_.max_suspended_overhead_range > 0.0 &&
            dis_robot > params_.max_suspended_overhead_range)
        {
          far_sparse_wall = true;
        } else if (col->overhead_thick && lidar_z_offset_ > 0.0 &&
                   params_.lidar_beam_pitch_step_deg > 0.0)
        {
          const double beam_step_z =
            dis_robot * std::tan(params_.lidar_beam_pitch_step_deg * kPi / 180.0);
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
    std::vector<Column *> to_clear;
    for (Column * col : active_cols) {
      if (col->classification != CellClass::HARD_OBSTACLE) {
        continue;
      }
      int hard_neighbors = 0;
      int free_neighbors = 0;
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
          } else if (nb->classification == CellClass::FREE) {
            free_neighbors++;
          }
        }
      }
      if ((hard_neighbors == 0 && free_neighbors >= 2) ||
          (hard_neighbors <= 1 && free_neighbors >= 5 && !col->cluster0_thick))
      {
        to_clear.push_back(col);
      }
    }
    for (Column * col : to_clear) {
      col->classification = CellClass::FREE;
    }

    // Pass 4b: Suppress isolated 1-cell unlatched LOW_CLEARANCE fringe specks hugging solid walls/curbs
    // (a genuine passable tunnel header spans multiple adjacent cells, never 1 lone cell on a solid wall).
    std::vector<Column *> to_revert_lc;
    for (Column * col : active_cols) {
      if (col->classification != CellClass::LOW_CLEARANCE || col->confirmed_low_clearance) {
        continue;
      }
      int lc_neighbors = 0;
      int hard_neighbors = 0;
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
          } else if (nb->classification == CellClass::HARD_OBSTACLE) {
            hard_neighbors++;
          }
        }
      }
      if (lc_neighbors <= 1 && hard_neighbors >= 2) {
        to_revert_lc.push_back(col);
      }
    }
    for (Column * col : to_revert_lc) {
      col->classification = CellClass::HARD_OBSTACLE;
    }
  }

  // Pass 5: Temporal confirmation for HARD_OBSTACLE and LOW_CLEARANCE to prevent 1-frame glitches
  // from getting stamped into /map or latched for seconds into low_clearance_map.
  const int min_confirm = std::max(1, params_.min_obstacle_confirm_frames);
  const int min_low_confirm = std::max(1, params_.min_low_clearance_confirm_frames);
  const double h_req_low_clear = params_.robot_height_low + params_.clearance_margin_low;
  for (Column * col : active_cols) {
    if (col->classification == CellClass::HARD_OBSTACLE) {
      col->consecutive_low_frames = 0;
      col->consecutive_hard_frames += 1;
      if (col->consecutive_hard_frames < min_confirm) {
        col->classification = col->has_ground ? CellClass::FREE : CellClass::UNKNOWN;
      } else {
        // Clear confirmed_low_clearance when a genuine floor-band blocker (< last_ground_z + h_req_low)
        // or non-ground-memorized solid wall is confirmed; never wipe a proven tunnel beam solely
        // because an elevated ramp/FOV view saw only the high beam points (>= last_ground_z + h_req_low).
        const bool real_floor_blocker =
          !col->has_ground_memory ||
          ((col->cluster0_min_z - col->last_ground_z) < h_req_low_clear);
        if (real_floor_blocker) {
          col->low_clearance_latch_until = -1.0;
          col->confirmed_low_clearance = false;
        }
      }
    } else if (col->classification == CellClass::LOW_CLEARANCE) {
      col->consecutive_hard_frames = 0;
      if (col->has_overhead) {
        col->consecutive_low_frames += 1;
        if (col->consecutive_low_frames >= min_low_confirm) {
          col->low_clearance_latch_until = now_sec + params_.low_clearance_latch_time;
          col->latched_clearance_m = col->overhead_min_z - col->surface_z;
          col->confirmed_low_clearance = true;
          col->last_ground_z = col->surface_z;
          col->last_ground_stamp = now_sec;
        } else if (now_sec > col->low_clearance_latch_until) {
          col->classification = col->has_ground ? CellClass::FREE : CellClass::UNKNOWN;
        }
      }
    } else {
      col->consecutive_hard_frames = 0;
      col->consecutive_low_frames = 0;
      // Persist verified traversable road elevation in static ground memory so close-range
      // horizontal LiDAR floor blind spots (<= 3.28 m) still resolve 0.12 m curbs and low beams.
      if (col->is_traversable_ground && col->classification == CellClass::FREE && !col->has_overhead) {
        col->last_ground_z = col->surface_z;
        col->last_ground_stamp = now_sec;
      }
    }
  }

  // Export classified cells
  last_stats_ = ClassifyStats{};
  classified_cells_.reserve(active_cols.size());
  for (const Column * col : active_cols) {
    if (col->classification == CellClass::UNKNOWN) {
      continue;
    }
    if (col->classification == CellClass::HARD_OBSTACLE) {
      last_stats_.total_hard++;
      const double d = std::hypot(
        (static_cast<double>(col->world_ix) + 0.5) * res - robot_x_,
        (static_cast<double>(col->world_iy) + 0.5) * res - robot_y_);
      if (d <= 4.0) {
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
    out.x = (static_cast<double>(col->world_ix) + 0.5) * res;
    out.y = (static_cast<double>(col->world_iy) + 0.5) * res;
    // For HARD_OBSTACLE cells, export the exact XY centroid of chassis-band obstacle points
    // ([floor_z + 0.06, floor_z + h_req_low]) so neither voxel quantization nor overhead beams
    // inside jamb cells shrink narrow 0.795 m competition tunnels inward in /map or wall fitting!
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
      double latest_bin_stamp = -1e18;
      const double floor_z = col->has_ground
        ? std::min(col->surface_z, col->bins.front().min_z)
        : col->bins.front().min_z;
      const double wall_z_thresh = floor_z + 0.06;
      const double wall_z_max = floor_z + std::max(0.32, params_.robot_height_low + params_.clearance_margin_low);
      for (const auto & b : col->bins) {
        latest_bin_stamp = std::max(latest_bin_stamp, b.last_stamp);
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
      out.is_live = ((now_sec - latest_bin_stamp) <= 0.40);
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
