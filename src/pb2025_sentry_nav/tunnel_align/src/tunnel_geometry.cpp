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

#include "tunnel_align/tunnel_geometry.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace tunnel_align
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double computeMedianInPlace(double * values, size_t n)
{
  if (n == 0) {
    return 0.0;
  }
  const size_t mid = n / 2;
  std::nth_element(values, values + static_cast<long>(mid), values + static_cast<long>(n));
  double med = values[mid];
  if (n % 2 == 0) {
    auto max_it = std::max_element(values, values + static_cast<long>(mid));
    med = 0.5 * (med + *max_it);
  }
  return med;
}

double computeMedianInPlace(std::vector<double> & values)
{
  return computeMedianInPlace(values.data(), values.size());
}

}  // namespace

double normalizeAngleRad(double angle_rad)
{
  double a = std::fmod(angle_rad + kPi, 2.0 * kPi);
  if (a <= 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

double normalizeAngleDeg(double angle_deg)
{
  double a = std::fmod(angle_deg + 180.0, 360.0);
  if (a <= 0.0) {
    a += 360.0;
  }
  return a - 180.0;
}

double selectNearestSymmetricHeading(
  double tunnel_axis_rad, double ref_heading_rad, int symmetry_fold)
{
  const int fold = std::max(1, symmetry_fold);
  const double step = 2.0 * kPi / static_cast<double>(fold);

  double best_heading = normalizeAngleRad(tunnel_axis_rad);
  double best_err = std::numeric_limits<double>::infinity();

  for (int k = 0; k < fold; ++k) {
    const double cand = normalizeAngleRad(tunnel_axis_rad + static_cast<double>(k) * step);
    const double err = std::abs(normalizeAngleRad(cand - ref_heading_rad));
    if (err < best_err) {
      best_err = err;
      best_heading = cand;
    }
  }
  return best_heading;
}

double computeTunnelAlignAngleDeg(
  AlignAngleMode mode, double tunnel_axis_map_rad, double gimbal_map_rad, double chassis_map_rad,
  double map_minus_imu_rad, int symmetry_fold, double sign_multiplier)
{
  const double target_chassis_map =
    selectNearestSymmetricHeading(tunnel_axis_map_rad, chassis_map_rad, symmetry_fold);

  double cmd_rad = 0.0;
  if (mode == AlignAngleMode::RELATIVE_GIMBAL) {
    cmd_rad = normalizeAngleRad(target_chassis_map - gimbal_map_rad);
  } else {
    cmd_rad = normalizeAngleRad(target_chassis_map - map_minus_imu_rad);
  }

  return normalizeAngleDeg(sign_multiplier * cmd_rad * 180.0 / kPi);
}

namespace
{

struct SliceEdge
{
  bool has_left = false;
  bool has_right = false;
  Point2D left_pt;
  Point2D right_pt;
};

struct HeadingEvalScratch
{
  std::vector<SliceEdge> slices_heap;
  std::vector<Point2D> raw_left;
  std::vector<Point2D> raw_right;
  std::vector<double> left_ys;
  std::vector<double> right_ys;
  std::vector<Point2D> left_inliers;
  std::vector<Point2D> right_inliers;
};

/// Evaluate candidate heading against pre-centered finite relative points `rel_pts` (p - anchor).
TunnelEstimate evaluateSingleHeadingRel(
  const std::vector<Point2D> & rel_pts, double seed_heading_rad,
  const TunnelEstimatorParams & params, double & out_quality, bool require_forward_walls,
  HeadingEvalScratch & scratch)
{
  out_quality = -1.0;
  TunnelEstimate est;
  est.axis_heading_rad = normalizeAngleRad(seed_heading_rad);

  const double ch = std::cos(seed_heading_rad);
  const double sh = std::sin(seed_heading_rad);
  const double slice_len = std::max(params.slice_length, 0.05);

  const int min_bin = static_cast<int>(std::floor(params.roi_min_x / slice_len));
  const int max_bin = static_cast<int>(std::floor(params.roi_max_x / slice_len));
  const int n_bins = (max_bin >= min_bin) ? (max_bin - min_bin + 1) : 0;

  constexpr int kStackBins = 64;
  SliceEdge slices_stack[kStackBins];
  SliceEdge * slices = nullptr;
  if (n_bins > 0 && n_bins <= kStackBins) {
    slices = slices_stack;
  } else if (n_bins > kStackBins) {
    scratch.slices_heap.assign(static_cast<size_t>(n_bins), SliceEdge{});
    slices = scratch.slices_heap.data();
  }

  int front_hits = 0;
  int spin_hits = 0;
  int left_cnt = 0;
  int right_cnt = 0;

  for (const auto & d : rel_pts) {
    const double lx = d.x * ch + d.y * sh;
    const double ly = -d.x * sh + d.y * ch;
    const double abs_y = std::abs(ly);

    if (
      lx >= params.front_obstacle_min_x && lx <= params.front_obstacle_check_dist &&
      abs_y <= params.front_obstacle_half_width)
    {
      front_hits++;
    }

    if (
      std::abs(lx) <= params.spin_clear_half_length &&
      abs_y <= params.spin_clear_half_width)
    {
      spin_hits++;
    }

    if (lx < params.roi_min_x || lx > params.roi_max_x || n_bins <= 0) {
      continue;
    }
    if (abs_y < params.min_half_width || abs_y > params.max_half_width) {
      continue;
    }

    int bi = static_cast<int>(std::floor(lx / slice_len)) - min_bin;
    if (bi < 0) {
      bi = 0;
    } else if (bi >= n_bins) {
      bi = n_bins - 1;
    }
    SliceEdge & edge = slices[bi];
    if (ly > 0.0) {
      if (!edge.has_left) {
        edge.has_left = true;
        edge.left_pt = {lx, ly};
        left_cnt++;
      } else if (ly < edge.left_pt.y) {
        edge.left_pt = {lx, ly};
      }
    } else {
      if (!edge.has_right) {
        edge.has_right = true;
        edge.right_pt = {lx, ly};
        right_cnt++;
      } else if (ly > edge.right_pt.y) {
        edge.right_pt = {lx, ly};
      }
    }
  }

  est.front_blocked = (front_hits >= params.front_obstacle_min_points);
  est.spin_zone_points = spin_hits;
  est.spin_zone_blocked = (spin_hits >= params.spin_clear_min_points);

  if (left_cnt < params.min_slices_per_side || right_cnt < params.min_slices_per_side) {
    return est;
  }

  Point2D stack_raw_l[kStackBins];
  Point2D stack_raw_r[kStackBins];
  double stack_ly[kStackBins];
  double stack_ry[kStackBins];
  Point2D stack_inl_l[kStackBins];
  Point2D stack_inl_r[kStackBins];

  Point2D * raw_left = stack_raw_l;
  Point2D * raw_right = stack_raw_r;
  double * left_ys = stack_ly;
  double * right_ys = stack_ry;
  Point2D * left_inliers = stack_inl_l;
  Point2D * right_inliers = stack_inl_r;
  if (n_bins > kStackBins) {
    scratch.raw_left.resize(static_cast<size_t>(left_cnt));
    scratch.raw_right.resize(static_cast<size_t>(right_cnt));
    scratch.left_ys.resize(static_cast<size_t>(left_cnt));
    scratch.right_ys.resize(static_cast<size_t>(right_cnt));
    scratch.left_inliers.resize(static_cast<size_t>(left_cnt));
    scratch.right_inliers.resize(static_cast<size_t>(right_cnt));
    raw_left = scratch.raw_left.data();
    raw_right = scratch.raw_right.data();
    left_ys = scratch.left_ys.data();
    right_ys = scratch.right_ys.data();
    left_inliers = scratch.left_inliers.data();
    right_inliers = scratch.right_inliers.data();
  }

  size_t nl = 0;
  size_t nr = 0;
  for (int bi = 0; bi < n_bins; ++bi) {
    const SliceEdge & e = slices[bi];
    if (e.has_left) {
      raw_left[nl] = e.left_pt;
      left_ys[nl] = e.left_pt.y;
      ++nl;
    }
    if (e.has_right) {
      raw_right[nr] = e.right_pt;
      right_ys[nr] = e.right_pt.y;
      ++nr;
    }
  }

  const double req_wall_len_pre =
    require_forward_walls ? params.min_wall_length : std::min(params.min_wall_length, 0.30);
  const int min_fwd_pre = std::max(1, params.min_slices_per_side - 1);

  // Prefer the innermost well-supported parallel wall band when a shorter lane curb lies inside
  // a longer outer arena wall across a wide discovery ROI (prevents the median from jumping past
  // a real lane curb onto the arena perimeter wall and synthesizing a double-wide fake corridor!).
  auto selectInnerWallRefY = [&](const Point2D * pts, double * ys, size_t n, bool is_left) -> double {
    const double med = computeMedianInPlace(ys, n);
    if (static_cast<int>(n) < params.min_slices_per_side * 2) {
      return med;
    }
    // Sort ys by ascending distance from centerline (|y|): left is positive, right is negative.
    std::sort(ys, ys + n, [is_left](double a, double b) {
      return is_left ? (a < b) : (a > b);
    });
    const double med_abs = std::abs(med);
    // Require a clear empty gap (>= 0.35 m) between an inner lane curb and a separate outer wall
    // (e.g. y=7.34 curb vs y=8.02 arena wall = 0.68 m) so normal wall chamfers / flares never
    // split a single corridor wall into a short tilted 3-slice line!
    const double min_wall_sep = std::max(0.35, 1.5 * params.wall_inlier_band);
    const int min_inner_cnt = std::max(4, params.min_slices_per_side + 1);
    const double min_inner_span = std::max(0.60, req_wall_len_pre);
    for (size_t i = 0; i < n; ++i) {
      const double cand = ys[i];
      if (std::abs(cand) > med_abs - min_wall_sep) {
        break;
      }
      int cnt = 0;
      int fwd = 0;
      double min_x = std::numeric_limits<double>::infinity();
      double max_x = -std::numeric_limits<double>::infinity();
      double sum_y = 0.0;
      for (size_t j = 0; j < n; ++j) {
        if (std::abs(pts[j].y - cand) <= params.wall_inlier_band) {
          ++cnt;
          sum_y += pts[j].y;
          if (pts[j].x > 0.0) {
            ++fwd;
          }
          if (pts[j].x < min_x) {
            min_x = pts[j].x;
          }
          if (pts[j].x > max_x) {
            max_x = pts[j].x;
          }
        }
      }
      if (
        cnt >= min_inner_cnt &&
        (max_x - min_x) >= min_inner_span &&
        (!require_forward_walls || fwd >= min_fwd_pre))
      {
        return sum_y / static_cast<double>(cnt);
      }
    }
    return med;
  };

  const double med_left_y = selectInnerWallRefY(raw_left, left_ys, nl, true);
  const double med_right_y = selectInnerWallRefY(raw_right, right_ys, nr, false);

  size_t nil = 0;
  size_t nir = 0;
  int fwd_left = 0;
  int fwd_right = 0;
  Point2D mean_l{0.0, 0.0};
  Point2D mean_r{0.0, 0.0};
  for (size_t i = 0; i < nl; ++i) {
    const Point2D & p = raw_left[i];
    if (std::abs(p.y - med_left_y) <= params.wall_inlier_band) {
      left_inliers[nil++] = p;
      mean_l.x += p.x;
      mean_l.y += p.y;
      if (p.x > 0.0) {
        fwd_left++;
      }
    }
  }
  for (size_t i = 0; i < nr; ++i) {
    const Point2D & p = raw_right[i];
    if (std::abs(p.y - med_right_y) <= params.wall_inlier_band) {
      right_inliers[nir++] = p;
      mean_r.x += p.x;
      mean_r.y += p.y;
      if (p.x > 0.0) {
        fwd_right++;
      }
    }
  }

  if (
    static_cast<int>(nil) < params.min_slices_per_side ||
    static_cast<int>(nir) < params.min_slices_per_side)
  {
    return est;
  }

  // Require meaningful wall support ahead of the robot so 360-deg search picks the direction
  // leading INTO the tunnel rather than away from it into an open room.
  const int min_fwd = std::max(1, params.min_slices_per_side - 1);
  if (require_forward_walls && (fwd_left < min_fwd || fwd_right < min_fwd)) {
    return est;
  }

  mean_l.x /= static_cast<double>(nil);
  mean_l.y /= static_cast<double>(nil);
  mean_r.x /= static_cast<double>(nir);
  mean_r.y /= static_cast<double>(nir);

  double cxx = 0.0;
  double cxy = 0.0;
  double cyy = 0.0;
  for (size_t i = 0; i < nil; ++i) {
    const double dx = left_inliers[i].x - mean_l.x;
    const double dy = left_inliers[i].y - mean_l.y;
    cxx += dx * dx;
    cxy += dx * dy;
    cyy += dy * dy;
  }
  for (size_t i = 0; i < nir; ++i) {
    const double dx = right_inliers[i].x - mean_r.x;
    const double dy = right_inliers[i].y - mean_r.y;
    cxx += dx * dx;
    cxy += dx * dy;
    cyy += dy * dy;
  }

  const double trace = cxx + cyy;
  const double diff = cxx - cyy;
  const double disc = std::sqrt(diff * diff + 4.0 * cxy * cxy);
  const double lambda_max = 0.5 * (trace + disc);
  const double lambda_min = std::max(0.0, 0.5 * (trace - disc));
  if (lambda_max < 1e-4) {
    return est;
  }
  if (lambda_min > 1e-6 && (lambda_max / lambda_min) < params.min_elongation_ratio) {
    return est;
  }

  double delta_rad = 0.5 * std::atan2(2.0 * cxy, diff);
  if (std::cos(delta_rad) < 0.0) {
    delta_rad = normalizeAngleRad(delta_rad + kPi);
  }
  // Single-seed refinement should stay within ±20 deg of the tested coarse heading.
  if (std::abs(delta_rad) > 20.0 * kPi / 180.0) {
    return est;
  }

  const double cd = std::cos(delta_rad);
  const double sd = std::sin(delta_rad);
  const double nx = -sd;
  const double ny = cd;
  const double left_dist = nx * mean_l.x + ny * mean_l.y;
  const double right_dist = -(nx * mean_r.x + ny * mean_r.y);
  const double corridor_width = left_dist + right_dist;
  if (
    left_dist <= 0.05 || right_dist <= 0.05 ||
    corridor_width < params.min_corridor_width ||
    corridor_width > params.max_corridor_width)
  {
    return est;
  }

  // Layer 1 anti-false-positive invariants: verify EACH side independently in the refined axis frame
  // so an L-shaped room corner (one long wall + 3 tilted perpendicular wall fragments) can never pass.
  struct SideStats
  {
    double min_u = 0.0;
    double max_u = 0.0;
    double span_u = 0.0;
    double rms_w = 0.0;
    double angle_diff_deg = 90.0;
    bool ok = false;
  };
  auto analyzeSide = [&](const Point2D * side_pts, size_t n_pts) -> SideStats {
    SideStats s;
    if (n_pts < 2) {
      return s;
    }
    s.min_u = std::numeric_limits<double>::infinity();
    s.max_u = -std::numeric_limits<double>::infinity();
    double sum_u = 0.0;
    double sum_w = 0.0;
    for (size_t i = 0; i < n_pts; ++i) {
      const double u = side_pts[i].x * cd + side_pts[i].y * sd;
      const double w = -side_pts[i].x * sd + side_pts[i].y * cd;
      if (u < s.min_u) {
        s.min_u = u;
      }
      if (u > s.max_u) {
        s.max_u = u;
      }
      sum_u += u;
      sum_w += w;
    }
    const double inv_n = 1.0 / static_cast<double>(n_pts);
    const double mu = sum_u * inv_n;
    const double mw = sum_w * inv_n;
    double suu = 0.0;
    double suw = 0.0;
    double sww = 0.0;
    for (size_t i = 0; i < n_pts; ++i) {
      const double du = (side_pts[i].x * cd + side_pts[i].y * sd) - mu;
      const double dw = (-side_pts[i].x * sd + side_pts[i].y * cd) - mw;
      suu += du * du;
      suw += du * dw;
      sww += dw * dw;
    }
    s.span_u = s.max_u - s.min_u;
    s.rms_w = std::sqrt(sww * inv_n);
    if (suu < 1e-4) {
      return s;
    }
    // 0.5 * atan2(2*suw, suu - sww) lies in (-90 deg, +90 deg]; perpendicular walls yield ±90 deg!
    s.angle_diff_deg = std::abs(0.5 * std::atan2(2.0 * suw, suu - sww)) * 180.0 / kPi;
    s.ok = true;
    return s;
  };

  const SideStats left_stats = analyzeSide(left_inliers, nil);
  const SideStats right_stats = analyzeSide(right_inliers, nir);
  const double req_wall_len =
    require_forward_walls ? params.min_wall_length : std::min(params.min_wall_length, 0.30);
  const double req_overlap =
    require_forward_walls ? params.min_bilateral_overlap : std::min(params.min_bilateral_overlap, 0.25);
  const double overlap_min_u = std::max(left_stats.min_u, right_stats.min_u);
  const double overlap_max_u = std::min(left_stats.max_u, right_stats.max_u);
  const double overlap_u = overlap_max_u - overlap_min_u;

  if (
    !left_stats.ok || !right_stats.ok ||
    left_stats.span_u < req_wall_len || right_stats.span_u < req_wall_len ||
    overlap_u < req_overlap ||
    left_stats.rms_w > params.max_side_rms || right_stats.rms_w > params.max_side_rms ||
    left_stats.angle_diff_deg > params.max_side_angle_diff_deg ||
    right_stats.angle_diff_deg > params.max_side_angle_diff_deg)
  {
    return est;
  }

  const double refined_heading = normalizeAngleRad(seed_heading_rad + delta_rad);

  // During corridor discovery, verify the overlapping corridor interior is passable:
  //  1) Not capped by a solid perpendicular room wall across >=45% of the corridor width;
  //  2) Not split down the middle by a longitudinal dividing curb/wall (e.g. a lane curb between
  //     an inner wall and a farther arena perimeter wall).
  if (require_forward_walls && params.max_interior_block_points > 0) {
    const double cr = std::cos(refined_heading);
    const double sr = std::sin(refined_heading);
    const double w_lo = -right_dist + params.interior_margin_m;
    const double w_hi = left_dist - params.interior_margin_m;
    const double mid_margin = std::max(params.interior_margin_m, 0.18);
    const double mid_lo = -right_dist + mid_margin;
    const double mid_hi = left_dist - mid_margin;
    if (w_hi > w_lo) {
      int interior_hits = 0;
      double min_int_w = std::numeric_limits<double>::infinity();
      double max_int_w = -std::numeric_limits<double>::infinity();
      int divider_hits = 0;
      double min_div_u = std::numeric_limits<double>::infinity();
      double max_div_u = -std::numeric_limits<double>::infinity();
      for (const auto & d : rel_pts) {
        const double u = d.x * cr + d.y * sr;
        const double w = -d.x * sr + d.y * cr;
        if (u >= overlap_min_u && u <= overlap_max_u && w >= w_lo && w <= w_hi) {
          interior_hits++;
          if (w < min_int_w) {
            min_int_w = w;
          }
          if (w > max_int_w) {
            max_int_w = w;
          }
          if (mid_hi > mid_lo && w >= mid_lo && w <= mid_hi) {
            divider_hits++;
            if (u < min_div_u) {
              min_div_u = u;
            }
            if (u > max_div_u) {
              max_div_u = u;
            }
          }
        }
      }
      if (
        interior_hits >= params.max_interior_block_points &&
        (max_int_w - min_int_w) >= 0.45 * corridor_width)
      {
        return est;
      }
      const int min_div_pts = std::max(6, params.max_interior_block_points);
      const double min_div_span = std::min(0.45, 0.55 * overlap_u);
      if (divider_hits >= min_div_pts && (max_div_u - min_div_u) >= min_div_span) {
        return est;
      }
    }
  }

  est.valid = true;
  est.axis_heading_rad = refined_heading;
  est.left_wall_dist_m = left_dist;
  est.right_wall_dist_m = right_dist;
  est.corridor_width_m = corridor_width;
  est.bilateral_overlap_m = overlap_u;
  est.lateral_offset_m = 0.5 * (right_dist - left_dist);
  est.left_inliers = static_cast<int>(nil);
  est.right_inliers = static_cast<int>(nir);

  // Quality favors strong bilateral overlap, forward coverage, and tight linear fit.
  const double n_fwd = static_cast<double>(fwd_left + fwd_right);
  const double n_total = static_cast<double>(est.left_inliers + est.right_inliers);
  const double rms_perp = std::sqrt(lambda_min / std::max(n_total, 1.0));
  const double balance = static_cast<double>(std::min(fwd_left, fwd_right));
  out_quality = (n_fwd + 0.35 * n_total + 0.5 * balance + 4.0 * overlap_u) / (rms_perp + 0.03);
  return est;
}

double computeEstimatorMaxRadiusSq(const TunnelEstimatorParams & params)
{
  const double roi_x = std::max(std::abs(params.roi_min_x), std::abs(params.roi_max_x));
  const double rx_max = std::max({
    roi_x,
    std::abs(params.front_obstacle_min_x),
    std::abs(params.front_obstacle_check_dist),
    std::abs(params.spin_clear_half_length)});
  const double ry_max = std::max({
    std::abs(params.max_half_width),
    std::abs(params.front_obstacle_half_width),
    std::abs(params.spin_clear_half_width)});
  // Conservative bound covering interior check after up to +/-20 deg refinement rotation
  const double max_u = roi_x * 0.94 + std::abs(params.max_half_width) * 0.35;
  const double r2_box = rx_max * rx_max + ry_max * ry_max;
  const double r2_int = max_u * max_u + params.max_half_width * params.max_half_width;
  return std::max(r2_box, r2_int) + 1e-3;
}

void filterRelativePoints(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor, double max_r2,
  std::vector<Point2D> & out_rel)
{
  out_rel.clear();
  for (const auto & p : obstacle_pts) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    const double dx = p.x - anchor.x;
    const double dy = p.y - anchor.y;
    if (dx * dx + dy * dy <= max_r2) {
      out_rel.push_back({dx, dy});
    }
  }
}

TunnelEstimate estimateTunnelFromWallsWithScratch(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor, double path_heading_rad,
  const TunnelEstimatorParams & params, bool full_angle_search,
  std::vector<Point2D> & rel_pts, HeadingEvalScratch & scratch)
{
  const double max_r2 = computeEstimatorMaxRadiusSq(params);
  filterRelativePoints(obstacle_pts, anchor, max_r2, rel_pts);

  TunnelEstimate best;
  best.axis_heading_rad = normalizeAngleRad(path_heading_rad);
  if (rel_pts.empty()) {
    best.front_blocked = (0 >= params.front_obstacle_min_points);
    best.spin_zone_points = 0;
    best.spin_zone_blocked = (0 >= params.spin_clear_min_points);
    return best;
  }

  // Coarse-to-fine search handles oblique approaches and full 360-deg tunnel discovery
  // (e.g. tunnel located directly behind a world-stabilized gimbal at 180 deg).
  const double search_half_deg =
    full_angle_search ? 180.0 : std::max(10.0, params.max_heading_correction_deg);
  const double step_deg = 10.0;

  double best_quality = -1.0;

  auto tryAcceptCandidate = [&](const TunnelEstimate & cand) {
    if (!cand.valid) {
      return;
    }
    // Always re-verify strictly at the refined heading BEFORE accepting into best!
    // Prevents a tilted coarse seed (e.g. 70 deg) from passing an L-corner that collapses at 90 deg.
    double q_ref = -1.0;
    const TunnelEstimate refined =
      evaluateSingleHeadingRel(rel_pts, cand.axis_heading_rad, params, q_ref, true, scratch);
    if (!refined.valid) {
      return;
    }
    if (!full_angle_search) {
      const double corr_deg =
        std::abs(normalizeAngleRad(refined.axis_heading_rad - path_heading_rad)) * 180.0 / kPi;
      if (corr_deg > params.max_heading_correction_deg) {
        return;
      }
    }
    const double ang_diff = std::abs(normalizeAngleRad(refined.axis_heading_rad - path_heading_rad));
    const double adj_q = q_ref * (1.0 - 0.05 * (ang_diff / kPi));
    if (adj_q > best_quality) {
      best_quality = adj_q;
      best = refined;
    }
  };

  // Check front safety along path_heading_rad as fallback
  double q0 = -1.0;
  const TunnelEstimate direct =
    evaluateSingleHeadingRel(rel_pts, path_heading_rad, params, q0, true, scratch);
  best.front_blocked = direct.front_blocked;
  best.spin_zone_blocked = direct.spin_zone_blocked;
  best.spin_zone_points = direct.spin_zone_points;

  if (static_cast<int>(rel_pts.size()) < 2 * params.min_slices_per_side) {
    return best;
  }
  tryAcceptCandidate(direct);

  const int n_steps = static_cast<int>(std::ceil(search_half_deg / step_deg));
  for (int k = -n_steps; k <= n_steps; ++k) {
    if (k == 0) {
      continue;
    }
    const double offset_deg = static_cast<double>(k) * step_deg;
    if (std::abs(offset_deg) > search_half_deg + 1e-3) {
      continue;
    }
    const double cand_rad = normalizeAngleRad(path_heading_rad + offset_deg * kPi / 180.0);
    double q = -1.0;
    const TunnelEstimate cand =
      evaluateSingleHeadingRel(rel_pts, cand_rad, params, q, true, scratch);
    tryAcceptCandidate(cand);
  }

  return best;
}

}  // namespace

TunnelEstimate estimateTunnelFromWalls(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor, double path_heading_rad,
  const TunnelEstimatorParams & params, bool full_angle_search)
{
  std::vector<Point2D> rel_pts;
  rel_pts.reserve(std::min<size_t>(obstacle_pts.size(), 256));
  HeadingEvalScratch scratch;
  return estimateTunnelFromWallsWithScratch(
    obstacle_pts, anchor, path_heading_rad, params, full_angle_search, rel_pts, scratch);
}

TunnelEstimate evaluateTunnelAtLockedHeading(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor, double locked_heading_rad,
  const TunnelEstimatorParams & params)
{
  std::vector<Point2D> rel_pts;
  rel_pts.reserve(std::min<size_t>(obstacle_pts.size(), 256));
  filterRelativePoints(obstacle_pts, anchor, computeEstimatorMaxRadiusSq(params), rel_pts);
  HeadingEvalScratch scratch;
  double q = -1.0;
  // During locked-heading TRAVERSE, keep bilateral wall tracking alive using side/rear tunnel walls
  // (require_forward_walls = false) so Point-LIO's forward blind sphere never triggers premature exit.
  return evaluateSingleHeadingRel(rel_pts, locked_heading_rad, params, q, false, scratch);
}

bool isFrontPathBlocked(
  const std::vector<Point2D> & live_pts, const Point2D & anchor, double heading_rad,
  const TunnelEstimatorParams & params)
{
  const double ch = std::cos(heading_rad);
  const double sh = std::sin(heading_rad);
  int hits = 0;
  for (const auto & p : live_pts) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    const double dx = p.x - anchor.x;
    const double dy = p.y - anchor.y;
    const double lx = dx * ch + dy * sh;
    const double ly = -dx * sh + dy * ch;
    if (
      lx >= params.front_obstacle_min_x && lx <= params.front_obstacle_check_dist &&
      std::abs(ly) <= params.front_obstacle_half_width)
    {
      hits++;
      if (hits >= params.front_obstacle_min_points) {
        return true;
      }
    }
  }
  return false;
}

DoorwayEstimate detectDoorwayOpening(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor,
  const TunnelEstimatorParams & params)
{
  DoorwayEstimate best;
  double best_score = -1.0;

  if (obstacle_pts.size() < 12) {
    return best;
  }

  const double u_min = std::max(0.15, params.doorway_min_wall_dist);
  const double u_max = std::max(u_min + 0.5, params.doorway_max_wall_dist);
  const double hist_res = 0.08;
  const double inv_hist_res = 1.0 / hist_res;
  const int n_bins = static_cast<int>(std::ceil((u_max - u_min) / hist_res)) + 1;
  const double max_v_extent = u_max + 0.5;
  const double max_u_wall = u_max + params.doorway_wall_band_m;
  const double wall_r2 = max_u_wall * max_u_wall + max_v_extent * max_v_extent + 1e-3;
  const double max_u_depth = u_max + std::max(0.16, params.doorway_depth_max_behind);
  const double max_v_depth = max_v_extent + 0.5 * params.max_corridor_width + 0.25;
  const double depth_r2 = std::max(wall_r2, max_u_depth * max_u_depth + max_v_depth * max_v_depth + 1e-3);

  std::vector<Point2D> rel_wall;
  std::vector<Point2D> rel_depth;
  rel_wall.reserve(obstacle_pts.size());
  rel_depth.reserve(obstacle_pts.size());
  for (const auto & p : obstacle_pts) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      continue;
    }
    const double dx = p.x - anchor.x;
    const double dy = p.y - anchor.y;
    const double r2 = dx * dx + dy * dy;
    if (r2 <= depth_r2) {
      rel_depth.push_back({dx, dy});
      if (r2 <= wall_r2) {
        rel_wall.push_back({dx, dy});
      }
    }
  }
  if (rel_wall.size() < 12) {
    return best;
  }

  static const auto kAngleTable = []() {
    std::array<std::array<double, 3>, 72> tbl{};
    for (int i = 0; i < 72; ++i) {
      const double th = static_cast<double>(-180 + i * 5) * kPi / 180.0;
      tbl[static_cast<size_t>(i)] = {th, std::cos(th), std::sin(th)};
    }
    return tbl;
  }();

  std::vector<Point2D> proj;
  proj.reserve(rel_wall.size());
  std::vector<int> hist(static_cast<size_t>(n_bins), 0);
  std::vector<std::pair<int, int>> peaks;
  peaks.reserve(static_cast<size_t>(n_bins));
  std::vector<int> chosen_bins;
  chosen_bins.reserve(3);
  std::vector<double> band_us;
  band_us.reserve(128);
  std::vector<Point2D> wall_band;
  wall_band.reserve(128);

  const double u_proj_lo = u_min - params.doorway_wall_band_m;
  const double u_proj_hi = u_max + params.doorway_wall_band_m;

  for (const auto & ang : kAngleTable) {
    const double theta = ang[0];
    const double ct = ang[1];
    const double st = ang[2];

    proj.clear();
    std::fill(hist.begin(), hist.end(), 0);

    for (const auto & d : rel_wall) {
      const double u = d.x * ct + d.y * st;
      if (u < u_proj_lo || u > u_proj_hi) {
        continue;
      }
      const double v = -d.x * st + d.y * ct;
      if (std::abs(v) > max_v_extent) {
        continue;
      }
      proj.push_back({u, v});
      if (u >= u_min && u <= u_max) {
        const int b = static_cast<int>(std::floor((u - u_min) * inv_hist_res));
        if (b >= 0 && b < n_bins) {
          hist[static_cast<size_t>(b)]++;
        }
      }
    }

    // Find up to 3 strongest separated wall-plane peaks along normal direction `theta`
    peaks.clear();
    for (int b = 0; b < n_bins; ++b) {
      int sum3 = hist[static_cast<size_t>(b)];
      if (b > 0) {
        sum3 += hist[static_cast<size_t>(b - 1)];
      }
      if (b + 1 < n_bins) {
        sum3 += hist[static_cast<size_t>(b + 1)];
      }
      if (sum3 >= 2 * params.doorway_min_flank_points) {
        peaks.push_back({sum3, b});
      }
    }
    if (peaks.empty()) {
      continue;
    }
    std::sort(
      peaks.begin(), peaks.end(),
      [](const auto & a, const auto & b) { return a.first > b.first; });

    chosen_bins.clear();
    for (const auto & pk : peaks) {
      bool far_enough = true;
      for (int prev : chosen_bins) {
        if (std::abs(pk.second - prev) < 3) {
          far_enough = false;
          break;
        }
      }
      if (far_enough) {
        chosen_bins.push_back(pk.second);
        if (chosen_bins.size() >= 3) {
          break;
        }
      }
    }

    for (int bin : chosen_bins) {
      const double u_peak = u_min + (static_cast<double>(bin) + 0.5) * hist_res;
      band_us.clear();
      wall_band.clear();
      for (const auto & uv : proj) {
        if (std::abs(uv.x - u_peak) <= params.doorway_wall_band_m) {
          band_us.push_back(uv.x);
          wall_band.push_back(uv);
        }
      }
      if (static_cast<int>(wall_band.size()) < 2 * params.doorway_min_flank_points) {
        continue;
      }

      const double u_wall = computeMedianInPlace(band_us);
      wall_band.erase(
        std::remove_if(
          wall_band.begin(), wall_band.end(),
          [&](const Point2D & uv) { return std::abs(uv.x - u_wall) > params.doorway_wall_band_m; }),
        wall_band.end());
      if (static_cast<int>(wall_band.size()) < 2 * params.doorway_min_flank_points) {
        continue;
      }

      std::sort(
        wall_band.begin(), wall_band.end(),
        [](const Point2D & a, const Point2D & b) { return a.y < b.y; });

      // Scan gaps between consecutive wall-band points sorted by tangential coordinate `v`
      for (size_t i = 0; i + 1 < wall_band.size(); ++i) {
        const double v_lo = wall_band[i].y;
        const double v_hi = wall_band[i + 1].y;
        const double gap = v_hi - v_lo;
        if (gap < params.min_corridor_width || gap > params.max_corridor_width) {
          continue;
        }

        // Verify contiguous flanking wall segment on the -v side
        size_t neg_start = i;
        while (neg_start > 0 && (wall_band[neg_start].y - wall_band[neg_start - 1].y) <= 0.28) {
          --neg_start;
        }
        const int neg_cnt = static_cast<int>(i - neg_start + 1);
        const double neg_span = wall_band[i].y - wall_band[neg_start].y;

        // Verify contiguous flanking wall segment on the +v side
        size_t pos_end = i + 1;
        while (pos_end + 1 < wall_band.size() &&
               (wall_band[pos_end + 1].y - wall_band[pos_end].y) <= 0.28)
        {
          ++pos_end;
        }
        const int pos_cnt = static_cast<int>(pos_end - (i + 1) + 1);
        const double pos_span = wall_band[pos_end].y - wall_band[i + 1].y;

        if (
          neg_cnt < params.doorway_min_flank_points || pos_cnt < params.doorway_min_flank_points ||
          neg_span < params.doorway_min_flank_length || pos_span < params.doorway_min_flank_length)
        {
          continue;
        }

        // Linear fit u = a + b*v on the flanking segments to verify straightness and refine wall normal
        double mean_u = 0.0;
        double mean_v = 0.0;
        const int flank_n = neg_cnt + pos_cnt;
        for (size_t k = neg_start; k <= i; ++k) {
          mean_u += wall_band[k].x;
          mean_v += wall_band[k].y;
        }
        for (size_t k = i + 1; k <= pos_end; ++k) {
          mean_u += wall_band[k].x;
          mean_v += wall_band[k].y;
        }
        mean_u /= static_cast<double>(flank_n);
        mean_v /= static_cast<double>(flank_n);

        double svv = 0.0;
        double suv = 0.0;
        for (size_t k = neg_start; k <= i; ++k) {
          const double dv = wall_band[k].y - mean_v;
          const double du = wall_band[k].x - mean_u;
          svv += dv * dv;
          suv += du * dv;
        }
        for (size_t k = i + 1; k <= pos_end; ++k) {
          const double dv = wall_band[k].y - mean_v;
          const double du = wall_band[k].x - mean_u;
          svv += dv * dv;
          suv += du * dv;
        }
        if (svv < 1e-4) {
          continue;
        }
        const double slope_b = suv / svv;
        const double delta_theta = -std::atan(slope_b);
        if (std::abs(delta_theta) > 12.0 * kPi / 180.0) {
          continue;
        }

        double sse = 0.0;
        for (size_t k = neg_start; k <= i; ++k) {
          const double err = (wall_band[k].x - mean_u) - slope_b * (wall_band[k].y - mean_v);
          sse += err * err;
        }
        for (size_t k = i + 1; k <= pos_end; ++k) {
          const double err = (wall_band[k].x - mean_u) - slope_b * (wall_band[k].y - mean_v);
          sse += err * err;
        }
        const double cos_delta = std::cos(delta_theta);
        const double wall_rms = std::sqrt(sse / static_cast<double>(flank_n)) * cos_delta;
        if (wall_rms > 0.06) {
          continue;
        }

        // Refined wall normal pointing INTO the doorway
        const double theta_ref = normalizeAngleRad(theta + delta_theta);
        const double cr = std::cos(theta_ref);
        const double sr = std::sin(theta_ref);

        // Compute refined gap endpoints in the refined frame
        const double v_mid_rough = 0.5 * (v_lo + v_hi);
        const double u_mid_rough = mean_u + slope_b * (v_mid_rough - mean_v);
        const Point2D center_odom{
          anchor.x + u_mid_rough * ct - v_mid_rough * st,
          anchor.y + u_mid_rough * st + v_mid_rough * ct};
        const double u_ref = (center_odom.x - anchor.x) * cr + (center_odom.y - anchor.y) * sr;
        const double v_ref = -(center_odom.x - anchor.x) * sr + (center_odom.y - anchor.y) * cr;
        if (u_ref < u_min || u_ref > u_max) {
          continue;
        }
        // gap = delta_v = W * cos(delta_theta), so true Euclidean opening width is gap / cos(delta_theta).
        const double opening_w = (cos_delta > 1e-6) ? (gap / cos_delta) : gap;
        if (opening_w < params.min_corridor_width || opening_w > params.max_corridor_width) {
          continue;
        }

        // Verify: (a) opening plane itself is unblocked; (b) real tunnel depth exists behind the gap!
        int opening_block_hits = 0;
        int depth_pts = 0;
        double min_depth_u = std::numeric_limits<double>::infinity();
        double max_depth_u = -std::numeric_limits<double>::infinity();
        const double half_open = 0.5 * opening_w;
        const double clear_half = std::max(0.05, half_open - 0.08);
        const double depth_v_band = half_open + 0.16;

        for (const auto & d : rel_depth) {
          const double u = d.x * cr + d.y * sr;
          const double v = -d.x * sr + d.y * cr;
          const double dv = std::abs(v - v_ref);

          if (std::abs(u - u_ref) <= 0.16 && dv <= clear_half) {
            opening_block_hits++;
          }
          if (
            u >= u_ref + params.doorway_depth_min_behind &&
            u <= u_ref + params.doorway_depth_max_behind &&
            dv <= depth_v_band)
          {
            depth_pts++;
            if (u < min_depth_u) {
              min_depth_u = u;
            }
            if (u > max_depth_u) {
              max_depth_u = u;
            }
          }
        }

        if (opening_block_hits > 1 || depth_pts < params.doorway_min_depth_points) {
          continue;
        }
        const double depth_span = max_depth_u - min_depth_u;
        if (depth_span < params.doorway_min_depth_span) {
          continue;
        }

        const double dist_to_center = std::hypot(center_odom.x - anchor.x, center_odom.y - anchor.y);
        const double flank_bonus = std::min(neg_span, 1.5) + std::min(pos_span, 1.5);
        const double score =
          (10.0 * depth_span + 0.4 * static_cast<double>(std::min(depth_pts, 40)) + flank_bonus) /
          ((dist_to_center + 0.5) * (wall_rms + 0.03));

        if (score > best_score) {
          best_score = score;
          best.valid = true;
          best.center_odom = center_odom;
          best.axis_heading_rad = theta_ref;
          best.opening_width_m = opening_w;
          best.wall_dist_m = u_ref;
          best.depth_span_m = depth_span;
          best.depth_support_points = depth_pts;
        }
      }
    }
  }

  return best;
}

PathTunnelTrigger detectTunnelAlongPath(
  const std::vector<Point2D> & path_odom, const Point2D & robot_odom,
  const std::vector<Point2D> & obstacle_pts, const TunnelEstimatorParams & est_params,
  const PathTriggerParams & trig_params,
  const std::function<bool(const Point2D &)> & is_low_clearance)
{
  PathTunnelTrigger out;
  if (path_odom.size() < 2) {
    return out;
  }

  // Find closest vertex on path to robot
  size_t idx0 = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < path_odom.size(); ++i) {
    const double dx = path_odom[i].x - robot_odom.x;
    const double dy = path_odom[i].y - robot_odom.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      idx0 = i;
    }
  }
  if (std::sqrt(best_d2) > trig_params.max_robot_to_path_dist_m) {
    return out;
  }

  // Cumulative arc length forward from idx0
  std::vector<double> cum_s(path_odom.size(), 0.0);
  for (size_t i = idx0 + 1; i < path_odom.size(); ++i) {
    cum_s[i] = cum_s[i - 1] + std::hypot(
      path_odom[i].x - path_odom[i - 1].x, path_odom[i].y - path_odom[i - 1].y);
  }
  const double total_rem = cum_s.back();
  const double max_s = std::min(
    trig_params.max_lookahead_m, total_rem - trig_params.min_remaining_after_trigger_m);
  if (max_s < trig_params.min_lookahead_m) {
    return out;
  }

  auto samplePosAt = [&](double target_s) -> Point2D {
    size_t i = idx0;
    while (i + 1 < path_odom.size() && cum_s[i + 1] < target_s) {
      ++i;
    }
    if (i + 1 >= path_odom.size()) {
      return path_odom.back();
    }
    const double seg = cum_s[i + 1] - cum_s[i];
    const double t = (seg > 1e-6) ? std::clamp((target_s - cum_s[i]) / seg, 0.0, 1.0) : 0.0;
    return {
      path_odom[i].x + t * (path_odom[i + 1].x - path_odom[i].x),
      path_odom[i].y + t * (path_odom[i + 1].y - path_odom[i].y)};
  };

  auto sampleAt = [&](double target_s, Point2D & pos, double & heading) -> bool {
    pos = samplePosAt(target_s);
    // Tangent from chord ~0.40 m ahead along path
    const double ahead_s = std::min(total_rem, target_s + 0.40);
    const Point2D pos_ahead = samplePosAt(ahead_s);
    const double dx = pos_ahead.x - pos.x;
    const double dy = pos_ahead.y - pos.y;
    if (std::hypot(dx, dy) < 0.08) {
      return false;
    }
    heading = std::atan2(dy, dx);
    return true;
  };

  // Use a local compact ROI around each path sample so the robot approaches within ~1.25 m
  // of the doorway at full spinning Nav2 speed before handing off to CrossTunnel.
  TunnelEstimatorParams p_local = est_params;
  p_local.roi_min_x = -0.35;
  p_local.roi_max_x = 0.85;
  p_local.max_heading_correction_deg = 25.0;
  p_local.max_corridor_width =
    std::min(est_params.max_corridor_width, trig_params.max_narrow_corridor_width_m);

  int lc_hits = 0;
  double first_lc_s = 0.0;
  double first_lc_heading = 0.0;
  Point2D first_lc_pt{0.0, 0.0};
  const double step = std::max(0.08, trig_params.sample_step_m);

  // Pre-filter obstacle_pts once against the padded AABB of the lookahead path segment
  std::vector<Point2D> corridor_obs;
  std::vector<Point2D> rel_scratch;
  HeadingEvalScratch eval_scratch;
  if (trig_params.trigger_by_narrow_walls && !obstacle_pts.empty()) {
    double min_px = std::numeric_limits<double>::infinity();
    double max_px = -std::numeric_limits<double>::infinity();
    double min_py = std::numeric_limits<double>::infinity();
    double max_py = -std::numeric_limits<double>::infinity();
    for (size_t i = idx0; i < path_odom.size(); ++i) {
      const auto & v = path_odom[i];
      if (v.x < min_px) min_px = v.x;
      if (v.x > max_px) max_px = v.x;
      if (v.y < min_py) min_py = v.y;
      if (v.y > max_py) max_py = v.y;
      if (cum_s[i] >= max_s) {
        break;
      }
    }
    const double pad = std::sqrt(computeEstimatorMaxRadiusSq(p_local)) + 0.05;
    min_px -= pad; max_px += pad;
    min_py -= pad; max_py += pad;
    corridor_obs.reserve(std::min<size_t>(obstacle_pts.size(), 256));
    for (const auto & p : obstacle_pts) {
      if (std::isfinite(p.x) && std::isfinite(p.y) &&
          p.x >= min_px && p.x <= max_px && p.y >= min_py && p.y <= max_py)
      {
        corridor_obs.push_back(p);
      }
    }
    rel_scratch.reserve(corridor_obs.size());
  }

  for (double s = trig_params.min_lookahead_m; s <= max_s + 1e-6; s += step) {
    Point2D pt;
    double th = 0.0;
    if (!sampleAt(s, pt, th)) {
      continue;
    }

    if (is_low_clearance && is_low_clearance(pt)) {
      if (lc_hits == 0) {
        first_lc_s = s;
        first_lc_heading = th;
        first_lc_pt = pt;
      }
      lc_hits++;
    }

    if (trig_params.trigger_by_narrow_walls &&
        static_cast<int>(corridor_obs.size()) >= 2 * p_local.min_slices_per_side)
    {
      const TunnelEstimate est = estimateTunnelFromWallsWithScratch(
        corridor_obs, pt, th, p_local, false, rel_scratch, eval_scratch);
      if (est.valid && est.corridor_width_m <= trig_params.max_narrow_corridor_width_m) {
        // Snap trigger_point_odom perpendicularly onto the exact fitted corridor centerline so
        // open-entry competition tunnels (no orthogonal front wall) stage dead-center!
        const double nx = -std::sin(est.axis_heading_rad);
        const double ny = std::cos(est.axis_heading_rad);
        out.triggered = true;
        out.by_narrow_walls = true;
        out.tunnel_heading_rad = est.axis_heading_rad;
        out.dist_along_path_m = s;
        out.corridor_width_m = est.corridor_width_m;
        out.trigger_point_odom = {
          pt.x - est.lateral_offset_m * nx,
          pt.y - est.lateral_offset_m * ny};
        return out;
      }
    }
  }

  if (lc_hits >= trig_params.min_low_clearance_hits) {
    // Trace the full first contiguous low-clearance run starting at first_lc_s (even slightly
    // beyond max_s) so 90-deg L-turn approaches compute the tunnel axis from the straight
    // tunnel interior chord instead of the curved corner fillet at the doorway mouth!
    double run_end_s = first_lc_s;
    const double scan_limit_s = std::min(total_rem, first_lc_s + 2.20);
    int miss_streak = 0;
    for (double sr = first_lc_s + step; sr <= scan_limit_s + 1e-6; sr += step) {
      const Point2D rpt = samplePosAt(sr);
      if (is_low_clearance && is_low_clearance(rpt)) {
        run_end_s = sr;
        miss_streak = 0;
      } else {
        if (++miss_streak >= 2) {
          break;
        }
      }
    }

    double best_lc_heading = first_lc_heading;
    const double run_len = run_end_s - first_lc_s;
    if (run_len >= 0.45) {
      // Trim 20% at entry and 15% at exit to avoid curved corner fillets right outside either mouth.
      double s_a = first_lc_s + 0.20 * run_len;
      double s_b = run_end_s - 0.15 * run_len;
      if ((s_b - s_a) < 0.30) {
        s_a = first_lc_s;
        s_b = run_end_s;
      }
      const Point2D pa = samplePosAt(s_a);
      const Point2D pb = samplePosAt(s_b);
      const double dx = pb.x - pa.x;
      const double dy = pb.y - pa.y;
      if (std::hypot(dx, dy) >= 0.25) {
        best_lc_heading = std::atan2(dy, dx);
      }
    }

    out.triggered = true;
    out.by_low_clearance = true;
    out.tunnel_heading_rad = best_lc_heading;
    out.dist_along_path_m = first_lc_s;
    out.trigger_point_odom = first_lc_pt;
    // If bilateral flanking curbs/walls exist around the low-clearance gantry beam, refine
    // heading & snap trigger_point_odom onto the exact corridor centerline.
    if (!obstacle_pts.empty()) {
      TunnelEstimatorParams p_lc = est_params;
      p_lc.roi_min_x = -0.80;
      p_lc.roi_max_x = 1.20;
      p_lc.max_heading_correction_deg = 25.0;
      const TunnelEstimate lc_est =
        estimateTunnelFromWalls(obstacle_pts, first_lc_pt, best_lc_heading, p_lc, false);
      if (lc_est.valid && lc_est.corridor_width_m <= trig_params.max_narrow_corridor_width_m) {
        const double nx = -std::sin(lc_est.axis_heading_rad);
        const double ny = std::cos(lc_est.axis_heading_rad);
        out.tunnel_heading_rad = lc_est.axis_heading_rad;
        out.corridor_width_m = lc_est.corridor_width_m;
        out.trigger_point_odom = {
          first_lc_pt.x - lc_est.lateral_offset_m * nx,
          first_lc_pt.y - lc_est.lateral_offset_m * ny};
      }
    }
    return out;
  }

  return out;
}

double computeSqrtDampedVelocity1D(
  double err_m, double meas_vel_m_s, double kp, double kd,
  double max_decel_m_s2, double max_speed_m_s)
{
  const double v_max = std::abs(max_speed_m_s);
  if (v_max <= 0.0) {
    return 0.0;
  }
  const double eff_kp = std::max(kp, 0.0);
  const double eff_kd = std::max(kd, 0.0);
  const double abs_err = std::abs(err_m);
  double v_ref = 0.0;
  if (max_decel_m_s2 > 1e-6 && eff_kp > 1e-6) {
    const double linear_dist = max_decel_m_s2 / (eff_kp * eff_kp);
    if (abs_err > linear_dist) {
      const double mag = std::sqrt(2.0 * max_decel_m_s2 * (abs_err - 0.5 * linear_dist));
      v_ref = (err_m >= 0.0) ? mag : -mag;
    } else {
      v_ref = eff_kp * err_m;
    }
  } else {
    v_ref = eff_kp * err_m;
  }
  const double v_cmd = v_ref - eff_kd * meas_vel_m_s;
  return std::clamp(v_cmd, -v_max, v_max);
}

double applyBreakawayFloor1D(
  double err, double v_cmd, double meas_vel, double floor_speed,
  double min_err, double max_creep_speed)
{
  if (floor_speed <= 0.0 || std::abs(err) <= min_err) {
    return v_cmd;
  }
  const double dir = (err >= 0.0) ? 1.0 : -1.0;
  // Never overwrite or sign-flip active velocity-damped counter-braking!
  if (v_cmd * dir < 0.0) {
    return v_cmd;
  }
  // Only boost when the chassis is genuinely stuck/creeping along the target direction.
  if (meas_vel * dir >= std::max(0.0, max_creep_speed)) {
    return v_cmd;
  }
  if (std::abs(v_cmd) < floor_speed) {
    return dir * floor_speed;
  }
  return v_cmd;
}

Vec2D computeCenteredTraverseVelocity(
  double axis_heading_rad, double lateral_offset_m, double forward_speed, double lateral_kp,
  double max_lateral_speed, double lateral_kd, double lateral_vel_m_s, double lateral_max_decel)
{
  const double v_lat = computeSqrtDampedVelocity1D(
    -lateral_offset_m, lateral_vel_m_s, lateral_kp, lateral_kd,
    lateral_max_decel, max_lateral_speed);
  const double c = std::cos(axis_heading_rad);
  const double s = std::sin(axis_heading_rad);
  return {forward_speed * c - v_lat * s, forward_speed * s + v_lat * c};
}

GoalTrimResult trimUnsafeGoalTail(
  const std::vector<Point2D> & path_costmap,
  const std::function<std::optional<uint8_t>(const Point2D &)> & cost_query,
  const GoalTrimParams & params)
{
  GoalTrimResult res;
  res.new_size = path_costmap.size();
  if (path_costmap.size() < 2 || !cost_query) {
    return res;
  }

  auto isUnsafe = [&](const Point2D & p) -> bool {
    const auto c = cost_query(p);
    return c.has_value() && *c != 255 && *c >= params.unsafe_cost_threshold;
  };

  // Precompute cumulative arc length from the start of the path.
  const size_t n = path_costmap.size();
  std::vector<double> arc(n, 0.0);
  for (size_t i = 1; i < n; ++i) {
    arc[i] = arc[i - 1] + std::hypot(
      path_costmap[i].x - path_costmap[i - 1].x, path_costmap[i].y - path_costmap[i - 1].y);
  }
  const double total_len = arc.back();

  // Only trigger if the goal itself (or a pose within end_check_window_m of the goal) is unsafe.
  size_t earliest_tip_unsafe = n;
  for (size_t i = n; i-- > 0;) {
    if ((total_len - arc[i]) > params.end_check_window_m) {
      break;
    }
    if (isUnsafe(path_costmap[i])) {
      earliest_tip_unsafe = i;
    }
  }
  if (earliest_tip_unsafe == n) {
    return res;
  }

  // Walk backward from earliest_tip_unsafe until we exit the unsafe region.
  bool found_safe = false;
  size_t safe_idx = 0;
  for (size_t i = earliest_tip_unsafe; i-- > 0;) {
    const double trimmed = total_len - arc[i];
    if (trimmed > params.max_trim_distance_m) {
      return res;  // Deep corridor goal (> max_trim_distance_m) -> do not trim.
    }
    if (!isUnsafe(path_costmap[i])) {
      found_safe = true;
      safe_idx = i;
      break;
    }
  }
  if (!found_safe) {
    return res;  // Entire path prefix up to robot is unsafe -> do not falsely report reached.
  }

  // Apply extra safety_margin_m backoff outside the inscribed edge so FollowPath & local_costmap
  // discretization jitter never re-trigger collision detection.
  size_t final_idx = safe_idx;
  const double target_arc = std::max(0.0, arc[safe_idx] - std::max(0.0, params.safety_margin_m));
  while (final_idx > 0 && arc[final_idx] > target_arc) {
    --final_idx;
  }
  // If backing off landed on another unsafe pose, keep walking back within budget.
  const double max_total_trim = params.max_trim_distance_m + std::max(0.0, params.safety_margin_m);
  while (final_idx > 0 && isUnsafe(path_costmap[final_idx])) {
    if ((total_len - arc[final_idx]) > max_total_trim) {
      return res;
    }
    --final_idx;
  }
  if (isUnsafe(path_costmap[final_idx])) {
    return res;
  }

  res.trimmed = true;
  res.new_size = final_idx + 1;
  res.trimmed_dist_m = total_len - arc[final_idx];
  return res;
}

GoalClampResult clampGoalToBounds(
  const Point2D & start, const Point2D & goal,
  double min_x, double min_y, double max_x, double max_y, double inset_m)
{
  GoalClampResult res;
  res.goal = goal;
  if (max_x <= min_x || max_y <= min_y) {
    return res;
  }
  // Leave any in-bounds goal completely untouched.
  if (goal.x >= min_x && goal.x <= max_x && goal.y >= min_y && goal.y <= max_y) {
    return res;
  }

  const double margin = std::max(0.0, inset_m);
  const double x_lo = (max_x - min_x > 2.0 * margin) ? (min_x + margin) : 0.5 * (min_x + max_x);
  const double x_hi = (max_x - min_x > 2.0 * margin) ? (max_x - margin) : 0.5 * (min_x + max_x);
  const double y_lo = (max_y - min_y > 2.0 * margin) ? (min_y + margin) : 0.5 * (min_y + max_y);
  const double y_hi = (max_y - min_y > 2.0 * margin) ? (max_y - margin) : 0.5 * (min_y + max_y);

  const Point2D s{std::clamp(start.x, x_lo, x_hi), std::clamp(start.y, y_lo, y_hi)};
  const double dx = goal.x - s.x;
  const double dy = goal.y - s.y;

  // Ray-AABB intersection along p(t) = s + t * (goal - s), t in [0, 1]
  double t_max = 1.0;
  if (dx > 1e-9) {
    t_max = std::min(t_max, (x_hi - s.x) / dx);
  } else if (dx < -1e-9) {
    t_max = std::min(t_max, (x_lo - s.x) / dx);
  }
  if (dy > 1e-9) {
    t_max = std::min(t_max, (y_hi - s.y) / dy);
  } else if (dy < -1e-9) {
    t_max = std::min(t_max, (y_lo - s.y) / dy);
  }
  t_max = std::clamp(t_max, 0.0, 1.0);

  res.clamped = true;
  res.goal = {
    std::clamp(s.x + t_max * dx, x_lo, x_hi),
    std::clamp(s.y + t_max * dy, y_lo, y_hi)};
  return res;
}

Point2D snapFrontierGoalToTraversable(
  const Point2D & start, const Point2D & raw_goal, const Point2D & clamped_goal,
  double x_lo, double y_lo, double x_hi, double y_hi,
  const std::function<std::optional<uint8_t>(const Point2D &)> & cost_query,
  const FrontierSnapParams & params)
{
  if (!cost_query) {
    return clamped_goal;
  }
  const auto c0 = cost_query(clamped_goal);
  if (!c0.has_value() || *c0 < params.blocked_cost_threshold || *c0 == 255) {
    return clamped_goal;
  }

  const double radius = std::max(0.0, params.search_radius_m);
  const double step = std::max(0.05, params.search_step_m);
  const double radius_sq = radius * radius + 1e-9;

  bool has_best_pref = false;
  double best_pref_score = 0.0;
  Point2D best_pref = clamped_goal;

  bool has_best_any = false;
  double best_any_score = 0.0;
  Point2D best_any = clamped_goal;

  for (double dx = -radius; dx <= radius + 1e-9; dx += step) {
    for (double dy = -radius; dy <= radius + 1e-9; dy += step) {
      if (dx * dx + dy * dy > radius_sq) {
        continue;
      }
      const Point2D p{clamped_goal.x + dx, clamped_goal.y + dy};
      if (p.x < x_lo || p.x > x_hi || p.y < y_lo || p.y > y_hi) {
        continue;
      }
      if (std::hypot(p.x - start.x, p.y - start.y) <= params.min_dist_from_start_m) {
        continue;
      }
      const auto c = cost_query(p);
      if (!c.has_value() || (*c >= params.blocked_cost_threshold && *c != 255)) {
        continue;
      }

      const double cost_pen = (*c == 255) ? 0.05 : (static_cast<double>(*c) / 252.0) * 0.40;
      const double score =
        std::hypot(p.x - raw_goal.x, p.y - raw_goal.y) +
        0.20 * std::hypot(p.x - clamped_goal.x, p.y - clamped_goal.y) +
        cost_pen;

      if (!has_best_any || score < best_any_score) {
        has_best_any = true;
        best_any_score = score;
        best_any = p;
      }
      if ((*c <= params.preferred_cost_max || *c == 255) &&
          (!has_best_pref || score < best_pref_score))
      {
        has_best_pref = true;
        best_pref_score = score;
        best_pref = p;
      }
    }
  }

  if (has_best_pref) {
    return best_pref;
  }
  if (has_best_any) {
    return best_any;
  }
  return clamped_goal;
}

bool isTunnelTriggerGeometryValid(
  double dist_along_path_m, double stage_dv_m,
  double base_max_lookahead_m,
  double straight_max_lookahead_m,
  double straight_max_dv_m)
{
  if (!std::isfinite(dist_along_path_m) || !std::isfinite(stage_dv_m) || dist_along_path_m < 0.0) {
    return false;
  }
  const double abs_dv = std::abs(stage_dv_m);
  const double max_stage_dv = (dist_along_path_m > 1.35) ? 0.65 : 0.80;
  if (abs_dv > max_stage_dv) {
    return false;
  }
  if (dist_along_path_m > base_max_lookahead_m) {
    return (dist_along_path_m <= straight_max_lookahead_m) && (abs_dv <= straight_max_dv_m);
  }
  return true;
}

SingleWallExitClearance evaluateSingleWallExitClearance(
  const std::vector<Point2D> & wall_pts, const Point2D & robot, double heading_rad,
  double min_safe_clearance_m, double target_clearance_m)
{
  SingleWallExitClearance res;
  if (wall_pts.empty()) {
    return res;
  }

  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  std::vector<double> left_ys;
  std::vector<double> right_ys;
  left_ys.reserve(64);
  right_ys.reserve(64);

  for (const auto & pt : wall_pts) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
      continue;
    }
    const double dx = pt.x - robot.x;
    const double dy = pt.y - robot.y;
    const double xr = dx * c + dy * s;
    const double yr = -dx * s + dy * c;
    if (xr < -0.35 || xr > 0.65) {
      continue;
    }
    const double ayr = std::abs(yr);
    if (ayr < 0.18 || ayr > 0.65) {
      continue;
    }
    if (yr > 0.0) {
      left_ys.push_back(ayr);
    } else {
      right_ys.push_back(ayr);
    }
  }

  auto robustInner = [](std::vector<double> & v) -> double {
    std::sort(v.begin(), v.end());
    const size_t idx = std::min<size_t>(std::max<size_t>(1, v.size() / 6), v.size() - 1);
    return v[idx];
  };

  const bool has_left = left_ys.size() >= 3;
  const bool has_right = right_ys.size() >= 3;
  if (has_left == has_right) {
    return res;
  }

  const double d_wall = has_left ? robustInner(left_ys) : robustInner(right_ys);
  res.min_wall_dist_m = d_wall;
  if (d_wall < min_safe_clearance_m) {
    res.single_wall_too_close = true;
    const double push = std::max(0.0, target_clearance_m - d_wall);
    res.push_lat_err_m = has_left ? push : -push;
  }
  return res;
}

CircularOffsetFilter::CircularOffsetFilter(double alpha)
: alpha_(std::clamp(alpha, 0.01, 1.0))
{
}

void CircularOffsetFilter::reset()
{
  initialized_ = false;
  ema_cos_ = 1.0;
  ema_sin_ = 0.0;
}

double CircularOffsetFilter::update(double measured_offset_rad)
{
  const double c = std::cos(measured_offset_rad);
  const double s = std::sin(measured_offset_rad);
  if (!initialized_) {
    ema_cos_ = c;
    ema_sin_ = s;
    initialized_ = true;
  } else {
    ema_cos_ = (1.0 - alpha_) * ema_cos_ + alpha_ * c;
    ema_sin_ = (1.0 - alpha_) * ema_sin_ + alpha_ * s;
    const double norm = std::hypot(ema_cos_, ema_sin_);
    if (norm > 1e-6) {
      ema_cos_ /= norm;
      ema_sin_ /= norm;
    }
  }
  return value();
}

uint8_t selectLoweredLifterPosture(const LowerPostureInputs & in)
{
  if (in.middle_stalled_this_traverse) {
    return 1U;
  }
  const bool after_bottom_unstick =
    (in.stall_unstick_count > 0) && !in.tried_middle_this_traverse &&
    (in.medium_low >= 1 || in.ultra_low <= 2);
  if (in.conservative_bottom_first) {
    return after_bottom_unstick ? 2U : 1U;
  }
  const bool steep_ramp = in.has_lidar_odom && (in.robot_tilt_rad >= 5.5 * kPi / 180.0);
  const bool majority_medium = (in.medium_low >= 2 && in.medium_low >= in.ultra_low);
  const bool no_ultra_live =
    (in.ultra_low == 0) &&
    (in.medium_low >= 1 || steep_ramp || (in.using_static_tunnel_mask && in.has_live_lc));
  if (no_ultra_live || majority_medium || after_bottom_unstick) {
    return 2U;
  }
  return 1U;
}

bool shouldProactivelyLiftBottomToMiddle(const ProactiveMiddleInputs & in)
{
  if (!in.has_live_lc || in.tried_middle_this_traverse || in.middle_stalled_this_traverse) {
    return false;
  }
  // Uphill ramp (>= 4.6 deg): lift when close-up clearance shows >= 2:1 medium-low majority.
  if (in.climb_sin >= 0.08) {
    return (in.ahead_med >= 6) && (in.ahead_med >= 2 * in.ahead_ultra);
  }
  // Downhill convex ramp crest (<= -5.7 deg, opt-in): require strong medium-low clearance
  // BOTH directly overhead and ahead so a downhill approach toward a flat low beam never lifts.
  if (in.allow_downhill_crest_lift && in.climb_sin <= -0.10) {
    const bool roof_high = (in.roof_med >= 6) && (in.roof_med >= 3 * in.roof_ultra);
    const bool ahead_high =
      (in.ahead_med >= 10) && (in.ahead_med >= 3 * in.ahead_ultra) && (in.ahead_ultra <= 3);
    return roof_high && ahead_high;
  }
  return false;
}

bool shouldUnstickLiftBottomToMiddle(const UnstickMiddleInputs & in)
{
  if (in.tried_middle_this_traverse || in.middle_stalled_this_traverse) {
    return false;
  }
  // Never lift BOTTOM -> MIDDLE on flat/near-flat ground (< 4.0 deg) under an ultra-low beam:
  // flat stalls are side-wall snags or floor blockers, NEVER ramp-crest belly hangs.
  // Exception: on a confirmed 0.40 m MEDIUM-only ramp crest (zero ultra-low overhead/ahead,
  // strong roof_med >= 6 and ahead_med >= 4), the chassis can seesaw across the breakover apex
  // at 0.8..3.9 deg tilt while MIDDLE (0.348 m) still has >5 cm roof clearance.
  const bool on_ramp_tilt = in.has_lidar_odom && (in.robot_tilt_rad >= 4.0 * kPi / 180.0);
  const bool on_medium_ramp_crest =
    in.has_lidar_odom && in.has_live_lc &&
    (in.robot_tilt_rad >= 0.5 * kPi / 180.0) &&
    (in.roof_ultra == 0) && (in.ahead_ultra == 0) &&
    (in.roof_med >= 4) && (in.ahead_med >= 4);
  if (!on_ramp_tilt && !on_medium_ramp_crest) {
    return false;
  }
  if (!in.has_live_lc || in.roof_ultra <= 1) {
    return true;
  }
  return (in.roof_med >= in.roof_ultra) && (in.ahead_med >= 2) && (in.ahead_med >= in.ahead_ultra);
}

bool shouldRouteOffCenterToApproach(const OffCenterApproachInputs & in)
{
  const double abs_lat = std::abs(in.lateral_offset_m);
  if (!in.est_valid || abs_lat <= in.offcenter_thresh_m) {
    return false;
  }
  if (!in.spin_zone_blocked) {
    return true;
  }
  if (in.overhead_low_at_robot || !in.stage_los_clear || abs_lat > 0.55) {
    return false;
  }
  // lateral_offset_m = 0.5 * (right_dist - left_dist):
  //   < 0 -> shifted RIGHT (pinched on right wall), centerline is to the LEFT (check left_wall_dist_m).
  //   > 0 -> shifted LEFT (pinched on left wall), centerline is to the RIGHT (check right_wall_dist_m).
  const double open_toward_center =
    (in.lateral_offset_m < 0.0) ? in.left_wall_dist_m : in.right_wall_dist_m;
  return open_toward_center >= 0.45;
}

bool hasClearSegmentOdom(
  const Point2D & a, const Point2D & b, const std::vector<Point2D> & wall_pts,
  double clearance_half_width_m, int min_block_points)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double len = std::hypot(dx, dy);
  if (len < 0.40) {
    return true;
  }
  const double ux = dx / len;
  const double uy = dy / len;
  const int req_pts = std::max(1, min_block_points);
  int blocked_pts = 0;
  for (const auto & p : wall_pts) {
    const double rx = p.x - a.x;
    const double ry = p.y - a.y;
    const double along = rx * ux + ry * uy;
    if (along < 0.35 || along > len - 0.15) {
      continue;
    }
    const double lat = std::abs(-rx * uy + ry * ux);
    if (lat <= clearance_half_width_m) {
      if (++blocked_pts >= req_pts) {
        return false;
      }
    }
  }
  return true;
}

bool refineDoorwayWithMaskPointsAndJambs(
  DoorwayEstimate & dw, const std::vector<Point2D> & mask_comp_pts_odom,
  double mask_resolution_m, const std::vector<Point2D> & wall_pts,
  double max_pca_snap_deg)
{
  bool mask_centered = false;
  double mask_w = 0.0;
  if (mask_comp_pts_odom.size() >= 12 && mask_resolution_m > 1e-4) {
    double mx_sum = 0.0;
    double my_sum = 0.0;
    for (const auto & p : mask_comp_pts_odom) {
      mx_sum += p.x;
      my_sum += p.y;
    }
    const double inv_n = 1.0 / static_cast<double>(mask_comp_pts_odom.size());
    const double mean_x = mx_sum * inv_n;
    const double mean_y = my_sum * inv_n;
    double cxx = 0.0;
    double cxy = 0.0;
    double cyy = 0.0;
    for (const auto & p : mask_comp_pts_odom) {
      const double dx = p.x - mean_x;
      const double dy = p.y - mean_y;
      cxx += dx * dx;
      cxy += dx * dy;
      cyy += dy * dy;
    }
    cxx *= inv_n;
    cxy *= inv_n;
    cyy *= inv_n;
    const double tr = cxx + cyy;
    const double disc = std::hypot(cxx - cyy, 2.0 * cxy);
    const double lam1 = 0.5 * (tr + disc);
    const double lam2 = 0.5 * (tr - disc);
    if (lam2 > 1e-6 && (lam1 / lam2) >= 1.55) {
      const double phi = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
      double best_h = dw.axis_heading_rad;
      double best_diff = 1e9;
      for (int k = 0; k < 4; ++k) {
        const double cand = normalizeAngleRad(phi + static_cast<double>(k) * (0.5 * kPi));
        const double diff = std::abs(normalizeAngleRad(cand - dw.axis_heading_rad));
        if (diff < best_diff) {
          best_diff = diff;
          best_h = cand;
        }
      }
      if (best_diff <= max_pca_snap_deg * kPi / 180.0) {
        dw.axis_heading_rad = best_h;
      }
    }
    const double c_ax = std::cos(dw.axis_heading_rad);
    const double s_ax = std::sin(dw.axis_heading_rad);
    const double nx = -s_ax;
    const double ny = c_ax;
    double v_min = 1e9;
    double v_max = -1e9;
    for (const auto & p : mask_comp_pts_odom) {
      const double v = (p.x - dw.center_odom.x) * nx + (p.y - dw.center_odom.y) * ny;
      v_min = std::min(v_min, v);
      v_max = std::max(v_max, v);
    }
    const double init_mask_w = (v_max - v_min) + mask_resolution_m;
    if (init_mask_w >= 0.45 && init_mask_w <= 1.25) {
      const double v_shift = std::clamp(0.5 * (v_min + v_max), -0.30, 0.30);
      dw.center_odom.x += v_shift * nx;
      dw.center_odom.y += v_shift * ny;
      mask_w = init_mask_w;
      dw.opening_width_m = std::min(dw.opening_width_m, mask_w);
      mask_centered = true;
    }
  }

  // Refine short/wide hand-painted mask PCA heading against clean bilateral doorway walls,
  // then re-center the mask laterally onto the refined axis normal.
  if (mask_centered && !wall_pts.empty()) {
    TunnelEstimatorParams p_wall;
    p_wall.roi_min_x = -0.55;
    p_wall.roi_max_x = 0.85;
    p_wall.min_half_width = 0.22;
    p_wall.max_half_width = 0.65;
    p_wall.min_corridor_width = 0.65;
    p_wall.max_corridor_width = 0.94;
    p_wall.slice_length = 0.12;
    p_wall.wall_inlier_band = 0.16;
    p_wall.min_slices_per_side = 3;
    p_wall.min_wall_length = 0.35;
    p_wall.min_bilateral_overlap = 0.35;
    p_wall.max_side_rms = 0.06;
    p_wall.max_side_angle_diff_deg = 12.0;

    std::vector<Point2D> rel_pts;
    rel_pts.reserve(std::min<size_t>(wall_pts.size(), 256));
    filterRelativePoints(wall_pts, dw.center_odom, computeEstimatorMaxRadiusSq(p_wall), rel_pts);
    HeadingEvalScratch scratch;
    double q_cand = -1.0;
    const TunnelEstimate cand =
      evaluateSingleHeadingRel(rel_pts, dw.axis_heading_rad, p_wall, q_cand, false, scratch);
    if (cand.valid) {
      double q_ref = -1.0;
      const TunnelEstimate refined =
        evaluateSingleHeadingRel(rel_pts, cand.axis_heading_rad, p_wall, q_ref, false, scratch);
      const double d_ang_deg =
        std::abs(normalizeAngleRad(refined.axis_heading_rad - dw.axis_heading_rad)) * 180.0 / kPi;
      if (refined.valid && refined.corridor_width_m <= 0.92 &&
          refined.bilateral_overlap_m >= 0.35 && d_ang_deg <= 12.0)
      {
        dw.axis_heading_rad = refined.axis_heading_rad;
        const double ref_c = std::cos(dw.axis_heading_rad);
        const double ref_s = std::sin(dw.axis_heading_rad);
        const double ref_nx = -ref_s;
        const double ref_ny = ref_c;
        double rv_min = 1e9;
        double rv_max = -1e9;
        for (const auto & p : mask_comp_pts_odom) {
          const double v = (p.x - dw.center_odom.x) * ref_nx + (p.y - dw.center_odom.y) * ref_ny;
          rv_min = std::min(rv_min, v);
          rv_max = std::max(rv_max, v);
        }
        const double ref_mask_w = (rv_max - rv_min) + mask_resolution_m;
        if (ref_mask_w >= 0.45 && ref_mask_w <= 1.25) {
          const double rv_shift = std::clamp(0.5 * (rv_min + rv_max), -0.30, 0.30);
          dw.center_odom.x += rv_shift * ref_nx;
          dw.center_odom.y += rv_shift * ref_ny;
          mask_w = ref_mask_w;
          dw.opening_width_m = std::min(dw.opening_width_m, mask_w);
        }
      }
    }
  }

  // Physical 3D bilateral jamb walls refine lateral center when both sides are firmly seen;
  // when static mask PCA already centered the doorway, bound jamb nudge to +-4 cm unless
  // the painted mask is visibly wider than the physical jamb gap (overpaint > 6 cm).
  const double c_ax = std::cos(dw.axis_heading_rad);
  const double s_ax = std::sin(dw.axis_heading_rad);
  const double nx = -s_ax;
  const double ny = c_ax;
  int left_cnt = 0;
  int right_cnt = 0;
  double min_left_v = 1e9;
  double min_right_v = 1e9;
  for (const auto & wp : wall_pts) {
    const double dx = wp.x - dw.center_odom.x;
    const double dy = wp.y - dw.center_odom.y;
    const double u = dx * c_ax + dy * s_ax;
    const double v = dx * nx + dy * ny;
    if (u >= -0.30 && u <= 0.60 && std::abs(v) >= 0.24 && std::abs(v) <= 0.62) {
      if (v > 0.0) {
        left_cnt++;
        min_left_v = std::min(min_left_v, v);
      } else {
        right_cnt++;
        min_right_v = std::min(min_right_v, -v);
      }
    }
  }
  const double jamb_w = min_left_v + min_right_v;
  const int min_jamb_pts = mask_centered ? 6 : 3;
  if (left_cnt >= min_jamb_pts && right_cnt >= min_jamb_pts && jamb_w >= 0.62 && jamb_w <= 1.05) {
    const double overpaint_m =
      (mask_centered && mask_w > 0.0) ? std::max(0.0, mask_w - jamb_w) : 0.0;
    const double max_shift = mask_centered
      ? ((overpaint_m > 0.06) ? std::clamp(0.5 * overpaint_m + 0.04, 0.04, 0.14) : 0.04)
      : 0.25;
    const double v_shift = std::clamp(0.5 * (min_left_v - min_right_v), -max_shift, max_shift);
    dw.center_odom.x += v_shift * nx;
    dw.center_odom.y += v_shift * ny;
    dw.opening_width_m = std::min(dw.opening_width_m, jamb_w);
  }
  return mask_centered;
}

double computeUphillFeedforwardSpeed(
  double base_speed_m_s, double climb_sin, double max_speed_m_s,
  double slope_gain, double min_climb_sin)
{
  if (climb_sin < min_climb_sin) {
    return base_speed_m_s;
  }
  const double boosted = std::clamp(
    base_speed_m_s + slope_gain * climb_sin, base_speed_m_s, std::max(base_speed_m_s, max_speed_m_s));
  return std::max(base_speed_m_s, boosted);
}

PlanReversalResult evaluatePlanReversal(
  const std::vector<Point2D> & path_odom, const Point2D & robot_odom, double locked_axis_rad,
  const Point2D & prev_goal_odom, bool has_prev_goal, int prev_reversal_ticks,
  int confirm_ticks, double goal_shift_thresh_m, double dot_thresh)
{
  PlanReversalResult res;
  res.reversal_ticks = 0;
  if (path_odom.size() < 2) {
    return res;
  }

  res.goal_odom = path_odom.back();
  if (has_prev_goal) {
    const double gd = std::hypot(res.goal_odom.x - prev_goal_odom.x, res.goal_odom.y - prev_goal_odom.y);
    res.goal_changed = (gd >= goal_shift_thresh_m);
  }

  // Locate closest vertex on the path to robot_odom
  size_t idx0 = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < path_odom.size(); ++i) {
    const double dx = path_odom[i].x - robot_odom.x;
    const double dy = path_odom[i].y - robot_odom.y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      idx0 = i;
    }
  }

  // Find a lookahead point ~0.60 m ahead along the path (or the final goal if shorter)
  double acc = 0.0;
  size_t idx1 = idx0;
  for (size_t i = idx0 + 1; i < path_odom.size(); ++i) {
    acc += std::hypot(
      path_odom[i].x - path_odom[i - 1].x, path_odom[i].y - path_odom[i - 1].y);
    idx1 = i;
    if (acc >= 0.60) {
      break;
    }
  }
  const double dx = path_odom[idx1].x - path_odom[idx0].x;
  const double dy = path_odom[idx1].y - path_odom[idx0].y;
  const double chord = std::hypot(dx, dy);
  if (chord < 0.15) {
    // Remaining path is tiny; compare goal directly relative to robot if goal shifted
    if (res.goal_changed) {
      const double gdx = res.goal_odom.x - robot_odom.x;
      const double gdy = res.goal_odom.y - robot_odom.y;
      const double glen = std::hypot(gdx, gdy);
      if (glen >= 0.25) {
        const double ux = std::cos(locked_axis_rad);
        const double uy = std::sin(locked_axis_rad);
        res.alignment_dot = (gdx * ux + gdy * uy) / glen;
        if (res.alignment_dot < dot_thresh) {
          res.reversal_ticks = std::max(1, confirm_ticks);
          res.reversed = true;
        }
      }
    }
    return res;
  }

  const double ux = std::cos(locked_axis_rad);
  const double uy = std::sin(locked_axis_rad);
  res.alignment_dot = (dx * ux + dy * uy) / chord;

  if (res.alignment_dot < dot_thresh) {
    if (res.goal_changed) {
      res.reversal_ticks = std::max(1, confirm_ticks);
      res.reversed = true;
    } else {
      res.reversal_ticks = prev_reversal_ticks + 1;
      res.reversed = (res.reversal_ticks >= std::max(1, confirm_ticks));
    }
  } else {
    res.reversal_ticks = 0;
    res.reversed = false;
  }
  return res;
}

double CircularOffsetFilter::value() const
{
  return std::atan2(ema_sin_, ema_cos_);
}

}  // namespace tunnel_align
