// Copyright 2025 Lihan Chen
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

#include "pb_omni_pid_pursuit_controller/pursuit_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pb_omni_pid_pursuit_controller
{

namespace
{

constexpr double kEps = 1e-9;

double dist2D(const Point2D & a, const Point2D & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

Point2D lerp2D(const Point2D & a, const Point2D & b, double t)
{
  return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
}

double circumcircleRadius(const Point2D & p1, const Point2D & p2, const Point2D & p3)
{
  // Translation-invariant formulation anchored at p2 avoids catastrophic cancellation
  // when coordinates are far from the origin: R = |a| * |b| * |a - b| / (2 * |a x b|).
  const double ax = p1.x - p2.x;
  const double ay = p1.y - p2.y;
  const double bx = p3.x - p2.x;
  const double by = p3.y - p2.y;
  const double twice_area = std::abs(ax * by - ay * bx);
  if (twice_area < kEps) {
    return 1e9;
  }
  const double a = std::hypot(ax, ay);
  const double b = std::hypot(bx, by);
  const double c = std::hypot(ax - bx, ay - by);
  const double radius = (a * b * c) / (2.0 * twice_area);
  if (!std::isfinite(radius) || radius < kEps) {
    return 1e9;
  }
  return radius;
}

}  // namespace

std::vector<double> computeCumulativeArcLengths(const std::vector<Point2D> & path)
{
  std::vector<double> cumulative;
  if (path.empty()) {
    return cumulative;
  }
  cumulative.reserve(path.size());
  cumulative.push_back(0.0);
  for (size_t i = 1; i < path.size(); ++i) {
    cumulative.push_back(cumulative.back() + dist2D(path[i - 1], path[i]));
  }
  return cumulative;
}

Point2D samplePointAtArcLength(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative_arc_lengths,
  double target_arc_length)
{
  if (path.empty() || cumulative_arc_lengths.empty()) {
    return {};
  }
  if (target_arc_length <= 0.0 || path.size() == 1) {
    return path.front();
  }
  if (target_arc_length >= cumulative_arc_lengths.back()) {
    return path.back();
  }
  auto it = std::lower_bound(
    cumulative_arc_lengths.begin(), cumulative_arc_lengths.end(), target_arc_length);
  const size_t idx = static_cast<size_t>(std::distance(cumulative_arc_lengths.begin(), it));
  if (idx == 0) {
    return path.front();
  }
  const double seg_len = cumulative_arc_lengths[idx] - cumulative_arc_lengths[idx - 1];
  if (seg_len < kEps) {
    return path[idx];
  }
  const double ratio = (target_arc_length - cumulative_arc_lengths[idx - 1]) / seg_len;
  return lerp2D(path[idx - 1], path[idx], ratio);
}

double pointToSegmentDistance(const Point2D & p, const Point2D & a, const Point2D & b)
{
  const double abx = b.x - a.x;
  const double aby = b.y - a.y;
  const double len_sq = abx * abx + aby * aby;
  if (len_sq < kEps) {
    return dist2D(p, a);
  }
  const double t = std::clamp(((p.x - a.x) * abx + (p.y - a.y) * aby) / len_sq, 0.0, 1.0);
  const Point2D proj{a.x + t * abx, a.y + t * aby};
  return dist2D(p, proj);
}

double computeMaxChordDeviation(
  const std::vector<Point2D> & path, size_t end_idx, const Point2D & candidate)
{
  if (path.empty() || end_idx == 0) {
    return 0.0;
  }
  const size_t clamped_end = std::min(end_idx, path.size() - 1);
  const Point2D & start = path.front();
  double max_dev = 0.0;
  for (size_t j = 1; j <= clamped_end; ++j) {
    max_dev = std::max(max_dev, pointToSegmentDistance(path[j], start, candidate));
  }
  return max_dev;
}

bool isSegmentSafeForLookahead(
  const Point2D & target, const CostQuery & cost_query, uint8_t los_cost_threshold,
  uint8_t inscribed_cost, double step_size)
{
  if (!cost_query) {
    return true;
  }
  const double length = std::hypot(target.x, target.y);
  const double step = std::max(step_size, 0.01);
  if (length < kEps) {
    return true;
  }

  const auto origin_cost_opt = cost_query(Point2D{0.0, 0.0});
  const uint8_t raw_origin_cost = origin_cost_opt.value_or(0);
  const uint8_t origin_cost = (raw_origin_cost == 255U) ? uint8_t{0} : raw_origin_cost;

  const int steps = std::max(1, static_cast<int>(std::ceil(length / step)));
  for (int i = 1; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const Point2D sample{target.x * t, target.y * t};
    const auto cost_opt = cost_query(sample);
    if (!cost_opt.has_value() || *cost_opt == 255U) {
      continue;
    }
    const uint8_t c = *cost_opt;
    // Allow escaping a brief 1-2 step border overlap if strictly moving to lower cost.
    const bool escaping_origin =
      (origin_cost >= inscribed_cost) && (t * length <= 2.0 * step) && (c < origin_cost);
    if (c >= inscribed_cost && !escaping_origin) {
      return false;
    }
    if (origin_cost < los_cost_threshold) {
      if (c >= los_cost_threshold) {
        return false;
      }
    } else if (c > origin_cost) {
      // Already in an inflated cell: do not allow cutting into even higher cost.
      return false;
    }
  }
  return true;
}

bool isSegmentInCollision(
  const Point2D & a, const Point2D & b, const CostQuery & cost_query, uint8_t inscribed_cost,
  double step_size, bool robot_is_at_a)
{
  if (!cost_query) {
    return false;
  }
  const double length = dist2D(a, b);
  const double step = std::max(step_size, 0.01);
  const uint8_t raw_start_cost = robot_is_at_a ? cost_query(a).value_or(0) : 0;
  const uint8_t start_cost = (raw_start_cost == 255U) ? uint8_t{0} : raw_start_cost;

  if (length < kEps) {
    const auto c = cost_query(b);
    return c.has_value() && *c != 255U && *c >= inscribed_cost && !robot_is_at_a;
  }

  const int steps = std::max(1, static_cast<int>(std::ceil(length / step)));
  const int start_i = robot_is_at_a ? 1 : 0;
  for (int i = start_i; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const Point2D sample = lerp2D(a, b, t);
    const auto cost_opt = cost_query(sample);
    if (!cost_opt.has_value() || *cost_opt == 255U) {
      continue;
    }
    const uint8_t c = *cost_opt;
    if (c >= inscribed_cost) {
      const bool escaping =
        robot_is_at_a && (start_cost >= inscribed_cost) && (t * length <= 2.0 * step) &&
        (c < start_cost);
      if (!escaping) {
        return true;
      }
    }
  }
  return false;
}

LookaheadResult selectClampedLookaheadPoint(
  const std::vector<Point2D> & path, const LookaheadParams & params, const CostQuery & cost_query)
{
  LookaheadResult result;
  if (path.empty()) {
    return result;
  }
  if (path.size() == 1) {
    result.point = path.front();
    return result;
  }

  const auto cumulative = computeCumulativeArcLengths(path);
  const double target_dist = std::max(params.lookahead_dist, 0.0);
  const bool check_chord = params.max_chord_deviation > 0.0;
  const bool check_los = params.use_costmap_los_clamp && static_cast<bool>(cost_query);

  // If the start of the path is already beyond lookahead_dist, aim straight at path[0].
  if (std::hypot(path[0].x, path[0].y) >= target_dist) {
    result.point = path[0];
    result.segment_index = 0;
    result.arc_length = 0.0;
    return result;
  }

  auto evaluateCandidate = [&](size_t seg_idx, const Point2D & cand, bool & chord_ok, bool & los_ok,
                               double & dev) {
    dev = check_chord ? computeMaxChordDeviation(path, seg_idx, cand) : 0.0;
    chord_ok = !check_chord || (dev <= params.max_chord_deviation);
    los_ok = !check_los || isSegmentSafeForLookahead(
                             cand, cost_query, params.los_cost_threshold, params.inscribed_cost,
                             params.los_step_size);
    return chord_ok && los_ok;
  };

  size_t best_idx = 0;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const Point2D & p1 = path[i];
    const Point2D & p2 = path[i + 1];
    const double seg_len = cumulative[i + 1] - cumulative[i];
    const double d2 = std::hypot(p2.x, p2.y);

    bool chord_ok = true;
    bool los_ok = true;
    double dev = 0.0;
    const bool p2_valid = evaluateCandidate(i, p2, chord_ok, los_ok, dev);

    if (p2_valid && d2 < target_dist) {
      best_idx = i + 1;
      continue;
    }

    // Either p2 reached/exceeded lookahead_dist, or p2 violated chord/LOS constraints.
    if (!params.use_interpolation) {
      if (p2_valid) {
        result.point = p2;
        result.segment_index = i + 1;
        result.arc_length = cumulative[i + 1];
        result.max_chord_deviation = dev;
        return result;
      }
      result.point = path[best_idx];
      result.segment_index = best_idx;
      result.arc_length = cumulative[best_idx];
      result.max_chord_deviation =
        check_chord ? computeMaxChordDeviation(path, best_idx, path[best_idx]) : 0.0;
      result.clamped_by_chord = !chord_ok;
      result.clamped_by_los = !los_ok;
      return result;
    }

    // Binary search largest t in [0, 1] satisfying distance <= target_dist, chord, and LOS.
    double lo = 0.0;
    double hi = 1.0;
    bool hit_chord = false;
    bool hit_los = false;
    for (int iter = 0; iter < 14; ++iter) {
      const double mid = 0.5 * (lo + hi);
      const Point2D cand = lerp2D(p1, p2, mid);
      const double d_cand = std::hypot(cand.x, cand.y);
      bool mid_chord_ok = true;
      bool mid_los_ok = true;
      double mid_dev = 0.0;
      const bool mid_ok = evaluateCandidate(i, cand, mid_chord_ok, mid_los_ok, mid_dev);
      if (mid_ok && d_cand <= target_dist) {
        lo = mid;
      } else {
        if (!mid_chord_ok) {
          hit_chord = true;
        }
        if (!mid_los_ok) {
          hit_los = true;
        }
        hi = mid;
      }
    }

    const Point2D chosen = lerp2D(p1, p2, lo);
    result.point = chosen;
    result.segment_index = i;
    result.arc_length = cumulative[i] + lo * seg_len;
    result.max_chord_deviation = check_chord ? computeMaxChordDeviation(path, i, chosen) : 0.0;
    result.clamped_by_chord = hit_chord && !chord_ok;
    result.clamped_by_los = hit_los && !los_ok;
    return result;
  }

  // Reached end of path without violating constraints.
  result.point = path.back();
  result.segment_index = path.size() - 1;
  result.arc_length = cumulative.back();
  result.max_chord_deviation =
    check_chord ? computeMaxChordDeviation(path, path.size() - 1, path.back()) : 0.0;
  return result;
}

CrossTrackResult computeCrossTrackVector(
  const std::vector<Point2D> & path, double max_search_arc_length)
{
  CrossTrackResult res;
  if (path.empty()) {
    return res;
  }
  if (path.size() == 1) {
    res.projection = path.front();
    res.perpendicular_error = path.front();
    res.distance = std::hypot(path.front().x, path.front().y);
    return res;
  }

  const auto cumulative = computeCumulativeArcLengths(path);
  double best_dist_sq = std::numeric_limits<double>::max();
  Point2D best_proj = path.front();
  Point2D best_tangent{1.0, 0.0};
  double best_arc = 0.0;

  for (size_t i = 0; i + 1 < path.size(); ++i) {
    if (i > 0 && cumulative[i] > max_search_arc_length) {
      break;
    }
    const Point2D & a = path[i];
    const Point2D & b = path[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len_sq = dx * dx + dy * dy;
    if (len_sq < kEps) {
      continue;
    }
    const double t = std::clamp(((-a.x) * dx + (-a.y) * dy) / len_sq, 0.0, 1.0);
    const Point2D proj{a.x + t * dx, a.y + t * dy};
    const double d_sq = proj.x * proj.x + proj.y * proj.y;
    if (d_sq < best_dist_sq) {
      best_dist_sq = d_sq;
      best_proj = proj;
      const double seg_len = std::sqrt(len_sq);
      best_tangent = {dx / seg_len, dy / seg_len};
      best_arc = cumulative[i] + t * seg_len;
    }
  }

  res.projection = best_proj;
  res.tangent = best_tangent;
  res.arc_length = best_arc;

  // Keep only the component perpendicular to the path tangent so CTE never opposes forward motion.
  const double along = best_proj.x * best_tangent.x + best_proj.y * best_tangent.y;
  res.perpendicular_error = {
    best_proj.x - along * best_tangent.x,
    best_proj.y - along * best_tangent.y,
  };
  res.distance = std::hypot(res.perpendicular_error.x, res.perpendicular_error.y);
  return res;
}

CurvatureResult computeArcLengthCurvature(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative_arc_lengths,
  double center_arc_length, double backward_dist, double forward_dist)
{
  CurvatureResult res;
  if (path.size() < 3 || cumulative_arc_lengths.size() != path.size()) {
    if (!path.empty()) {
      res.backward_point = path.front();
      res.forward_point = path.back();
    }
    return res;
  }

  const Point2D center = samplePointAtArcLength(path, cumulative_arc_lengths, center_arc_length);
  const Point2D back =
    samplePointAtArcLength(path, cumulative_arc_lengths, center_arc_length - backward_dist);
  const Point2D fwd =
    samplePointAtArcLength(path, cumulative_arc_lengths, center_arc_length + forward_dist);

  res.backward_point = back;
  res.forward_point = fwd;
  const double radius = circumcircleRadius(back, center, fwd);
  res.curvature = (radius > kEps) ? (1.0 / radius) : 0.0;
  return res;
}

double smoothLookaheadDistance(
  double raw_lookahead_dist, double prev_lookahead_dist, double alpha, double max_rate,
  double dt, double min_dist, double max_dist)
{
  const double low = std::min(min_dist, max_dist);
  const double high = std::max(min_dist, max_dist);
  const double raw = std::clamp(raw_lookahead_dist, low, high);
  const double prev = std::clamp(prev_lookahead_dist, low, high);

  double filtered = raw;
  if (alpha > 0.0 && alpha < 1.0) {
    filtered = prev + alpha * (raw - prev);
  }
  if (max_rate > 0.0 && dt > 0.0) {
    const double max_step = max_rate * dt;
    filtered = prev + std::clamp(filtered - prev, -max_step, max_step);
  }
  return std::clamp(filtered, low, high);
}

double computeLookaheadVelocityLimit(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative_arc_lengths,
  const LookaheadVelocityProfileParams & params)
{
  const double v_max = std::max(params.max_vel, 0.0);
  const double v_min = std::clamp(params.min_vel, 0.0, v_max);
  if (
    path.size() < 3 || cumulative_arc_lengths.size() != path.size() ||
    params.max_lat_accel <= 1e-6 || params.max_decel <= 1e-6 || params.horizon_m <= 1e-6)
  {
    return v_max;
  }

  const double total_len = cumulative_arc_lengths.back();
  const double scan_len = std::min(total_len, params.horizon_m);
  const double ds = std::max(params.sample_step_m, 0.05);
  if (scan_len < ds) {
    return v_max;
  }

  const size_t n_samples = static_cast<size_t>(std::floor(scan_len / ds)) + 1U;
  std::vector<double> v_prof(n_samples, v_max);

  for (size_t i = 0; i < n_samples; ++i) {
    const double s = std::min(static_cast<double>(i) * ds, total_len);
    const auto curv = computeArcLengthCurvature(
      path, cumulative_arc_lengths, s, params.backward_dist, params.forward_dist);
    if (curv.curvature > params.curvature_min) {
      const double v_curve = std::sqrt(params.max_lat_accel / std::max(curv.curvature, 1e-6));
      v_prof[i] = std::clamp(v_curve, v_min, v_max);
    }
  }

  // Backward braking pass: v[i] <= sqrt(v[i+1]^2 + 2 * a_decel * ds)
  for (size_t i = n_samples - 1U; i > 0U; --i) {
    const double v_next = v_prof[i];
    const double v_brake = std::sqrt(v_next * v_next + 2.0 * params.max_decel * ds);
    v_prof[i - 1U] = std::min(v_prof[i - 1U], v_brake);
  }

  return std::clamp(v_prof.front(), v_min, v_max);
}

Point2D computeSoftCostmapRepulsion(
  const CostQuery & cost_query, const SoftRepulsionParams & params)
{
  Point2D repel{0.0, 0.0};
  if (!cost_query || params.gain <= 0.0 || params.max_vel <= 0.0 || params.sample_radius_m <= 0.0) {
    return repel;
  }
  const double denom =
    std::max(1.0, static_cast<double>(params.inscribed_cost) - static_cast<double>(params.cost_threshold));

  constexpr int kDirs = 8;
  constexpr double kTwoPi = 6.28318530717958647692;
  double rx = 0.0;
  double ry = 0.0;
  int active = 0;
  for (int k = 0; k < kDirs; ++k) {
    const double ang = (kTwoPi * static_cast<double>(k)) / static_cast<double>(kDirs);
    const double ux = std::cos(ang);
    const double uy = std::sin(ang);
    const auto c_opt = cost_query(Point2D{params.sample_radius_m * ux, params.sample_radius_m * uy});
    if (!c_opt.has_value()) {
      continue;
    }
    const uint8_t c = *c_opt;
    // Ignore NO_INFORMATION (255) and free/low-cost cells
    if (c == 255U || c < params.cost_threshold) {
      continue;
    }
    const double clamped_c = static_cast<double>(std::min(c, params.inscribed_cost));
    const double w = std::clamp((clamped_c - static_cast<double>(params.cost_threshold)) / denom, 0.0, 1.0);
    rx -= w * ux;
    ry -= w * uy;
    ++active;
  }

  if (active == 0) {
    return repel;
  }

  // Normalize gently (2.5 approximates single-sided 3-ray wall coverage) so open walls produce
  // predictable smooth push while symmetric corridors naturally cancel to zero.
  const double norm_div = std::max(2.5, static_cast<double>(active) * 0.5);
  repel.x = (rx / norm_div) * params.gain;
  repel.y = (ry / norm_div) * params.gain;
  const double mag = std::hypot(repel.x, repel.y);
  if (mag > params.max_vel && mag > kEps) {
    const double scale = params.max_vel / mag;
    repel.x *= scale;
    repel.y *= scale;
  }
  return repel;
}

double computeGoalProximityRepulsionScale(
  double remaining_goal_dist_m, double fade_start_m, double fade_end_m)
{
  if (fade_start_m <= fade_end_m) {
    return (remaining_goal_dist_m > fade_end_m) ? 1.0 : 0.0;
  }
  return std::clamp((remaining_goal_dist_m - fade_end_m) / (fade_start_m - fade_end_m), 0.0, 1.0);
}

OpenFieldDetourResult selectOpenFieldDetourVelocity(
  double desired_heading_rad, double desired_speed, int prev_side_sign,
  const CostQuery & cost_query, const OpenFieldDetourParams & params)
{
  OpenFieldDetourResult res;
  if (!cost_query || desired_speed <= 1e-4) {
    return res;
  }

  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  constexpr int kOffsetsDeg[] = {
    20, -20, 40, -40, 60, -60, 80, -80, 100, -100, 120, -120, 145, -145, 165, -165, 180};
  const double step = std::max(params.step_size_m, 0.02);
  const double probes[2] = {params.probe_dist_m, params.short_probe_dist_m};

  for (double probe_dist : probes) {
    if (probe_dist <= 1e-3) {
      continue;
    }
    bool found_any = false;
    double best_score = 0.0;
    double best_phi = 0.0;
    int best_abs_deg = 180;
    int best_side = 0;

    for (int deg : kOffsetsDeg) {
      const double rad = static_cast<double>(deg) * kDegToRad;
      const double phi = desired_heading_rad + rad;
      const double ux = std::cos(phi);
      const double uy = std::sin(phi);
      const Point2D probe_end{probe_dist * ux, probe_dist * uy};
      if (isSegmentInCollision(
            Point2D{0.0, 0.0}, probe_end, cost_query, params.inscribed_cost, step, true))
      {
        continue;
      }

      double cost_sum = 0.0;
      constexpr int kSamples = 4;
      for (int s = 1; s <= kSamples; ++s) {
        const double frac = static_cast<double>(s) / static_cast<double>(kSamples);
        const auto c_opt = cost_query(Point2D{probe_end.x * frac, probe_end.y * frac});
        if (!c_opt.has_value() || *c_opt == 255U) {
          cost_sum += 0.25;
        } else {
          cost_sum += std::min(static_cast<double>(*c_opt), 252.0) / 252.0;
        }
      }
      const double mean_cost_norm = cost_sum / static_cast<double>(kSamples);
      const int side_sign = (deg == 180 || deg == 0) ? 0 : ((deg > 0) ? 1 : -1);
      const double hyst =
        (prev_side_sign != 0 && side_sign != 0 && side_sign != prev_side_sign)
        ? params.side_hysteresis_penalty
        : 0.0;
      const double score = 1.10 * std::cos(rad) - 0.85 * mean_cost_norm - hyst;

      if (!found_any || score > best_score) {
        found_any = true;
        best_score = score;
        best_phi = phi;
        best_abs_deg = std::abs(deg);
        best_side = side_sign;
      }
    }

    if (found_any) {
      const bool evade = (best_abs_deg > 115);
      const double spd = std::min(desired_speed, evade ? params.max_evade_speed : params.max_detour_speed);
      res.found = true;
      res.evasive_retreat = evade;
      res.side_sign = best_side;
      res.vel = Point2D{spd * std::cos(best_phi), spd * std::sin(best_phi)};
      return res;
    }
  }

  return res;
}

}  // namespace pb_omni_pid_pursuit_controller
