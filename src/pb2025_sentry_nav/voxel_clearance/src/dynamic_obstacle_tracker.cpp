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

#include "voxel_clearance/dynamic_obstacle_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <utility>

namespace voxel_clearance
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

inline int64_t packCellKey(int ix, int iy)
{
  return (static_cast<int64_t>(ix) << 32) | static_cast<uint32_t>(iy);
}

struct ClusterObs
{
  double cx = 0.0;
  double cy = 0.0;
  double extent_m = 0.0;
  size_t cell_count = 0;
  bool merged = false;
};

struct MatchCandidate
{
  size_t track_idx = 0;
  size_t obs_idx = 0;
  double dist = 0.0;
};

}  // namespace

DynamicObstacleTracker::DynamicObstacleTracker(const DynamicTrackerParams & params)
: params_(params)
{
}

void DynamicObstacleTracker::reset()
{
  tracks_.clear();
  snapshots_.clear();
  soft_cells_.clear();
  last_stats_ = DynamicTrackerStats{};
  next_track_id_ = 1;
  last_update_sec_ = -1e9;
}

void DynamicObstacleTracker::setParams(const DynamicTrackerParams & params)
{
  params_ = params;
}

double DynamicObstacleTracker::normalizeAngle(double a)
{
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

void DynamicObstacleTracker::update(
  double now_sec,
  double robot_x,
  double robot_y,
  double robot_vx,
  double robot_vy,
  const std::vector<ClassifiedCell> & cells,
  const std::function<bool(double, double)> & is_allowed_soft_cell)
{
  if (last_update_sec_ > -1e8 && now_sec < last_update_sec_ - 0.5) {
    reset();
  }
  last_update_sec_ = now_sec;

  snapshots_.clear();
  soft_cells_.clear();
  last_stats_ = DynamicTrackerStats{};

  const double res = std::max(0.02, params_.cell_resolution_m);
  const double max_r2 = params_.max_track_range_m * params_.max_track_range_m;

  // Gather candidate dynamic cells within tracking range.
  std::vector<const ClassifiedCell *> cand_cells;
  std::unordered_map<int64_t, size_t> cell_lookup;
  cand_cells.reserve(128);
  cell_lookup.reserve(256);
  for (const auto & c : cells) {
    if (!c.is_dynamic_candidate) {
      continue;
    }
    const double dx = c.x - robot_x;
    const double dy = c.y - robot_y;
    if ((dx * dx + dy * dy) > max_r2) {
      continue;
    }
    const int64_t key = packCellKey(c.world_ix, c.world_iy);
    if (cell_lookup.find(key) != cell_lookup.end()) {
      continue;
    }
    cell_lookup.emplace(key, cand_cells.size());
    cand_cells.push_back(&c);
  }
  last_stats_.cand_cells = cand_cells.size();

  // 8-connected BFS clustering.
  std::vector<uint8_t> visited(cand_cells.size(), 0U);
  std::vector<ClusterObs> observations;
  std::vector<size_t> comp_indices;
  std::vector<double> along_vals;
  std::queue<size_t> bfs;
  comp_indices.reserve(64);
  along_vals.reserve(64);

  for (size_t i = 0; i < cand_cells.size(); ++i) {
    if (visited[i] != 0U) {
      continue;
    }
    visited[i] = 1U;
    comp_indices.clear();
    bfs.push(i);
    while (!bfs.empty()) {
      const size_t cur_idx = bfs.front();
      bfs.pop();
      comp_indices.push_back(cur_idx);
      const ClassifiedCell * cur = cand_cells[cur_idx];
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          const auto it = cell_lookup.find(packCellKey(cur->world_ix + dx, cur->world_iy + dy));
          if (it != cell_lookup.end() && visited[it->second] == 0U) {
            visited[it->second] = 1U;
            bfs.push(it->second);
          }
        }
      }
    }

    const size_t n = comp_indices.size();
    if (static_cast<int>(n) < params_.min_cluster_cells) {
      continue;
    }

    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const size_t idx : comp_indices) {
      const ClassifiedCell * c = cand_cells[idx];
      if (c->x < min_x) min_x = c->x;
      if (c->x > max_x) max_x = c->x;
      if (c->y < min_y) min_y = c->y;
      if (c->y > max_y) max_y = c->y;
    }
    const double extent_x = max_x - min_x + res;
    const double extent_y = max_y - min_y + res;
    const double max_dim = std::max(extent_x, extent_y);
    if (max_dim < params_.min_cluster_extent_m) {
      continue;
    }

    last_stats_.raw_clusters++;
    const bool merged =
      (static_cast<int>(n) > params_.max_cluster_cells) ||
      (max_dim > params_.max_cluster_extent_m);
    if (merged) {
      last_stats_.rejected_merged++;
    }

    // Guardrail #1: fixed-radius ray-offset chassis center fit for partial front-arc LiDAR views.
    const double mid_x = 0.5 * (min_x + max_x);
    const double mid_y = 0.5 * (min_y + max_y);
    const double vx_r = mid_x - robot_x;
    const double vy_r = mid_y - robot_y;
    const double dist_r = std::hypot(vx_r, vy_r);
    double est_cx = mid_x;
    double est_cy = mid_y;
    if (dist_r > 1e-4 && params_.assumed_chassis_radius_m > 0.0) {
      const double ux = vx_r / dist_r;
      const double uy = vy_r / dist_r;
      const double px = -uy;
      const double py = ux;
      along_vals.clear();
      double s_min = std::numeric_limits<double>::infinity();
      double s_max = -std::numeric_limits<double>::infinity();
      double lat_min = std::numeric_limits<double>::infinity();
      double lat_max = -std::numeric_limits<double>::infinity();
      for (const size_t idx : comp_indices) {
        const ClassifiedCell * c = cand_cells[idx];
        const double rx = c->x - robot_x;
        const double ry = c->y - robot_y;
        const double s_along = rx * ux + ry * uy;
        const double s_lat = rx * px + ry * py;
        along_vals.push_back(s_along);
        if (s_along < s_min) s_min = s_along;
        if (s_along > s_max) s_max = s_along;
        if (s_lat < lat_min) lat_min = s_lat;
        if (s_lat > lat_max) lat_max = s_lat;
      }
      std::sort(along_vals.begin(), along_vals.end());
      const size_t q_idx =
        (n >= 4U) ? std::min(n - 1U, static_cast<size_t>(std::floor(0.15 * static_cast<double>(n))))
                  : 0U;
      const double s_front = along_vals[q_idx];
      const double depth_span = s_max - s_min;
      const double r_ch = params_.assumed_chassis_radius_m;
      const double blend = std::clamp((depth_span - 0.8 * r_ch) / std::max(1e-3, r_ch), 0.0, 1.0);
      const double est_s = (1.0 - blend) * (s_front + r_ch) + blend * (0.5 * (s_min + s_max));
      const double est_lat = 0.5 * (lat_min + lat_max);
      est_cx = robot_x + est_s * ux + est_lat * px;
      est_cy = robot_y + est_s * uy + est_lat * py;
    }

    observations.push_back(ClusterObs{est_cx, est_cy, max_dim, n, merged});
  }

  // Greedy closest-pair data association within match_max_dist_m.
  std::vector<MatchCandidate> matches;
  matches.reserve(tracks_.size() * observations.size());
  for (size_t ti = 0; ti < tracks_.size(); ++ti) {
    for (size_t oi = 0; oi < observations.size(); ++oi) {
      const double pred_dt = std::clamp(now_sec - tracks_[ti].last_seen_sec, 0.0, params_.track_timeout_sec);
      const double pred_x = tracks_[ti].x + (tracks_[ti].has_vel ? tracks_[ti].vx * pred_dt : 0.0);
      const double pred_y = tracks_[ti].y + (tracks_[ti].has_vel ? tracks_[ti].vy * pred_dt : 0.0);
      const double d = std::hypot(observations[oi].cx - pred_x, observations[oi].cy - pred_y);
      if (d <= params_.match_max_dist_m) {
        matches.push_back(MatchCandidate{ti, oi, d});
      }
    }
  }
  std::sort(
    matches.begin(), matches.end(),
    [](const MatchCandidate & a, const MatchCandidate & b) { return a.dist < b.dist; });

  std::vector<uint8_t> track_matched(tracks_.size(), 0U);
  std::vector<uint8_t> obs_matched(observations.size(), 0U);
  const double max_dir_rad = params_.max_dir_change_deg * kPi / 180.0;

  for (const auto & mc : matches) {
    if (track_matched[mc.track_idx] != 0U || obs_matched[mc.obs_idx] != 0U) {
      continue;
    }
    track_matched[mc.track_idx] = 1U;
    obs_matched[mc.obs_idx] = 1U;

    Track & tr = tracks_[mc.track_idx];
    const ClusterObs & obs = observations[mc.obs_idx];
    const double dt = now_sec - tr.last_seen_sec;
    const double raw_step = std::hypot(obs.cx - tr.x, obs.cy - tr.y);

    // Guardrail #3b: merge/split size jump or teleport step resets velocity history immediately.
    const bool size_jump =
      (std::max(obs.extent_m, tr.ema_extent) > 0.78) &&
      (std::abs(obs.extent_m - tr.ema_extent) >
       params_.max_size_jump_ratio * std::max(0.35, tr.ema_extent));
    const bool speed_jump =
      (dt > 1e-3) && ((raw_step / dt) > params_.max_raw_step_speed_mps);

    tr.x = obs.cx;
    tr.y = obs.cy;
    tr.ema_extent = 0.5 * tr.ema_extent + 0.5 * obs.extent_m;
    tr.last_seen_sec = now_sec;

    if (obs.merged || size_jump || speed_jump) {
      if (size_jump) {
        last_stats_.rejected_size_jump++;
      }
      if (speed_jump) {
        last_stats_.rejected_speed_jump++;
      }
      tr.history.clear();
      tr.vx = 0.0;
      tr.vy = 0.0;
      tr.has_vel = false;
      tr.has_vel_angle = false;
      tr.consistent_dir_frames = 0;
      tr.prediction_valid = false;
      continue;
    }

    // Deduplicate same-timestamp updates.
    if (!tr.history.empty() && std::abs(now_sec - tr.history.back().t) < 0.01) {
      tr.history.back().x = obs.cx;
      tr.history.back().y = obs.cy;
    } else {
      tr.history.push_back(HistorySample{now_sec, obs.cx, obs.cy});
    }
    while (!tr.history.empty() && (now_sec - tr.history.front().t) > params_.velocity_window_sec) {
      tr.history.pop_front();
    }

    // Guardrail #2: sliding OLS velocity fit + deadband + direction consistency + linearity check.
    const int n_hist = static_cast<int>(tr.history.size());
    const double span = (n_hist >= 2) ? (tr.history.back().t - tr.history.front().t) : 0.0;
    if (n_hist < std::max(2, params_.min_history_samples) || span < params_.min_window_span_sec) {
      tr.prediction_valid = false;
      continue;
    }

    double t_mean = 0.0;
    double x_mean = 0.0;
    double y_mean = 0.0;
    for (const auto & s : tr.history) {
      t_mean += s.t;
      x_mean += s.x;
      y_mean += s.y;
    }
    const double inv_n = 1.0 / static_cast<double>(n_hist);
    t_mean *= inv_n;
    x_mean *= inv_n;
    y_mean *= inv_n;

    double s_tt = 0.0;
    double s_tx = 0.0;
    double s_ty = 0.0;
    for (const auto & s : tr.history) {
      const double dti = s.t - t_mean;
      s_tt += dti * dti;
      s_tx += dti * (s.x - x_mean);
      s_ty += dti * (s.y - y_mean);
    }
    if (s_tt <= 1e-6) {
      tr.prediction_valid = false;
      continue;
    }

    const double vx_ols = s_tx / s_tt;
    const double vy_ols = s_ty / s_tt;
    double res_sq_sum = 0.0;
    for (const auto & s : tr.history) {
      const double dti = s.t - t_mean;
      const double ex = s.x - (x_mean + vx_ols * dti);
      const double ey = s.y - (y_mean + vy_ols * dti);
      res_sq_sum += ex * ex + ey * ey;
    }
    const double rms_res = std::sqrt(res_sq_sum * inv_n);

    const double alpha = std::clamp(params_.velocity_ema_alpha, 0.05, 1.0);
    if (!tr.has_vel) {
      tr.vx = vx_ols;
      tr.vy = vy_ols;
      tr.has_vel = true;
    } else {
      tr.vx = alpha * vx_ols + (1.0 - alpha) * tr.vx;
      tr.vy = alpha * vy_ols + (1.0 - alpha) * tr.vy;
    }
    const double raw_ema_spd = std::hypot(tr.vx, tr.vy);
    if (raw_ema_spd > params_.max_predict_speed_mps && raw_ema_spd > 1e-6) {
      const double scale = params_.max_predict_speed_mps / raw_ema_spd;
      tr.vx *= scale;
      tr.vy *= scale;
    }

    const double speed = std::hypot(tr.vx, tr.vy);
    const double ols_speed = std::hypot(vx_ols, vy_ols);
    const double net_disp = std::hypot(
      tr.history.back().x - tr.history.front().x,
      tr.history.back().y - tr.history.front().y);
    if (speed >= params_.min_predict_speed_mps &&
        ols_speed >= params_.min_predict_speed_mps &&
        net_disp >= params_.min_net_displacement_m &&
        rms_res <= params_.max_ols_residual_m)
    {
      const double vel_angle = std::atan2(vy_ols, vx_ols);
      if (!tr.has_vel_angle || std::abs(normalizeAngle(vel_angle - tr.last_vel_angle)) <= max_dir_rad) {
        tr.consistent_dir_frames += 1;
      } else {
        tr.consistent_dir_frames = 1;
      }
      tr.last_vel_angle = vel_angle;
      tr.has_vel_angle = true;
      const int base_dir_frames = std::max(1, params_.min_consistent_dir_frames);
      const int req_dir_frames = (speed >= 1.1) ? base_dir_frames : (base_dir_frames + 1);
      tr.prediction_valid = (tr.consistent_dir_frames >= req_dir_frames);
    } else {
      if (rms_res > params_.max_ols_residual_m) {
        last_stats_.rejected_ols_res++;
      } else {
        last_stats_.rejected_deadband++;
      }
      tr.consistent_dir_frames = 0;
      tr.prediction_valid = false;
    }
  }

  // Spawn new tracks for unmatched non-merged observations.
  for (size_t oi = 0; oi < observations.size(); ++oi) {
    if (obs_matched[oi] != 0U || observations[oi].merged) {
      continue;
    }
    Track tr;
    tr.id = next_track_id_++;
    tr.x = observations[oi].cx;
    tr.y = observations[oi].cy;
    tr.ema_extent = observations[oi].extent_m;
    tr.last_seen_sec = now_sec;
    tr.history.push_back(HistorySample{now_sec, tr.x, tr.y});
    tracks_.push_back(std::move(tr));
  }

  // Prune stale tracks.
  tracks_.erase(
    std::remove_if(
      tracks_.begin(), tracks_.end(),
      [&](const Track & tr) { return (now_sec - tr.last_seen_sec) > params_.track_timeout_sec; }),
    tracks_.end());

  // Emit snapshots & Guardrail #4/#5 bounded soft-cost prediction ribbons.
  const int min_cost = std::clamp(params_.min_soft_cost, 1, 220);
  const int max_cost = std::clamp(params_.max_soft_cost, min_cost, 220);
  const double step_t = std::max(0.05, params_.predict_step_sec);
  const double start_t = std::max(0.0, params_.predict_start_sec);
  const double horizon_t = std::max(start_t, params_.predict_horizon_sec);
  const double self_r2 = params_.self_exclusion_radius_m * params_.self_exclusion_radius_m;
  const double ribbon_r = std::max(res * 0.5, params_.ribbon_radius_m);
  const double ribbon_r2 = ribbon_r * ribbon_r;
  const int cell_rad = std::max(1, static_cast<int>(std::ceil(ribbon_r / res)));

  std::unordered_map<int64_t, uint8_t> soft_grid;
  soft_grid.reserve(256);

  for (const auto & tr : tracks_) {
    const double spd = std::hypot(tr.vx, tr.vy);
    if (spd > last_stats_.max_track_speed_mps) {
      last_stats_.max_track_speed_mps = spd;
    }
    snapshots_.push_back(
      DynamicTrackSnapshot{tr.id, tr.x, tr.y, tr.vx, tr.vy, spd, tr.ema_extent, tr.prediction_valid});
    if (!tr.prediction_valid) {
      continue;
    }

    // Guardrail #5: TTC approaching / cross-traffic gate.
    const double rx0 = tr.x - robot_x;
    const double ry0 = tr.y - robot_y;
    const double d0 = std::hypot(rx0, ry0);
    const double rvx = tr.vx - robot_vx;
    const double rvy = tr.vy - robot_vy;
    const double rv2 = rvx * rvx + rvy * rvy;
    double t_cpa = 0.0;
    if (rv2 > 1e-6) {
      t_cpa = std::clamp(-(rx0 * rvx + ry0 * rvy) / rv2, 0.0, params_.ttc_max_sec);
    }
    const double d_cpa = std::hypot(rx0 + rvx * t_cpa, ry0 + rvy * t_cpa);
    const double outward_dot = rx0 * tr.vx + ry0 * tr.vy;
    if (d_cpa > params_.ttc_conflict_dist_m && outward_dot > 0.25 * d0 * spd) {
      last_stats_.suppressed_receding++;
      continue;
    }

    last_stats_.predicted_tracks++;

    // Guardrail #4: speed-adaptive fading soft-cost ribbon strictly in [min_cost, max_cost] (< 253).
    const double speed_alpha = std::clamp((spd - 1.2) / 1.2, 0.0, 1.0);
    double eff_horizon = horizon_t +
      speed_alpha * std::max(0.0, params_.max_predict_horizon_sec - horizon_t);
    if (spd > 1e-3 && params_.max_predict_distance_m > 0.0) {
      eff_horizon = std::min(eff_horizon, params_.max_predict_distance_m / spd);
    }
    eff_horizon = std::max(start_t, eff_horizon);
    const double t_span = std::max(1e-3, eff_horizon - start_t);
    for (double t = start_t; t <= eff_horizon + 1e-6; t += step_t) {
      const double frac = std::clamp((t - start_t) / t_span, 0.0, 1.0);
      const double px = tr.x + tr.vx * t;
      const double py = tr.y + tr.vy * t;
      const int gcx = static_cast<int>(std::floor(px / res));
      const int gcy = static_cast<int>(std::floor(py / res));
      for (int oy = -cell_rad; oy <= cell_rad; ++oy) {
        for (int ox = -cell_rad; ox <= cell_rad; ++ox) {
          const int gx = gcx + ox;
          const int gy = gcy + oy;
          const double wx = (static_cast<double>(gx) + 0.5) * res;
          const double wy = (static_cast<double>(gy) + 0.5) * res;
          const double dpx = wx - px;
          const double dpy = wy - py;
          if ((dpx * dpx + dpy * dpy) > ribbon_r2) {
            continue;
          }
          const double dsx = wx - robot_x;
          const double dsy = wy - robot_y;
          if ((dsx * dsx + dsy * dsy) < self_r2) {
            continue;
          }
          if (is_allowed_soft_cell && !is_allowed_soft_cell(wx, wy)) {
            continue;
          }
          const double dist_r = std::sqrt(dpx * dpx + dpy * dpy);
          const double core_r = std::min(0.30, ribbon_r * 0.55);
          const double r_frac = std::clamp(
            (dist_r - core_r) / std::max(0.05, ribbon_r - core_r), 0.0, 1.0);
          const double fade = std::clamp(0.60 * frac + 0.55 * r_frac, 0.0, 1.0);
          const uint8_t cell_cost = static_cast<uint8_t>(std::clamp<long>(
            std::lround(max_cost - fade * (max_cost - min_cost)), min_cost, max_cost));
          const int64_t key = packCellKey(gx, gy);
          auto it = soft_grid.find(key);
          if (it == soft_grid.end()) {
            soft_grid.emplace(key, cell_cost);
          } else if (cell_cost > it->second) {
            it->second = cell_cost;
          }
        }
      }
    }
  }

  soft_cells_.reserve(soft_grid.size());
  for (const auto & kv : soft_grid) {
    const int gx = static_cast<int>(kv.first >> 32);
    const int gy = static_cast<int>(static_cast<uint32_t>(kv.first & 0xFFFFFFFFULL));
    soft_cells_.push_back(PredictedSoftCell{
      (static_cast<double>(gx) + 0.5) * res,
      (static_cast<double>(gy) + 0.5) * res,
      kv.second});
  }

  last_stats_.active_tracks = tracks_.size();
  last_stats_.emitted_soft_cells = soft_cells_.size();
}

}  // namespace voxel_clearance
