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

#ifndef VOXEL_CLEARANCE__DYNAMIC_OBSTACLE_TRACKER_HPP_
#define VOXEL_CLEARANCE__DYNAMIC_OBSTACLE_TRACKER_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>

#include "voxel_clearance/clearance_grid.hpp"

namespace voxel_clearance
{

struct DynamicTrackerParams
{
  double cell_resolution_m = 0.10;
  double max_track_range_m = 5.8;
  int min_cluster_cells = 3;
  int max_cluster_cells = 45;
  double min_cluster_extent_m = 0.25;
  // Guardrail #3a: reject merged multi-robot clusters from velocity prediction.
  double max_cluster_extent_m = 0.95;
  // Guardrail #1: fixed-radius ray-offset chassis center fit for partial front-arc LiDAR views.
  double assumed_chassis_radius_m = 0.26;
  double match_max_dist_m = 0.72;
  // Guardrail #3b: reset velocity history on cluster merge/split size jump or teleport step.
  double max_size_jump_ratio = 0.55;
  double max_raw_step_speed_mps = 5.0;
  // Guardrail #2: sliding OLS window + low-speed deadband + direction consistency + linearity.
  double velocity_window_sec = 0.40;
  int min_history_samples = 3;
  double min_window_span_sec = 0.18;
  double velocity_ema_alpha = 0.60;
  double min_predict_speed_mps = 0.35;
  double min_net_displacement_m = 0.22;
  // Guardrail #4: bounded speed & short horizon with soft cost strictly < 253.
  double max_predict_speed_mps = 3.20;
  double max_dir_change_deg = 45.0;
  int min_consistent_dir_frames = 2;
  double max_ols_residual_m = 0.15;
  double track_timeout_sec = 0.40;
  double predict_horizon_sec = 0.75;
  double max_predict_horizon_sec = 1.00;
  double max_predict_distance_m = 2.40;
  double predict_step_sec = 0.10;
  double predict_start_sec = 0.10;
  double ribbon_radius_m = 0.62;
  double self_exclusion_radius_m = 0.42;
  // Guardrail #5: emit ribbons only for approaching/cross-traffic vehicles inside TTC window.
  double ttc_max_sec = 1.65;
  double ttc_conflict_dist_m = 1.55;
  int min_soft_cost = 95;
  int max_soft_cost = 215;
};

struct DynamicTrackSnapshot
{
  int id = 0;
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double speed = 0.0;
  double extent_m = 0.0;
  bool prediction_valid = false;
};

struct PredictedSoftCell
{
  double x = 0.0;
  double y = 0.0;
  uint8_t cost = 0;
};

struct DynamicTrackerStats
{
  size_t cand_cells = 0;
  size_t raw_clusters = 0;
  size_t rejected_merged = 0;
  size_t active_tracks = 0;
  size_t predicted_tracks = 0;
  size_t suppressed_receding = 0;
  size_t emitted_soft_cells = 0;
  size_t rejected_size_jump = 0;
  size_t rejected_speed_jump = 0;
  size_t rejected_ols_res = 0;
  size_t rejected_deadband = 0;
  double max_track_speed_mps = 0.0;
};

class DynamicObstacleTracker
{
public:
  explicit DynamicObstacleTracker(const DynamicTrackerParams & params = DynamicTrackerParams{});

  void reset();
  void setParams(const DynamicTrackerParams & params);
  const DynamicTrackerParams & params() const { return params_; }

  void update(
    double now_sec,
    double robot_x,
    double robot_y,
    double robot_vx,
    double robot_vy,
    const std::vector<ClassifiedCell> & cells,
    const std::function<bool(double, double)> & is_allowed_soft_cell = nullptr);

  const std::vector<DynamicTrackSnapshot> & tracks() const { return snapshots_; }
  const std::vector<PredictedSoftCell> & softCells() const { return soft_cells_; }
  const DynamicTrackerStats & lastStats() const { return last_stats_; }

private:
  struct HistorySample
  {
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
  };

  struct Track
  {
    int id = 0;
    double x = 0.0;
    double y = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double ema_extent = 0.0;
    double last_seen_sec = 0.0;
    double last_vel_angle = 0.0;
    bool has_vel = false;
    bool has_vel_angle = false;
    bool prediction_valid = false;
    int consistent_dir_frames = 0;
    std::deque<HistorySample> history;
  };

  static double normalizeAngle(double a);

  DynamicTrackerParams params_;
  int next_track_id_ = 1;
  double last_update_sec_ = -1e9;
  std::vector<Track> tracks_;
  std::vector<DynamicTrackSnapshot> snapshots_;
  std::vector<PredictedSoftCell> soft_cells_;
  DynamicTrackerStats last_stats_;
};

}  // namespace voxel_clearance

#endif  // VOXEL_CLEARANCE__DYNAMIC_OBSTACLE_TRACKER_HPP_
