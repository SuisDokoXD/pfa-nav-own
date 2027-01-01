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

#ifndef VOXEL_CLEARANCE__CLEARANCE_GRID_HPP_
#define VOXEL_CLEARANCE__CLEARANCE_GRID_HPP_

#include <cstdint>
#include <functional>
#include <vector>

namespace voxel_clearance
{

enum class CellClass : uint8_t
{
  UNKNOWN = 0,
  FREE = 1,
  LOW_CLEARANCE = 2,
  HARD_OBSTACLE = 3,
};

struct Point3D
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct ClearanceParams
{
  // Rolling 3D column grid geometry
  double xy_resolution = 0.10;
  double z_resolution = 0.02;
  double grid_radius = 10.0;
  double decay_time = 2.0;
  // Fast decay (sec) for vertically isolated single-hit ZBins (count == 1 with no neighboring
  // bin within cluster_z_gap). <= 0 disables (legacy). Setting < min_obstacle_confirm_frames * dt
  // suppresses 1-shot flying-pixel / blooming outliers before they confirm as HARD_OBSTACLE while
  // keeping multi-hit cells and vertically spanned walls/robots/curbs for the full decay_time.
  double single_hit_decay_time = 0.0;
  // Fast decay (sec) for unconfirmed or young (< persistent_obstacle_hits distinct scans) obstacle
  // bins within transient_decay_max_range (m). <= 0 disables (legacy). Persistent static walls
  // (>= persistent_obstacle_hits) and confirmed LOW_CLEARANCE retain the full decay_time.
  double transient_obstacle_decay_time = 0.0;
  double transient_decay_max_range = 5.5;
  int persistent_obstacle_hits = 10;
  // Max grace window (sec) to keep un-refreshed pre-epoch bins after a lift completion or abrupt
  // Z-reference jump (markZShiftEpoch). Fresh post-epoch scans immediately purge pre-epoch bins
  // in the same column, eliminating double-floor fake-wall rings. <= 0 disables.
  double z_shift_stale_grace_sec = 0.25;
  double ground_memory_time = 60.0;
  double low_clearance_latch_time = 6.0;
  // Dedicated static-mapping obstacle channel (consumed only when mapping_cloud has subscribers,
  // i.e. slam:=True). Holds confirmed static walls/platforms for `mapping_wall_hold_sec` inside
  // `mapping_max_range` without altering navigation fast-decay (`decay_time` / `transient_obstacle_decay_time`).
  double mapping_max_range = 3.6;
  double mapping_wall_hold_sec = 6.0;

  // Slope-aware Z crop relative to robot base_z
  double min_rel_z = -2.5;
  double max_rel_z = 2.5;
  double dis_ratio_z = 0.5;
  // Ignore floor-less columns whose lowest point sits >= ceiling_ignore_rel_z above the local
  // floor reference (prevents indoor 2..4 m ceilings / high overhangs from becoming phantom
  // HARD_OBSTACLE walls when floor rays are occluded). <= 0 disables (legacy).
  double ceiling_ignore_rel_z = 0.0;

  // Robot self-filter box around (robot_x, robot_y, base_z)
  double self_filter_half_x = 0.30;
  double self_filter_half_y = 0.30;
  double self_filter_min_z = -0.10;
  double self_filter_max_z_margin = 0.15;
  // Optional 3D spherical blind-zone filter around each LiDAR optical dome (m; <= 0 disabled).
  // Rejects close-range glass-dome / dust blooming returns on off-center dual Mid-360 mounts
  // without widening the chassis self-filter box into narrow 0.795 m tunnel walls.
  double sensor_blind_radius = 0.0;

  // Step A: vertical clustering & single-column wall thickness test
  double cluster_z_gap = 0.08;
  double max_ground_thickness = 0.12;
  int min_ground_points = 1;
  int min_overhead_points = 1;

  // Step B: neighbor slope continuity & step/curb detection
  double max_traversable_slope_deg = 30.0;
  double max_step_height = 0.12;
  bool despeckle_isolated_obstacles = true;
  // Also prune exact 2-cell connected non-persistent HARD_OBSTACLE micro-islands on verified open
  // floor (pure_free_frames >= 3) surrounded by FREE cells without eroding >= 3-cell clusters.
  bool despeckle_two_cell_open_islands = false;
  int min_plane_fit_neighbors = 5;
  int min_obstacle_confirm_frames = 1;
  // Require each pre-confirmation increment of consecutive_hard_frames to observe a genuinely new
  // obstacle scan (timestamp advance >= confirm_min_scan_dt) so 1-scan noise bursts cannot confirm
  // merely by sitting in decay_time.
  bool require_distinct_scan_confirm = false;
  double confirm_min_scan_dt = 0.04;

  // Step C: overhead vertical clearance classification (supports dual-height lifter)
  double robot_height_high = 0.55;
  double robot_height_low = 0.55;
  double clearance_margin_high = 0.05;
  double clearance_margin_low = 0.005;
  // Minimum vertical FOV angle (deg, negative = downward) of the primary LiDAR for exact
  // ray-horizon disambiguation of suspended headers vs solid walls in the floor blind spot.
  double lidar_min_vert_angle_deg = -7.0;
  // Maximum range (m) at which a floor-less thick vertical face may be classified as a
  // suspended doorway header (beyond this range, sparse lower LiDAR rings on far solid outer
  // walls can miss z < h_req_low). <= 0 disables the range cap.
  double max_suspended_overhead_range = 4.2;
  // Vertical angular spacing (deg) between adjacent primary LiDAR rings + floor-cut height (m)
  // used to verify at least one ray aimed beneath cluster0_min_z without hitting a solid wall.
  double lidar_beam_pitch_step_deg = 2.0;
  double lidar_z_offset_high = 0.29;
  double extra_cloud_floor_cut_m = 0.08;
  // Consecutive frames required before confirming & latching a LOW_CLEARANCE cell.
  int min_low_clearance_confirm_frames = 1;
  // Consecutive clean open-floor observations (1.00..2.80 m while !frozen_ and lidar_z_offset_ >
  // robot_height_low + 0.02, with NO overhead hits remaining) required to clear a stale
  // LOW_CLEARANCE latch without permanently banning the cell.
  int open_sky_clear_frames = 4;
  // Fast confirmation frames for dense tall near-field dynamic bodies (<= 3.5 m, span >= 0.22 m,
  // pts >= 4). <= 0 disables (uses min_obstacle_confirm_frames).
  int min_tall_obstacle_confirm_frames = 2;
  // When false (strict hollow-only mode), disable floor-less one-sided ring/base_z guessing so
  // solid slopes, highland curbs & solid walls without hollow space underneath NEVER trigger
  // LOW_CLEARANCE; only same-column ground+overhead hollow voxels (Test C), two-sided spanning
  // bridges, confirmed beams, lowered upward optical proof, or user tunnel masks may emit it.
  bool allow_floorless_header_guess = true;
  // Prior-map mode optimization: inside eroded static open floor (`is_prior_open_floor` callback),
  // confirm >= 3-cell thick tall vehicle bodies in 1 frame and prune elevated residuals on the first
  // clean-floor scan after departure. Disabled unless callback is supplied.
  bool prior_open_floor_fast_dynamic = false;
  // Minimum distinct scans required to confirm `fast_prior_dynamic` multi-cell bodies inside
  // eroded prior open floor (default 1 preserves sim/legacy tests; set 2 on real robot to stop
  // 1-frame glass multipath bursts from bypassing temporal confirmation).
  int prior_open_floor_fast_confirm_frames = 1;
};

struct ClassifyStats
{
  size_t total_hard = 0;
  size_t near_hard = 0;
  size_t far_hard = 0;
  size_t hard_thick = 0;
  size_t hard_step_live = 0;
  size_t hard_step_mem = 0;
  size_t hard_elev_slab = 0;
  size_t hard_slope = 0;
  size_t hard_overhead_low = 0;
  size_t hard_far_overhead = 0;
  size_t low_clearance = 0;
  size_t free_cells = 0;
};

struct ClassifiedCell
{
  int world_ix = 0;
  int world_iy = 0;
  double x = 0.0;
  double y = 0.0;
  double surface_z = 0.0;
  double slope_rad = 0.0;
  double clearance_m = -1.0;  // >= 0 when overhead cluster detected
  bool is_live = false;       // true when updated within fresh live window
  bool is_dynamic_candidate = false;  // true for live HARD_OBSTACLE inside eroded prior open floor
  CellClass classification = CellClass::UNKNOWN;
};

struct MappingCell
{
  int world_ix = 0;
  int world_iy = 0;
  double x = 0.0;
  double y = 0.0;
  double surface_z = 0.0;
};

class ClearanceGrid
{
public:
  explicit ClearanceGrid(const ClearanceParams & params = ClearanceParams{});

  void reset();
  void setParams(const ClearanceParams & params);
  const ClearanceParams & params() const { return params_; }

  /// Freeze/unfreeze new point cloud insertion (used during stationary lifter stroke).
  void setFrozen(bool frozen) { frozen_ = frozen; }
  bool isFrozen() const { return frozen_; }

  /// Record a Z-reference shift epoch (e.g. lifter stroke completion or abrupt odom Z-jump).
  /// Pre-epoch ZBins (< epoch_stamp_sec) are immediately purged from any column receiving fresh
  /// post-epoch hits (eliminating double-floor ghost walls) and expire after z_shift_stale_grace_sec
  /// when untouched, while preserving confirmed LOW_CLEARANCE latches.
  void markZShiftEpoch(double epoch_stamp_sec, bool invalidate_ground_memory = false);

  /// Update robot 3D ground-reference pose in odom frame (and optional current LiDAR Z offset).
  void updateRobotPose(
    double robot_x, double robot_y, double base_z, double lidar_z_offset = -1.0);

  /// Insert a 3D point cloud in odom frame at timestamp `stamp_sec`.
  /// Optional `sensor_origins` lists 3D LiDAR optical centers in the same odom frame for
  /// `sensor_blind_radius` dome-reflection rejection.
  void insertPoints(
    const std::vector<Point3D> & points, double stamp_sec,
    const std::vector<Point3D> * sensor_origins = nullptr);

  /// Decay stale voxels and classify all active cells in the rolling window.
  /// Optional `is_tunnel_mask_cell(x, y)` (in odom frame) marks user-annotated tunnel cells in
  /// prior-map mode so overhead beams inside painted cells stay LOW_CLEARANCE while genuine
  /// floor-band blockers (< h_req_low) still register as HARD_OBSTACLE.
  /// Optional `is_prior_open_floor(x, y)` (in odom frame) marks eroded static white floor strictly
  /// away from walls/platforms/unknown cells in prior-map mode for 1-frame dynamic confirm/clear
  /// and downstream dynamic vehicle tracking.
  void classify(
    double now_sec,
    const std::function<bool(double, double)> & is_tunnel_mask_cell = nullptr,
    bool emit_mapping_cells = false,
    const std::function<bool(double, double)> & is_prior_open_floor = nullptr);

  /// Access classified cells from the most recent `classify()` call.
  const std::vector<ClassifiedCell> & classifiedCells() const { return classified_cells_; }

  /// Access static-mapping obstacle cells emitted on the most recent `classify(..., true)` call.
  const std::vector<MappingCell> & mappingCells() const { return mapping_cells_; }

  /// Access classification breakdown statistics from the most recent `classify()` call.
  const ClassifyStats & lastStats() const { return last_stats_; }

  /// Look up the classification at world (x, y) from the latest `classify()` call.
  CellClass queryCell(double x, double y) const;

  int centerIx() const { return center_ix_; }
  int centerIy() const { return center_iy_; }
  int gridWidth() const { return grid_width_; }
  int halfWidth() const { return half_width_; }

private:
  struct ZBin
  {
    int iz = 0;
    uint32_t count = 0;
    double sum_x = 0.0;
    double sum_y = 0.0;
    double min_z = 0.0;
    double max_z = 0.0;
    double first_stamp = 0.0;
    double last_stamp = 0.0;
  };

  struct VerticalCluster
  {
    double min_z = 0.0;
    double max_z = 0.0;
    double last_stamp = -1e9;
    uint32_t total_points = 0;
  };

  struct Column
  {
    // Hot neighbor-query fields packed into the first 52 bytes (single 64-byte cache line)
    double surface_z = 0.0;
    double last_ground_z = 0.0;
    double last_ground_stamp = -1e9;
    double cluster0_min_z = 0.0;
    int world_ix = 0;
    int world_iy = 0;
    bool initialized = false;
    bool active = false;
    bool has_ground = false;
    bool has_ground_memory = false;
    bool is_traversable_ground = false;
    bool is_step_obstacle = false;
    bool has_overhead = false;
    bool overhead_thick = false;
    bool cluster0_thick = false;
    bool confirmed_low_clearance = false;
    bool fast_prior_dynamic = false;
    uint8_t hard_reason = 0;  // 1=thick, 2=step_live, 3=step_mem, 4=elev_slab, 5=slope, 6=ovh_low, 7=far_ovh
    CellClass classification = CellClass::UNKNOWN;

    // Colder per-column fields (Pass 1 / Pass 5 / Export)
    std::vector<ZBin> bins;
    double low_clearance_latch_until = -1.0;
    double latched_clearance_m = -1.0;
    double mapping_wall_until = -1.0;
    double mapping_wall_x = 0.0;
    double mapping_wall_y = 0.0;
    double mapping_wall_z = 0.0;
    double overhead_min_z = 0.0;
    double cluster0_last_stamp = -1e9;
    double overhead_last_stamp = -1e9;
    double cluster0_height_span = 0.0;
    double slope_rad = 0.0;
    double last_confirm_obs_stamp = -1e9;
    double last_confirm_low_stamp = -1e9;
    int consecutive_hard_frames = 0;
    int consecutive_low_frames = 0;
    int confirmed_obs_hits = 0;
    uint16_t cluster0_points = 0;
    uint16_t pure_free_frames = 0;
  };

  int worldToGrid(double v) const;
  int wrapIndex(int idx) const;
  void shiftVerticalFrame(double dz);
  static void resetColumnPreservingBins(Column & col, int world_ix, int world_iy);
  Column * getOrCreateColumn(int world_ix, int world_iy);
  const Column * findColumn(int world_ix, int world_iy) const;
  Column * findColumn(int world_ix, int world_iy);

  ClearanceParams params_;
  int half_width_ = 0;
  int grid_width_ = 0;
  int row_words_ = 0;
  double inv_xy_res_ = 10.0;
  double inv_z_res_ = 50.0;
  double grid_radius_sq_ = 100.0;
  double max_slope_rad_ = 0.5235987755982988;
  double tan_max_slope_ = 0.5773502691896257;
  double tan_min_vert_angle_ = 0.1227845609029046;
  double tan_beam_pitch_step_ = 0.03492076949174773;
  double dist_5x5_[5][5] = {};
  double allowed_step_5x5_[5][5] = {};

  std::vector<Column> columns_;
  std::vector<uint64_t> row_bits_;
  std::vector<Column *> active_cols_buf_;
  std::vector<Column *> to_clear_buf_;
  std::vector<Column *> to_revert_lc_buf_;
  std::vector<VerticalCluster> clusters_buf_;
  std::vector<ClassifiedCell> classified_cells_;
  std::vector<MappingCell> mapping_cells_;
  ClassifyStats last_stats_;

  bool pose_initialized_ = false;
  bool frozen_ = false;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  double base_z_ = 0.0;
  double lidar_z_offset_ = -1.0;
  bool has_z_ref_ = false;
  double z_ref_base_z_ = 0.0;
  double z_ref_accum_dxy_ = 0.0;
  double z_shift_epoch_stamp_ = -1e9;
  bool z_shift_invalidate_ground_mem_ = false;
  int center_ix_ = 0;
  int center_iy_ = 0;
  int center_slot_x_ = 0;
  int center_slot_y_ = 0;
};

}  // namespace voxel_clearance

#endif  // VOXEL_CLEARANCE__CLEARANCE_GRID_HPP_
