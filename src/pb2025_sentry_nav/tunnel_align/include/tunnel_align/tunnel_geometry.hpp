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

#ifndef TUNNEL_ALIGN__TUNNEL_GEOMETRY_HPP_
#define TUNNEL_ALIGN__TUNNEL_GEOMETRY_HPP_

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace tunnel_align
{

struct Point2D
{
  double x = 0.0;
  double y = 0.0;
};

struct Vec2D
{
  double vx = 0.0;
  double vy = 0.0;
};

/// Contract for VisionToGimbal.tunnel_align_angle_deg:
/// - RELATIVE_GIMBAL (Option A, recommended): target chassis yaw relative to current gimbal yaw
///   (0 deg = align chassis flush with gimbal; wrap(theta_tunnel - theta_gimbal) = align to tunnel).
/// - IMU_WORLD (Option B): target chassis absolute yaw in C-board power-on IMU frame
///   (host subtracts calibrated map-minus-IMU offset Delta_psi).
enum class AlignAngleMode
{
  RELATIVE_GIMBAL = 0,
  IMU_WORLD = 1,
};

struct TunnelEstimatorParams
{
  double roi_min_x = -0.6;
  double roi_max_x = 2.6;
  double min_half_width = 0.28;
  double max_half_width = 1.00;
  double min_corridor_width = 0.40;
  double max_corridor_width = 1.30;
  double slice_length = 0.20;
  double wall_inlier_band = 0.30;
  int min_slices_per_side = 3;
  double max_heading_correction_deg = 40.0;
  double min_elongation_ratio = 3.0;
  // Layer 1 anti-false-positive invariants (reject L-shaped room corners & capped dead-ends)
  double min_wall_length = 0.40;
  double min_bilateral_overlap = 0.35;
  double max_side_rms = 0.08;
  double max_side_angle_diff_deg = 16.0;
  double interior_margin_m = 0.09;
  int max_interior_block_points = 5;
  // Layer 2 doorway-gap + depth detector parameters (far / off-center occluded doorway approach)
  double doorway_min_wall_dist = 0.30;
  double doorway_max_wall_dist = 4.80;
  double doorway_wall_band_m = 0.12;
  double doorway_min_flank_length = 0.30;
  int doorway_min_flank_points = 4;
  double doorway_depth_min_behind = 0.22;
  double doorway_depth_max_behind = 2.80;
  double doorway_min_depth_span = 0.30;
  int doorway_min_depth_points = 4;
  double front_obstacle_min_x = 0.15;
  double front_obstacle_check_dist = 0.45;
  double front_obstacle_half_width = 0.24;
  int front_obstacle_min_points = 3;
  // Physical spin-clearance box around robot center: RESTORE (resuming spin) is forbidden
  // while >= spin_clear_min_points wall points lie inside [-half_length, +half_length] x [-half_width, +half_width].
  double spin_clear_half_length = 0.45;
  double spin_clear_half_width = 0.42;
  int spin_clear_min_points = 3;
};

struct TunnelEstimate
{
  bool valid = false;
  bool front_blocked = false;
  bool spin_zone_blocked = false;
  int spin_zone_points = 0;
  double axis_heading_rad = 0.0;
  /// Positive when anchor (robot) is to the LEFT of corridor centerline; negative when RIGHT.
  double lateral_offset_m = 0.0;
  double corridor_width_m = 0.0;
  double left_wall_dist_m = 0.0;
  double right_wall_dist_m = 0.0;
  double bilateral_overlap_m = 0.0;
  int left_inliers = 0;
  int right_inliers = 0;
};

struct DoorwayEstimate
{
  bool valid = false;
  Point2D center_odom;
  double axis_heading_rad = 0.0;
  double opening_width_m = 0.0;
  double wall_dist_m = 0.0;
  double depth_span_m = 0.0;
  int depth_support_points = 0;
};

/// Wrap angle to (-pi, pi].
double normalizeAngleRad(double angle_rad);

/// Wrap angle to (-180, 180].
double normalizeAngleDeg(double angle_deg);

/// Pick the symmetric equivalent of `tunnel_axis_rad` closest to `ref_heading_rad`.
/// symmetry_fold: 4 for square chassis (90 deg), 2 for rectangular (180 deg), 1 for exact.
double selectNearestSymmetricHeading(
  double tunnel_axis_rad, double ref_heading_rad, int symmetry_fold);

/// Compute VisionToGimbal.tunnel_align_angle_deg under Option A or Option B.
/// sign_multiplier: +1.0 for CCW-positive (standard ROS), -1.0 if firmware expects CW-positive.
double computeTunnelAlignAngleDeg(
  AlignAngleMode mode, double tunnel_axis_map_rad, double gimbal_map_rad, double chassis_map_rad,
  double map_minus_imu_rad, int symmetry_fold, double sign_multiplier = 1.0);

/// Extract parallel corridor heading and lateral centerline offset from 2D wall points.
/// Performs a coarse angle search around `path_heading_rad` (within `±max_heading_correction_deg`,
/// or full 360 deg if `full_angle_search` is true) followed by joint parallel-wall PCA refinement.
/// Falls back to `valid = false` and `axis_heading_rad = path_heading_rad` if walls are insufficient.
TunnelEstimate estimateTunnelFromWalls(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor, double path_heading_rad,
  const TunnelEstimatorParams & params = TunnelEstimatorParams{}, bool full_angle_search = false);

/// Evaluate corridor walls and front-obstacle safety strictly along a single locked travel heading
/// (NO oblique ±40 deg sweep). Use during active TRAVERSE so perpendicular room walls at a tunnel
/// exit can never hijack heading or trigger oblique front_blocked false positives.
TunnelEstimate evaluateTunnelAtLockedHeading(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor, double locked_heading_rad,
  const TunnelEstimatorParams & params = TunnelEstimatorParams{});

/// Evaluate front-obstacle safety box strictly on fresh/live points along `heading_rad`,
/// isolated from longer rolling wall memory so odometry drift can never create ghost front blocks.
bool isFrontPathBlocked(
  const std::vector<Point2D> & live_pts, const Point2D & anchor, double heading_rad,
  const TunnelEstimatorParams & params = TunnelEstimatorParams{});

/// Detect a doorway opening (wall gap flanked by colinear wall segments + verified tunnel depth
/// behind the gap) for approaching narrow tunnels from far away or off-center positions where one
/// inner tunnel wall is occluded by the doorway wall.
DoorwayEstimate detectDoorwayOpening(
  const std::vector<Point2D> & obstacle_pts, const Point2D & anchor,
  const TunnelEstimatorParams & params = TunnelEstimatorParams{});

struct PathTunnelTrigger
{
  bool triggered = false;
  bool by_narrow_walls = false;
  bool by_low_clearance = false;
  double tunnel_heading_rad = 0.0;
  double dist_along_path_m = 0.0;
  double corridor_width_m = 0.0;
  Point2D trigger_point_odom{0.0, 0.0};
};

struct PathTriggerParams
{
  double min_lookahead_m = 0.25;
  double max_lookahead_m = 1.25;
  double sample_step_m = 0.20;
  double min_remaining_after_trigger_m = 0.50;
  double max_narrow_corridor_width_m = 0.72;
  double max_robot_to_path_dist_m = 1.00;
  int min_low_clearance_hits = 2;
  bool trigger_by_narrow_walls = true;
};

/// Inspect a Nav2 path in odom frame ahead of `robot_odom` to decide whether the path enters
/// a narrow corridor (width <= max_narrow_corridor_width_m) or a low-clearance overhead zone.
PathTunnelTrigger detectTunnelAlongPath(
  const std::vector<Point2D> & path_odom, const Point2D & robot_odom,
  const std::vector<Point2D> & obstacle_pts, const TunnelEstimatorParams & est_params,
  const PathTriggerParams & trig_params = PathTriggerParams{},
  const std::function<bool(const Point2D &)> & is_low_clearance = nullptr);

/// 1D C^1-smooth square-root deceleration profile + velocity-damping PD controller.
/// Drives `err_m = target - current` to zero with physical deceleration limit `max_decel_m_s2`
/// (linear kp*err inside a_dec/kp^2, sqrt(2*a_dec*(|e|-e_lin/2)) outside) minus `kd * meas_vel_m_s`.
/// Set `max_decel_m_s2 <= 0` for pure linear PD; set `kd <= 0` for pure P/sqrt.
double computeSqrtDampedVelocity1D(
  double err_m, double meas_vel_m_s, double kp, double kd,
  double max_decel_m_s2, double max_speed_m_s);

/// Apply a static-friction breakaway floor ONLY when the controller commands motion toward the
/// target (err * v_cmd >= 0) AND the measured velocity toward the target is genuinely creeping or
/// stalled (< max_creep_speed). Never overwrites or sign-flips active D-term counter-braking.
double applyBreakawayFloor1D(
  double err, double v_cmd, double meas_vel, double floor_speed,
  double min_err, double max_creep_speed = 0.08);

/// Compute map/odom-frame velocity along `axis_heading_rad` plus bounded centering lateral PD
/// (optionally damped by measured lateral velocity `lateral_vel_m_s` and sqrt-decelerated).
Vec2D computeCenteredTraverseVelocity(
  double axis_heading_rad, double lateral_offset_m, double forward_speed, double lateral_kp,
  double max_lateral_speed, double lateral_kd = 0.0, double lateral_vel_m_s = 0.0,
  double lateral_max_decel = 0.0);

struct GoalTrimParams
{
  uint8_t unsafe_cost_threshold = 253;  // nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE
  double end_check_window_m = 0.10;     // check final 0.10 m of path for unsafe goal placement
  double max_trim_distance_m = 0.70;    // refuse to trim deep corridor goals (> 0.70 m)
  double safety_margin_m = 0.08;        // extra backoff outside inscribed edge
};

struct GoalTrimResult
{
  bool trimmed = false;
  size_t new_size = 0;
  double trimmed_dist_m = 0.0;
};

/// Trim the tail of a path whose final goal falls inside local_costmap's spinning inscribed
/// obstacle ring (e.g. the 0.24..0.48 m gap between global and local robot_radius near walls
/// and tunnel mouths when NOT crossing a tunnel).
/// `cost_query` returns the raw Nav2 cost (0..255) in costmap frame, or std::nullopt if out of
/// bounds. Unknown cost (255) is treated as non-blocking.
GoalTrimResult trimUnsafeGoalTail(
  const std::vector<Point2D> & path_costmap,
  const std::function<std::optional<uint8_t>(const Point2D &)> & cost_query,
  const GoalTrimParams & params = GoalTrimParams{});

struct GoalClampResult
{
  bool clamped = false;
  Point2D goal{0.0, 0.0};
};

/// Validate approach-trigger geometry: blocks premature 90-deg blind-corner triggers
/// (`stage_dv > 0.65 m` far / `0.80 m` close), while allowing well-aligned straight-ahead
/// approaches (`stage_dv <= straight_max_dv_m`) to trigger up to `straight_max_lookahead_m`
/// so Nav2 never drifts into a flanking wall corner right outside the tunnel mouth.
bool isTunnelTriggerGeometryValid(
  double dist_along_path_m, double stage_dv_m,
  double base_max_lookahead_m,
  double straight_max_lookahead_m = 2.50,
  double straight_max_dv_m = 0.40);

struct SingleWallExitClearance
{
  bool single_wall_too_close = false;
  double min_wall_dist_m = 1e9;
  /// Signed lateral error in the same convention as `TRAVERSE` `raw_lat_err`:
  /// positive when left wall is too close (drives robot right), negative when right wall is too close.
  double push_lat_err_m = 0.0;
};

/// Check whether a tunnel exit still has a single-sided flanking/retaining wall closer than
/// `min_safe_clearance_m` (e.g. 0.40 m > local_costmap robot_radius 0.31 m) while the opposite
/// side has already opened up. Prevents handing off to Nav2 inside local_costmap's lethal ring.
SingleWallExitClearance evaluateSingleWallExitClearance(
  const std::vector<Point2D> & wall_pts, const Point2D & robot, double heading_rad,
  double min_safe_clearance_m = 0.40, double target_clearance_m = 0.48);

/// Clamp an out-of-bounds goal along the ray from `start` into `[min_x, max_x] x [min_y, max_y]`
/// inset by `inset_m`. Goals already inside the costmap bounds are returned untouched.
/// Prevents ROS 2 Humble SmacPlanner2D from wrapping out-of-bounds SLAM goals modulo map width.
GoalClampResult clampGoalToBounds(
  const Point2D & start, const Point2D & goal,
  double min_x, double min_y, double max_x, double max_y, double inset_m = 0.25);

struct FrontierSnapParams
{
  uint8_t blocked_cost_threshold = 253;  // 253 INSCRIBED / 254 LETHAL blocked; 255 UNKNOWN allowed
  uint8_t preferred_cost_max = 127;
  double search_radius_m = 3.0;
  double search_step_m = 0.15;
  double min_dist_from_start_m = 0.35;
};

/// When a clamped SLAM frontier goal lands on an inscribed/lethal obstacle (253 or 254),
/// snap it to the best traversable (or unknown) cell within `[x_lo, x_hi] x [y_lo, y_hi]`
/// biasing toward `raw_goal` so the planner routes cleanly around obstacles at the frontier.
Point2D snapFrontierGoalToTraversable(
  const Point2D & start, const Point2D & raw_goal, const Point2D & clamped_goal,
  double x_lo, double y_lo, double x_hi, double y_hi,
  const std::function<std::optional<uint8_t>(const Point2D &)> & cost_query,
  const FrontierSnapParams & params = FrontierSnapParams{});

struct LowerPostureInputs
{
  bool conservative_bottom_first = false;
  bool middle_stalled_this_traverse = false;
  bool tried_middle_this_traverse = false;
  bool has_live_lc = false;
  bool using_static_tunnel_mask = false;
  bool has_lidar_odom = false;
  double robot_tilt_rad = 0.0;
  int medium_low = 0;
  int ultra_low = 0;
  int stall_unstick_count = 0;
};

/// Select initial lowered lifter posture before entering a low overhead beam:
/// returns 1 (BOTTOM) or 2 (MIDDLE).
/// When `conservative_bottom_first` is true, always prefers BOTTOM initially so real
/// dual-LiDAR self-occlusion at TOP height cannot misclassify a 0.253-0.259 m beam as
/// medium-low and bump the turret/barrel at MIDDLE height (~0.264 m). Only selects MIDDLE
/// after a prior BOTTOM unstick on the same traverse (or via proactive ramp-crest lift).
uint8_t selectLoweredLifterPosture(const LowerPostureInputs & in);

struct ProactiveMiddleInputs
{
  bool allow_downhill_crest_lift = false;
  bool has_live_lc = false;
  bool tried_middle_this_traverse = false;
  bool middle_stalled_this_traverse = false;
  /// Signed slope sin(theta) along locked tunnel heading (>0 uphill, <0 downhill).
  double climb_sin = 0.0;
  int ahead_med = 0;
  int ahead_ultra = 0;
  int roof_med = 0;
  int roof_ultra = 0;
};

/// Decide whether a robot currently traversing at BOTTOM (where the primary LiDAR sits below
/// low beams and measures true beam underside unobstructed) should proactively lift to MIDDLE
/// on a steep ramp to prevent convex-crest belly stalling without risking low-beam collision.
bool shouldProactivelyLiftBottomToMiddle(const ProactiveMiddleInputs & in);

struct UnstickMiddleInputs
{
  bool has_lidar_odom = false;
  bool has_live_lc = false;
  bool tried_middle_this_traverse = false;
  bool middle_stalled_this_traverse = false;
  double robot_tilt_rad = 0.0;
  int roof_med = 0;
  int roof_ultra = 0;
  int ahead_med = 0;
  int ahead_ultra = 0;
};

/// Decide whether a robot stalled at BOTTOM during TRAVERSE may safely lift to MIDDLE for
/// extra belly clearance. Strictly requires genuine ramp tilt (>= 4.0 deg) AND non-ultra-low
/// roof clearance so flat-ground side-wall snags NEVER lift the turret into an overhead beam!
bool shouldUnstickLiftBottomToMiddle(const UnstickMiddleInputs & in);

struct OffCenterApproachInputs
{
  bool est_valid = false;
  double lateral_offset_m = 0.0;
  double left_wall_dist_m = 0.0;
  double right_wall_dist_m = 0.0;
  bool spin_zone_blocked = false;
  bool overhead_low_at_robot = false;
  bool stage_los_clear = true;
  double offcenter_thresh_m = 0.12;
};

/// Decide whether an off-center bilateral corridor lock should route through APPROACH_DOORWAY
/// onto the centerline staging point instead of either bypassing directly into ALIGN_TUNNEL
/// or aborting via BACK_OUT. Allows routing even when brushing ONE outer flank wall
/// (`spin_zone_blocked`) provided the centerline side is wide open (>= 0.45 m), overhead is
/// clear, and line-of-sight to the centerline stage is unobstructed.
bool shouldRouteOffCenterToApproach(const OffCenterApproachInputs & in);

/// Check whether the straight segment from `a` to `b` in odom frame is free of wall obstacles
/// (ignoring immediate robot self-vicinity < 0.35 m and endpoint margin 0.15 m).
bool hasClearSegmentOdom(
  const Point2D & a, const Point2D & b, const std::vector<Point2D> & wall_pts,
  double clearance_half_width_m = 0.18, int min_block_points = 3);

/// Refine a plan-seeded DoorwayEstimate using connected static tunnel-mask component points in
/// odom frame (PCA axis snap within max_pca_snap_deg, lateral centering) and physical 3D
/// bilateral jamb walls (clamped to +-4 cm when mask-centered, +-25 cm otherwise).
/// Returns true if static mask PCA centered the doorway.
bool refineDoorwayWithMaskPointsAndJambs(
  DoorwayEstimate & dw, const std::vector<Point2D> & mask_comp_pts_odom,
  double mask_resolution_m, const std::vector<Point2D> & wall_pts,
  double max_pca_snap_deg = 42.0);

/// Gravity-compensated uphill feedforward speed along a tunnel ramp.
/// When `climb_sin >= min_climb_sin` (~2.3 deg uphill), raises cruise command smoothly up to
/// `max_speed_m_s` so drive P-loop droop does not stall on 18+ deg competition ramps.
double computeUphillFeedforwardSpeed(
  double base_speed_m_s, double climb_sin, double max_speed_m_s = 2.30,
  double slope_gain = 4.8, double min_climb_sin = 0.04);

struct PlanReversalResult
{
  bool reversed = false;
  bool goal_changed = false;
  double alignment_dot = 1.0;
  int reversal_ticks = 0;
  Point2D goal_odom{0.0, 0.0};
};

/// Evaluate whether a newly received global path (in odom frame) asks the robot to reverse out
/// of the currently locked tunnel axis (`locked_axis_rad`).
/// - Immediate reversal when the path's final goal shifted > `goal_shift_thresh_m` AND the local
///   path direction points opposite (`dot < dot_thresh`).
/// - Debounced reversal (`confirm_ticks`) when the goal stayed put, rejecting 1-tick planner
///   flicker inside narrow tunnels.
PlanReversalResult evaluatePlanReversal(
  const std::vector<Point2D> & path_odom, const Point2D & robot_odom, double locked_axis_rad,
  const Point2D & prev_goal_odom, bool has_prev_goal, int prev_reversal_ticks,
  int confirm_ticks = 4, double goal_shift_thresh_m = 0.50, double dot_thresh = -0.35);

/// Circular exponential moving average filter for angular offsets (handles ±pi smoothly).
class CircularOffsetFilter
{
public:
  explicit CircularOffsetFilter(double alpha = 0.2);

  void reset();
  double update(double measured_offset_rad);
  bool initialized() const { return initialized_; }
  double value() const;

private:
  double alpha_ = 0.2;
  bool initialized_ = false;
  double ema_cos_ = 1.0;
  double ema_sin_ = 0.0;
};

}  // namespace tunnel_align

#endif  // TUNNEL_ALIGN__TUNNEL_GEOMETRY_HPP_
