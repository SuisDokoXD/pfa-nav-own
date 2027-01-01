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

#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__PURSUIT_GEOMETRY_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__PURSUIT_GEOMETRY_HPP_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace pb_omni_pid_pursuit_controller
{

struct Point2D
{
  double x = 0.0;
  double y = 0.0;
};

struct LookaheadParams
{
  double lookahead_dist = 0.5;
  double max_chord_deviation = 0.06;
  bool use_interpolation = true;
  bool use_costmap_los_clamp = true;
  uint8_t los_cost_threshold = 253;
  uint8_t inscribed_cost = 253;
  double los_step_size = 0.05;
};

struct LookaheadResult
{
  Point2D point;
  size_t segment_index = 0;
  double arc_length = 0.0;
  double max_chord_deviation = 0.0;
  bool clamped_by_chord = false;
  bool clamped_by_los = false;
};

struct CrossTrackResult
{
  Point2D projection;
  Point2D perpendicular_error;
  Point2D tangent;
  double distance = 0.0;
  double arc_length = 0.0;
};

struct CurvatureResult
{
  double curvature = 0.0;
  Point2D backward_point;
  Point2D forward_point;
};

using CostQuery = std::function<std::optional<uint8_t>(const Point2D &)>;

/// Compute cumulative arc lengths along a 2D polyline.
std::vector<double> computeCumulativeArcLengths(const std::vector<Point2D> & path);

/// Sample a point on a 2D polyline at a target cumulative arc length.
Point2D samplePointAtArcLength(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative_arc_lengths,
  double target_arc_length);

/// Perpendicular distance from point p to finite segment [a, b].
double pointToSegmentDistance(const Point2D & p, const Point2D & a, const Point2D & b);

/// Maximum perpendicular deviation of intermediate path points path[0..end_idx]
/// from the chord connecting path[0] to candidate.
double computeMaxChordDeviation(
  const std::vector<Point2D> & path, size_t end_idx, const Point2D & candidate);

/// Check whether straight segment origin(0,0)->target avoids high-cost/inscribed cells
/// in local costmap when advancing the lookahead carrot.
bool isSegmentSafeForLookahead(
  const Point2D & target, const CostQuery & cost_query, uint8_t los_cost_threshold,
  uint8_t inscribed_cost, double step_size);

/// Check whether straight segment a->b enters an inscribed/lethal obstacle cell.
/// If robot_is_at_a is true and the start cell is already >= inscribed_cost,
/// allows a short 1-2 step escape toward strictly lower cost.
bool isSegmentInCollision(
  const Point2D & a, const Point2D & b, const CostQuery & cost_query, uint8_t inscribed_cost,
  double step_size, bool robot_is_at_a = false);

/// Select lookahead carrot point in robot frame (origin = robot), walking sequentially
/// along the path and clamping by lookahead distance, max chord deviation, and optional LOS cost.
LookaheadResult selectClampedLookaheadPoint(
  const std::vector<Point2D> & path, const LookaheadParams & params,
  const CostQuery & cost_query = nullptr);

/// Compute perpendicular cross-track correction vector from robot origin (0,0)
/// to the closest point on the forward prefix of the path.
CrossTrackResult computeCrossTrackVector(
  const std::vector<Point2D> & path, double max_search_arc_length = 1.0);

/// Compute 3-point circumcircle curvature at a given true arc length along the path.
CurvatureResult computeArcLengthCurvature(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative_arc_lengths,
  double center_arc_length, double backward_dist, double forward_dist);

/// Smooth and rate-limit nominal lookahead distance to reject odometry velocity spikes.
double smoothLookaheadDistance(
  double raw_lookahead_dist, double prev_lookahead_dist, double alpha, double max_rate,
  double dt, double min_dist, double max_dist);

struct LookaheadVelocityProfileParams
{
  double max_vel = 1.5;
  double min_vel = 0.25;
  double curvature_min = 0.4;
  double max_lat_accel = 1.6;
  double max_decel = 1.8;
  double horizon_m = 2.5;
  double sample_step_m = 0.12;
  double backward_dist = 0.3;
  double forward_dist = 0.7;
  double brake_lead_dist_m = 0.0;
  double brake_lead_time_sec = 0.0;
  double current_speed = 0.0;
  bool enforce_end_stop = false;
  double goal_max_decel = 1.8;
  double end_vel = 0.25;
  double goal_stop_margin_m = 0.0;
};

/// Compute smooth backward-integrated velocity ceiling at the robot's current position along the
/// forward path horizon so the robot brakes smoothly BEFORE sharp turns instead of overshooting.
double computeLookaheadVelocityLimit(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative_arc_lengths,
  const LookaheadVelocityProfileParams & params);

struct ActiveReverseBrakeParams
{
  bool enabled = false;
  double kp = 2.5;
  double overspeed_deadband = 0.20;
  double min_meas_speed = 0.25;
  double max_reverse_vel = 3.5;
  double max_total_vel = 6.0;
};

/// Apply active reverse counter-braking opposite to actual motion when measured speed exceeds
/// the desired forward velocity along the direction of travel.
Point2D applyActiveReverseBraking(
  const Point2D & v_des, const Point2D & v_meas,
  const ActiveReverseBrakeParams & params);

struct SoftRepulsionParams
{
  double sample_radius_m = 0.36;
  uint8_t cost_threshold = 120;
  uint8_t inscribed_cost = 253;
  double gain = 0.40;
  double max_vel = 0.35;
};

/// Compute bounded smooth lateral repulsion velocity in robot frame from local costmap inflation
/// gradient (returns zero in open space and cancels symmetrically in centered corridors).
Point2D computeSoftCostmapRepulsion(
  const CostQuery & cost_query, const SoftRepulsionParams & params);

/// Smoothly taper soft costmap repulsion to 0 as the robot approaches the final goal
/// (eliminates GNRON potential-field local minima near wall-adjacent goals while preserving
/// full open-field dynamic avoidance during cruising).
double computeGoalProximityRepulsionScale(
  double remaining_goal_dist_m, double fade_start_m = 0.90, double fade_end_m = 0.25);

struct OpenFieldDetourParams
{
  double probe_dist_m = 0.60;
  double short_probe_dist_m = 0.35;
  double step_size_m = 0.05;
  uint8_t inscribed_cost = 253;
  double max_detour_speed = 0.95;
  double max_evade_speed = 0.55;
  double side_hysteresis_penalty = 0.18;
};

struct OpenFieldDetourResult
{
  bool found = false;
  bool evasive_retreat = false;
  int side_sign = 0;  // +1 left, -1 right, 0 straight/reverse
  Point2D vel{0.0, 0.0};
};

/// Select a verified collision-free omnidirectional tangential sidestep (or evasive retreat)
/// velocity in robot frame when the nominal pursuit segment is blocked by a dynamic obstacle.
OpenFieldDetourResult selectOpenFieldDetourVelocity(
  double desired_heading_rad, double desired_speed, int prev_side_sign,
  const CostQuery & cost_query, const OpenFieldDetourParams & params = OpenFieldDetourParams{});

/// Shift a robot-frame path by -lead_offset (predicting robot forward by +lead_offset to
/// compensate odometry pose latency) and prune passed waypoints ahead of the predicted origin
/// using a bounded arc-length search so tight parallel lanes/hairpins are never skipped.
std::vector<Point2D> shiftAndPrunePathForPoseLead(
  const std::vector<Point2D> & path, const Point2D & lead_offset,
  double max_lead_dist_m = 0.80);

}  // namespace pb_omni_pid_pursuit_controller

#endif  // PB_OMNI_PID_PURSUIT_CONTROLLER__PURSUIT_GEOMETRY_HPP_
