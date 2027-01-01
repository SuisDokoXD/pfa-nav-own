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

#include "pb_omni_pid_pursuit_controller/tunnel_assist_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <utility>

#include "nav2_util/node_utils.hpp"

namespace pb_omni_pid_pursuit_controller
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

template<typename T>
T declareAndGetParam(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & full_name,
  const T & default_val)
{
  nav2_util::declare_parameter_if_not_declared(node, full_name, rclcpp::ParameterValue(default_val));
  T val = default_val;
  node->get_parameter(full_name, val);
  return val;
}

}  // namespace

const char * tunnelStateName(TunnelState s)
{
  switch (s) {
    case TunnelState::OPEN_FIELD: return "OPEN_FIELD";
    case TunnelState::PRE_ALIGN_APPROACH: return "PRE_ALIGN_APPROACH";
    case TunnelState::ENTRY_GATE: return "ENTRY_GATE";
    case TunnelState::CORRIDOR_TRAVERSE: return "CORRIDOR_TRAVERSE";
    case TunnelState::CORRIDOR_BACK_OUT: return "CORRIDOR_BACK_OUT";
    case TunnelState::EXIT_RESTORE: return "EXIT_RESTORE";
  }
  return "UNKNOWN";
}

WatchdogSafetyAction evaluateIdleWatchdogSafety(const WatchdogSafetyInputs & in)
{
  WatchdogSafetyAction act;
  const bool lowered = in.enable_lifter_control && in.lifter_valid &&
                       (in.lifter_pos == 1 || in.lifter_pos == 2);
  const bool in_tunnel_state = (in.state != TunnelState::OPEN_FIELD);

  if (!in_tunnel_state && !in.align_active) {
    // Normal open-field idle: never spam forced TOP raises (lets bench/manual lowering stay put);
    // pause spin if squeezed into walls/beam externally, and restore spin once clear.
    if (in.overhead_low || in.spin_zone_blocked) {
      act.hold_stop_spin = true;
    } else if (in.open_field_spin_paused) {
      act.resume_open_field_spin = true;
    }
    return act;
  }

  // Never raise under an overhead beam, and never resume spin inside a tight gap.
  if (in.overhead_low) {
    act.hold_stop_spin = true;
    act.keep_align_locked = in.align_active;
    act.command_raise_top = false;
    act.release_to_open_field = false;
    return act;
  }

  if (lowered) {
    act.hold_stop_spin = true;
    act.keep_align_locked = in.align_active;
    act.command_raise_top = true;
    act.release_to_open_field = false;
    return act;
  }

  if (in.enable_lifter_control && in.lifter_valid && !in.lifter_stationary) {
    act.hold_stop_spin = true;
    act.keep_align_locked = in.align_active;
    return act;
  }

  if (in.spin_zone_blocked) {
    act.hold_stop_spin = true;
    act.keep_align_locked = in.align_active;
    return act;
  }

  // Overhead is clear, lifter is stationary at TOP, and spin box is clear -> safe to restore!
  act.release_to_open_field = true;
  return act;
}

bool evaluateOverheadBlockedForRaise(
  const RaiseOverheadInputs & in, RaiseOverheadState & state)
{
  const bool live_3d_base_ready =
    in.use_live_3d_raise_clearance &&
    in.using_static_mask &&
    in.has_fresh_live_3d &&
    in.saw_live_3d_beam;
  const bool lowered_now = in.lifter_valid && (in.lifter_pos == 1 || in.lifter_pos == 2);

  // Once live 3D has already approved raising past an over-painted static mask rim, keep
  // honoring live 3D even after lifter reaches TOP (pos == 0) until either the robot exits
  // the mask rim (!mask_overhead) or live 3D detects a real overhead beam again.
  if (state.live_3d_cleared_mask_rim) {
    if (!live_3d_base_ready || in.live_3d_overhead) {
      state.live_3d_cleared_mask_rim = false;
      state.live_clear_timer_active = false;
      return in.mask_overhead || (live_3d_base_ready && in.live_3d_overhead);
    }
    if (!in.mask_overhead) {
      state.live_3d_cleared_mask_rim = false;
      state.live_clear_timer_active = false;
      return false;
    }
    return false;
  }

  if (!live_3d_base_ready || !lowered_now) {
    state.live_clear_timer_active = false;
    return in.mask_overhead;
  }

  if (in.live_3d_overhead) {
    state.live_clear_timer_active = false;
    return true;
  }

  if (!in.mask_overhead) {
    state.live_clear_timer_active = false;
    return false;
  }

  if (!state.live_clear_timer_active) {
    state.live_clear_timer_active = true;
    state.live_clear_start_sec = in.now_sec;
  }
  if ((in.now_sec - state.live_clear_start_sec) >= std::max(0.0, in.clear_confirm_sec)) {
    state.live_3d_cleared_mask_rim = true;
    return false;
  }
  return true;
}

bool shouldAcceptMidTunnelPlanReversal(bool goal_changed, bool front_blocked_active)
{
  return goal_changed || front_blocked_active;
}

bool shouldReleaseTraverseOnDivergedGoal(
  bool goal_diverged,
  bool eligible_for_exit,
  BeamPhase beam_phase,
  bool walls_valid,
  double past_mouth_s)
{
  return goal_diverged && eligible_for_exit && !walls_valid &&
         (beam_phase == BeamPhase::PAST_BEAM || past_mouth_s >= 0.80);
}

std::vector<tunnel_align::Point2D> filterBlockedObstaclePointsOutsideRobot(
  const std::vector<tunnel_align::Point2D> & pts,
  const tunnel_align::Point2D & robot_odom,
  double min_robot_clearance_m)
{
  if (min_robot_clearance_m <= 0.0 ||
      !std::isfinite(robot_odom.x) || !std::isfinite(robot_odom.y))
  {
    return pts;
  }
  const double min_r2 = min_robot_clearance_m * min_robot_clearance_m;
  std::vector<tunnel_align::Point2D> filtered;
  filtered.reserve(pts.size());
  for (const auto & p : pts) {
    const double dx = p.x - robot_odom.x;
    const double dy = p.y - robot_odom.y;
    if (dx * dx + dy * dy >= min_r2) {
      filtered.push_back(p);
    }
  }
  return filtered;
}

void BlockedTunnelRegistry::recordBlockedTunnel(
  double x, double y, double axis_rad, double now_sec, double ttl_sec,
  double merge_radius_m)
{
  pruneExpired(now_sec);
  if (ttl_sec <= 0.0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(axis_rad)) {
    return;
  }
  const double expire_sec = now_sec + ttl_sec;
  const double merge_r2 = merge_radius_m * merge_radius_m;
  for (auto & e : entries_) {
    const double dx = e.x - x;
    const double dy = e.y - y;
    if (dx * dx + dy * dy <= merge_r2) {
      e.x = x;
      e.y = y;
      e.axis_rad = axis_rad;
      e.expire_sec = std::max(e.expire_sec, expire_sec);
      return;
    }
  }
  if (entries_.size() >= 8U) {
    // Drop the entry closest to expiring.
    auto oldest = std::min_element(
      entries_.begin(), entries_.end(),
      [](const BlockedTunnelEntry & a, const BlockedTunnelEntry & b) {
        return a.expire_sec < b.expire_sec;
      });
    *oldest = BlockedTunnelEntry{x, y, axis_rad, expire_sec};
  } else {
    entries_.push_back(BlockedTunnelEntry{x, y, axis_rad, expire_sec});
  }
}

size_t BlockedTunnelRegistry::pruneExpired(double now_sec)
{
  const size_t before = entries_.size();
  entries_.erase(
    std::remove_if(
      entries_.begin(), entries_.end(),
      [now_sec](const BlockedTunnelEntry & e) { return now_sec >= e.expire_sec; }),
    entries_.end());
  return before - entries_.size();
}

std::vector<tunnel_align::Point2D> BlockedTunnelRegistry::generateObstaclePoints(
  double now_sec,
  double half_length_m,
  double half_width_m,
  double spacing_m)
{
  pruneExpired(now_sec);
  std::vector<tunnel_align::Point2D> pts;
  if (entries_.empty() || spacing_m <= 1e-3 || half_length_m < 0.0 || half_width_m < 0.0) {
    return pts;
  }
  const int nu = static_cast<int>(std::floor((2.0 * half_length_m) / spacing_m + 1e-6)) + 1;
  const int nv = static_cast<int>(std::floor((2.0 * half_width_m) / spacing_m + 1e-6)) + 1;
  pts.reserve(entries_.size() * static_cast<size_t>(nu * nv));

  for (const auto & e : entries_) {
    const double c = std::cos(e.axis_rad);
    const double s = std::sin(e.axis_rad);
    for (int iu = 0; iu < nu; ++iu) {
      const double u = -half_length_m + static_cast<double>(iu) * spacing_m;
      for (int iv = 0; iv < nv; ++iv) {
        const double v = -half_width_m + static_cast<double>(iv) * spacing_m;
        pts.push_back(tunnel_align::Point2D{
          e.x + u * c - v * s,
          e.y + u * s + v * c});
      }
    }
  }
  return pts;
}

int computeTunnelTriggerConfirmTicks(
  int base_confirm_ticks,
  bool has_mask_anchor,
  double dist_along_path_m,
  double stage_dv_m,
  bool by_low_clearance,
  double corridor_width_m)
{
  const int req = std::max(1, base_confirm_ticks);
  if (has_mask_anchor) {
    if (dist_along_path_m <= 0.75) {
      return 1;
    }
    if (dist_along_path_m <= 1.35) {
      return std::min(req, 2);
    }
    return req;
  }
  const bool narrow_or_beam =
    by_low_clearance || (corridor_width_m > 0.1 && corridor_width_m <= 0.86);
  if (narrow_or_beam && std::abs(stage_dv_m) <= 0.30) {
    if (dist_along_path_m <= 0.60) {
      return 1;
    }
    if (dist_along_path_m <= 0.90) {
      return std::min(req, 2);
    }
  }
  return req;
}

double computePreAlignBeamLookaheadM(bool doorway_mask_centered, double climb_sin)
{
  if (doorway_mask_centered) {
    return 1.65;
  }
  return (climb_sin > 0.04) ? 1.15 : 2.00;
}

bool hasBilateralWallsForUnmaskedLowClearance(
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const tunnel_align::Point2D & center_odom,
  double heading_rad,
  const tunnel_align::TunnelEstimatorParams & base_est)
{
  if (wall_pts.empty()) {
    return false;
  }
  tunnel_align::TunnelEstimatorParams est = base_est;
  est.roi_min_x = -0.80;
  est.roi_max_x = 1.60;
  est.min_corridor_width = 0.45;
  est.max_corridor_width = 1.45;
  est.min_slices_per_side = 2;
  est.min_wall_length = 0.25;
  est.min_bilateral_overlap = 0.20;
  const auto est_res =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, center_odom, heading_rad, est);
  if (est_res.valid) {
    return true;
  }

  // Fallback bilateral jamb/pillar check for short gantry arches (~0.35 m deep).
  const double ch = std::cos(heading_rad);
  const double sh = std::sin(heading_rad);
  int left_cnt = 0;
  int right_cnt = 0;
  double min_left_v = std::numeric_limits<double>::infinity();
  double max_right_v = -std::numeric_limits<double>::infinity();
  for (const auto & p : wall_pts) {
    const double dx = p.x - center_odom.x;
    const double dy = p.y - center_odom.y;
    const double u = dx * ch + dy * sh;
    if (u < -0.60 || u > 1.30) {
      continue;
    }
    const double v = -dx * sh + dy * ch;
    if (v >= 0.30 && v <= 0.90) {
      ++left_cnt;
      if (v < min_left_v) {
        min_left_v = v;
      }
    } else if (v <= -0.30 && v >= -0.90) {
      ++right_cnt;
      if (v > max_right_v) {
        max_right_v = v;
      }
    }
  }
  if (left_cnt >= 3 && right_cnt >= 3) {
    const double gap = min_left_v - max_right_v;
    return gap >= 0.50 && gap <= 1.45;
  }
  return false;
}

double computeEntryGateBeamLookaheadM(double climb_sin)
{
  return (climb_sin > 0.04) ? 0.95 : 2.15;
}

bool shouldPublishTraverseAheadHint(
  BeamPhase beam_phase,
  bool eligible_for_exit,
  bool walls_valid,
  bool single_wall_too_close,
  double corridor_open_dist_m,
  double exit_clear_distance_m)
{
  const double early_release_dist = std::min(0.25, 0.5 * std::max(0.0, exit_clear_distance_m));
  const bool cleanly_exiting_open =
    (beam_phase == BeamPhase::PAST_BEAM) && eligible_for_exit &&
    !walls_valid && !single_wall_too_close &&
    (corridor_open_dist_m >= early_release_dist);
  return !cleanly_exiting_open;
}

TraverseLateralResult selectTraverseLateralError(const TraverseLateralInputs & in)
{
  TraverseLateralResult res;
  const bool tight_bilateral =
    in.est_valid &&
    (in.est_corridor_width_m <= 0.94) &&
    (in.est_bilateral_overlap_m >= 0.30);
  const bool allow_single_wall_exit =
    in.single_wall_too_close &&
    (in.beam_phase == BeamPhase::PAST_BEAM) &&
    !in.overhead_now && !in.beam_immediately_ahead;

  if (in.doorway_mask_centered) {
    const bool in_masked_tunnel =
      (in.beam_phase != BeamPhase::PAST_BEAM) ||
      in.overhead_now || in.beam_immediately_ahead ||
      (in.past_mouth_s < 0.35);
    if (in_masked_tunnel) {
      if (tight_bilateral &&
          std::abs(in.est_lateral_offset_m - in.mask_lat_err_m) <= in.max_wall_vs_mask_diff_m)
      {
        res.valid = true;
        res.lat_err_m = in.est_lateral_offset_m;
        return res;
      }
      res.valid = true;
      res.lat_err_m = in.mask_lat_err_m;
      return res;
    }
    // Past masked beam: adopt only tight walls agreeing closely with mask, else guarded exit push
    if (tight_bilateral &&
        std::abs(in.est_lateral_offset_m - in.mask_lat_err_m) <= 0.12)
    {
      res.valid = true;
      res.lat_err_m = in.est_lateral_offset_m;
      return res;
    }
    if (allow_single_wall_exit) {
      res.valid = true;
      res.lat_err_m = std::clamp(in.single_wall_push_lat_err_m, -0.14, 0.14);
      return res;
    }
    return res;
  }

  // Unmasked mode (e.g. online SLAM): reject wide outer-wall jumps while inside tunnel/beam
  if (in.est_valid && (in.past_mouth_s >= -0.10 || in.est_corridor_width_m <= 0.92)) {
    const bool wide_wall_jump =
      (in.est_corridor_width_m > 0.96) &&
      (std::abs(in.est_lateral_offset_m - in.mask_lat_err_m) > 0.12);
    if (wide_wall_jump && (in.overhead_now || in.beam_immediately_ahead || in.past_mouth_s < 0.35)) {
      res.valid = true;
      res.lat_err_m = in.mask_lat_err_m;
      return res;
    }
    res.valid = true;
    res.lat_err_m = in.est_lateral_offset_m;
    return res;
  }
  if (in.past_mouth_s < 0.20) {
    res.valid = true;
    res.lat_err_m = in.mask_lat_err_m;
    return res;
  }
  if (allow_single_wall_exit) {
    res.valid = true;
    res.lat_err_m = std::clamp(in.single_wall_push_lat_err_m, -0.14, 0.14);
    return res;
  }
  return res;
}

bool shouldReleaseTraverseNearOrPastGoal(
  bool has_locked_goal,
  const tunnel_align::Point2D & robot_odom,
  const tunnel_align::Point2D & locked_goal_odom,
  double locked_axis_rad,
  bool eligible_for_exit,
  BeamPhase beam_phase,
  bool walls_valid,
  double past_mouth_s,
  double goal_release_ahead_m)
{
  if (!has_locked_goal || !eligible_for_exit || walls_valid) {
    return false;
  }
  if (beam_phase != BeamPhase::PAST_BEAM && past_mouth_s < 0.80) {
    return false;
  }
  const double c_ax = std::cos(locked_axis_rad);
  const double s_ax = std::sin(locked_axis_rad);
  const double dx = locked_goal_odom.x - robot_odom.x;
  const double dy = locked_goal_odom.y - robot_odom.y;
  const double goal_ahead_s = dx * c_ax + dy * s_ax;
  if (goal_ahead_s <= goal_release_ahead_m) {
    return true;
  }
  const double goal_dist = std::hypot(dx, dy);
  return (goal_dist >= 0.15) && ((goal_ahead_s / goal_dist) < 0.35);
}

void updateTraverseBeamPhase(
  bool overhead_now,
  bool beam_under_or_near,
  bool beam_immediately_ahead,
  bool beam_ahead_for_raise,
  double traveled_m,
  BeamPhase & beam_phase,
  double & last_beam_s,
  double past_beam_hysteresis_m)
{
  if (overhead_now || beam_under_or_near) {
    beam_phase = BeamPhase::UNDER_BEAM;
    last_beam_s = traveled_m;
  } else if (beam_phase == BeamPhase::UNDER_BEAM &&
             !beam_immediately_ahead && !beam_ahead_for_raise &&
             (traveled_m - last_beam_s) >= std::max(0.0, past_beam_hysteresis_m))
  {
    beam_phase = BeamPhase::PAST_BEAM;
  }
}

MidTraverseLowerAction evaluateMidTraverseLower(
  const MidTraverseLiftInputs & in, MidTraverseLiftFlags & flags)
{
  if (in.lifter_pos == 0 && in.beam_phase != BeamPhase::PAST_BEAM && in.beam_entering) {
    // Always cancel any prior mid_traverse_raise latch so completing this lower NEVER stalls
    // for lifter_timeout_sec inside mid_traverse_raise_wait.
    flags.commanded_top = false;
    const double retry_sec = std::min(1.5, std::max(0.5, 0.4 * in.lifter_timeout_sec));
    const double elapsed = in.now_sec - flags.cmd_time_sec;
    if (!flags.commanded_lower || elapsed >= retry_sec || elapsed < 0.0) {
      flags.commanded_lower = true;
      flags.cmd_time_sec = in.now_sec;
      return MidTraverseLowerAction::COMMAND_LOWER;
    }
    return MidTraverseLowerAction::HOLD_LOWER_PENDING;
  }
  if (in.lifter_pos != 0 || !in.beam_entering) {
    flags.commanded_lower = false;
  }
  return MidTraverseLowerAction::NONE;
}

MidTraverseRaiseAction evaluateMidTraverseRaise(
  const MidTraverseLiftInputs & in, MidTraverseLiftFlags & flags)
{
  if (in.lifter_pos != 0 && in.beam_phase == BeamPhase::PAST_BEAM &&
      !in.overhead_now && !in.beam_immediately_ahead && !in.beam_ahead_for_raise &&
      !flags.commanded_top)
  {
    flags.commanded_top = true;
    flags.commanded_lower = false;
    flags.cmd_time_sec = in.now_sec;
    return MidTraverseRaiseAction::COMMAND_RAISE_TOP;
  }
  const double elapsed = in.now_sec - flags.cmd_time_sec;
  if (flags.commanded_top && in.lifter_pos != 0 && in.stop_for_mid_traverse_raise &&
      elapsed >= 0.0 && elapsed < in.lifter_timeout_sec)
  {
    return MidTraverseRaiseAction::HOLD_RAISE_WAIT;
  }
  return MidTraverseRaiseAction::NONE;
}

bool refineLockedTunnelAxis(
  double & locked_axis_rad,
  const tunnel_align::TunnelEstimate & est,
  bool has_static_mask,
  bool in_traverse,
  bool past_beam,
  double max_unmasked_entry_shift_deg)
{
  if (!est.valid) {
    return false;
  }
  const double d_ang = tunnel_align::normalizeAngleRad(est.axis_heading_rad - locked_axis_rad);
  const double abs_deg = std::abs(d_ang) * 180.0 / kPi;

  if (in_traverse) {
    if (has_static_mask || past_beam) {
      return false;
    }
    if (est.corridor_width_m > 0.98 || est.bilateral_overlap_m < 0.45 || abs_deg > 18.0) {
      return false;
    }
    constexpr double kMaxStepRad = 1.5 * kPi / 180.0;
    const double step = std::clamp(0.12 * d_ang, -kMaxStepRad, kMaxStepRad);
    locked_axis_rad = tunnel_align::normalizeAngleRad(locked_axis_rad + step);
    return true;
  }

  const double max_shift_deg = has_static_mask ? 3.5 : max_unmasked_entry_shift_deg;
  if (abs_deg <= max_shift_deg) {
    locked_axis_rad = tunnel_align::normalizeAngleRad(locked_axis_rad + 0.35 * d_ang);
    return true;
  }
  return false;
}

bool refineUnmaskedDoorwayCenter(
  tunnel_align::Point2D & doorway_center_odom,
  const tunnel_align::Point2D & robot_odom,
  double locked_axis_rad,
  const tunnel_align::TunnelEstimate & est,
  bool has_static_mask)
{
  if (has_static_mask || !est.valid ||
      est.corridor_width_m > 1.00 || est.bilateral_overlap_m < 0.35)
  {
    return false;
  }
  const double nx = -std::sin(locked_axis_rad);
  const double ny = std::cos(locked_axis_rad);
  const double dw_lat_from_robot =
    (doorway_center_odom.x - robot_odom.x) * nx +
    (doorway_center_odom.y - robot_odom.y) * ny;
  const double delta_lat = -(est.lateral_offset_m + dw_lat_from_robot);
  if (std::abs(delta_lat) > 0.35) {
    return false;
  }
  const double step = std::clamp(0.35 * delta_lat, -0.05, 0.05);
  doorway_center_odom.x += step * nx;
  doorway_center_odom.y += step * ny;
  return true;
}

void TunnelAssistController::loadParameters(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & prefix)
{
  auto p = [&](const std::string & k) { return prefix + "." + k; };

  cfg_.enabled = declareAndGetParam(node, p("enabled"), false);
  if (!cfg_.enabled) {
    return;
  }

  // Perception topics & frames
  cfg_.perception.wall_cloud_topic =
    declareAndGetParam(node, p("wall_cloud_topic"), std::string("clearance_wall_cloud"));
  cfg_.perception.wall_cloud_pre_filtered =
    declareAndGetParam(node, p("wall_cloud_pre_filtered"), true);
  cfg_.perception.low_clearance_map_topic =
    declareAndGetParam(node, p("low_clearance_map_topic"), std::string("low_clearance_map"));
  cfg_.perception.tunnel_mask_topic =
    declareAndGetParam(node, p("tunnel_mask_topic"), std::string("tunnel_mask_map"));
  cfg_.perception.lifter_state_topic =
    declareAndGetParam(node, p("lifter_state_topic"), std::string("lifter_state"));
  cfg_.perception.gimbal_state_topic =
    declareAndGetParam(node, p("gimbal_state_topic"), std::string("gimbal_state"));
  cfg_.perception.gimbal_rel_yaw_topic =
    declareAndGetParam(node, p("gimbal_rel_yaw_topic"), std::string("gimbal_rel_yaw"));
  cfg_.perception.gimbal_rel_yaw_sign =
    declareAndGetParam(node, p("gimbal_rel_yaw_sign"), 1.0);
  cfg_.perception.gimbal_rel_yaw_timeout_sec =
    declareAndGetParam(node, p("gimbal_rel_yaw_timeout_sec"), 0.25);
  cfg_.perception.odom_topic =
    declareAndGetParam(node, p("odom_topic"), std::string("odometry"));
  cfg_.perception.lidar_odom_topic =
    declareAndGetParam(node, p("lidar_odom_topic"), std::string("lidar_odometry"));
  cfg_.perception.odom_frame =
    declareAndGetParam(node, p("odom_frame"), std::string("odom"));
  cfg_.perception.gimbal_frame =
    declareAndGetParam(node, p("gimbal_frame"), std::string("gimbal_yaw"));
  cfg_.perception.chassis_frame =
    declareAndGetParam(node, p("chassis_frame"), std::string("base_footprint"));
  cfg_.perception.wall_z_min_rel = declareAndGetParam(node, p("wall_z_min_rel"), 0.08);
  cfg_.perception.wall_z_max_rel = declareAndGetParam(node, p("wall_z_max_rel"), 0.23);
  cfg_.perception.wall_cloud_decay_sec = declareAndGetParam(node, p("wall_cloud_decay_sec"), 3.0);
  cfg_.perception.front_obstacle_decay_sec =
    declareAndGetParam(node, p("front_obstacle_decay_sec"), 0.5);
  cfg_.perception.wall_voxel_size = declareAndGetParam(node, p("wall_voxel_size"), 0.02);
  cfg_.perception.wall_self_filter_radius =
    declareAndGetParam(node, p("wall_self_filter_radius"), 0.32);
  cfg_.perception.wall_max_range = declareAndGetParam(node, p("wall_max_range"), 5.5);
  cfg_.perception.lidar_z_offset_high = declareAndGetParam(node, p("lidar_z_offset_high"), 0.3003);
  cfg_.perception.lidar_z_offset_low = declareAndGetParam(node, p("lidar_z_offset_low"), 0.2181);
  cfg_.perception.imu_offset_filter_alpha =
    declareAndGetParam(node, p("imu_offset_filter_alpha"), 0.2);

  // Output topics
  cfg_.cmd_spin_topic = declareAndGetParam(node, p("cmd_spin_topic"), std::string("cmd_spin"));
  cfg_.tunnel_align_topic =
    declareAndGetParam(node, p("tunnel_align_topic"), std::string("tunnel_align"));
  cfg_.tunnel_axis_topic =
    declareAndGetParam(node, p("tunnel_axis_topic"), std::string("tunnel_axis_odom_rad"));
  cfg_.lifter_cmd_topic =
    declareAndGetParam(node, p("lifter_cmd_topic"), std::string("lifter_cmd"));
  cfg_.status_topic =
    declareAndGetParam(node, p("status_topic"), std::string("tunnel_align_status"));
  cfg_.marker_topic =
    declareAndGetParam(node, p("marker_topic"), std::string("tunnel_align_markers"));
  cfg_.tunnel_ahead_hint_topic =
    declareAndGetParam(node, p("tunnel_ahead_hint_topic"), std::string("tunnel_ahead_hint"));
  cfg_.blocked_tunnel_topic =
    declareAndGetParam(node, p("blocked_tunnel_topic"), std::string("blocked_tunnel_obstacles"));

  // Firmware alignment contract
  const std::string mode_str =
    declareAndGetParam(node, p("align_angle_mode"), std::string("relative_gimbal"));
  cfg_.align_mode = (mode_str == "imu_world")
    ? tunnel_align::AlignAngleMode::IMU_WORLD
    : tunnel_align::AlignAngleMode::RELATIVE_GIMBAL;
  cfg_.align_angle_sign = declareAndGetParam(node, p("align_angle_sign"), 1.0);
  cfg_.chassis_symmetry_fold = declareAndGetParam(node, p("chassis_symmetry_fold"), 4);

  // Lifter control
  cfg_.enable_lifter_control = declareAndGetParam(node, p("enable_lifter_control"), true);
  cfg_.perception.enable_lifter_control = cfg_.enable_lifter_control;
  cfg_.lifter_lower_only_on_low_clearance =
    declareAndGetParam(node, p("lifter_lower_only_on_low_clearance"), true);
  cfg_.stop_for_mid_traverse_raise =
    declareAndGetParam(node, p("stop_for_mid_traverse_raise"), true);
  cfg_.conservative_lower_posture =
    declareAndGetParam(node, p("conservative_lower_posture"), true);
  cfg_.trigger_only_on_tunnel_mask =
    declareAndGetParam(node, p("trigger_only_on_tunnel_mask"), true);
  cfg_.lifter_timeout_sec = declareAndGetParam(node, p("lifter_timeout_sec"), 4.5);
  cfg_.raise_clearance_radius_m = declareAndGetParam(node, p("raise_clearance_radius_m"), 0.32);
  cfg_.use_live_3d_raise_clearance =
    declareAndGetParam(node, p("use_live_3d_raise_clearance"), true);
  cfg_.live_3d_raise_clear_confirm_sec = std::max(
    0.0, declareAndGetParam(node, p("live_3d_raise_clear_confirm_sec"), 0.25));
  cfg_.mid_traverse_raise_lookahead_m = std::max(
    0.45, declareAndGetParam(node, p("mid_traverse_raise_lookahead_m"), 0.95));

  // Rolling pre-align & approach
  cfg_.rolling_pre_align = declareAndGetParam(node, p("rolling_pre_align"), true);
  cfg_.pre_lower_du_max_m = declareAndGetParam(node, p("pre_lower_du_max_m"), 0.55);
  cfg_.pre_lower_rolling_speed_cap =
    declareAndGetParam(node, p("pre_lower_rolling_speed_cap"), 0.45);
  cfg_.resume_spin_speed = declareAndGetParam(node, p("resume_spin_speed"), 3.14);
  cfg_.align_timeout_sec = declareAndGetParam(node, p("align_timeout_sec"), 4.0);
  cfg_.doorway_stage_dist_m = declareAndGetParam(node, p("doorway_stage_dist_m"), 0.65);
  cfg_.approach_speed = declareAndGetParam(node, p("approach_speed"), 1.00);
  cfg_.approach_kp = declareAndGetParam(node, p("approach_kp"), 2.8);
  cfg_.approach_kd = declareAndGetParam(node, p("approach_kd"), 0.25);
  cfg_.approach_max_decel = declareAndGetParam(node, p("approach_max_decel"), 1.6);
  cfg_.approach_timeout_sec = declareAndGetParam(node, p("approach_timeout_sec"), 8.0);

  // Centered corridor traversal
  cfg_.traverse_speed = declareAndGetParam(node, p("traverse_speed"), 1.25);
  cfg_.traverse_accel_time_sec = declareAndGetParam(node, p("traverse_accel_time_sec"), 0.25);
  cfg_.lateral_kp = declareAndGetParam(node, p("lateral_kp"), 3.6);
  cfg_.lateral_kd = declareAndGetParam(node, p("lateral_kd"), 0.30);
  cfg_.lateral_max_decel = declareAndGetParam(node, p("lateral_max_decel"), 1.8);
  cfg_.max_lateral_speed = declareAndGetParam(node, p("max_lateral_speed"), 0.60);
  cfg_.min_entry_lateral_speed = declareAndGetParam(node, p("min_entry_lateral_speed"), 0.22);
  cfg_.entry_centering_timeout_sec =
    declareAndGetParam(node, p("entry_centering_timeout_sec"), 0.85);
  cfg_.lateral_ema_alpha = declareAndGetParam(node, p("lateral_ema_alpha"), 0.55);
  cfg_.lateral_deadband_m = declareAndGetParam(node, p("lateral_deadband_m"), 0.002);
  cfg_.lateral_entry_tol_m = declareAndGetParam(node, p("lateral_entry_tol_m"), 0.028);
  cfg_.lateral_cruise_slow_m = declareAndGetParam(node, p("lateral_cruise_slow_m"), 0.045);
  cfg_.max_traverse_distance = declareAndGetParam(node, p("max_traverse_distance"), 6.5);
  cfg_.exit_clear_distance = declareAndGetParam(node, p("exit_clear_distance"), 0.50);
  cfg_.post_beam_exit_roi_max_x = declareAndGetParam(node, p("post_beam_exit_roi_max_x"), 1.05);

  // Trigger & abort
  cfg_.path_trigger.min_lookahead_m =
    declareAndGetParam(node, p("auto_trigger_min_lookahead_m"), 0.25);
  cfg_.path_trigger.max_lookahead_m =
    declareAndGetParam(node, p("auto_trigger_max_lookahead_m"), 2.10);
  cfg_.path_trigger.sample_step_m =
    declareAndGetParam(node, p("auto_trigger_sample_step_m"), 0.08);
  cfg_.path_trigger.min_remaining_after_trigger_m =
    declareAndGetParam(node, p("auto_trigger_min_remaining_m"), 0.55);
  cfg_.path_trigger.max_narrow_corridor_width_m =
    declareAndGetParam(node, p("auto_trigger_max_width_m"), 0.86);
  cfg_.path_trigger.min_low_clearance_hits =
    declareAndGetParam(node, p("auto_trigger_min_lc_hits"), 2);
  cfg_.auto_trigger_confirm_ticks =
    declareAndGetParam(node, p("auto_trigger_confirm_ticks"), 4);
  cfg_.plan_reversal_confirm_ticks =
    declareAndGetParam(node, p("plan_reversal_confirm_ticks"), 4);
  cfg_.post_crossing_cooldown_sec =
    declareAndGetParam(node, p("post_crossing_cooldown_sec"), 1.2);
  cfg_.blocked_abort_sec = declareAndGetParam(node, p("blocked_abort_sec"), 2.5);
  cfg_.blocked_clear_resume_sec = declareAndGetParam(node, p("blocked_clear_resume_sec"), 0.40);
  cfg_.back_out_speed = declareAndGetParam(node, p("back_out_speed"), 0.45);
  cfg_.enable_blocked_back_out = declareAndGetParam(node, p("enable_blocked_back_out"), true);
  cfg_.enable_blocked_tunnel_detour =
    declareAndGetParam(node, p("enable_blocked_tunnel_detour"), true);
  cfg_.blocked_tunnel_ttl_sec = declareAndGetParam(node, p("blocked_tunnel_ttl_sec"), 20.0);

  // Corridor estimator params (matched to tunnel_align_params_new_sentry.yaml)
  auto & e = cfg_.estimator;
  e.roi_min_x = declareAndGetParam(node, p("roi_min_x"), -0.7);
  e.roi_max_x = declareAndGetParam(node, p("roi_max_x"), 3.5);
  e.min_half_width = declareAndGetParam(node, p("min_half_width"), 0.05);
  e.max_half_width = declareAndGetParam(node, p("max_half_width"), 0.95);
  e.min_corridor_width = declareAndGetParam(node, p("min_corridor_width"), 0.68);
  e.max_corridor_width = declareAndGetParam(node, p("max_corridor_width"), 1.12);
  e.slice_length = declareAndGetParam(node, p("slice_length"), 0.18);
  e.wall_inlier_band = declareAndGetParam(node, p("wall_inlier_band"), 0.25);
  e.min_slices_per_side = declareAndGetParam(node, p("min_slices_per_side"), 3);
  e.max_heading_correction_deg = declareAndGetParam(node, p("max_heading_correction_deg"), 40.0);
  e.min_elongation_ratio = declareAndGetParam(node, p("min_elongation_ratio"), 2.8);
  e.min_wall_length = declareAndGetParam(node, p("min_wall_length"), 0.42);
  e.min_bilateral_overlap = declareAndGetParam(node, p("min_bilateral_overlap"), 0.35);
  e.max_side_rms = declareAndGetParam(node, p("max_side_rms"), 0.08);
  e.max_side_angle_diff_deg = declareAndGetParam(node, p("max_side_angle_diff_deg"), 16.0);
  e.interior_margin_m = declareAndGetParam(node, p("interior_margin_m"), 0.10);
  e.max_interior_block_points = declareAndGetParam(node, p("max_interior_block_points"), 5);
  e.front_obstacle_min_x = declareAndGetParam(node, p("front_obstacle_min_x"), 0.34);
  e.front_obstacle_check_dist = declareAndGetParam(node, p("front_obstacle_check_dist"), 0.65);
  e.front_obstacle_half_width = declareAndGetParam(node, p("front_obstacle_half_width"), 0.21);
  e.front_obstacle_min_points = declareAndGetParam(node, p("front_obstacle_min_points"), 3);
  e.spin_clear_half_length = declareAndGetParam(node, p("spin_clear_half_length"), 0.42);
  e.spin_clear_half_width = declareAndGetParam(node, p("spin_clear_half_width"), 0.40);
  e.spin_clear_min_points = declareAndGetParam(node, p("spin_clear_min_points"), 3);
}

void TunnelAssistController::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & plugin_name,
  const std::shared_ptr<tf2_ros::Buffer> & tf_buffer)
{
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  loadParameters(node, plugin_name + ".tunnel_assist");
  if (!cfg_.enabled) {
    RCLCPP_INFO(logger_, "TunnelAssistController disabled (%s.tunnel_assist.enabled=false).",
                plugin_name.c_str());
    return;
  }

  perception_.configure(node, tf_buffer, cfg_.perception);

  cmd_spin_pub_ = node->create_publisher<example_interfaces::msg::Float32>(cfg_.cmd_spin_topic, 10);
  tunnel_align_pub_ = node->create_publisher<geometry_msgs::msg::Vector3>(cfg_.tunnel_align_topic, 10);
  tunnel_axis_pub_ = node->create_publisher<example_interfaces::msg::Float32>(cfg_.tunnel_axis_topic, 10);
  lifter_cmd_pub_ = node->create_publisher<std_msgs::msg::UInt8>(cfg_.lifter_cmd_topic, 10);
  status_pub_ = node->create_publisher<std_msgs::msg::String>(cfg_.status_topic, 10);
  marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(cfg_.marker_topic, 10);
  ahead_hint_pub_ =
    node->create_publisher<geometry_msgs::msg::Vector3Stamped>(cfg_.tunnel_ahead_hint_topic, 10);
  blocked_tunnel_pub_ =
    node->create_publisher<sensor_msgs::msg::PointCloud2>(
      cfg_.blocked_tunnel_topic, rclcpp::QoS(5).reliable());

  watchdog_timer_ = node->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&TunnelAssistController::watchdogCallback, this));

  RCLCPP_INFO(
    logger_,
    "TunnelAssistController configured: rolling_pre_align=%s lifter=%s conservative_lower=%s "
    "traverse_speed=%.2f m/s",
    cfg_.rolling_pre_align ? "true" : "false",
    cfg_.enable_lifter_control ? "true" : "false",
    cfg_.conservative_lower_posture ? "true" : "false",
    cfg_.traverse_speed);
}

void TunnelAssistController::activate()
{
  if (!cfg_.enabled) {
    return;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (cmd_spin_pub_) cmd_spin_pub_->on_activate();
  if (tunnel_align_pub_) tunnel_align_pub_->on_activate();
  if (tunnel_axis_pub_) tunnel_axis_pub_->on_activate();
  if (lifter_cmd_pub_) lifter_cmd_pub_->on_activate();
  if (status_pub_) status_pub_->on_activate();
  if (marker_pub_) marker_pub_->on_activate();
  if (ahead_hint_pub_) ahead_hint_pub_->on_activate();
  if (blocked_tunnel_pub_) blocked_tunnel_pub_->on_activate();
  blocked_tunnels_.clear();
  last_blocked_pub_sec_ = -1e9;
  activated_ = true;
  open_field_spin_paused_ = false;
  state_ = TunnelState::OPEN_FIELD;
  state_enter_time_ = clock_->now();
  last_compute_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
  post_crossing_cooldown_until_ = rclcpp::Time(0, 0, clock_->get_clock_type());
}

void TunnelAssistController::deactivate()
{
  if (!cfg_.enabled) {
    return;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  activated_ = false;
  // Safety invariant: NEVER blindly command TOP raise or resume spin on deactivate!
  if (cmd_spin_pub_) cmd_spin_pub_->on_deactivate();
  if (tunnel_align_pub_) tunnel_align_pub_->on_deactivate();
  if (tunnel_axis_pub_) tunnel_axis_pub_->on_deactivate();
  if (lifter_cmd_pub_) lifter_cmd_pub_->on_deactivate();
  if (status_pub_) status_pub_->on_deactivate();
  if (marker_pub_) marker_pub_->on_deactivate();
  if (ahead_hint_pub_) ahead_hint_pub_->on_deactivate();
  if (blocked_tunnel_pub_) blocked_tunnel_pub_->on_deactivate();
}

void TunnelAssistController::cleanup()
{
  watchdog_timer_.reset();
  cmd_spin_pub_.reset();
  tunnel_align_pub_.reset();
  tunnel_axis_pub_.reset();
  lifter_cmd_pub_.reset();
  status_pub_.reset();
  marker_pub_.reset();
  ahead_hint_pub_.reset();
  blocked_tunnel_pub_.reset();
  blocked_tunnels_.clear();
  perception_.reset();
}

bool TunnelAssistController::isTunnelActive() const
{
  if (!cfg_.enabled) {
    return false;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  return state_ != TunnelState::OPEN_FIELD;
}

TunnelState TunnelAssistController::currentState() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return state_;
}

void TunnelAssistController::publishCmdSpin(double spin_rad_s)
{
  last_cmd_spin_ = spin_rad_s;
  if (cmd_spin_pub_ && cmd_spin_pub_->is_activated()) {
    example_interfaces::msg::Float32 msg;
    msg.data = static_cast<float>(spin_rad_s);
    cmd_spin_pub_->publish(msg);
  }
}

void TunnelAssistController::publishTunnelAlign(bool active, double angle_deg)
{
  align_active_ = active;
  if (tunnel_align_pub_ && tunnel_align_pub_->is_activated()) {
    geometry_msgs::msg::Vector3 msg;
    msg.x = active ? angle_deg : 0.0;
    msg.y = active ? 1.0 : 0.0;
    msg.z = 0.0;
    tunnel_align_pub_->publish(msg);
  }
}

void TunnelAssistController::publishTunnelAxis(double axis_odom_rad)
{
  if (tunnel_axis_pub_ && tunnel_axis_pub_->is_activated()) {
    example_interfaces::msg::Float32 msg;
    msg.data = static_cast<float>(tunnel_align::normalizeAngleRad(axis_odom_rad));
    tunnel_axis_pub_->publish(msg);
  }
}

void TunnelAssistController::publishLifterCmd(uint8_t pos_cmd)
{
  if (lifter_cmd_pub_ && lifter_cmd_pub_->is_activated()) {
    std_msgs::msg::UInt8 msg;
    msg.data = pos_cmd;
    lifter_cmd_pub_->publish(msg);
  }
}

void TunnelAssistController::publishAheadHint(bool active, double heading_odom_rad, double dist_m)
{
  if (ahead_hint_pub_ && ahead_hint_pub_->is_activated()) {
    geometry_msgs::msg::Vector3Stamped msg;
    msg.header.stamp = clock_->now();
    msg.header.frame_id = cfg_.perception.odom_frame;
    msg.vector.x = active ? heading_odom_rad : 0.0;
    msg.vector.y = active ? dist_m : 0.0;
    msg.vector.z = active ? 1.0 : 0.0;
    ahead_hint_pub_->publish(msg);
  }
}

void TunnelAssistController::publishStatus(const std::string & extra)
{
  if (status_pub_ && status_pub_->is_activated()) {
    std_msgs::msg::String msg;
    msg.data = std::string(tunnelStateName(state_)) + (extra.empty() ? "" : (" " + extra));
    status_pub_->publish(msg);
  }
}

void TunnelAssistController::recordBlockedTunnelLocked(
  const tunnel_align::Point2D & center_odom, double axis_rad, const rclcpp::Time & now_t)
{
  if (!cfg_.enable_blocked_tunnel_detour || cfg_.blocked_tunnel_ttl_sec <= 0.0) {
    return;
  }
  blocked_tunnels_.recordBlockedTunnel(
    center_odom.x, center_odom.y, axis_rad, now_t.seconds(), cfg_.blocked_tunnel_ttl_sec);
  RCLCPP_WARN(
    logger_,
    "TunnelAssistController: marked tunnel blocked at odom=(%.2f, %.2f) axis=%.1fdeg for %.1fs "
    "(active_blocked=%zu) -> publishing virtual detour obstacle to global_costmap",
    center_odom.x, center_odom.y, axis_rad * 180.0 / kPi,
    cfg_.blocked_tunnel_ttl_sec, blocked_tunnels_.activeCount());
  tickBlockedTunnelPublisherLocked(now_t, true);
}

void TunnelAssistController::tickBlockedTunnelPublisherLocked(
  const rclcpp::Time & now_t, bool force_publish)
{
  if (!cfg_.enable_blocked_tunnel_detour || !blocked_tunnel_pub_ ||
      !blocked_tunnel_pub_->is_activated())
  {
    return;
  }
  const double now_sec = now_t.seconds();
  blocked_tunnels_.pruneExpired(now_sec);
  if (blocked_tunnels_.activeCount() == 0U) {
    return;
  }
  // Republish at 2.5 Hz (0.40 s) while active so global_costmap's 1.0 s observation_persistence
  // keeps the virtual doorway plug fresh and auto-clears <= 1.0 s after TTL expiry.
  if (!force_publish && (now_sec - last_blocked_pub_sec_) < 0.40) {
    return;
  }

  auto pts = blocked_tunnels_.generateObstaclePoints(now_sec, 0.45, 0.45, 0.10);
  if (has_last_robot_odom_) {
    // Never drop virtual lethal obstacle points on top of the robot while it is still inside or
    // backing out of the doorway (exceeds robot_radius=0.27 m + localization/inflation margin).
    pts = filterBlockedObstaclePointsOutsideRobot(pts, last_robot_odom_, 0.75);
  }
  if (pts.empty()) {
    return;
  }
  last_blocked_pub_sec_ = now_sec;

  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = now_t;
  msg.header.frame_id = cfg_.perception.odom_frame;
  msg.height = 1U;
  msg.width = static_cast<uint32_t>(pts.size());
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.point_step = 16U;
  msg.row_step = msg.width * msg.point_step;

  msg.fields.resize(4U);
  const char * names[4] = {"x", "y", "z", "intensity"};
  for (uint32_t i = 0; i < 4U; ++i) {
    msg.fields[i].name = names[i];
    msg.fields[i].offset = i * 4U;
    msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg.fields[i].count = 1U;
  }

  msg.data.resize(static_cast<size_t>(msg.row_step));
  uint8_t * ptr = msg.data.data();
  const float zero_z = 0.0f;
  const float lethal_intensity = 1.0f;
  for (const auto & p : pts) {
    const float fx = static_cast<float>(p.x);
    const float fy = static_cast<float>(p.y);
    std::memcpy(ptr + 0, &fx, sizeof(float));
    std::memcpy(ptr + 4, &fy, sizeof(float));
    std::memcpy(ptr + 8, &zero_z, sizeof(float));
    std::memcpy(ptr + 12, &lethal_intensity, sizeof(float));
    ptr += 16U;
  }
  blocked_tunnel_pub_->publish(msg);
}

void TunnelAssistController::publishDiagnosticsHud(double cmd_vx_odom, double cmd_vy_odom)
{
  if (!cfg_.enabled || !marker_pub_ || !marker_pub_->is_activated()) {
    return;
  }
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (!has_last_robot_odom_) {
    return;
  }
  publishMarkersLocked(last_robot_odom_, cmd_vx_odom, cmd_vy_odom);
}

void TunnelAssistController::publishMarkersLocked(
  const tunnel_align::Point2D & robot_odom, double cmd_vx_odom, double cmd_vy_odom)
{
  if (!marker_pub_ || !marker_pub_->is_activated()) {
    return;
  }
  // Use zero stamp so RViz resolves odom -> map with the latest available TF instead of
  // failing future-extrapolation whenever 20 Hz HUD ticks outpace 5 Hz small_gicp map->odom TF.
  const builtin_interfaces::msg::Time stamp;
  const std::string & frame = cfg_.perception.odom_frame;
  const bool in_tunnel = (state_ != TunnelState::OPEN_FIELD);
  const LifterSnapshot lifter = perception_.getLifterSnapshot();
  const char * lift_str = (!lifter.valid) ? "?" : (lifter.pos == 0 ? "TOP" : (lifter.pos == 1 ? "BOT" : "MID"));

  visualization_msgs::msg::MarkerArray ma;
  ma.markers.reserve(6);

  // ID 0: Locked tunnel heading axis arrow
  {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = frame;
    m.ns = "tunnel_assist";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::ARROW;
    m.action = in_tunnel ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    m.pose.position.x = robot_odom.x;
    m.pose.position.y = robot_odom.y;
    m.pose.position.z = 0.25;
    m.pose.orientation.z = std::sin(0.5 * locked_axis_rad_);
    m.pose.orientation.w = std::cos(0.5 * locked_axis_rad_);
    m.scale.x = 1.05;
    m.scale.y = 0.07;
    m.scale.z = 0.07;
    m.color.r = (state_ == TunnelState::CORRIDOR_BACK_OUT) ? 1.0f : 0.1f;
    m.color.g = (state_ == TunnelState::CORRIDOR_TRAVERSE) ? 1.0f : 0.75f;
    m.color.b = 0.2f;
    m.color.a = 0.9f;
    ma.markers.push_back(std::move(m));
  }

  // ID 1: Floating 3D status HUD above robot
  {
    visualization_msgs::msg::Marker txt;
    txt.header.stamp = stamp;
    txt.header.frame_id = frame;
    txt.ns = "tunnel_assist";
    txt.id = 1;
    txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    txt.action = visualization_msgs::msg::Marker::ADD;
    txt.pose.position.x = robot_odom.x;
    txt.pose.position.y = robot_odom.y;
    txt.pose.position.z = 0.75;
    txt.pose.orientation.w = 1.0;
    txt.scale.z = 0.20;
    const double cmd_spd = std::hypot(cmd_vx_odom, cmd_vy_odom);
    char label[160];
    if (!in_tunnel) {
      std::snprintf(
        label, sizeof(label), "OPEN | %s | v=%.2f | spin=%.1f",
        lift_str, cmd_spd, last_cmd_spin_);
      txt.color.r = 0.85f;
      txt.color.g = 1.0f;
      txt.color.b = 0.85f;
    } else {
      std::snprintf(
        label, sizeof(label), "%s | %s | lat=%+.1fcm | ax=%.0fdeg | v=%.2f%s",
        tunnelStateName(state_), lift_str, filtered_lat_err_ * 100.0,
        locked_axis_rad_ * 180.0 / kPi, cmd_spd,
        front_blocked_active_ ? " | BLK!" : "");
      if (front_blocked_active_ || state_ == TunnelState::CORRIDOR_BACK_OUT) {
        txt.color.r = 1.0f;
        txt.color.g = 0.30f;
        txt.color.b = 0.25f;
      } else if (state_ == TunnelState::CORRIDOR_TRAVERSE) {
        txt.color.r = 0.2f;
        txt.color.g = 1.0f;
        txt.color.b = 0.9f;
      } else {
        txt.color.r = 1.0f;
        txt.color.g = 0.90f;
        txt.color.b = 0.25f;
      }
    }
    txt.color.a = 0.95f;
    txt.text = label;
    ma.markers.push_back(std::move(txt));
  }

  // ID 2: Locked doorway center anchor (green sphere)
  {
    visualization_msgs::msg::Marker dw;
    dw.header.stamp = stamp;
    dw.header.frame_id = frame;
    dw.ns = "tunnel_assist";
    dw.id = 2;
    dw.type = visualization_msgs::msg::Marker::SPHERE;
    dw.action = in_tunnel ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    dw.pose.position.x = doorway_center_odom_.x;
    dw.pose.position.y = doorway_center_odom_.y;
    dw.pose.position.z = 0.16;
    dw.pose.orientation.w = 1.0;
    dw.scale.x = dw.scale.y = dw.scale.z = 0.18;
    dw.color.r = 0.1f;
    dw.color.g = 1.0f;
    dw.color.b = 0.3f;
    dw.color.a = 0.85f;
    ma.markers.push_back(std::move(dw));
  }

  // ID 3: Doorway staging point (yellow sphere, during approach & gate)
  {
    const bool show_stage =
      (state_ == TunnelState::PRE_ALIGN_APPROACH || state_ == TunnelState::ENTRY_GATE);
    visualization_msgs::msg::Marker st;
    st.header.stamp = stamp;
    st.header.frame_id = frame;
    st.ns = "tunnel_assist";
    st.id = 3;
    st.type = visualization_msgs::msg::Marker::SPHERE;
    st.action = show_stage ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    st.pose.position.x = stage_pt_odom_.x;
    st.pose.position.y = stage_pt_odom_.y;
    st.pose.position.z = 0.16;
    st.pose.orientation.w = 1.0;
    st.scale.x = st.scale.y = st.scale.z = 0.16;
    st.color.r = 1.0f;
    st.color.g = 0.85f;
    st.color.b = 0.1f;
    st.color.a = 0.85f;
    ma.markers.push_back(std::move(st));
  }

  // ID 4: Live 3D front obstacle detection box along locked tunnel axis
  {
    visualization_msgs::msg::Marker box;
    box.header.stamp = stamp;
    box.header.frame_id = frame;
    box.ns = "tunnel_assist";
    box.id = 4;
    box.type = visualization_msgs::msg::Marker::CUBE;
    box.action = in_tunnel ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    const double len = std::max(0.05, cfg_.estimator.front_obstacle_check_dist - cfg_.estimator.front_obstacle_min_x);
    const double mid = 0.5 * (cfg_.estimator.front_obstacle_min_x + cfg_.estimator.front_obstacle_check_dist);
    box.pose.position.x = robot_odom.x + mid * std::cos(locked_axis_rad_);
    box.pose.position.y = robot_odom.y + mid * std::sin(locked_axis_rad_);
    box.pose.position.z = 0.15;
    box.pose.orientation.z = std::sin(0.5 * locked_axis_rad_);
    box.pose.orientation.w = std::cos(0.5 * locked_axis_rad_);
    box.scale.x = len;
    box.scale.y = 2.0 * cfg_.estimator.front_obstacle_half_width;
    box.scale.z = 0.22;
    if (front_blocked_active_) {
      box.color.r = 1.0f;
      box.color.g = 0.15f;
      box.color.b = 0.15f;
      box.color.a = 0.45f;
    } else {
      box.color.r = 0.15f;
      box.color.g = 0.85f;
      box.color.b = 1.0f;
      box.color.a = 0.20f;
    }
    ma.markers.push_back(std::move(box));
  }

  // ID 5: Commanded velocity vector arrow (both OPEN_FIELD and tunnel modes)
  {
    const double spd = std::hypot(cmd_vx_odom, cmd_vy_odom);
    visualization_msgs::msg::Marker vel;
    vel.header.stamp = stamp;
    vel.header.frame_id = frame;
    vel.ns = "tunnel_assist";
    vel.id = 5;
    vel.type = visualization_msgs::msg::Marker::ARROW;
    vel.action = (spd > 0.05) ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
    const double v_ang = std::atan2(cmd_vy_odom, cmd_vx_odom);
    vel.pose.position.x = robot_odom.x;
    vel.pose.position.y = robot_odom.y;
    vel.pose.position.z = 0.34;
    vel.pose.orientation.z = std::sin(0.5 * v_ang);
    vel.pose.orientation.w = std::cos(0.5 * v_ang);
    vel.scale.x = std::clamp(spd * 0.65, 0.15, 1.6);
    vel.scale.y = 0.06;
    vel.scale.z = 0.06;
    vel.color.r = 0.15f;
    vel.color.g = 1.0f;
    vel.color.b = 0.35f;
    vel.color.a = 0.90f;
    ma.markers.push_back(std::move(vel));
  }

  marker_pub_->publish(ma);
}

void TunnelAssistController::setStateLocked(
  TunnelState next, const rclcpp::Time & now_t, const std::string & reason)
{
  if (state_ == next) {
    return;
  }
  RCLCPP_INFO(
    logger_,
    "TunnelAssistController: %s -> %s (%s)",
    tunnelStateName(state_), tunnelStateName(next), reason.c_str());
  state_ = next;
  state_enter_time_ = now_t;

  if (next == TunnelState::OPEN_FIELD) {
    ahead_confirm_ticks_ = 0;
    reversal_ticks_ = 0;
    plan_reversal_triggered_ = false;
    goal_diverged_from_axis_ = false;
    has_locked_goal_ = false;
    turn_away_ticks_ = 0;
    entry_centered_ = false;
    has_filtered_lat_ = false;
    filtered_lat_err_ = 0.0;
    corridor_open_dist_ = 0.0;
    has_last_traverse_odom_ = false;
    beam_phase_ = BeamPhase::BEFORE_BEAM;
    lifter_commanded_lower_ = false;
    lifter_commanded_top_ = false;
    entry_saw_beam_ = false;
    saw_live_3d_beam_this_crossing_ = false;
    raise_overhead_state_ = RaiseOverheadState{};
    tried_middle_this_traverse_ = false;
    middle_stalled_this_traverse_ = false;
    stall_unstick_count_ = 0;
    stall_unstick_active_ = false;
    ramp_surge_state_ = 0;
    ramp_surge_attempts_ = 0;
    bottom_unstick_surge_ = false;
    front_blocked_active_ = false;
    watchdog_raising_top_ = false;
    open_field_spin_paused_ = false;
  } else if (next == TunnelState::PRE_ALIGN_APPROACH) {
    lifter_commanded_lower_ = false;
    lifter_commanded_top_ = false;
    entry_saw_beam_ = false;
    saw_live_3d_beam_this_crossing_ = false;
    raise_overhead_state_ = RaiseOverheadState{};
    front_blocked_active_ = false;
    open_field_spin_paused_ = false;
  } else if (next == TunnelState::ENTRY_GATE) {
    front_blocked_active_ = false;
    entry_saw_beam_ = lifter_commanded_lower_;
    // Preserve lifter_commanded_lower_ & lifter_cmd_time_ if PRE_ALIGN_APPROACH already
    // triggered rolling pre-lower, so ENTRY_GATE does not re-issue duplicate lifter commands.
    centering_start_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
    // Preserve any pending plan_reversal_triggered_ from PRE_ALIGN_APPROACH so ENTRY_GATE
    // immediately backs out / exits instead of crossing opposite to the new goal.
    goal_diverged_from_axis_ = false;
  } else if (next == TunnelState::CORRIDOR_TRAVERSE) {
    cruise_start_time_ = now_t;
    last_progress_time_ = now_t;
    recenter_start_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
    max_progress_s_ = 0.0;
    corridor_open_dist_ = 0.0;
    has_last_traverse_odom_ = false;
    front_blocked_active_ = false;
    ramp_surge_state_ = 0;
    ramp_surge_attempts_ = 0;
    bottom_unstick_surge_ = false;
    lifter_commanded_lower_ = false;
    lifter_commanded_top_ = false;
    reversal_ticks_ = 0;
    plan_reversal_triggered_ = false;
    goal_diverged_from_axis_ = false;
    open_field_spin_paused_ = false;
  } else if (next == TunnelState::CORRIDOR_BACK_OUT) {
    back_clear_dist_ = 0.0;
    has_last_back_odom_ = false;
    back_out_unwedged_ = false;
    back_out_middle_stalled_ = false;
    back_out_max_traveled_ = 0.0;
    back_out_last_progress_time_ = now_t;
    lifter_commanded_lower_ = false;
    ramp_surge_state_ = 0;
    bottom_unstick_surge_ = false;
    front_blocked_active_ = false;
    plan_reversal_triggered_ = false;
    goal_diverged_from_axis_ = false;
    reversal_ticks_ = 0;
    open_field_spin_paused_ = false;
  } else if (next == TunnelState::EXIT_RESTORE) {
    lifter_commanded_top_ = false;
    front_blocked_active_ = false;
    ramp_surge_state_ = 0;
    goal_diverged_from_axis_ = false;
    open_field_spin_paused_ = false;
  }
}

double TunnelAssistController::computeAlignAngleDegLocked(const RobotPoseOdom & pose) const
{
  // Note: updateAndGetImuOffset is called via mutable perception_ in step; use 0.0 fallback for RELATIVE_GIMBAL.
  const double imu_offset = (cfg_.align_mode == tunnel_align::AlignAngleMode::IMU_WORLD)
    ? const_cast<TunnelPerceptionCache &>(perception_).updateAndGetImuOffset(pose.gimbal_yaw_rad)
    : 0.0;
  return tunnel_align::computeTunnelAlignAngleDeg(
    cfg_.align_mode, locked_axis_rad_, pose.gimbal_yaw_rad, pose.chassis_yaw_rad,
    imu_offset, cfg_.chassis_symmetry_fold, cfg_.align_angle_sign);
}

uint8_t TunnelAssistController::chooseLowerPostureLocked(
  const tunnel_align::Point2D & robot_odom, double heading_rad,
  int * out_medium_low, int * out_ultra_low) const
{
  int ultra_low = 0;
  int medium_low = 0;
  const bool has_live_lc = perception_.hasFreshLiveLowClearance(3.0);
  if (has_live_lc) {
    perception_.inspectLiveClearanceTier(
      robot_odom, heading_rad, -0.20, 1.15, 0.24, ultra_low, medium_low);
  }
  if (out_medium_low) *out_medium_low = medium_low;
  if (out_ultra_low) *out_ultra_low = ultra_low;

  tunnel_align::LowerPostureInputs in;
  in.conservative_bottom_first = cfg_.conservative_lower_posture;
  in.middle_stalled_this_traverse = middle_stalled_this_traverse_;
  in.tried_middle_this_traverse = tried_middle_this_traverse_;
  in.has_live_lc = has_live_lc;
  in.using_static_tunnel_mask = perception_.usingStaticTunnelMask();
  in.has_lidar_odom = perception_.hasLidarOdom();
  in.robot_tilt_rad = perception_.getRobotTiltRad();
  in.medium_low = medium_low;
  in.ultra_low = ultra_low;
  in.stall_unstick_count = stall_unstick_count_;
  return tunnel_align::selectLoweredLifterPosture(in);
}

bool TunnelAssistController::refineDoorwayWithMaskOrWallsLocked(
  tunnel_align::DoorwayEstimate & dw,
  const std::vector<tunnel_align::Point2D> & wall_pts) const
{
  if (!dw.valid) {
    return false;
  }
  std::vector<tunnel_align::Point2D> mask_pts;
  double mask_res = 0.0;
  perception_.extractMaskComponentNearOdom(dw.center_odom, mask_pts, mask_res);
  return tunnel_align::refineDoorwayWithMaskPointsAndJambs(dw, mask_pts, mask_res, wall_pts, 42.0);
}

void TunnelAssistController::onNewGlobalPlan(const nav_msgs::msg::Path & path)
{
  if (!cfg_.enabled) {
    return;
  }
  std::vector<tunnel_align::Point2D> path_odom;
  if (!perception_.transformPathToOdom(path, path_odom)) {
    return;
  }
  const RobotPoseOdom pose = perception_.lookupRobotPoseOdom();
  if (!pose.valid) {
    return;
  }

  std::lock_guard<std::mutex> lk(state_mtx_);
  if (state_ == TunnelState::ENTRY_GATE || state_ == TunnelState::CORRIDOR_TRAVERSE) {
    const auto rev = tunnel_align::evaluatePlanReversal(
      path_odom, pose.pos, locked_axis_rad_, locked_goal_odom_, has_locked_goal_,
      reversal_ticks_, cfg_.plan_reversal_confirm_ticks, 0.50, -0.35);
    if (rev.goal_changed || !has_locked_goal_) {
      locked_goal_odom_ = rev.goal_odom;
      has_locked_goal_ = true;
    }
    if (state_ == TunnelState::CORRIDOR_TRAVERSE && rev.goal_changed) {
      goal_diverged_from_axis_ = (rev.alignment_dot < 0.35);
      if (goal_diverged_from_axis_) {
        RCLCPP_INFO(
          logger_,
          "TunnelAssistController: post-traverse goal diverged from locked axis (dot=%.2f)",
          rev.alignment_dot);
      }
    }
    if (!shouldAcceptMidTunnelPlanReversal(rev.goal_changed, front_blocked_active_)) {
      // Transient 2D global_costmap pinch noise inside narrow 0.795 m tunnels must NOT abort
      // an active crossing when the 3D live front-obstacle gate verifies the corridor is clear.
      reversal_ticks_ = 0;
    } else {
      reversal_ticks_ = rev.reversal_ticks;
      if (rev.reversed) {
        plan_reversal_triggered_ = true;
        reversal_was_goal_change_ = rev.goal_changed;
        RCLCPP_INFO(
          logger_,
          "TunnelAssistController: mid-tunnel plan reversal confirmed "
          "(goal_changed=%s front_blocked=%s dot=%.2f ticks=%d)",
          rev.goal_changed ? "true" : "false", front_blocked_active_ ? "true" : "false",
          rev.alignment_dot, rev.reversal_ticks);
      }
    }
  } else if (state_ == TunnelState::PRE_ALIGN_APPROACH) {
    const auto rev = tunnel_align::evaluatePlanReversal(
      path_odom, pose.pos, locked_axis_rad_, locked_goal_odom_, has_locked_goal_,
      turn_away_ticks_, cfg_.plan_reversal_confirm_ticks, 0.50, -0.25);
    turn_away_ticks_ = rev.reversal_ticks;
    if (rev.reversed) {
      plan_reversal_triggered_ = true;
      reversal_was_goal_change_ = rev.goal_changed;
    }
    if (rev.goal_changed) {
      locked_goal_odom_ = rev.goal_odom;
      has_locked_goal_ = true;
    }
  }
}

TunnelStepOutput TunnelAssistController::step(
  const nav_msgs::msg::Path & active_plan,
  const geometry_msgs::msg::PoseStamped & /*robot_pose*/,
  const geometry_msgs::msg::Twist & /*robot_velocity*/)
{
  TunnelStepOutput out;
  if (!cfg_.enabled) {
    return out;
  }

  perception_.refreshMaskTransform();
  const RobotPoseOdom pose = perception_.lookupRobotPoseOdom();
  if (!pose.valid) {
    return out;
  }

  std::vector<tunnel_align::Point2D> wall_pts;
  std::vector<tunnel_align::Point2D> live_pts;
  const bool defer_wall_copy =
    (currentState() == TunnelState::OPEN_FIELD) &&
    perception_.usingStaticTunnelMask() && cfg_.trigger_only_on_tunnel_mask;
  if (!defer_wall_copy) {
    perception_.getWallPoints(wall_pts, live_pts);
  }

  std::vector<tunnel_align::Point2D> path_odom;
  perception_.transformPathToOdom(active_plan, path_odom);

  const rclcpp::Time now_t = clock_->now();

  std::lock_guard<std::mutex> lk(state_mtx_);
  if (defer_wall_copy && state_ != TunnelState::OPEN_FIELD) {
    perception_.getWallPoints(wall_pts, live_pts);
  }
  last_compute_time_ = now_t;
  last_robot_odom_ = pose.pos;
  has_last_robot_odom_ = true;
  watchdog_raising_top_ = false;

  switch (state_) {
    case TunnelState::OPEN_FIELD:
      stepOpenFieldLocked(pose, path_odom, wall_pts, live_pts, now_t, out);
      break;
    case TunnelState::PRE_ALIGN_APPROACH:
      stepPreAlignApproachLocked(pose, path_odom, wall_pts, live_pts, now_t, out);
      break;
    case TunnelState::ENTRY_GATE:
      stepEntryGateLocked(pose, wall_pts, live_pts, now_t, out);
      break;
    case TunnelState::CORRIDOR_TRAVERSE:
      stepCorridorTraverseLocked(pose, wall_pts, live_pts, now_t, out);
      break;
    case TunnelState::CORRIDOR_BACK_OUT:
      stepCorridorBackOutLocked(pose, wall_pts, live_pts, now_t, out);
      break;
    case TunnelState::EXIT_RESTORE:
      stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
      break;
  }

  tickBlockedTunnelPublisherLocked(now_t, false);

  out.state = state_;
  if (out.override_velocity) {
    publishMarkersLocked(pose.pos, out.vx_odom, out.vy_odom);
  }
  return out;
}

void TunnelAssistController::maybeResumeOpenFieldSpinLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & wall_pts)
{
  if (!open_field_spin_paused_) {
    return;
  }
  std::vector<tunnel_align::Point2D> lazy_wall_pts;
  std::vector<tunnel_align::Point2D> lazy_live_pts;
  const auto * pts_ptr = &wall_pts;
  if (wall_pts.empty() && perception_.usingStaticTunnelMask() && cfg_.trigger_only_on_tunnel_mask) {
    perception_.getWallPoints(lazy_wall_pts, lazy_live_pts);
    pts_ptr = &lazy_wall_pts;
  }
  const bool overhead_now =
    perception_.hasLowClearanceAroundRobot(pose.pos, cfg_.raise_clearance_radius_m);
  const auto spin_est =
    tunnel_align::evaluateTunnelAtLockedHeading(*pts_ptr, pose.pos, pose.gimbal_yaw_rad, cfg_.estimator);
  if (!overhead_now && !spin_est.spin_zone_blocked) {
    open_field_spin_paused_ = false;
    publishCmdSpin(cfg_.resume_spin_speed);
    RCLCPP_INFO(
      logger_,
      "TunnelAssistController: open-field spin guard cleared -> resuming spin (%.2f rad/s)",
      cfg_.resume_spin_speed);
  }
}

void TunnelAssistController::stepOpenFieldLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & path_odom,
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const std::vector<tunnel_align::Point2D> & live_pts,
  const rclcpp::Time & now_t,
  TunnelStepOutput & out)
{
  out.override_velocity = false;
  out.bypass_local_costmap_collision = false;

  const bool in_cooldown =
    (post_crossing_cooldown_until_.nanoseconds() > 0 && now_t < post_crossing_cooldown_until_);

  if (path_odom.size() < 2) {
    ahead_confirm_ticks_ = 0;
    publishAheadHint(false, 0.0, 0.0);
    maybeResumeOpenFieldSpinLocked(pose, wall_pts);
    return;
  }

  const bool lc_fresh = perception_.hasActiveLowClearanceSource(2.0);
  std::function<bool(const tunnel_align::Point2D &)> lc_query;
  if (lc_fresh) {
    lc_query = [this](const tunnel_align::Point2D & pt) {
      return perception_.queryLowClearanceOdom(pt);
    };
  }

  tunnel_align::PathTriggerParams trig_cfg = cfg_.path_trigger;
  const double straight_max_look = std::max(trig_cfg.max_lookahead_m, 2.50);
  trig_cfg.max_lookahead_m = straight_max_look;
  if (perception_.usingStaticTunnelMask() && cfg_.trigger_only_on_tunnel_mask) {
    trig_cfg.trigger_by_narrow_walls = false;
    trig_cfg.min_low_clearance_hits = std::min(2, std::max(1, trig_cfg.min_low_clearance_hits));
  }

  const tunnel_align::PathTunnelTrigger trig = tunnel_align::detectTunnelAlongPath(
    path_odom, pose.pos, wall_pts, cfg_.estimator, trig_cfg, lc_query);

  if (!trig.triggered) {
    ahead_confirm_ticks_ = 0;
    publishAheadHint(false, 0.0, 0.0);
    maybeResumeOpenFieldSpinLocked(pose, wall_pts);
    return;
  }

  std::vector<tunnel_align::Point2D> lazy_wall_pts;
  std::vector<tunnel_align::Point2D> lazy_live_pts;
  if (wall_pts.empty() && perception_.usingStaticTunnelMask() && cfg_.trigger_only_on_tunnel_mask) {
    perception_.getWallPoints(lazy_wall_pts, lazy_live_pts);
  }
  const auto & eff_wall_pts = lazy_wall_pts.empty() ? wall_pts : lazy_wall_pts;
  const auto & eff_live_pts = lazy_live_pts.empty() ? live_pts : lazy_live_pts;

  tunnel_align::DoorwayEstimate chk_dw;
  chk_dw.valid = true;
  chk_dw.center_odom = trig.trigger_point_odom;
  chk_dw.axis_heading_rad = trig.tunnel_heading_rad;
  chk_dw.opening_width_m = (trig.corridor_width_m > 0.1) ? trig.corridor_width_m : 0.85;
  const bool mask_centered = refineDoorwayWithMaskOrWallsLocked(chk_dw, eff_wall_pts);

  double chk_heading = trig.tunnel_heading_rad;
  tunnel_align::Point2D chk_center = trig.trigger_point_odom;
  if (std::abs(tunnel_align::normalizeAngleRad(chk_dw.axis_heading_rad - chk_heading)) <=
      42.0 * kPi / 180.0)
  {
    chk_heading = chk_dw.axis_heading_rad;
    chk_center = chk_dw.center_odom;
  }

  if (!(perception_.usingStaticTunnelMask() && mask_centered) &&
      trig.by_low_clearance && !trig.by_narrow_walls &&
      !hasBilateralWallsForUnmaskedLowClearance(eff_wall_pts, chk_center, chk_heading, cfg_.estimator))
  {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 3000,
      "TunnelAssistController: rejected unmasked open-field by_lc=1 trigger lacking bilateral "
      "flanking walls (axis=%.1fdeg dist=%.2fm)",
      chk_heading * 180.0 / kPi, trig.dist_along_path_m);
    ahead_confirm_ticks_ = 0;
    publishAheadHint(false, 0.0, 0.0);
    maybeResumeOpenFieldSpinLocked(pose, eff_wall_pts);
    return;
  }

  const double ch = std::cos(chk_heading);
  const double sh = std::sin(chk_heading);

  // During post-crossing cooldown, only suppress re-triggering on the SAME tunnel just exited;
  // allow immediate pre-alignment if chaining into a DIFFERENT adjacent/perpendicular tunnel.
  if (in_cooldown) {
    bool same_as_exited = !has_last_exited_tunnel_;
    if (has_last_exited_tunnel_) {
      const double d_prev = std::hypot(
        chk_center.x - last_exited_doorway_odom_.x,
        chk_center.y - last_exited_doorway_odom_.y);
      const double ang_diff =
        std::abs(tunnel_align::normalizeAngleRad(chk_heading - last_exited_axis_rad_));
      const double ang_same_line = std::min(ang_diff, kPi - ang_diff);
      same_as_exited = (d_prev < 1.80) && (ang_same_line < 45.0 * kPi / 180.0);
    }
    if (same_as_exited) {
      ahead_confirm_ticks_ = 0;
      publishAheadHint(false, 0.0, 0.0);
      maybeResumeOpenFieldSpinLocked(pose, eff_wall_pts);
      return;
    }
  }

  const tunnel_align::Point2D stage_pt{
    chk_center.x - cfg_.doorway_stage_dist_m * ch,
    chk_center.y - cfg_.doorway_stage_dist_m * sh};
  const double stage_dv = std::abs(
    -(stage_pt.x - pose.pos.x) * sh + (stage_pt.y - pose.pos.y) * ch);

  const bool geom_ok =
    tunnel_align::isTunnelTriggerGeometryValid(
      trig.dist_along_path_m, stage_dv, cfg_.path_trigger.max_lookahead_m,
      straight_max_look, 0.40) &&
    tunnel_align::hasClearSegmentOdom(pose.pos, stage_pt, eff_wall_pts);

  if (!geom_ok) {
    ahead_confirm_ticks_ = 0;
    publishAheadHint(false, 0.0, 0.0);
    maybeResumeOpenFieldSpinLocked(pose, eff_wall_pts);
    return;
  }

  ahead_confirm_ticks_++;
  publishAheadHint(true, chk_heading, trig.dist_along_path_m);
  const int req_confirm = computeTunnelTriggerConfirmTicks(
    cfg_.auto_trigger_confirm_ticks,
    perception_.usingStaticTunnelMask() && mask_centered,
    trig.dist_along_path_m, stage_dv, trig.by_low_clearance, chk_dw.opening_width_m);
  if (ahead_confirm_ticks_ < req_confirm) {
    return;
  }

  // Confirmed tunnel ahead -> engage Rolling Pre-Align inside controller!
  locked_axis_rad_ = chk_heading;
  doorway_center_odom_ = chk_center;
  stage_pt_odom_ = stage_pt;
  locked_opening_width_m_ = chk_dw.opening_width_m;
  doorway_mask_centered_ = mask_centered;
  locked_goal_odom_ = path_odom.back();
  has_locked_goal_ = true;
  turn_away_ticks_ = 0;
  reversal_ticks_ = 0;
  plan_reversal_triggered_ = false;
  beam_phase_ = BeamPhase::BEFORE_BEAM;

  publishCmdSpin(0.0);
  publishTunnelAxis(locked_axis_rad_);
  publishTunnelAlign(true, computeAlignAngleDegLocked(pose));

  char buf[192];
  std::snprintf(
    buf, sizeof(buf), "axis=%.1fdeg dist=%.2fm dv=%.2fm mask_centered=%d by_lc=%d by_nw=%d",
    locked_axis_rad_ * 180.0 / kPi, trig.dist_along_path_m, stage_dv,
    doorway_mask_centered_ ? 1 : 0,
    trig.by_low_clearance ? 1 : 0,
    trig.by_narrow_walls ? 1 : 0);
  setStateLocked(TunnelState::PRE_ALIGN_APPROACH, now_t, buf);
  publishStatus(buf);

  // Immediately run PRE_ALIGN_APPROACH on this same tick for zero-latency transition.
  stepPreAlignApproachLocked(pose, path_odom, eff_wall_pts, eff_live_pts, now_t, out);
}

void TunnelAssistController::updateLive3DBeamSeenLocked(
  const tunnel_align::Point2D & robot_odom)
{
  if (saw_live_3d_beam_this_crossing_ || !perception_.hasFreshLiveLowClearance(3.0)) {
    return;
  }
  if (perception_.hasLiveLowClearanceAroundRobot(robot_odom, cfg_.raise_clearance_radius_m) ||
      perception_.hasLiveLowClearanceAlongAxis(robot_odom, locked_axis_rad_, -0.25, 0.95, 0.24, 1))
  {
    saw_live_3d_beam_this_crossing_ = true;
    RCLCPP_INFO(
      logger_, "TunnelAssistController: live 3D low_clearance beam observed during crossing");
  }
}

bool TunnelAssistController::isOverheadBlockedForRaiseLocked(
  const tunnel_align::Point2D & robot_odom,
  const LifterSnapshot & lifter,
  const rclcpp::Time & now_t)
{
  const bool mask_overhead =
    perception_.hasLowClearanceAroundRobot(robot_odom, cfg_.raise_clearance_radius_m);
  const bool using_static_mask = perception_.usingStaticTunnelMask();
  const bool has_fresh_live_3d = perception_.hasFreshLiveLowClearance(3.0);
  const bool live_3d_overhead =
    (cfg_.use_live_3d_raise_clearance && using_static_mask && has_fresh_live_3d)
    ? perception_.hasLiveLowClearanceAroundRobot(robot_odom, cfg_.raise_clearance_radius_m)
    : mask_overhead;

  RaiseOverheadInputs in;
  in.use_live_3d_raise_clearance = cfg_.use_live_3d_raise_clearance;
  in.using_static_mask = using_static_mask;
  in.has_fresh_live_3d = has_fresh_live_3d;
  in.lifter_valid = lifter.valid;
  in.lifter_pos = lifter.pos;
  in.saw_live_3d_beam = saw_live_3d_beam_this_crossing_;
  in.mask_overhead = mask_overhead;
  in.live_3d_overhead = live_3d_overhead;
  in.now_sec = now_t.seconds();
  in.clear_confirm_sec = cfg_.live_3d_raise_clear_confirm_sec;

  const bool blocked = evaluateOverheadBlockedForRaise(in, raise_overhead_state_);
  if (mask_overhead && !blocked && using_static_mask) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 1000,
      "TunnelAssistController: live 3D overhead clear for >= %.2fs -> overriding over-painted static mask rim for safe raise",
      cfg_.live_3d_raise_clear_confirm_sec);
  }
  return blocked;
}

void TunnelAssistController::stepPreAlignApproachLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & path_odom,
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const std::vector<tunnel_align::Point2D> & live_pts,
  const rclcpp::Time & now_t,
  TunnelStepOutput & out)
{
  const double elapsed = (now_t - state_enter_time_).seconds();
  const LifterSnapshot lifter = perception_.getLifterSnapshot();
  updateLive3DBeamSeenLocked(pose.pos);
  const bool overhead_at_robot =
    perception_.hasLowClearanceAroundRobot(pose.pos, cfg_.raise_clearance_radius_m);

  // Check if user redirected path away before entering the tunnel.
  const tunnel_align::TunnelEstimate spin_chk =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
  if (plan_reversal_triggered_ && !overhead_at_robot && !spin_chk.spin_zone_blocked) {
    setStateLocked(TunnelState::EXIT_RESTORE, now_t, "plan redirected away before entry");
    stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  // Refine axis gently from bilateral walls when seen (capped at 3.5 deg with static mask to
  // reject oblique ramp-mouth bevels; allows up to 20 deg unmasked so oblique SLAM tangents snap).
  const bool has_mask_anchor = perception_.usingStaticTunnelMask() && doorway_mask_centered_;
  refineLockedTunnelAxis(
    locked_axis_rad_, spin_chk, has_mask_anchor,
    /*in_traverse=*/false, /*past_beam=*/false);
  refineUnmaskedDoorwayCenter(
    doorway_center_odom_, pose.pos, locked_axis_rad_, spin_chk, has_mask_anchor);

  // Always command stop-spin + chassis/gimbal alignment in parallel with omni approach!
  publishCmdSpin(0.0);
  publishTunnelAxis(locked_axis_rad_);
  publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
  publishAheadHint(true, locked_axis_rad_, 0.5);

  const double c_ax = std::cos(locked_axis_rad_);
  const double s_ax = std::sin(locked_axis_rad_);
  stage_pt_odom_ = {
    doorway_center_odom_.x - cfg_.doorway_stage_dist_m * c_ax,
    doorway_center_odom_.y - cfg_.doorway_stage_dist_m * s_ax};

  const double dx_stage = stage_pt_odom_.x - pose.pos.x;
  const double dy_stage = stage_pt_odom_.y - pose.pos.y;
  const double du = dx_stage * c_ax + dy_stage * s_ax;       // forward distance to stage point
  const double dv = -dx_stage * s_ax + dy_stage * c_ax;      // lateral error to centerline
  const double v_along = pose.vx_odom * c_ax + pose.vy_odom * s_ax;
  const double v_lat = -pose.vx_odom * s_ax + pose.vy_odom * c_ax;

  const bool yaw_ok = !lifter.valid || lifter.yaw_aligned;
  const bool front_blocked =
    tunnel_align::isFrontPathBlocked(live_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
  const double climb_sin = perception_.computeClimbSin(locked_axis_rad_);

  // Check if we can proactively start lowering while rolling straight into the mouth.
  // Widen beam lookahead when anchored to the static tunnel mask so lowering (1.0 s stroke)
  // overlaps cleanly with the final 0.70 m approach instead of stopping cold at the doorway.
  // Keep tight 0.25 m gate on uphill ramps (climb_sin > 0.04) so the lowered belly never snags
  // on a ramp lip before the overhead beam.
  const double beam_lookahead_m = computePreAlignBeamLookaheadM(doorway_mask_centered_, climb_sin);
  const bool beam_near =
    cfg_.enable_lifter_control &&
    perception_.hasLowClearanceAlongAxis(
      pose.pos, locked_axis_rad_, -0.25, beam_lookahead_m, 0.24, 1);
  const double effective_pre_lower_du =
    (climb_sin > 0.04) ? std::min(cfg_.pre_lower_du_max_m, 0.25) : cfg_.pre_lower_du_max_m;
  if (beam_near && yaw_ok && !front_blocked && std::abs(dv) <= 0.12 &&
      du <= effective_pre_lower_du &&
      lifter.valid && lifter.pos == 0 && !lifter_commanded_lower_)
  {
    target_lower_pos_ = chooseLowerPostureLocked(pose.pos, locked_axis_rad_);
    publishLifterCmd(target_lower_pos_);
    lifter_commanded_lower_ = true;
    lifter_cmd_time_ = now_t;
    RCLCPP_INFO(
      logger_, "PRE_ALIGN_APPROACH: pre-lowering chassis to pos=%u while rolling to mouth (du=%.2f dv=%.2f)",
      target_lower_pos_, du, dv);
  }

  // Safe rolling-lower glide window: while still safely outside the overhead beam (du > 0.15 m
  // AND no beam within 0.55 m ahead of robot center), let the chassis keep rolling forward at a
  // capped speed so the 1.0 s lift stroke overlaps with doorway approach.
  const bool beam_close_ahead =
    perception_.hasLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.25, 0.55, 0.24, 1);
  const bool lifter_descending =
    cfg_.enable_lifter_control && lifter_commanded_lower_ && lifter.valid &&
    (!lifter.stationary || lifter.pos != static_cast<int>(target_lower_pos_));
  const bool safe_rolling_lower =
    cfg_.rolling_pre_align && yaw_ok && !front_blocked && lifter_descending &&
    (du > 0.15) && !beam_close_ahead;

  // Already inside/past staging point OR well-centered straight approach ready to enter gate:
  const bool already_at_stage = (du <= 0.12 && std::abs(dv) <= 0.08);
  const bool rolling_passthrough =
    cfg_.rolling_pre_align && yaw_ok && !front_blocked && !safe_rolling_lower &&
    (du <= 0.35 && std::abs(dv) <= 0.08);
  const bool already_in_corridor =
    spin_chk.valid && (std::abs(spin_chk.lateral_offset_m) <= 0.12) && (du <= 0.22);

  if (already_at_stage || rolling_passthrough || already_in_corridor ||
      elapsed >= cfg_.approach_timeout_sec)
  {
    setStateLocked(TunnelState::ENTRY_GATE, now_t,
                   rolling_passthrough ? "rolling pre-align ready" : "reached doorway staging");
    stepEntryGateLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  // Compute omni approach velocity toward centerline staging point
  double v_u = tunnel_align::computeSqrtDampedVelocity1D(
    du, v_along, cfg_.approach_kp, cfg_.approach_kd, cfg_.approach_max_decel, cfg_.approach_speed);
  double v_v = tunnel_align::computeSqrtDampedVelocity1D(
    dv, v_lat, cfg_.approach_kp, cfg_.approach_kd, cfg_.approach_max_decel, cfg_.approach_speed);
  if (yaw_ok && du <= 0.35 && std::abs(dv) > cfg_.lateral_entry_tol_m) {
    v_v = tunnel_align::applyBreakawayFloor1D(
      dv, v_v, v_lat, cfg_.min_entry_lateral_speed, cfg_.lateral_entry_tol_m, 0.08);
  }

  // Rolling pre-align: if laterally well-centered & yaw aligned & clear & not lowering, keep
  // smooth forward glide speed right into the mouth without braking to zero at stage_pt!
  if (cfg_.rolling_pre_align && yaw_ok && !front_blocked && std::abs(dv) <= 0.10 &&
      du > 0.0 && (!beam_near || (lifter.valid && lifter.pos == target_lower_pos_ && lifter.stationary)))
  {
    v_u = std::max(v_u, 0.72 * cfg_.approach_speed);
  } else if (safe_rolling_lower && std::abs(dv) <= 0.12) {
    v_u = std::clamp(
      std::max(v_u, cfg_.pre_lower_rolling_speed_cap), 0.0, cfg_.pre_lower_rolling_speed_cap);
  }

  // On 90-deg turns (large |dv|), prioritize lateral alignment before advancing past mouth
  if (std::abs(dv) > 0.35 && du < 0.45 && v_u > 0.0) {
    v_u *= 0.15;
  } else if (std::abs(dv) > 0.22 && du < 0.40 && v_u > 0.0) {
    v_u *= 0.25;
  }

  // Gravity-compensated uphill feedforward on ramp approaches
  if (climb_sin > 0.04 && du > 0.10 && !front_blocked) {
    v_u = std::max(v_u, std::clamp(0.45 + 2.5 * climb_sin, 0.45, 1.25));
  }

  // Hard safety gate: never advance forward into an active obstacle or while mid-lift near beam!
  if (front_blocked && v_u > 0.0) {
    v_u = 0.0;
  }
  if (cfg_.enable_lifter_control && lifter.valid && !lifter.stationary && v_u > 0.0) {
    if (safe_rolling_lower) {
      v_u = std::min(v_u, cfg_.pre_lower_rolling_speed_cap);
    } else {
      v_u = 0.0;
    }
  }

  // Clamp combined speed
  const double spd = std::hypot(v_u, v_v);
  const double cap = std::max(cfg_.approach_speed, 1.25);
  if (spd > cap && spd > 1e-6) {
    v_u *= cap / spd;
    v_v *= cap / spd;
  }

  out.override_velocity = true;
  // Bypass local_costmap inscribed check once close to mouth (aligned / stopping spin) since
  // live 3D isFrontPathBlocked + wall centerline protect the robot cleanly.
  out.bypass_local_costmap_collision = true;
  out.vx_odom = v_u * c_ax - v_v * s_ax;
  out.vy_odom = v_u * s_ax + v_v * c_ax;
  publishStatus("approaching");
  (void)path_odom;
}

void TunnelAssistController::stepEntryGateLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const std::vector<tunnel_align::Point2D> & live_pts,
  const rclcpp::Time & now_t,
  TunnelStepOutput & out)
{
  const double elapsed = (now_t - state_enter_time_).seconds();
  const LifterSnapshot lifter = perception_.getLifterSnapshot();
  updateLive3DBeamSeenLocked(pose.pos);
  const bool overhead_at_robot =
    perception_.hasLowClearanceAroundRobot(pose.pos, cfg_.raise_clearance_radius_m);

  // Mid-gate dynamic goal reversal
  const tunnel_align::TunnelEstimate est =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
  if (plan_reversal_triggered_) {
    // Same-goal reversal means the global planner detected a blockage inside/past this tunnel
    // and rerouted around it; latch a virtual blocked-tunnel plug so SmacPlanner2D does not
    // oscillate back into the doorway once the robot backs behind a wall and loses LiDAR LOS.
    if (!reversal_was_goal_change_) {
      recordBlockedTunnelLocked(doorway_center_odom_, locked_axis_rad_, now_t);
    }
    if (overhead_at_robot || est.spin_zone_blocked) {
      back_out_start_odom_ = pose.pos;
      setStateLocked(TunnelState::CORRIDOR_BACK_OUT, now_t, "plan reversed at entry gate");
      stepCorridorBackOutLocked(pose, wall_pts, live_pts, now_t, out);
    } else {
      setStateLocked(TunnelState::EXIT_RESTORE, now_t, "plan reversed before entry");
      stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
    }
    return;
  }

  // Refine axis gently from bilateral walls if visible (3.5 deg cap with mask, 20 deg unmasked)
  const bool has_mask_anchor = perception_.usingStaticTunnelMask() && doorway_mask_centered_;
  refineLockedTunnelAxis(
    locked_axis_rad_, est, has_mask_anchor,
    /*in_traverse=*/false, /*past_beam=*/false);
  refineUnmaskedDoorwayCenter(
    doorway_center_odom_, pose.pos, locked_axis_rad_, est, has_mask_anchor);

  publishCmdSpin(0.0);
  publishTunnelAxis(locked_axis_rad_);
  publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
  publishAheadHint(true, locked_axis_rad_, 0.3);

  // 1. Yaw alignment gate (must finish at TOP so gimbal forward-locks cleanly before lowering!)
  const bool yaw_ok = !lifter.valid || lifter.yaw_aligned || (elapsed >= cfg_.align_timeout_sec);

  // 2. Lifter lowering gate (only lower AFTER yaw_ok so gimbal forward-lock finishes at TOP!)
  const double climb_sin = perception_.computeClimbSin(locked_axis_rad_);
  const double entry_beam_lookahead_m = computeEntryGateBeamLookaheadM(climb_sin);
  const bool beam_seen_now =
    overhead_at_robot ||
    perception_.hasLowClearanceAlongAxis(
      pose.pos, locked_axis_rad_, -0.25, entry_beam_lookahead_m, 0.24, 1);
  if (beam_seen_now) {
    entry_saw_beam_ = true;
  }
  const bool need_lower =
    cfg_.enable_lifter_control &&
    (!cfg_.lifter_lower_only_on_low_clearance || entry_saw_beam_);

  bool lifter_ok = true;
  if (need_lower && lifter.valid) {
    if (!yaw_ok) {
      lifter_ok = false;
    } else {
      if (!lifter_commanded_lower_) {
        target_lower_pos_ = chooseLowerPostureLocked(pose.pos, locked_axis_rad_);
        if (lifter.pos != static_cast<int>(target_lower_pos_)) {
          publishLifterCmd(target_lower_pos_);
          lifter_cmd_time_ = now_t;
          RCLCPP_INFO(
            logger_, "ENTRY_GATE: lowering chassis to pos=%u (current=%d)",
            target_lower_pos_, lifter.pos);
        }
        lifter_commanded_lower_ = true;
      }
      const double lift_elapsed = (lifter_cmd_time_.nanoseconds() > 0)
        ? (now_t - lifter_cmd_time_).seconds() : elapsed;
      lifter_ok =
        (lifter.pos == static_cast<int>(target_lower_pos_) && lifter.stationary) ||
        (lift_elapsed >= cfg_.lifter_timeout_sec);
    }
  } else if (cfg_.enable_lifter_control && lifter.valid && !lifter.stationary) {
    lifter_ok = false;
  }

  // 3. Lateral centering gate (start centering timeout ONLY after yaw_ok && lifter_ok!)
  // Trust bilateral wall fit only when it forms a genuine tight tunnel corridor (width <= 0.92 m,
  // overlap >= 0.45 m); otherwise trust the exact mask-centered doorway_center_odom_ so outer
  // retaining walls before the mouth never pull the robot off centerline.
  const double c_ax = std::cos(locked_axis_rad_);
  const double s_ax = std::sin(locked_axis_rad_);
  const double v_lat_meas = -pose.vx_odom * s_ax + pose.vy_odom * c_ax;

  const bool tight_bilateral_fit =
    est.valid && (est.corridor_width_m <= 0.92) && (est.bilateral_overlap_m >= 0.45);
  double lat_err = 0.0;
  bool has_lat = false;
  if (tight_bilateral_fit && !doorway_mask_centered_) {
    lat_err = est.lateral_offset_m;
    has_lat = true;
  } else if (tight_bilateral_fit && doorway_mask_centered_) {
    // Compare tight bilateral walls vs mask centerline; reject wall fits shifted > 8 cm by bevels
    const double dx = pose.pos.x - doorway_center_odom_.x;
    const double dy = pose.pos.y - doorway_center_odom_.y;
    const double mask_lat = -dx * s_ax + dy * c_ax;
    lat_err = (std::abs(est.lateral_offset_m - mask_lat) <= 0.08)
      ? est.lateral_offset_m : mask_lat;
    has_lat = true;
  } else {
    // Use lateral offset to doorway centerline when bilateral inner walls are not yet tight
    const double dx = pose.pos.x - doorway_center_odom_.x;
    const double dy = pose.pos.y - doorway_center_odom_.y;
    lat_err = -dx * s_ax + dy * c_ax;
    has_lat = true;
  }

  if (has_lat) {
    filtered_lat_err_ = has_filtered_lat_
      ? (cfg_.lateral_ema_alpha * lat_err + (1.0 - cfg_.lateral_ema_alpha) * filtered_lat_err_)
      : lat_err;
    has_filtered_lat_ = true;
  }

  double centering_elapsed = 0.0;
  if (yaw_ok && lifter_ok) {
    if (centering_start_time_.nanoseconds() == 0) {
      centering_start_time_ = now_t;
    }
    centering_elapsed = (now_t - centering_start_time_).seconds();
  }

  const bool center_ok =
    !has_lat ||
    (std::abs(filtered_lat_err_) <= cfg_.lateral_entry_tol_m) ||
    (yaw_ok && lifter_ok && centering_elapsed >= cfg_.entry_centering_timeout_sec);

  // 4. Live 3D front obstacle gate
  const bool front_blocked =
    tunnel_align::isFrontPathBlocked(live_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
  if (front_blocked) {
    if (!front_blocked_active_) {
      front_blocked_active_ = true;
      front_blocked_start_time_ = now_t;
      RCLCPP_WARN(logger_, "ENTRY_GATE: front obstacle detected inside tunnel mouth -> holding!");
    }
    const double blk_sec = (now_t - front_blocked_start_time_).seconds();
    if (cfg_.enable_blocked_back_out && blk_sec >= cfg_.blocked_abort_sec) {
      recordBlockedTunnelLocked(doorway_center_odom_, locked_axis_rad_, now_t);
      if (overhead_at_robot || est.spin_zone_blocked) {
        back_out_start_odom_ = pose.pos;
        setStateLocked(TunnelState::CORRIDOR_BACK_OUT, now_t, "entry blocked timeout");
        stepCorridorBackOutLocked(pose, wall_pts, live_pts, now_t, out);
      } else {
        setStateLocked(TunnelState::EXIT_RESTORE, now_t, "entry blocked timeout outside");
        stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
      }
      return;
    }
  } else {
    front_blocked_active_ = false;
  }

  // All gates satisfied -> enter CORRIDOR_TRAVERSE immediately on this tick!
  if (yaw_ok && lifter_ok && center_ok && !front_blocked) {
    traverse_start_odom_ = pose.pos;
    entry_centered_ = true;
    setStateLocked(TunnelState::CORRIDOR_TRAVERSE, now_t, "entry gate clear");
    stepCorridorTraverseLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  // While waiting at ENTRY_GATE: strictly v_fwd = 0, apply pure lateral centering once yaw_ok
  // (or hold full zero while lifter is moving / yaw is actively aligning).
  double vx = 0.0;
  double vy = 0.0;
  if (yaw_ok && lifter_ok && !center_ok && has_lat &&
      std::abs(filtered_lat_err_) > cfg_.lateral_deadband_m)
  {
    auto vel = tunnel_align::computeCenteredTraverseVelocity(
      locked_axis_rad_, filtered_lat_err_, 0.0, cfg_.lateral_kp, cfg_.max_lateral_speed,
      cfg_.lateral_kd, v_lat_meas, cfg_.lateral_max_decel);
    // Gentle breakaway floor for precise +-2.8 cm mouth centering
    const double v_lat_cmd = -vel.vx * s_ax + vel.vy * c_ax;
    const double boosted = tunnel_align::applyBreakawayFloor1D(
      -filtered_lat_err_, v_lat_cmd, v_lat_meas, cfg_.min_entry_lateral_speed,
      cfg_.lateral_deadband_m, 0.08);
    vx = -boosted * s_ax;
    vy = boosted * c_ax;
  }

  out.override_velocity = true;
  out.bypass_local_costmap_collision = true;
  out.vx_odom = vx;
  out.vy_odom = vy;
  publishStatus(
    std::string("gate yaw=") + (yaw_ok ? "1" : "0") +
    " lift=" + (lifter_ok ? "1" : "0") +
    " ctr=" + (center_ok ? "1" : "0") +
    " blk=" + (front_blocked ? "1" : "0"));
}

void TunnelAssistController::stepCorridorTraverseLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const std::vector<tunnel_align::Point2D> & live_pts,
  const rclcpp::Time & now_t,
  TunnelStepOutput & out)
{
  const LifterSnapshot lifter = perception_.getLifterSnapshot();
  double c_ax = std::cos(locked_axis_rad_);
  double s_ax = std::sin(locked_axis_rad_);

  // Always maintain stop-spin + locked alignment while traversing!
  publishCmdSpin(0.0);
  publishTunnelAxis(locked_axis_rad_);
  publishTunnelAlign(true, computeAlignAngleDegLocked(pose));

  // Track forward distance traveled along locked tunnel axis
  const double traveled =
    (pose.pos.x - traverse_start_odom_.x) * c_ax +
    (pose.pos.y - traverse_start_odom_.y) * s_ax;
  const double past_mouth_s =
    (pose.pos.x - doorway_center_odom_.x) * c_ax +
    (pose.pos.y - doorway_center_odom_.y) * s_ax;

  // Beam phase tracking: BEFORE_BEAM -> UNDER_BEAM -> PAST_BEAM
  updateLive3DBeamSeenLocked(pose.pos);
  const bool overhead_now = isOverheadBlockedForRaiseLocked(pose.pos, lifter, now_t);
  const bool live_3d_rear_mode =
    cfg_.use_live_3d_raise_clearance &&
    perception_.usingStaticTunnelMask() &&
    perception_.hasFreshLiveLowClearance(3.0) &&
    saw_live_3d_beam_this_crossing_ &&
    ((lifter.valid && (lifter.pos == 1 || lifter.pos == 2)) ||
     raise_overhead_state_.live_3d_cleared_mask_rim);
  const bool beam_under_or_near = live_3d_rear_mode
    ? perception_.hasLiveLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.20, 0.25, 0.24, 1)
    : perception_.hasLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.20, 0.25, 0.24, 1);
  const bool beam_immediately_ahead = live_3d_rear_mode
    ? perception_.hasLiveLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.20, 0.45, 0.24, 1)
    : perception_.hasLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.20, 0.45, 0.24, 1);
  const bool beam_ahead_for_raise = live_3d_rear_mode
    ? (perception_.hasLiveLowClearanceAlongAxis(
         pose.pos, locked_axis_rad_, -0.20, cfg_.mid_traverse_raise_lookahead_m, 0.24, 1) ||
       perception_.hasLowClearanceAlongAxis(
         pose.pos, locked_axis_rad_, 0.45, cfg_.mid_traverse_raise_lookahead_m, 0.24, 1))
    : perception_.hasLowClearanceAlongAxis(
        pose.pos, locked_axis_rad_, -0.20, cfg_.mid_traverse_raise_lookahead_m, 0.24, 1);

  const double past_beam_hyst_m =
    (perception_.usingStaticTunnelMask() && doorway_mask_centered_) ? 0.05 : 0.20;
  updateTraverseBeamPhase(
    overhead_now, beam_under_or_near, beam_immediately_ahead, beam_ahead_for_raise,
    traveled, beam_phase_, last_beam_s_, past_beam_hyst_m);

  // Evaluate corridor walls strictly along locked_axis_rad_ (restrict ROI after clearing beam
  // so distant highland walls 1.5-3.5 m ahead never prevent tunnel exit!).
  tunnel_align::TunnelEstimatorParams trav_est = cfg_.estimator;
  if (beam_phase_ == BeamPhase::PAST_BEAM) {
    trav_est.roi_max_x = std::min(trav_est.roi_max_x, cfg_.post_beam_exit_roi_max_x);
  } else if (doorway_mask_centered_) {
    trav_est.roi_max_x = std::min(trav_est.roi_max_x, 1.35);
  }
  const tunnel_align::TunnelEstimate est =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, pose.pos, locked_axis_rad_, trav_est);

  // Update exit eligibility (past beam or confirmed no beam in [-0.25, +1.35] m & past mouth)
  const bool beam_still_ahead =
    perception_.hasLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.25, 1.35, 0.24, 1);
  const bool eligible_for_exit =
    !overhead_now && !beam_immediately_ahead &&
    (beam_phase_ == BeamPhase::PAST_BEAM || (!beam_still_ahead && past_mouth_s >= 0.35));

  // If a new goal diverged after clearing the beam and bilateral walls, release immediately to
  // EXIT_RESTORE instead of driving into a single outer wall until the stall watchdog fires.
  if (shouldReleaseTraverseOnDivergedGoal(
        goal_diverged_from_axis_, eligible_for_exit, beam_phase_, est.valid, past_mouth_s))
  {
    setStateLocked(TunnelState::EXIT_RESTORE, now_t, "post-beam goal diverged");
    stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  if (shouldReleaseTraverseNearOrPastGoal(
        has_locked_goal_, pose.pos, locked_goal_odom_, locked_axis_rad_,
        eligible_for_exit, beam_phase_, est.valid, past_mouth_s))
  {
    setStateLocked(TunnelState::EXIT_RESTORE, now_t, "post-beam near or past locked goal");
    stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  // Mid-tunnel dynamic goal change / confirmed plan reversal -> smooth centered BACK_OUT!
  if (plan_reversal_triggered_) {
    if (!reversal_was_goal_change_) {
      recordBlockedTunnelLocked(doorway_center_odom_, locked_axis_rad_, now_t);
    }
    back_out_start_odom_ = pose.pos;
    setStateLocked(TunnelState::CORRIDOR_BACK_OUT, now_t, "dynamic replan reversal");
    stepCorridorBackOutLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  if (traveled > max_progress_s_ + 0.04) {
    max_progress_s_ = traveled;
    last_progress_time_ = now_t;
  }
  const double stall_sec = (now_t - last_progress_time_).seconds();

  // In unmasked mode (e.g. online SLAM), gently track tight bilateral walls before PAST_BEAM
  // so initial oblique tangents never stay frozen into a wall-grazing heading.
  if (refineLockedTunnelAxis(
        locked_axis_rad_, est,
        perception_.usingStaticTunnelMask() && doorway_mask_centered_,
        /*in_traverse=*/true, /*past_beam=*/(beam_phase_ == BeamPhase::PAST_BEAM)))
  {
    c_ax = std::cos(locked_axis_rad_);
    s_ax = std::sin(locked_axis_rad_);
    publishTunnelAxis(locked_axis_rad_);
    publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
  }

  // Single-wall exit clearance check (prevents spinning near a retaining wall on asymmetric exits)
  const auto single_wall_exit =
    tunnel_align::evaluateSingleWallExitClearance(wall_pts, pose.pos, locked_axis_rad_, 0.40, 0.48);

  if (has_last_traverse_odom_) {
    const double step_d = std::hypot(
      pose.pos.x - last_traverse_odom_.x, pose.pos.y - last_traverse_odom_.y);
    if (eligible_for_exit && !est.valid && !single_wall_exit.single_wall_too_close) {
      corridor_open_dist_ += step_d;
    } else if (est.valid || overhead_now) {
      corridor_open_dist_ = 0.0;
    }
  }
  last_traverse_odom_ = pose.pos;
  has_last_traverse_odom_ = true;

  const bool keep_ahead_hint = shouldPublishTraverseAheadHint(
    beam_phase_, eligible_for_exit, est.valid, single_wall_exit.single_wall_too_close,
    corridor_open_dist_, cfg_.exit_clear_distance);
  publishAheadHint(
    keep_ahead_hint,
    keep_ahead_hint ? locked_axis_rad_ : 0.0,
    keep_ahead_hint ? 0.2 : 0.0);

  // Check tunnel exit completion -> EXIT_RESTORE
  const bool exited_corridor =
    eligible_for_exit &&
    ((corridor_open_dist_ >= cfg_.exit_clear_distance && !est.spin_zone_blocked) ||
     (traveled >= cfg_.max_traverse_distance));
  if (exited_corridor) {
    setStateLocked(TunnelState::EXIT_RESTORE, now_t, "corridor exited cleanly");
    stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  // Compute lateral centering signal with guarded wall/mask arbitration
  const double mask_lat_err =
    -(pose.pos.x - doorway_center_odom_.x) * s_ax +
    (pose.pos.y - doorway_center_odom_.y) * c_ax;
  TraverseLateralInputs lat_in;
  lat_in.est_valid = est.valid;
  lat_in.est_lateral_offset_m = est.lateral_offset_m;
  lat_in.est_corridor_width_m = est.corridor_width_m;
  lat_in.est_bilateral_overlap_m = est.bilateral_overlap_m;
  lat_in.doorway_mask_centered = doorway_mask_centered_;
  lat_in.mask_lat_err_m = mask_lat_err;
  lat_in.past_mouth_s = past_mouth_s;
  lat_in.beam_phase = beam_phase_;
  lat_in.overhead_now = overhead_now;
  lat_in.beam_immediately_ahead = beam_immediately_ahead;
  lat_in.single_wall_too_close = single_wall_exit.single_wall_too_close;
  lat_in.single_wall_push_lat_err_m = single_wall_exit.push_lat_err_m;
  const TraverseLateralResult lat_res = selectTraverseLateralError(lat_in);
  const double raw_lat_err = lat_res.lat_err_m;
  const bool has_lat_signal = lat_res.valid;
  if (has_lat_signal) {
    filtered_lat_err_ = has_filtered_lat_
      ? (cfg_.lateral_ema_alpha * raw_lat_err + (1.0 - cfg_.lateral_ema_alpha) * filtered_lat_err_)
      : raw_lat_err;
    has_filtered_lat_ = true;
  }

  const double v_lat_meas = -pose.vx_odom * s_ax + pose.vy_odom * c_ax;
  const double climb_sin = perception_.computeClimbSin(locked_axis_rad_);
  const double robot_tilt_rad = perception_.getRobotTiltRad();
  const bool on_ramp_now = perception_.hasLidarOdom() && (robot_tilt_rad >= 3.5 * kPi / 180.0);

  // Release temporary ramp-crest unstick window once moved >= 0.25 m
  if (stall_unstick_active_ &&
      std::hypot(pose.pos.x - stall_unstick_odom_.x, pose.pos.y - stall_unstick_odom_.y) >= 0.25)
  {
    stall_unstick_active_ = false;
  }

  // --- Lifter mid-traverse management (100% preserving eb37873 safety invariants) ---
  if (cfg_.enable_lifter_control && lifter.valid) {
    // 1. Mid-stroke pause: hold forward velocity at 0 while 4-bar lifter is actively moving
    if (!lifter.stationary) {
      if (lifter.pos != 0) {
        lifter_commanded_lower_ = false;
      }
      last_progress_time_ = now_t;  // Do not count lift stroke time as stall!
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("lifter_moving");
      return;
    }

    // 2. Pre-beam lowering if still at TOP while approaching a low beam inside the corridor
    const double lower_lookahead_m = stall_unstick_active_ ? 0.40 : (on_ramp_now ? 0.44 : 0.62);
    const bool beam_entering =
      overhead_now ||
      perception_.hasLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.20, lower_lookahead_m, 0.24, 1);
    MidTraverseLiftFlags lift_flags{
      lifter_commanded_top_,
      lifter_commanded_lower_,
      (lifter_cmd_time_.nanoseconds() > 0) ? lifter_cmd_time_.seconds() : 0.0};
    MidTraverseLiftInputs lift_in;
    lift_in.now_sec = now_t.seconds();
    lift_in.lifter_pos = lifter.pos;
    lift_in.beam_phase = beam_phase_;
    lift_in.overhead_now = overhead_now;
    lift_in.beam_immediately_ahead = beam_immediately_ahead;
    lift_in.beam_ahead_for_raise = beam_ahead_for_raise;
    lift_in.beam_entering = beam_entering;
    lift_in.stop_for_mid_traverse_raise = cfg_.stop_for_mid_traverse_raise;
    lift_in.lifter_timeout_sec = cfg_.lifter_timeout_sec;

    const bool was_commanded_lower = lifter_commanded_lower_;
    const auto lower_act = evaluateMidTraverseLower(lift_in, lift_flags);
    lifter_commanded_top_ = lift_flags.commanded_top;
    lifter_commanded_lower_ = lift_flags.commanded_lower;
    if (lower_act == MidTraverseLowerAction::COMMAND_LOWER) {
      target_lower_pos_ = chooseLowerPostureLocked(pose.pos, locked_axis_rad_);
      publishLifterCmd(target_lower_pos_);
      if (!was_commanded_lower) {
        lifter_cmd_time_ = now_t;
        last_progress_time_ = now_t;
      } else {
        lifter_cmd_time_ = now_t;
      }
      RCLCPP_INFO(
        logger_, "CORRIDOR_TRAVERSE: beam entering within %.2fm -> lowering TOP -> pos=%u",
        lower_lookahead_m, target_lower_pos_);
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("mid_traverse_lower");
      return;
    } else if (lower_act == MidTraverseLowerAction::HOLD_LOWER_PENDING) {
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("mid_traverse_lower");
      return;
    }

    // 3. Proactive BOTTOM -> MIDDLE ramp-crest lift (eb37873 invariant)
    if (lifter.pos == 1 && !tried_middle_this_traverse_ && !middle_stalled_this_traverse_ &&
        ((climb_sin >= 0.08) || (cfg_.conservative_lower_posture && climb_sin <= -0.10)))
    {
      int ahead_ultra = 0, ahead_med = 0, roof_ultra = 0, roof_med = 0;
      perception_.inspectLiveClearanceTier(pose.pos, locked_axis_rad_, 0.15, 1.05, 0.24, ahead_ultra, ahead_med);
      perception_.inspectLiveClearanceTier(pose.pos, locked_axis_rad_, -0.25, 0.25, 0.24, roof_ultra, roof_med);
      tunnel_align::ProactiveMiddleInputs pin;
      pin.allow_downhill_crest_lift = cfg_.conservative_lower_posture;
      pin.has_live_lc = perception_.hasFreshLiveLowClearance(3.0);
      pin.tried_middle_this_traverse = tried_middle_this_traverse_;
      pin.middle_stalled_this_traverse = middle_stalled_this_traverse_;
      pin.climb_sin = climb_sin;
      pin.ahead_med = ahead_med;
      pin.ahead_ultra = ahead_ultra;
      pin.roof_med = roof_med;
      pin.roof_ultra = roof_ultra;
      if (tunnel_align::shouldProactivelyLiftBottomToMiddle(pin)) {
        tried_middle_this_traverse_ = true;
        target_lower_pos_ = 2U;
        lifter_commanded_top_ = false;
        lifter_commanded_lower_ = false;
        publishLifterCmd(2U);
        lifter_cmd_time_ = now_t;
        last_progress_time_ = now_t;
        RCLCPP_INFO(
          logger_, "CORRIDOR_TRAVERSE: proactive BOTTOM -> MIDDLE on ramp (climb=%.1fdeg)",
          std::asin(std::clamp(climb_sin, -1.0, 1.0)) * 180.0 / kPi);
        out.override_velocity = true;
        out.bypass_local_costmap_collision = true;
        out.vx_odom = 0.0;
        out.vy_odom = 0.0;
        publishStatus("proactive_middle");
        return;
      }
    }

    // 4. Mid-traverse raise back to TOP once strictly PAST_BEAM (before steep exit ramps)
    const auto raise_act = evaluateMidTraverseRaise(lift_in, lift_flags);
    lifter_commanded_top_ = lift_flags.commanded_top;
    lifter_commanded_lower_ = lift_flags.commanded_lower;
    if (raise_act == MidTraverseRaiseAction::COMMAND_RAISE_TOP) {
      publishLifterCmd(0U);
      lifter_cmd_time_ = now_t;
      last_progress_time_ = now_t;
      RCLCPP_INFO(
        logger_, "CORRIDOR_TRAVERSE: cleared low beam (traveled=%.2fm) -> raising chassis to TOP",
        traveled);
      if (cfg_.stop_for_mid_traverse_raise) {
        out.override_velocity = true;
        out.bypass_local_costmap_collision = true;
        out.vx_odom = 0.0;
        out.vy_odom = 0.0;
        publishStatus("mid_traverse_raise");
        return;
      }
    } else if (raise_act == MidTraverseRaiseAction::HOLD_RAISE_WAIT) {
      last_progress_time_ = now_t;
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("mid_traverse_raise_wait");
      return;
    }
  }

  // --- Live 3D front obstacle safety gate ---
  const bool front_blocked =
    tunnel_align::isFrontPathBlocked(live_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
  if (front_blocked) {
    if (!front_blocked_active_) {
      front_blocked_active_ = true;
      front_blocked_start_time_ = now_t;
      RCLCPP_WARN(logger_, "CORRIDOR_TRAVERSE: front obstacle detected -> holding in corridor!");
    }
    front_clear_start_time_ = rclcpp::Time(0, 0, clock_->get_clock_type());
    last_progress_time_ = now_t;  // Obstruction wait is tracked by front_blocked_start_time_
    const double blk_sec = (now_t - front_blocked_start_time_).seconds();
    if (cfg_.enable_blocked_back_out && blk_sec >= cfg_.blocked_abort_sec) {
      recordBlockedTunnelLocked(doorway_center_odom_, locked_axis_rad_, now_t);
      const tunnel_align::Point2D blocked_spot{
        pose.pos.x + 0.50 * c_ax, pose.pos.y + 0.50 * s_ax};
      if (std::hypot(
            blocked_spot.x - doorway_center_odom_.x,
            blocked_spot.y - doorway_center_odom_.y) > 0.65)
      {
        recordBlockedTunnelLocked(blocked_spot, locked_axis_rad_, now_t);
      }
      back_out_start_odom_ = pose.pos;
      setStateLocked(TunnelState::CORRIDOR_BACK_OUT, now_t, "corridor front blocked timeout");
      stepCorridorBackOutLocked(pose, wall_pts, live_pts, now_t, out);
      return;
    }
    out.override_velocity = true;
    out.bypass_local_costmap_collision = true;
    out.vx_odom = 0.0;
    out.vy_odom = 0.0;
    publishStatus("hold_blocked");
    return;
  } else if (front_blocked_active_) {
    if (front_clear_start_time_.nanoseconds() == 0) {
      front_clear_start_time_ = now_t;
    }
    if ((now_t - front_clear_start_time_).seconds() < cfg_.blocked_clear_resume_sec) {
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("blocked_clearing");
      return;
    }
    front_blocked_active_ = false;
    last_progress_time_ = now_t;
  }

  // --- Stall recovery ladder (exact eb37873 logic) ---
  if (cfg_.enable_lifter_control && lifter.valid && ramp_surge_state_ == 0) {
    // A. Uphill lip run-up surge at MIDDLE/TOP when stalled >= 1.0 s on uphill >= 3.2 deg
    if (stall_sec >= 1.0 && (lifter.pos == 2 || lifter.pos == 0) &&
        climb_sin >= 0.055 && ramp_surge_attempts_ < 2)
    {
      ramp_surge_attempts_++;
      ramp_surge_state_ = 1;
      bottom_unstick_surge_ = false;
      ramp_surge_start_time_ = now_t;
      last_progress_time_ = now_t;
      RCLCPP_WARN(
        logger_, "CORRIDOR_TRAVERSE stalled %.1fs uphill (pos=%d climb=%.1fdeg) -> uphill surge #%d!",
        stall_sec, lifter.pos, std::asin(std::clamp(climb_sin, -1.0, 1.0)) * 180.0 / kPi,
        ramp_surge_attempts_);
    } else if (stall_sec >= 1.0 && lifter.pos == 1) {
      const bool roof_too_close =
        overhead_now ||
        perception_.hasLowClearanceAlongAxis(pose.pos, locked_axis_rad_, -0.25, 0.48, 0.24, 1);
      if (!roof_too_close && stall_unstick_count_ < 3) {
        // Clear overhead -> raise temporarily to TOP to clear ramp crest
        stall_unstick_count_++;
        stall_unstick_active_ = true;
        stall_unstick_odom_ = pose.pos;
        lifter_commanded_lower_ = false;
        publishLifterCmd(0U);
        lifter_cmd_time_ = now_t;
        last_progress_time_ = now_t;
        RCLCPP_WARN(
          logger_, "CORRIDOR_TRAVERSE stalled %.1fs at BOTTOM with clear roof (unstick #%d) -> TOP!",
          stall_sec, stall_unstick_count_);
        out.override_velocity = true;
        out.bypass_local_costmap_collision = true;
        out.vx_odom = 0.0;
        out.vy_odom = 0.0;
        publishStatus("unstick_top");
        return;
      }

      // Check verified ramp/crest BOTTOM -> MIDDLE lift (exact supervisor sampling boxes)
      int roof_ultra = 0, roof_med = 0, ahead_ultra = 0, ahead_med = 0;
      perception_.inspectLiveClearanceTier(pose.pos, locked_axis_rad_, -0.24, 0.24, 0.22, roof_ultra, roof_med);
      perception_.inspectLiveClearanceTier(pose.pos, locked_axis_rad_, -0.25, 0.85, 0.24, ahead_ultra, ahead_med);
      tunnel_align::UnstickMiddleInputs uin;
      uin.has_lidar_odom = perception_.hasLidarOdom();
      uin.has_live_lc = perception_.hasFreshLiveLowClearance(3.0);
      uin.tried_middle_this_traverse = tried_middle_this_traverse_;
      uin.middle_stalled_this_traverse = middle_stalled_this_traverse_;
      uin.robot_tilt_rad = robot_tilt_rad;
      uin.roof_med = roof_med;
      uin.roof_ultra = roof_ultra;
      uin.ahead_med = ahead_med;
      uin.ahead_ultra = ahead_ultra;
      if (tunnel_align::shouldUnstickLiftBottomToMiddle(uin)) {
        tried_middle_this_traverse_ = true;
        target_lower_pos_ = 2U;
        lifter_commanded_top_ = false;
        lifter_commanded_lower_ = false;
        publishLifterCmd(2U);
        lifter_cmd_time_ = now_t;
        last_progress_time_ = now_t;
        RCLCPP_WARN(
          logger_,
          "CORRIDOR_TRAVERSE stalled %.1fs at BOTTOM (tilt=%.1fdeg roof_m=%d roof_u=%d ahead_m=%d ahead_u=%d) -> MIDDLE!",
          stall_sec, robot_tilt_rad * 180.0 / kPi, roof_med, roof_ultra, ahead_med, ahead_ultra);
        out.override_velocity = true;
        out.bypass_local_costmap_collision = true;
        out.vx_odom = 0.0;
        out.vy_odom = 0.0;
        publishStatus("unstick_middle");
        return;
      }

      // Ultra-low tunnel 1-shot centered pull-back & re-center / surge
      if (stall_sec >= 1.2 && ramp_surge_attempts_ < 1) {
        ramp_surge_attempts_++;
        ramp_surge_state_ = 1;
        bottom_unstick_surge_ = true;
        ramp_surge_start_time_ = now_t;
        last_progress_time_ = now_t;
        RCLCPP_WARN(
          logger_,
          "CORRIDOR_TRAVERSE snagged %.1fs at BOTTOM (tilt=%.1fdeg lat=%.3fm roof_m=%d roof_u=%d) -> micro-surge!",
          stall_sec, robot_tilt_rad * 180.0 / kPi, filtered_lat_err_, roof_med, roof_ultra);
      }
    } else if (stall_sec >= 1.3 && lifter.pos == 2) {
      // Stalled at MIDDLE under low roof -> drop back to BOTTOM
      middle_stalled_this_traverse_ = true;
      target_lower_pos_ = 1U;
      lifter_commanded_top_ = false;
      lifter_commanded_lower_ = false;
      publishLifterCmd(1U);
      lifter_cmd_time_ = now_t;
      last_progress_time_ = now_t;
      RCLCPP_WARN(logger_, "CORRIDOR_TRAVERSE stalled %.1fs at MIDDLE -> dropping to BOTTOM!", stall_sec);
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("middle_fallback_bottom");
      return;
    }

    // 4.0 s unrecoverable stall watchdog -> cleanly back out instead of sitting wedged forever
    if (stall_sec >= 4.0 && cfg_.enable_blocked_back_out) {
      if (!overhead_now && !beam_immediately_ahead && !est.spin_zone_blocked && traveled >= 1.5) {
        setStateLocked(TunnelState::EXIT_RESTORE, now_t, "stall watchdog cleared tunnel");
        stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
      } else {
        back_out_start_odom_ = pose.pos;
        setStateLocked(TunnelState::CORRIDOR_BACK_OUT, now_t, "traverse 4.0s stall watchdog");
        stepCorridorBackOutLocked(pose, wall_pts, live_pts, now_t, out);
      }
      return;
    }
  }

  // --- Forward speed profile (cruise + uphill feedforward + ramp surge + post-pullback recenter) ---
  const bool climbing_uphill = (climb_sin >= 0.04);
  double fwd_speed = 0.0;

  if (!entry_centered_) {
    // Re-centering pause after flat-ground snag pull-back: center within +-2.8 cm (max 0.85 s)
    if (recenter_start_time_.nanoseconds() == 0) {
      recenter_start_time_ = now_t;
    }
    const double rec_dt = (now_t - recenter_start_time_).seconds();
    if (!has_lat_signal || std::abs(filtered_lat_err_) <= cfg_.lateral_entry_tol_m ||
        rec_dt >= cfg_.entry_centering_timeout_sec)
    {
      entry_centered_ = true;
      cruise_start_time_ = now_t;
      last_progress_time_ = now_t;
    } else {
      last_progress_time_ = now_t;
      fwd_speed = 0.0;
    }
  }

  if (entry_centered_) {
    const double ramp_t = std::max(cfg_.traverse_accel_time_sec, 0.05);
    const double ramp = (climbing_uphill || ramp_surge_state_ != 0)
      ? 1.0
      : std::clamp((now_t - cruise_start_time_).seconds() / ramp_t, 0.45, 1.0);
    fwd_speed = cfg_.traverse_speed * ramp;

    if (has_lat_signal && std::abs(filtered_lat_err_) > cfg_.lateral_cruise_slow_m &&
        !climbing_uphill && ramp_surge_state_ == 0)
    {
      const double ratio = std::clamp(
        1.0 - (std::abs(filtered_lat_err_) - cfg_.lateral_cruise_slow_m) / 0.12, 0.55, 1.0);
      fwd_speed *= ratio;
    }

    fwd_speed = tunnel_align::computeUphillFeedforwardSpeed(fwd_speed, climb_sin, 2.30, 4.8, 0.04);

    if (ramp_surge_state_ == 1) {
      const double surge_dt = (now_t - ramp_surge_start_time_).seconds();
      const double pull_dur = bottom_unstick_surge_ ? 0.35 : 0.55;
      const double pull_spd = bottom_unstick_surge_ ? -0.55 : -0.95;
      const bool rear_blocked = tunnel_align::isFrontPathBlocked(
        live_pts, pose.pos, tunnel_align::normalizeAngleRad(locked_axis_rad_ + kPi), cfg_.estimator);
      if (surge_dt >= pull_dur || rear_blocked) {
        if (bottom_unstick_surge_ && !climbing_uphill && has_lat_signal &&
            std::abs(filtered_lat_err_) > 0.035)
        {
          // Flat-ground doorway snag with lateral error: re-center cleanly before advancing!
          ramp_surge_state_ = 0;
          bottom_unstick_surge_ = false;
          entry_centered_ = false;
          recenter_start_time_ = now_t;
          last_progress_time_ = now_t;
          fwd_speed = 0.0;
          RCLCPP_INFO(
            logger_,
            "CORRIDOR_TRAVERSE BOTTOM-unstick pull-back complete (lat=%.3fm) -> re-centering!",
            filtered_lat_err_);
        } else {
          ramp_surge_state_ = 2;
          ramp_surge_start_time_ = now_t;
          last_progress_time_ = now_t;
        }
      } else {
        fwd_speed = pull_spd;
      }
    } else if (ramp_surge_state_ == 2) {
      const double surge_dt = (now_t - ramp_surge_start_time_).seconds();
      const double charge_dur = bottom_unstick_surge_ ? 0.90 : 1.50;
      const double charge_spd = bottom_unstick_surge_ ? 1.45 : 2.35;
      if (surge_dt >= charge_dur ||
          (!bottom_unstick_surge_ && surge_dt >= 0.60 && climb_sin < 0.025))
      {
        ramp_surge_state_ = 0;
        bottom_unstick_surge_ = false;
        last_progress_time_ = now_t;
      } else {
        fwd_speed = charge_spd;
      }
    }
  }

  const double lat_input =
    (has_lat_signal && std::abs(filtered_lat_err_) > cfg_.lateral_deadband_m)
    ? filtered_lat_err_ : 0.0;
  auto vel_odom = tunnel_align::computeCenteredTraverseVelocity(
    locked_axis_rad_, lat_input, fwd_speed, cfg_.lateral_kp, cfg_.max_lateral_speed,
    cfg_.lateral_kd, v_lat_meas, cfg_.lateral_max_decel);
  if (!entry_centered_ && has_lat_signal && std::abs(filtered_lat_err_) > cfg_.lateral_deadband_m) {
    const double v_lat_cmd = -vel_odom.vx * s_ax + vel_odom.vy * c_ax;
    const double boosted = tunnel_align::applyBreakawayFloor1D(
      -filtered_lat_err_, v_lat_cmd, v_lat_meas, cfg_.min_entry_lateral_speed,
      cfg_.lateral_deadband_m, 0.08);
    vel_odom.vx = -boosted * s_ax;
    vel_odom.vy = boosted * c_ax;
  }

  out.override_velocity = true;
  out.bypass_local_costmap_collision = true;
  out.vx_odom = vel_odom.vx;
  out.vy_odom = vel_odom.vy;
  publishStatus("traversing");
}

void TunnelAssistController::stepCorridorBackOutLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const std::vector<tunnel_align::Point2D> & live_pts,
  const rclcpp::Time & now_t,
  TunnelStepOutput & out)
{
  const double c_ax = std::cos(locked_axis_rad_);
  const double s_ax = std::sin(locked_axis_rad_);
  const double back_heading = tunnel_align::normalizeAngleRad(locked_axis_rad_ + kPi);

  // Maintain stop-spin + locked alignment + safe lowered lifter while backing out!
  publishCmdSpin(0.0);
  publishTunnelAxis(locked_axis_rad_);
  publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
  publishAheadHint(true, locked_axis_rad_, 0.2);

  const LifterSnapshot lifter = perception_.getLifterSnapshot();
  const bool overhead_now = isOverheadBlockedForRaiseLocked(pose.pos, lifter, now_t);
  const tunnel_align::TunnelEstimate est =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
  const bool clear_for_restore = !overhead_now && !est.spin_zone_blocked;

  // Safety guard: if a dynamic replan reversal happened right after mid-traverse raise to TOP,
  // NEVER reverse a raised turret back under the low overhead beam behind us — re-lower to
  // BOTTOM first before backing out!
  const bool beam_behind =
    cfg_.enable_lifter_control &&
    perception_.hasLowClearanceAlongAxis(pose.pos, back_heading, -0.25, 0.95, 0.24, 1);
  if (cfg_.enable_lifter_control && lifter.valid && (beam_behind || overhead_now)) {
    if (lifter.pos == 0) {
      const double retry_sec = std::min(1.5, std::max(0.5, 0.4 * cfg_.lifter_timeout_sec));
      if (!lifter_commanded_lower_ || (now_t - lifter_cmd_time_).seconds() >= retry_sec) {
        publishLifterCmd(1U);
        target_lower_pos_ = 1U;
        lifter_commanded_lower_ = true;
        lifter_cmd_time_ = now_t;
        RCLCPP_WARN(
          logger_,
          "CORRIDOR_BACK_OUT: low beam behind while at TOP -> re-lowering to BOTTOM before backing out!");
      }
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("back_out_lowering");
      return;
    }
    lifter_commanded_lower_ = false;
    if (!lifter.stationary && (now_t - lifter_cmd_time_).seconds() < cfg_.lifter_timeout_sec) {
      back_out_last_progress_time_ = now_t;
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("back_out_lifter_wait");
      return;
    }
  }

  if (has_last_back_odom_) {
    const double step_d = std::hypot(pose.pos.x - last_back_odom_.x, pose.pos.y - last_back_odom_.y);
    // Do NOT require !est.valid here: est looks +1.10 m FORWARD into the tunnel mouth we are
    // backing away from, so it stays valid even after the robot is 1 m clear in the open field!
    if (clear_for_restore) {
      back_clear_dist_ += step_d;
    } else {
      back_clear_dist_ = 0.0;
    }
  }
  last_back_odom_ = pose.pos;
  has_last_back_odom_ = true;

  const double back_traveled = std::hypot(
    pose.pos.x - back_out_start_odom_.x, pose.pos.y - back_out_start_odom_.y);
  if (back_traveled > back_out_max_traveled_ + 0.04) {
    back_out_max_traveled_ = back_traveled;
    back_out_last_progress_time_ = now_t;
  }
  const double back_stall_sec = (now_t - back_out_last_progress_time_).seconds();
  const double back_elapsed = (now_t - state_enter_time_).seconds();
  const bool rear_blocked =
    tunnel_align::isFrontPathBlocked(live_pts, pose.pos, back_heading, cfg_.estimator);

  // Belly-wedged unwedge rescue during CORRIDOR_BACK_OUT (matches legacy supervisor invariant):
  // If high-centered on a ramp crest at BOTTOM (< 4 cm motion for >= 1.2 s), raise to TOP
  // (when overhead and rear are clear) or MIDDLE (on a ramp with medium clearance) so wheels
  // regain traction cleanly instead of wedging forever in CORRIDOR_BACK_OUT!
  if (cfg_.enable_lifter_control && lifter.valid && !rear_blocked) {
    if (!lifter.stationary && (now_t - lifter_cmd_time_).seconds() < cfg_.lifter_timeout_sec) {
      back_out_last_progress_time_ = now_t;
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("back_out_unwedge_wait");
      return;
    }
    if (!back_out_unwedged_ && lifter.pos == 1 && back_stall_sec >= 1.2) {
      int roof_ultra = 0;
      int roof_med = 0;
      int ahead_ultra = 0;
      int ahead_med = 0;
      perception_.inspectLiveClearanceTier(
        pose.pos, locked_axis_rad_, -0.24, 0.24, 0.22, roof_ultra, roof_med);
      perception_.inspectLiveClearanceTier(
        pose.pos, back_heading, 0.15, 0.95, 0.24, ahead_ultra, ahead_med);
      const bool has_live_lc = perception_.hasFreshLiveLowClearance(3.0);
      const double robot_tilt_rad = perception_.getRobotTiltRad();
      bool safe_to_unwedge = !overhead_now && !beam_behind;
      if (!safe_to_unwedge) {
        tunnel_align::UnstickMiddleInputs uin;
        uin.has_lidar_odom = perception_.hasLidarOdom();
        uin.has_live_lc = has_live_lc;
        uin.tried_middle_this_traverse = false;
        uin.middle_stalled_this_traverse = back_out_middle_stalled_;
        uin.robot_tilt_rad = robot_tilt_rad;
        uin.roof_ultra = roof_ultra;
        uin.roof_med = roof_med;
        uin.ahead_ultra = ahead_ultra;
        uin.ahead_med = ahead_med;
        safe_to_unwedge = tunnel_align::shouldUnstickLiftBottomToMiddle(uin);
      }
      if (safe_to_unwedge) {
        back_out_unwedged_ = true;
        const uint8_t rescue_pos = (overhead_now || beam_behind) ? 2U : 0U;
        if (rescue_pos == 0U) {
          lifter_commanded_lower_ = false;
        }
        target_lower_pos_ = rescue_pos;
        publishLifterCmd(rescue_pos);
        lifter_cmd_time_ = now_t;
        back_out_last_progress_time_ = now_t;
        RCLCPP_WARN(
          logger_,
          "CORRIDOR_BACK_OUT belly-wedged at BOTTOM (moved=%.2fm stall=%.1fs tilt=%.1fdeg "
          "overhead=%d roof_m=%d roof_u=%d) -> lifting to pos=%u to unwedge!",
          back_traveled, back_stall_sec, robot_tilt_rad * 180.0 / kPi,
          overhead_now ? 1 : 0, roof_med, roof_ultra, rescue_pos);
        out.override_velocity = true;
        out.bypass_local_costmap_collision = true;
        out.vx_odom = 0.0;
        out.vy_odom = 0.0;
        publishStatus("back_out_unwedge_lift");
        return;
      }
    } else if (back_out_unwedged_ && !back_out_middle_stalled_ && lifter.pos == 2 &&
               back_stall_sec >= 1.5 && (overhead_now || beam_behind))
    {
      // Safety fallback: if MIDDLE contacts a low roof during back-out, drop back to BOTTOM
      back_out_middle_stalled_ = true;
      target_lower_pos_ = 1U;
      publishLifterCmd(1U);
      lifter_cmd_time_ = now_t;
      back_out_last_progress_time_ = now_t;
      RCLCPP_WARN(
        logger_, "CORRIDOR_BACK_OUT stalled %.1fs at MIDDLE -> dropping back to BOTTOM!",
        back_stall_sec);
      out.override_velocity = true;
      out.bypass_local_costmap_collision = true;
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
      publishStatus("back_out_middle_fallback");
      return;
    }
  }

  if (clear_for_restore &&
      (back_clear_dist_ >= 0.45 || back_traveled >= 2.5 || rear_blocked || back_elapsed >= 4.5))
  {
    setStateLocked(TunnelState::EXIT_RESTORE, now_t, "backed out clear of tunnel");
    stepExitRestoreLocked(pose, wall_pts, live_pts, now_t, out);
    return;
  }

  // Check rear obstacle safety while still under beam / in tight walls
  if (rear_blocked) {
    out.override_velocity = true;
    out.bypass_local_costmap_collision = true;
    out.vx_odom = 0.0;
    out.vy_odom = 0.0;
    publishStatus("back_out_rear_blocked");
    return;
  }

  // Uphill reverse feedforward + stalled breakaway boost so backing off a ramp crest never stalls
  const double back_climb_sin = perception_.computeClimbSin(back_heading);
  double eff_back_speed = cfg_.back_out_speed;
  if (back_climb_sin >= 0.03) {
    eff_back_speed = std::max(
      eff_back_speed, std::clamp(cfg_.back_out_speed + 5.5 * back_climb_sin, 0.90, 1.85));
  }
  if (back_stall_sec >= 0.8) {
    eff_back_speed = std::max(eff_back_speed, 1.20);
  }

  const double v_lat_meas = -pose.vx_odom * s_ax + pose.vy_odom * c_ax;
  const double lat_err = est.valid ? est.lateral_offset_m : 0.0;
  const auto vel_odom = tunnel_align::computeCenteredTraverseVelocity(
    locked_axis_rad_, lat_err, -eff_back_speed, cfg_.lateral_kp, cfg_.max_lateral_speed,
    cfg_.lateral_kd, v_lat_meas, cfg_.lateral_max_decel);

  out.override_velocity = true;
  out.bypass_local_costmap_collision = true;
  out.vx_odom = vel_odom.vx;
  out.vy_odom = vel_odom.vy;
  publishStatus("backing_out");
}

void TunnelAssistController::stepExitRestoreLocked(
  const RobotPoseOdom & pose,
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const std::vector<tunnel_align::Point2D> & live_pts,
  const rclcpp::Time & now_t,
  TunnelStepOutput & out)
{
  const LifterSnapshot lifter = perception_.getLifterSnapshot();
  const bool overhead_now = isOverheadBlockedForRaiseLocked(pose.pos, lifter, now_t);
  const tunnel_align::TunnelEstimate est =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, pose.pos, locked_axis_rad_, cfg_.estimator);

  // Never raise under an overhead beam!
  if (overhead_now) {
    publishCmdSpin(0.0);
    publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
    const bool front_blocked =
      tunnel_align::isFrontPathBlocked(live_pts, pose.pos, locked_axis_rad_, cfg_.estimator);
    const bool lifter_moving = cfg_.enable_lifter_control && lifter.valid && !lifter.stationary;
    out.override_velocity = true;
    out.bypass_local_costmap_collision = true;
    if (front_blocked || lifter_moving) {
      out.vx_odom = 0.0;
      out.vy_odom = 0.0;
    } else {
      // Inch slowly forward out from under the beam if we somehow entered EXIT_RESTORE early
      out.vx_odom = 0.35 * std::cos(locked_axis_rad_);
      out.vy_odom = 0.35 * std::sin(locked_axis_rad_);
    }
    publishStatus("exit_clearing_beam");
    return;
  }

  // Raise lifter back to TOP before releasing spin (retry if dropped, never spin while lowered!)
  if (cfg_.enable_lifter_control && lifter.valid && lifter.pos != 0) {
    const double retry_sec = std::min(1.5, std::max(0.5, 0.4 * cfg_.lifter_timeout_sec));
    if (!lifter_commanded_top_ || (now_t - lifter_cmd_time_).seconds() >= retry_sec) {
      publishLifterCmd(0U);
      lifter_commanded_top_ = true;
      lifter_cmd_time_ = now_t;
      RCLCPP_INFO(logger_, "EXIT_RESTORE: raising chassis to TOP (from pos=%d)", lifter.pos);
    }
    publishCmdSpin(0.0);
    publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
    out.override_velocity = true;
    out.bypass_local_costmap_collision = true;
    out.vx_odom = 0.0;
    out.vy_odom = 0.0;
    publishStatus("exit_raising_top");
    return;
  } else if (cfg_.enable_lifter_control && lifter.valid && !lifter.stationary &&
             (now_t - lifter_cmd_time_).seconds() < cfg_.lifter_timeout_sec)
  {
    publishCmdSpin(0.0);
    publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
    out.override_velocity = true;
    out.bypass_local_costmap_collision = true;
    out.vx_odom = 0.0;
    out.vy_odom = 0.0;
    publishStatus("exit_lifter_settling");
    return;
  }

  // If spin box is still blocked by a close flanking wall, hand translation back to Pure Pursuit
  // while keeping cmd_spin = 0 until the robot moves clear (NEVER spin inside a tight gap!).
  if (est.spin_zone_blocked) {
    publishCmdSpin(0.0);
    publishTunnelAlign(false, 0.0);
    publishAheadHint(false, 0.0, 0.0);
    out.override_velocity = false;
    out.bypass_local_costmap_collision = false;
    publishStatus("exit_wait_spin_clear");
    return;
  }

  // Fully clear -> restore spinning open-field pursuit!
  publishTunnelAlign(false, 0.0);
  publishCmdSpin(cfg_.resume_spin_speed);
  publishAheadHint(false, 0.0, 0.0);
  has_last_exited_tunnel_ = true;
  last_exited_doorway_odom_ = doorway_center_odom_;
  last_exited_axis_rad_ = locked_axis_rad_;
  post_crossing_cooldown_until_ =
    now_t + rclcpp::Duration::from_seconds(cfg_.post_crossing_cooldown_sec);
  setStateLocked(TunnelState::OPEN_FIELD, now_t, "tunnel complete, spin restored");
  publishStatus("open_field");
  out.override_velocity = false;
  out.bypass_local_costmap_collision = false;
}

void TunnelAssistController::watchdogCallback()
{
  if (!cfg_.enabled) {
    return;
  }

  rclcpp::Time now_t;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (!activated_ || !clock_) {
      return;
    }
    now_t = clock_->now();
    // If computeVelocityCommands() ran recently (< 0.25 s), FollowPath owns control.
    if (last_compute_time_.nanoseconds() > 0 && (now_t - last_compute_time_).seconds() < 0.25) {
      return;
    }
  }

  // FollowPath is idle / finished / canceled: enforce under-beam & tight-gap safety!
  perception_.refreshMaskTransform();
  const RobotPoseOdom pose = perception_.lookupRobotPoseOdom();
  if (!pose.valid) {
    return;
  }
  std::vector<tunnel_align::Point2D> wall_pts;
  std::vector<tunnel_align::Point2D> live_pts;
  perception_.getWallPoints(wall_pts, live_pts);
  const LifterSnapshot lifter = perception_.getLifterSnapshot();

  std::lock_guard<std::mutex> lk(state_mtx_);
  const bool overhead_low = isOverheadBlockedForRaiseLocked(pose.pos, lifter, now_t);
  last_robot_odom_ = pose.pos;
  has_last_robot_odom_ = true;
  tickBlockedTunnelPublisherLocked(now_t, false);
  const tunnel_align::TunnelEstimate est =
    tunnel_align::evaluateTunnelAtLockedHeading(wall_pts, pose.pos, locked_axis_rad_, cfg_.estimator);

  WatchdogSafetyInputs win;
  win.state = state_;
  win.lifter_valid = lifter.valid;
  win.lifter_pos = lifter.pos;
  win.lifter_stationary = lifter.stationary;
  win.enable_lifter_control = cfg_.enable_lifter_control;
  win.overhead_low = overhead_low;
  win.spin_zone_blocked = est.spin_zone_blocked;
  win.align_active = align_active_;
  win.open_field_spin_paused = open_field_spin_paused_;

  const WatchdogSafetyAction act = evaluateIdleWatchdogSafety(win);

  if (act.hold_stop_spin) {
    if (state_ == TunnelState::OPEN_FIELD && !align_active_) {
      open_field_spin_paused_ = true;
    }
    publishCmdSpin(0.0);
  }
  if (act.keep_align_locked) {
    publishTunnelAxis(locked_axis_rad_);
    publishTunnelAlign(true, computeAlignAngleDegLocked(pose));
  }
  if (act.command_raise_top) {
    if (!watchdog_raising_top_) {
      publishLifterCmd(0U);
      watchdog_raising_top_ = true;
      watchdog_raise_start_time_ = now_t;
      RCLCPP_INFO(
        logger_, "TunnelAssistController Watchdog: idle outside low beam -> safely raising to TOP!");
    } else if ((now_t - watchdog_raise_start_time_).seconds() >= cfg_.lifter_timeout_sec) {
      // Timeout guard: re-issue once
      publishLifterCmd(0U);
      watchdog_raise_start_time_ = now_t;
    }
    return;
  }
  if (act.resume_open_field_spin) {
    open_field_spin_paused_ = false;
    publishCmdSpin(cfg_.resume_spin_speed);
    RCLCPP_INFO(
      logger_,
      "TunnelAssistController Watchdog: open-field spin guard cleared -> resuming spin (%.2f rad/s)",
      cfg_.resume_spin_speed);
  }
  if (act.release_to_open_field) {
    open_field_spin_paused_ = false;
    publishTunnelAlign(false, 0.0);
    publishCmdSpin(cfg_.resume_spin_speed);
    publishAheadHint(false, 0.0, 0.0);
    if (state_ != TunnelState::OPEN_FIELD) {
      setStateLocked(TunnelState::OPEN_FIELD, now_t, "watchdog restored clear idle state");
    }
    watchdog_raising_top_ = false;
  }
  last_robot_odom_ = pose.pos;
  has_last_robot_odom_ = true;
  publishMarkersLocked(pose.pos, 0.0, 0.0);
}

}  // namespace pb_omni_pid_pursuit_controller
