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

#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__TUNNEL_ASSIST_CONTROLLER_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__TUNNEL_ASSIST_CONTROLLER_HPP_

#include <tf2_ros/buffer.h>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pb_omni_pid_pursuit_controller/tunnel_perception_cache.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tunnel_align/tunnel_geometry.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace pb_omni_pid_pursuit_controller
{

enum class TunnelState
{
  OPEN_FIELD = 0,
  PRE_ALIGN_APPROACH = 1,
  ENTRY_GATE = 2,
  CORRIDOR_TRAVERSE = 3,
  CORRIDOR_BACK_OUT = 4,
  EXIT_RESTORE = 5,
};

const char * tunnelStateName(TunnelState s);

enum class BeamPhase
{
  BEFORE_BEAM = 0,
  UNDER_BEAM = 1,
  PAST_BEAM = 2,
};

struct TunnelAssistConfig
{
  bool enabled = false;
  TunnelPerceptionConfig perception;

  // Output topic names (identical hardware contract to tunnel_align_supervisor / gimbal_bridge)
  std::string cmd_spin_topic = "cmd_spin";
  std::string tunnel_align_topic = "tunnel_align";
  std::string tunnel_axis_topic = "tunnel_axis_odom_rad";
  std::string lifter_cmd_topic = "lifter_cmd";
  std::string status_topic = "tunnel_align_status";
  std::string marker_topic = "tunnel_align_markers";
  std::string tunnel_ahead_hint_topic = "tunnel_ahead_hint";
  std::string blocked_tunnel_topic = "blocked_tunnel_obstacles";

  // Firmware alignment contract
  tunnel_align::AlignAngleMode align_mode = tunnel_align::AlignAngleMode::RELATIVE_GIMBAL;
  double align_angle_sign = 1.0;
  int chassis_symmetry_fold = 4;

  // Lifter control
  bool enable_lifter_control = true;
  bool lifter_lower_only_on_low_clearance = true;
  bool stop_for_mid_traverse_raise = true;
  bool conservative_lower_posture = true;
  bool trigger_only_on_tunnel_mask = true;
  double lifter_timeout_sec = 4.5;
  double raise_clearance_radius_m = 0.32;
  bool use_live_3d_raise_clearance = true;
  double live_3d_raise_clear_confirm_sec = 0.25;
  double mid_traverse_raise_lookahead_m = 0.95;

  // Rolling pre-align & approach
  bool rolling_pre_align = true;
  double pre_lower_du_max_m = 0.55;
  double pre_lower_rolling_speed_cap = 0.45;
  double resume_spin_speed = 3.14;
  double align_timeout_sec = 4.0;
  double doorway_stage_dist_m = 0.65;
  double approach_speed = 1.00;
  double approach_kp = 2.8;
  double approach_kd = 0.25;
  double approach_max_decel = 1.6;
  double approach_timeout_sec = 8.0;

  // Centered corridor traversal
  double traverse_speed = 1.25;
  double traverse_accel_time_sec = 0.25;
  double lateral_kp = 3.6;
  double lateral_kd = 0.30;
  double lateral_max_decel = 1.8;
  double max_lateral_speed = 0.60;
  double min_entry_lateral_speed = 0.22;
  double entry_centering_timeout_sec = 0.85;
  double lateral_ema_alpha = 0.55;
  double lateral_deadband_m = 0.002;
  double lateral_entry_tol_m = 0.028;
  double lateral_cruise_slow_m = 0.045;
  double max_traverse_distance = 6.5;
  double exit_clear_distance = 0.50;
  double post_beam_exit_roi_max_x = 1.05;

  // Auto-trigger & abort/back-out
  tunnel_align::PathTriggerParams path_trigger;
  tunnel_align::TunnelEstimatorParams estimator;
  int auto_trigger_confirm_ticks = 4;
  int plan_reversal_confirm_ticks = 4;
  double post_crossing_cooldown_sec = 1.2;
  double blocked_abort_sec = 2.5;
  double blocked_clear_resume_sec = 0.40;
  double back_out_speed = 0.45;
  bool enable_blocked_back_out = true;
  bool enable_blocked_tunnel_detour = true;
  double blocked_tunnel_ttl_sec = 20.0;
};

struct TunnelStepOutput
{
  bool override_velocity = false;
  bool bypass_local_costmap_collision = false;
  double vx_odom = 0.0;
  double vy_odom = 0.0;
  TunnelState state = TunnelState::OPEN_FIELD;
};

/// Pure state-machine helper exposed for unit testing of the watchdog safety invariant.
struct WatchdogSafetyInputs
{
  TunnelState state = TunnelState::OPEN_FIELD;
  bool lifter_valid = false;
  int lifter_pos = 0;
  bool lifter_stationary = true;
  bool enable_lifter_control = true;
  bool overhead_low = false;
  bool spin_zone_blocked = false;
  bool align_active = false;
  bool open_field_spin_paused = false;
};

struct WatchdogSafetyAction
{
  bool hold_stop_spin = false;
  bool keep_align_locked = false;
  bool command_raise_top = false;
  bool release_to_open_field = false;
  bool resume_open_field_spin = false;
};

/// Determine safe idle/cancel watchdog action when FollowPath is not actively stepping.
/// Guarantees the robot NEVER raises into a low overhead beam and NEVER resumes chassis spin
/// inside a tight gap, while safely finishing TOP-raise + spin-restore once clear.
WatchdogSafetyAction evaluateIdleWatchdogSafety(const WatchdogSafetyInputs & in);

/// Inputs for hybrid mask-vs-live-3D overhead arbitration when deciding whether it is safe to
/// raise the lifter back to TOP.
struct RaiseOverheadInputs
{
  bool use_live_3d_raise_clearance = true;
  bool using_static_mask = false;
  bool has_fresh_live_3d = false;
  bool lifter_valid = false;
  int lifter_pos = 0;  // 0=TOP, 1=BOTTOM, 2=MIDDLE
  bool saw_live_3d_beam = false;
  bool mask_overhead = false;
  bool live_3d_overhead = false;
  double now_sec = 0.0;
  double clear_confirm_sec = 0.25;
};

struct RaiseOverheadState
{
  bool live_clear_timer_active = false;
  double live_clear_start_sec = 0.0;
  bool live_3d_cleared_mask_rim = false;
};

/// Decide whether overhead clearance is still blocked for raising back to TOP.
/// Overrides an over-painted static mask rim ONLY when live 3D `/low_clearance_map` is fresh,
/// the chassis is currently lowered, live 3D actually saw a low beam during this crossing, and
/// live 3D reports overhead clear continuously for `>= clear_confirm_sec`.
bool evaluateOverheadBlockedForRaise(
  const RaiseOverheadInputs & in, RaiseOverheadState & state);

/// Mutable lifter-command handshake flags tracked during CORRIDOR_TRAVERSE.
struct MidTraverseLiftFlags
{
  bool commanded_top = false;
  bool commanded_lower = false;
  double cmd_time_sec = 0.0;
};

/// Pure snapshot of beam/lifter perception inputs for mid-traverse raise/lower decisions.
struct MidTraverseLiftInputs
{
  double now_sec = 0.0;
  int lifter_pos = 1;  // 0=TOP, 1=BOTTOM, 2=MIDDLE
  BeamPhase beam_phase = BeamPhase::BEFORE_BEAM;
  bool overhead_now = false;
  bool beam_immediately_ahead = false;
  bool beam_ahead_for_raise = false;
  bool beam_entering = false;
  bool stop_for_mid_traverse_raise = true;
  double lifter_timeout_sec = 4.5;
};

enum class MidTraverseLowerAction
{
  NONE = 0,
  COMMAND_LOWER = 1,       // First tick: publish lower cmd & log once, hold velocity 0
  HOLD_LOWER_PENDING = 2,  // Subsequent ticks while waiting for C-board actuation: hold velocity 0
};

enum class MidTraverseRaiseAction
{
  NONE = 0,
  COMMAND_RAISE_TOP = 1,   // First tick PAST_BEAM with clear raise lookahead: publish TOP cmd
  HOLD_RAISE_WAIT = 2,     // Waiting for commanded TOP raise to reach pos=0 before timeout
};

/// Advance CORRIDOR_TRAVERSE beam phase (BEFORE_BEAM -> UNDER_BEAM -> PAST_BEAM).
/// Transitioning to PAST_BEAM strictly requires `!beam_ahead_for_raise` so brief roof gaps
/// or upcoming beams within braking distance never trigger premature mid-traverse TOP raises.
void updateTraverseBeamPhase(
  bool overhead_now,
  bool beam_under_or_near,
  bool beam_immediately_ahead,
  bool beam_ahead_for_raise,
  double traveled_m,
  BeamPhase & beam_phase,
  double & last_beam_s,
  double past_beam_hysteresis_m = 0.20);

/// Decide whether a TOP chassis inside CORRIDOR_TRAVERSE must lower for an incoming low beam.
/// Always clears `flags.commanded_top` on lowering so completing the lower NEVER deadlocks in
/// `mid_traverse_raise_wait`, and deduplicates commands/logs while waiting for C-board motion.
MidTraverseLowerAction evaluateMidTraverseLower(
  const MidTraverseLiftInputs & in, MidTraverseLiftFlags & flags);

/// Decide whether a lowered chassis inside CORRIDOR_TRAVERSE should raise back to TOP once
/// strictly PAST_BEAM and clear beyond `mid_traverse_raise_lookahead_m`, or wait for a pending
/// commanded TOP raise to complete.
MidTraverseRaiseAction evaluateMidTraverseRaise(
  const MidTraverseLiftInputs & in, MidTraverseLiftFlags & flags);

/// Refine `locked_axis_rad` toward a valid bilateral wall estimate `est`:
/// - When `has_static_mask` is true: strictly caps entry refinement to 3.5 deg and disables
///   in-traverse updates (preserving static-mask & sim invariants).
/// - When unmasked at entry (`!in_traverse`): snaps oblique path tangents up to
///   `max_unmasked_entry_shift_deg` (default 20 deg) with gain 0.35.
/// - When unmasked during `CORRIDOR_TRAVERSE` (`in_traverse && !past_beam`): gently steps
///   (gain 0.12, max 1.5 deg/tick) only on tight, well-overlapped walls (<=0.98 m, >=0.45 m)
///   within 18 deg.
bool refineLockedTunnelAxis(
  double & locked_axis_rad,
  const tunnel_align::TunnelEstimate & est,
  bool has_static_mask,
  bool in_traverse,
  bool past_beam,
  double max_unmasked_entry_shift_deg = 20.0);

/// Refine `doorway_center_odom` laterally onto the bilateral wall centerline when unmasked
/// (e.g. online SLAM) so an oblique initial trigger point never pulls ENTRY_GATE off-center.
bool refineUnmaskedDoorwayCenter(
  tunnel_align::Point2D & doorway_center_odom,
  const tunnel_align::Point2D & robot_odom,
  double locked_axis_rad,
  const tunnel_align::TunnelEstimate & est,
  bool has_static_mask);

/// Compute confirmation ticks required before OPEN_FIELD -> PRE_ALIGN_APPROACH.
/// Enables close-range fast-confirm both for static-mask doorways and for aligned,
/// confirmed unmasked SLAM doorways so TunnelAssistController takes over before
/// OmniPidPursuitController's 0.60 m local-costmap collision check brakes at narrow mouths.
int computeTunnelTriggerConfirmTicks(
  int base_confirm_ticks,
  bool has_mask_anchor,
  double dist_along_path_m,
  double stage_dv_m,
  bool by_low_clearance,
  double corridor_width_m);

/// Verify bilateral static flanking wall support around an unmasked low-clearance doorway
/// trigger so open-field vehicles (turret overhangs) can never engage PRE_ALIGN_APPROACH.
bool hasBilateralWallsForUnmaskedLowClearance(
  const std::vector<tunnel_align::Point2D> & wall_pts,
  const tunnel_align::Point2D & center_odom,
  double heading_rad,
  const tunnel_align::TunnelEstimatorParams & base_est);

/// Overhead-beam lookahead distance (m) during PRE_ALIGN_APPROACH.
/// Keeps 1.15 m on uphill ramps (climb_sin > 0.04) so the lowered belly never snags a ramp lip;
/// widens unmasked flat-ground lookahead to 2.00 m (masked stays 1.65 m).
double computePreAlignBeamLookaheadM(bool doorway_mask_centered, double climb_sin);

/// Overhead-beam lookahead distance (m) during ENTRY_GATE.
/// Keeps 0.95 m on uphill ramps (climb_sin > 0.04); widens flat-ground lookahead to 2.15 m
/// so staging 0.65 m before outer tunnel side walls still detects the central low beam once
/// at ENTRY_GATE instead of starting at TOP and braking again mid-corridor.
double computeEntryGateBeamLookaheadM(double climb_sin);

/// Decide whether CORRIDOR_TRAVERSE should keep publishing `tunnel_ahead_hint=true`.
/// Releases the hint early once PAST_BEAM, clear of bilateral/single exit walls, and at least
/// min(0.25 m, 0.5 * exit_clear_distance_m) into open exit space so TrimUnsafeGoalPath can
/// sanitize wall-hugging goals before EXIT_RESTORE hands control back to OPEN_FIELD.
bool shouldPublishTraverseAheadHint(
  BeamPhase beam_phase,
  bool eligible_for_exit,
  bool walls_valid,
  bool single_wall_too_close,
  double corridor_open_dist_m,
  double exit_clear_distance_m);

struct TraverseLateralInputs
{
  bool est_valid = false;
  double est_lateral_offset_m = 0.0;
  double est_corridor_width_m = 0.0;
  double est_bilateral_overlap_m = 0.0;
  bool doorway_mask_centered = false;
  double mask_lat_err_m = 0.0;
  double past_mouth_s = 0.0;
  BeamPhase beam_phase = BeamPhase::BEFORE_BEAM;
  bool overhead_now = false;
  bool beam_immediately_ahead = false;
  bool single_wall_too_close = false;
  double single_wall_push_lat_err_m = 0.0;
  double max_wall_vs_mask_diff_m = 0.08;
};

struct TraverseLateralResult
{
  bool valid = false;
  double lat_err_m = 0.0;
};

/// Select lateral centering error during CORRIDOR_TRAVERSE.
/// Guards masked short tunnels against wide outer-wall mixes (`width > 0.94 m` or
/// disagreement > `max_wall_vs_mask_diff_m` with the calibrated doorway centerline) and
/// restricts single-wall exit repulsion strictly to `BeamPhase::PAST_BEAM` clear of beams.
TraverseLateralResult selectTraverseLateralError(const TraverseLateralInputs & in);

/// Decide whether CORRIDOR_TRAVERSE should immediately release to EXIT_RESTORE once the robot
/// has cleared the overhead beam and bilateral tunnel walls AND has reached/passed its locked
/// Nav2 goal along `locked_axis_rad` (`goal_ahead_s <= goal_release_ahead_m`) or the remaining
/// vector to that goal diverges off-axis (`goal_ahead_s / goal_dist < 0.35`).
bool shouldReleaseTraverseNearOrPastGoal(
  bool has_locked_goal,
  const tunnel_align::Point2D & robot_odom,
  const tunnel_align::Point2D & locked_goal_odom,
  double locked_axis_rad,
  bool eligible_for_exit,
  BeamPhase beam_phase,
  bool walls_valid,
  double past_mouth_s,
  double goal_release_ahead_m = 0.20);

struct BlockedTunnelEntry
{
  double x = 0.0;
  double y = 0.0;
  double axis_rad = 0.0;
  double expire_sec = 0.0;
};

/// Determine whether a mid-tunnel global plan reversal (during ENTRY_GATE or CORRIDOR_TRAVERSE)
/// should abort the active crossing. Always accepts genuine goal changes; same-goal reversals are
/// accepted ONLY when the 3D live front-obstacle gate confirms the corridor ahead is blocked
/// (ignoring transient 2D global_costmap pinch noise on narrow clear tunnels).
bool shouldAcceptMidTunnelPlanReversal(bool goal_changed, bool front_blocked_active);

/// Decide whether CORRIDOR_TRAVERSE should immediately release to EXIT_RESTORE when a newly
/// received goal diverges from `locked_axis_rad` after the robot has already cleared the
/// overhead beam and bilateral tunnel walls (preventing post-exit wall-ramming when a goal
/// finishes near a single outer arena wall and the next leg turns perpendicular or back).
bool shouldReleaseTraverseOnDivergedGoal(
  bool goal_diverged,
  bool eligible_for_exit,
  BeamPhase beam_phase,
  bool walls_valid,
  double past_mouth_s);

/// Filter virtual blocked-tunnel obstacle points so no point falls within `min_robot_clearance_m`
/// of the robot's current odom position. Prevents global_costmap from marking the robot's own
/// footprint LETHAL (`Starting point in lethal space!`) while the robot is still backing out of
/// the blocked tunnel.
std::vector<tunnel_align::Point2D> filterBlockedObstaclePointsOutsideRobot(
  const std::vector<tunnel_align::Point2D> & pts,
  const tunnel_align::Point2D & robot_odom,
  double min_robot_clearance_m = 0.75);

/// TTL-managed registry of temporarily blocked tunnels used to inject virtual lethal obstacles
/// into global_costmap (triggering SmacPlanner2D detour around an enemy-occupied tunnel).
class BlockedTunnelRegistry
{
public:
  void recordBlockedTunnel(
    double x, double y, double axis_rad, double now_sec, double ttl_sec,
    double merge_radius_m = 0.60);

  size_t pruneExpired(double now_sec);
  size_t activeCount() const { return entries_.size(); }
  void clear() { entries_.clear(); }

  /// Generate a 2D rotated obstacle patch covering [-half_length_m, +half_length_m] along
  /// axis_rad and [-half_width_m, +half_width_m] across axis_rad for every active entry.
  std::vector<tunnel_align::Point2D> generateObstaclePoints(
    double now_sec,
    double half_length_m = 0.45,
    double half_width_m = 0.45,
    double spacing_m = 0.10);

private:
  std::vector<BlockedTunnelEntry> entries_;
};

/// Modular in-controller tunnel crossing state machine + 20 Hz lifecycle safety watchdog.
/// Owned by OmniPidPursuitController when `tunnel_assist.enabled` is true.
class TunnelAssistController
{
public:
  TunnelAssistController() = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & plugin_name,
    const std::shared_ptr<tf2_ros::Buffer> & tf_buffer);

  void activate();
  void deactivate();
  void cleanup();

  bool isEnabled() const { return cfg_.enabled; }
  bool isTunnelActive() const;
  TunnelState currentState() const;

  /// Notify controller of a freshly received global plan (from OmniPidPursuitController::setPlan).
  void onNewGlobalPlan(const nav_msgs::msg::Path & path);

  /// Execute one control tick inside OmniPidPursuitController::computeVelocityCommands.
  TunnelStepOutput step(
    const nav_msgs::msg::Path & active_plan,
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const geometry_msgs::msg::Twist & robot_velocity);

  /// Publish lightweight RViz HUD (floating 3D status text, velocity vector, tunnel geometry).
  void publishDiagnosticsHud(double cmd_vx_odom, double cmd_vy_odom);

private:
  void loadParameters(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::string & prefix);

  void setStateLocked(TunnelState next, const rclcpp::Time & now_t, const std::string & reason);

  void publishCmdSpin(double spin_rad_s);
  void publishTunnelAlign(bool active, double angle_deg);
  void publishTunnelAxis(double axis_odom_rad);
  void publishLifterCmd(uint8_t pos_cmd);
  void publishAheadHint(bool active, double heading_odom_rad, double dist_m);
  void maybeResumeOpenFieldSpinLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & wall_pts);
  void publishStatus(const std::string & extra);
  void recordBlockedTunnelLocked(
    const tunnel_align::Point2D & center_odom, double axis_rad, const rclcpp::Time & now_t);
  void tickBlockedTunnelPublisherLocked(const rclcpp::Time & now_t, bool force_publish = false);
  void publishMarkersLocked(
    const tunnel_align::Point2D & robot_odom, double cmd_vx_odom, double cmd_vy_odom);

  double computeAlignAngleDegLocked(const RobotPoseOdom & pose) const;
  void updateLive3DBeamSeenLocked(const tunnel_align::Point2D & robot_odom);
  bool isOverheadBlockedForRaiseLocked(
    const tunnel_align::Point2D & robot_odom,
    const LifterSnapshot & lifter,
    const rclcpp::Time & now_t);
  uint8_t chooseLowerPostureLocked(
    const tunnel_align::Point2D & robot_odom, double heading_rad,
    int * out_medium_low = nullptr, int * out_ultra_low = nullptr) const;
  bool refineDoorwayWithMaskOrWallsLocked(
    tunnel_align::DoorwayEstimate & dw,
    const std::vector<tunnel_align::Point2D> & wall_pts) const;

  void stepOpenFieldLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & path_odom,
    const std::vector<tunnel_align::Point2D> & wall_pts,
    const std::vector<tunnel_align::Point2D> & live_pts,
    const rclcpp::Time & now_t,
    TunnelStepOutput & out);

  void stepPreAlignApproachLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & path_odom,
    const std::vector<tunnel_align::Point2D> & wall_pts,
    const std::vector<tunnel_align::Point2D> & live_pts,
    const rclcpp::Time & now_t,
    TunnelStepOutput & out);

  void stepEntryGateLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & wall_pts,
    const std::vector<tunnel_align::Point2D> & live_pts,
    const rclcpp::Time & now_t,
    TunnelStepOutput & out);

  void stepCorridorTraverseLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & wall_pts,
    const std::vector<tunnel_align::Point2D> & live_pts,
    const rclcpp::Time & now_t,
    TunnelStepOutput & out);

  void stepCorridorBackOutLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & wall_pts,
    const std::vector<tunnel_align::Point2D> & live_pts,
    const rclcpp::Time & now_t,
    TunnelStepOutput & out);

  void stepExitRestoreLocked(
    const RobotPoseOdom & pose,
    const std::vector<tunnel_align::Point2D> & wall_pts,
    const std::vector<tunnel_align::Point2D> & live_pts,
    const rclcpp::Time & now_t,
    TunnelStepOutput & out);

  void watchdogCallback();

  TunnelAssistConfig cfg_;
  TunnelPerceptionCache perception_;

  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("TunnelAssistController")};

  rclcpp_lifecycle::LifecyclePublisher<example_interfaces::msg::Float32>::SharedPtr cmd_spin_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Vector3>::SharedPtr tunnel_align_pub_;
  rclcpp_lifecycle::LifecyclePublisher<example_interfaces::msg::Float32>::SharedPtr tunnel_axis_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::UInt8>::SharedPtr lifter_cmd_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr ahead_hint_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr blocked_tunnel_pub_;

  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  mutable std::mutex state_mtx_;
  bool activated_ = false;
  TunnelState state_ = TunnelState::OPEN_FIELD;
  rclcpp::Time state_enter_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_compute_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time post_crossing_cooldown_until_{0, 0, RCL_ROS_TIME};
  bool has_last_exited_tunnel_ = false;
  tunnel_align::Point2D last_exited_doorway_odom_{0.0, 0.0};
  double last_exited_axis_rad_ = 0.0;

  // Locked tunnel geometry
  double locked_axis_rad_ = 0.0;
  tunnel_align::Point2D doorway_center_odom_{0.0, 0.0};
  tunnel_align::Point2D stage_pt_odom_{0.0, 0.0};
  double locked_opening_width_m_ = 0.85;
  bool doorway_mask_centered_ = false;
  bool align_active_ = false;

  // Detection & reversal debounce
  int ahead_confirm_ticks_ = 0;
  int reversal_ticks_ = 0;
  bool plan_reversal_triggered_ = false;
  bool goal_diverged_from_axis_ = false;
  bool reversal_was_goal_change_ = false;
  bool has_locked_goal_ = false;
  tunnel_align::Point2D locked_goal_odom_{0.0, 0.0};
  int turn_away_ticks_ = 0;

  // Traverse / lifter / stall / surge state
  tunnel_align::Point2D traverse_start_odom_{0.0, 0.0};
  rclcpp::Time cruise_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time centering_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time recenter_start_time_{0, 0, RCL_ROS_TIME};
  bool entry_centered_ = false;
  bool has_filtered_lat_ = false;
  double filtered_lat_err_ = 0.0;
  double corridor_open_dist_ = 0.0;
  tunnel_align::Point2D last_traverse_odom_{0.0, 0.0};
  bool has_last_traverse_odom_ = false;

  BeamPhase beam_phase_ = BeamPhase::BEFORE_BEAM;
  double last_beam_s_ = 0.0;
  uint8_t target_lower_pos_ = 1U;
  bool lifter_commanded_lower_ = false;
  bool lifter_commanded_top_ = false;
  bool entry_saw_beam_ = false;
  bool saw_live_3d_beam_this_crossing_ = false;
  RaiseOverheadState raise_overhead_state_;
  rclcpp::Time lifter_cmd_time_{0, 0, RCL_ROS_TIME};
  bool tried_middle_this_traverse_ = false;
  bool middle_stalled_this_traverse_ = false;
  int stall_unstick_count_ = 0;
  bool stall_unstick_active_ = false;
  tunnel_align::Point2D stall_unstick_odom_{0.0, 0.0};

  // Progress / stall / ramp surge
  double max_progress_s_ = 0.0;
  rclcpp::Time last_progress_time_{0, 0, RCL_ROS_TIME};
  int ramp_surge_state_ = 0;  // 0=normal, 1=pull-back, 2=forward charge
  int ramp_surge_attempts_ = 0;
  bool bottom_unstick_surge_ = false;
  rclcpp::Time ramp_surge_start_time_{0, 0, RCL_ROS_TIME};

  // Front obstacle gating
  bool front_blocked_active_ = false;
  rclcpp::Time front_blocked_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time front_clear_start_time_{0, 0, RCL_ROS_TIME};

  // Back-out tracking
  tunnel_align::Point2D back_out_start_odom_{0.0, 0.0};
  double back_clear_dist_ = 0.0;
  tunnel_align::Point2D last_back_odom_{0.0, 0.0};
  bool has_last_back_odom_ = false;
  bool back_out_unwedged_ = false;
  bool back_out_middle_stalled_ = false;
  double back_out_max_traveled_ = 0.0;
  rclcpp::Time back_out_last_progress_time_{0, 0, RCL_ROS_TIME};

  // Watchdog idle raise timer
  rclcpp::Time watchdog_raise_start_time_{0, 0, RCL_ROS_TIME};
  bool watchdog_raising_top_ = false;
  bool open_field_spin_paused_ = false;

  // Cached telemetry for RViz 3D HUD markers
  double last_cmd_spin_ = 3.14;
  tunnel_align::Point2D last_robot_odom_{0.0, 0.0};
  bool has_last_robot_odom_ = false;

  // Temporarily blocked tunnel detour registry
  BlockedTunnelRegistry blocked_tunnels_;
  double last_blocked_pub_sec_ = -1e9;
};

}  // namespace pb_omni_pid_pursuit_controller

#endif  // PB_OMNI_PID_PURSUIT_CONTROLLER__TUNNEL_ASSIST_CONTROLLER_HPP_
