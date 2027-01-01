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

#include "pb_omni_pid_pursuit_controller/omni_pid_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using nav2_util::declare_parameter_if_not_declared;
using nav2_util::geometry_utils::euclidean_distance;
using std::abs;
using std::hypot;
using std::max;
using std::min;
using namespace nav2_costmap_2d;  // NOLINT
using rcl_interfaces::msg::ParameterType;

namespace pb_omni_pid_pursuit_controller
{

void OmniPidPursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  node_ = parent;
  if (!node) {
    throw nav2_core::PlannerException("Unable to lock node!");
  }

  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  tf_ = tf;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  double transform_tolerance = 1.0;
  double control_frequency = 20.0;
  max_robot_pose_search_dist_ = getCostmapMaxExtent();

  declare_parameter_if_not_declared(
    node, plugin_name_ + ".translation_kp", rclcpp::ParameterValue(3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".translation_ki", rclcpp::ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".translation_kd", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_rotation", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotation_kp", rclcpp::ParameterValue(3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotation_ki", rclcpp::ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotation_kd", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_max_sum_error", rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_dist", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_velocity_scaled_lookahead_dist", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_lookahead_dist", rclcpp::ParameterValue(0.2));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_lookahead_dist", rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_time", rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_interpolation", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_rotate_to_heading", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_rotate_to_heading_treshold", rclcpp::ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_approach_linear_velocity", rclcpp::ParameterValue(0.05));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".approach_velocity_scaling_dist", rclcpp::ParameterValue(0.6));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_linear_min", rclcpp::ParameterValue(-3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_linear_max", rclcpp::ParameterValue(3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_angular_min", rclcpp::ParameterValue(-3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".v_angular_max", rclcpp::ParameterValue(3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_robot_pose_search_dist",
    rclcpp::ParameterValue(getCostmapMaxExtent()));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".curvature_min", rclcpp::ParameterValue(0.4));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".curvature_max", rclcpp::ParameterValue(0.7));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".reduction_ratio_at_high_curvature", rclcpp::ParameterValue(0.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".curvature_forward_dist", rclcpp::ParameterValue(0.7));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".curvature_backward_dist", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_velocity_scaling_factor_rate", rclcpp::ParameterValue(0.9));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_chord_deviation", rclcpp::ParameterValue(0.06));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_costmap_los_clamp", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".los_cost_threshold", rclcpp::ParameterValue(253));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".cte_kp", rclcpp::ParameterValue(1.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_cte_vel", rclcpp::ParameterValue(0.4));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_curvature_linear_velocity", rclcpp::ParameterValue(0.25));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".collision_check_dist", rclcpp::ParameterValue(0.6));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_collision_check", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_dist_filter_alpha", rclcpp::ParameterValue(0.2));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_lookahead_dist_rate", rclcpp::ParameterValue(0.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_lookahead_velocity_profile", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_max_lat_accel", rclcpp::ParameterValue(1.65));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_max_decel", rclcpp::ParameterValue(2.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_horizon_m", rclcpp::ParameterValue(2.2));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_brake_lead_dist_m", rclcpp::ParameterValue(0.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_brake_lead_time_sec", rclcpp::ParameterValue(0.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".pose_lead_time_sec", rclcpp::ParameterValue(0.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_pose_lead_dist_m", rclcpp::ParameterValue(0.70));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_goal_braking_profile", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_goal_max_decel", rclcpp::ParameterValue(1.8));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".profile_goal_stop_margin_m", rclcpp::ParameterValue(0.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_active_reverse_braking", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".active_reverse_brake_kp", rclcpp::ParameterValue(2.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".active_reverse_brake_deadband", rclcpp::ParameterValue(0.20));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".active_reverse_brake_min_speed", rclcpp::ParameterValue(0.25));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".active_reverse_brake_max_vel", rclcpp::ParameterValue(3.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".chassis_twist_topic", rclcpp::ParameterValue(std::string("chassis_odom_twist")));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".chassis_twist_timeout_sec", rclcpp::ParameterValue(0.25));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_soft_costmap_repulsion", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".repulsion_sample_radius_m", rclcpp::ParameterValue(0.28));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".repulsion_cost_threshold", rclcpp::ParameterValue(180));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".repulsion_gain", rclcpp::ParameterValue(0.30));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_repulsion_vel", rclcpp::ParameterValue(0.25));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_open_field_detour", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".detour_probe_dist_m", rclcpp::ParameterValue(0.60));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".detour_max_speed", rclcpp::ParameterValue(0.95));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".detour_evade_speed", rclcpp::ParameterValue(0.55));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".detour_max_duration_sec", rclcpp::ParameterValue(3.0));

  node->get_parameter(plugin_name_ + ".translation_kp", translation_kp_);
  node->get_parameter(plugin_name_ + ".translation_ki", translation_ki_);
  node->get_parameter(plugin_name_ + ".translation_kd", translation_kd_);
  node->get_parameter(plugin_name_ + ".enable_rotation", enable_rotation_);
  node->get_parameter(plugin_name_ + ".rotation_kp", rotation_kp_);
  node->get_parameter(plugin_name_ + ".rotation_ki", rotation_ki_);
  node->get_parameter(plugin_name_ + ".rotation_kd", rotation_kd_);
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance);
  node->get_parameter(plugin_name_ + ".min_max_sum_error", min_max_sum_error_);
  node->get_parameter(plugin_name_ + ".lookahead_dist", lookahead_dist_);
  node->get_parameter(
    plugin_name_ + ".use_velocity_scaled_lookahead_dist", use_velocity_scaled_lookahead_dist_);
  node->get_parameter(plugin_name_ + ".min_lookahead_dist", min_lookahead_dist_);
  node->get_parameter(plugin_name_ + ".max_lookahead_dist", max_lookahead_dist_);
  node->get_parameter(plugin_name_ + ".lookahead_time", lookahead_time_);
  node->get_parameter(plugin_name_ + ".use_interpolation", use_interpolation_);
  node->get_parameter(plugin_name_ + ".use_rotate_to_heading", use_rotate_to_heading_);
  node->get_parameter(
    plugin_name_ + ".use_rotate_to_heading_treshold", use_rotate_to_heading_treshold_);
  node->get_parameter(
    plugin_name_ + ".min_approach_linear_velocity", min_approach_linear_velocity_);
  node->get_parameter(
    plugin_name_ + ".approach_velocity_scaling_dist", approach_velocity_scaling_dist_);
  if (approach_velocity_scaling_dist_ > costmap_->getSizeInMetersX() / 2.0) {
    RCLCPP_WARN(
      logger_,
      "approach_velocity_scaling_dist is larger than forward costmap extent, "
      "leading to permanent slowdown");
  }
  node->get_parameter(plugin_name_ + ".v_linear_max", v_linear_max_);
  node->get_parameter(plugin_name_ + ".v_linear_min", v_linear_min_);
  node->get_parameter(plugin_name_ + ".v_angular_max", v_angular_max_);
  node->get_parameter(plugin_name_ + ".v_angular_min", v_angular_min_);
  node->get_parameter(plugin_name_ + ".max_robot_pose_search_dist", max_robot_pose_search_dist_);
  node->get_parameter(plugin_name_ + ".curvature_min", curvature_min_);
  node->get_parameter(plugin_name_ + ".curvature_max", curvature_max_);
  node->get_parameter(
    plugin_name_ + ".reduction_ratio_at_high_curvature", reduction_ratio_at_high_curvature_);
  node->get_parameter(plugin_name_ + ".curvature_forward_dist", curvature_forward_dist_);
  node->get_parameter(plugin_name_ + ".curvature_backward_dist", curvature_backward_dist_);
  node->get_parameter(
    plugin_name_ + ".max_velocity_scaling_factor_rate", max_velocity_scaling_factor_rate_);
  node->get_parameter(plugin_name_ + ".max_chord_deviation", max_chord_deviation_);
  node->get_parameter(plugin_name_ + ".use_costmap_los_clamp", use_costmap_los_clamp_);
  node->get_parameter(plugin_name_ + ".los_cost_threshold", los_cost_threshold_);
  node->get_parameter(plugin_name_ + ".cte_kp", cte_kp_);
  node->get_parameter(plugin_name_ + ".max_cte_vel", max_cte_vel_);
  node->get_parameter(
    plugin_name_ + ".min_curvature_linear_velocity", min_curvature_linear_velocity_);
  node->get_parameter(plugin_name_ + ".collision_check_dist", collision_check_dist_);
  node->get_parameter(plugin_name_ + ".enable_collision_check", enable_collision_check_);
  node->get_parameter(
    plugin_name_ + ".lookahead_dist_filter_alpha", lookahead_dist_filter_alpha_);
  node->get_parameter(plugin_name_ + ".max_lookahead_dist_rate", max_lookahead_dist_rate_);
  node->get_parameter(
    plugin_name_ + ".enable_lookahead_velocity_profile", enable_lookahead_velocity_profile_);
  node->get_parameter(plugin_name_ + ".profile_max_lat_accel", profile_max_lat_accel_);
  node->get_parameter(plugin_name_ + ".profile_max_decel", profile_max_decel_);
  node->get_parameter(plugin_name_ + ".profile_horizon_m", profile_horizon_m_);
  node->get_parameter(
    plugin_name_ + ".profile_brake_lead_dist_m", profile_brake_lead_dist_m_);
  node->get_parameter(
    plugin_name_ + ".profile_brake_lead_time_sec", profile_brake_lead_time_sec_);
  node->get_parameter(plugin_name_ + ".pose_lead_time_sec", pose_lead_time_sec_);
  node->get_parameter(plugin_name_ + ".max_pose_lead_dist_m", max_pose_lead_dist_m_);
  node->get_parameter(
    plugin_name_ + ".enable_goal_braking_profile", enable_goal_braking_profile_);
  node->get_parameter(plugin_name_ + ".profile_goal_max_decel", profile_goal_max_decel_);
  node->get_parameter(
    plugin_name_ + ".profile_goal_stop_margin_m", profile_goal_stop_margin_m_);
  node->get_parameter(
    plugin_name_ + ".enable_active_reverse_braking", enable_active_reverse_braking_);
  node->get_parameter(plugin_name_ + ".active_reverse_brake_kp", active_reverse_brake_kp_);
  node->get_parameter(
    plugin_name_ + ".active_reverse_brake_deadband", active_reverse_brake_deadband_);
  node->get_parameter(
    plugin_name_ + ".active_reverse_brake_min_speed", active_reverse_brake_min_speed_);
  node->get_parameter(
    plugin_name_ + ".active_reverse_brake_max_vel", active_reverse_brake_max_vel_);
  node->get_parameter(plugin_name_ + ".chassis_twist_topic", chassis_twist_topic_);
  node->get_parameter(
    plugin_name_ + ".chassis_twist_timeout_sec", chassis_twist_timeout_sec_);
  node->get_parameter(
    plugin_name_ + ".enable_soft_costmap_repulsion", enable_soft_costmap_repulsion_);
  node->get_parameter(
    plugin_name_ + ".repulsion_sample_radius_m", repulsion_sample_radius_m_);
  node->get_parameter(plugin_name_ + ".repulsion_cost_threshold", repulsion_cost_threshold_);
  node->get_parameter(plugin_name_ + ".repulsion_gain", repulsion_gain_);
  node->get_parameter(plugin_name_ + ".max_repulsion_vel", max_repulsion_vel_);
  node->get_parameter(plugin_name_ + ".enable_open_field_detour", enable_open_field_detour_);
  node->get_parameter(plugin_name_ + ".detour_probe_dist_m", detour_probe_dist_m_);
  node->get_parameter(plugin_name_ + ".detour_max_speed", detour_max_speed_);
  node->get_parameter(plugin_name_ + ".detour_evade_speed", detour_evade_speed_);
  node->get_parameter(plugin_name_ + ".detour_max_duration_sec", detour_max_duration_sec_);

  prev_detour_side_sign_ = 0;
  detour_active_sec_ = 0.0;

  last_velocity_scaling_factor_ = 1.0;
  filtered_lookahead_dist_ = min_lookahead_dist_;
  lookahead_dist_initialized_ = false;

  node->get_parameter("controller_frequency", control_frequency);

  transform_tolerance_ = tf2::durationFromSec(transform_tolerance);
  control_duration_ = 1.0 / control_frequency;

  local_path_pub_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", 1);
  carrot_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>("lookahead_point", 1);
  curvature_points_pub_ =
    node_.lock()
      ->create_publisher<visualization_msgs::msg::MarkerArray>(  // 初始化 MarkerArray Publisher
        "curvature_points_marker_array", rclcpp::QoS(10));

  move_pid_ = std::make_shared<PID>(
    control_duration_, v_linear_max_, v_linear_min_, translation_kp_, translation_kd_,
    translation_ki_);
  heading_pid_ = std::make_shared<PID>(
    control_duration_, v_angular_max_, v_angular_min_, rotation_kp_, rotation_kd_, rotation_ki_);

  if (!chassis_twist_topic_.empty()) {
    chassis_twist_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      chassis_twist_topic_, rclcpp::SensorDataQoS(),
      [this](const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        if (!std::isfinite(msg->twist.linear.x) || !std::isfinite(msg->twist.linear.y)) {
          return;
        }
        std::lock_guard<std::mutex> lock(chassis_twist_mtx_);
        chassis_vx_ = msg->twist.linear.x;
        chassis_vy_ = msg->twist.linear.y;
        chassis_twist_frame_ =
          msg->header.frame_id.empty() ? std::string("base_footprint") : msg->header.frame_id;
        last_chassis_twist_recv_ = clock_->now();
        has_chassis_twist_ = true;
      });
  }

  tunnel_assist_ = std::make_unique<TunnelAssistController>();
  tunnel_assist_->configure(node, plugin_name_, tf_);
}

void OmniPidPursuitController::cleanup()
{
  RCLCPP_INFO(
    logger_,
    "Cleaning up controller: %s of type"
    " pb_omni_pid_pursuit_controller::OmniPidPursuitController",
    plugin_name_.c_str());
  if (tunnel_assist_) {
    tunnel_assist_->cleanup();
    tunnel_assist_.reset();
  }
  chassis_twist_sub_.reset();
  local_path_pub_.reset();
  carrot_pub_.reset();
  curvature_points_pub_.reset();
}

void OmniPidPursuitController::activate()
{
  RCLCPP_INFO(
    logger_,
    "Activating controller: %s of type "
    "regulated_pure_pursuit_controller::OmniPidPursuitController",
    plugin_name_.c_str());
  local_path_pub_->on_activate();
  carrot_pub_->on_activate();
  curvature_points_pub_->on_activate();
  if (tunnel_assist_) {
    tunnel_assist_->activate();
  }
  last_velocity_scaling_factor_ = 1.0;
  filtered_lookahead_dist_ = min_lookahead_dist_;
  lookahead_dist_initialized_ = false;
  prev_detour_side_sign_ = 0;
  detour_active_sec_ = 0.0;
  has_prev_goal_pos_ = false;
  was_tunnel_override_ = false;
  transformed_plan_reaches_goal_ = false;
  {
    std::lock_guard<std::mutex> lock(chassis_twist_mtx_);
    has_chassis_twist_ = false;
    chassis_vx_ = 0.0;
    chassis_vy_ = 0.0;
  }
  has_prev_pose_vel_ = false;
  has_pose_vel_ = false;
  pose_vx_world_ = 0.0;
  pose_vy_world_ = 0.0;
  if (move_pid_) {
    move_pid_->reset();
  }
  if (heading_pid_) {
    heading_pid_->reset();
  }
  // Add callback for dynamic parameters
  auto node = node_.lock();
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&OmniPidPursuitController::dynamicParametersCallback, this, std::placeholders::_1));
}

void OmniPidPursuitController::deactivate()
{
  RCLCPP_INFO(
    logger_,
    "Deactivating controller: %s of type "
    "regulated_pure_pursuit_controller::OmniPidPursuitController",
    plugin_name_.c_str());
  if (tunnel_assist_) {
    tunnel_assist_->deactivate();
  }
  local_path_pub_->on_deactivate();
  carrot_pub_->on_deactivate();
  curvature_points_pub_->on_deactivate();
  dyn_params_handler_.reset();
}

geometry_msgs::msg::TwistStamped OmniPidPursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);

  // Keep global plan transformed & local_plan published on EVERY tick (required by
  // FakeVelTransform's odom+local_plan sync!). When actively crossing a tunnel, tolerate a
  // momentary empty/pruned plan without aborting mid-corridor.
  nav_msgs::msg::Path transformed_plan;
  bool have_transformed_plan = false;
  try {
    transformed_plan = transformGlobalPlan(pose);
    have_transformed_plan = true;
  } catch (const nav2_core::PlannerException &) {
    if (!tunnel_assist_ || !tunnel_assist_->isTunnelActive()) {
      throw;
    }
    nav_msgs::msg::Path fallback_local;
    fallback_local.header.frame_id = costmap_ros_->getBaseFrameID();
    fallback_local.header.stamp = pose.header.stamp;
    geometry_msgs::msg::PoseStamped origin_pose;
    origin_pose.header = fallback_local.header;
    origin_pose.pose.orientation.w = 1.0;
    fallback_local.poses.push_back(origin_pose);
    local_path_pub_->publish(fallback_local);
  }

  // Evaluate modular in-controller tunnel crossing state machine before locking costmap_
  if (tunnel_assist_ && tunnel_assist_->isEnabled()) {
    const TunnelStepOutput tunnel_out = tunnel_assist_->step(global_plan_, pose, velocity);
    if (tunnel_out.override_velocity) {
      was_tunnel_override_ = true;
      if (move_pid_) {
        move_pid_->reset();
      }
      geometry_msgs::msg::TwistStamped cmd_vel;
      cmd_vel.header = pose.header;
      cmd_vel.twist.linear.x = tunnel_out.vx_odom;
      cmd_vel.twist.linear.y = tunnel_out.vy_odom;
      cmd_vel.twist.angular.z = 0.0;
      return cmd_vel;
    }
  }

  if (!have_transformed_plan) {
    throw nav2_core::PlannerException("Resulting plan has 0 poses in it.");
  }

  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  std::vector<Point2D> plan_points;
  plan_points.reserve(transformed_plan.poses.size());
  for (const auto & ps : transformed_plan.poses) {
    plan_points.push_back({ps.pose.position.x, ps.pose.position.y});
  }
  auto cumulative_arc_lengths_mutable = computeCumulativeArcLengths(plan_points);
  const auto & cumulative_arc_lengths = cumulative_arc_lengths_mutable;

  // Build O(1) costmap query from robot base frame into local costmap frame
  geometry_msgs::msg::PoseStamped robot_pose_in_costmap;
  if (!transformPose(costmap_ros_->getGlobalFrameID(), pose, robot_pose_in_costmap)) {
    throw nav2_core::PlannerException(
      "Unable to transform robot pose into local costmap frame for collision checking.");
  }
  CostQuery cost_query = makeRobotFrameCostQuery(robot_pose_in_costmap);

  const std::vector<Point2D> unshifted_plan_points = plan_points;
  const bool in_open_field = !tunnel_assist_ || !tunnel_assist_->isTunnelActive();

  Point2D v_meas_base{0.0, 0.0};
  bool used_mcu_twist = false;
  const bool have_v_meas =
    getMeasuredBaseVelocity(robot_pose_in_costmap, v_meas_base, &used_mcu_twist);
  const double current_speed =
    have_v_meas ? hypot(v_meas_base.x, v_meas_base.y) : hypot(velocity.linear.x, velocity.linear.y);

  // Compensate Point-LIO pose lag using fresh 100 Hz MCU wheel twist (only when costmap LOS
  // clamp is disabled so cost_query frame never mismatches the shifted carrot geometry).
  if (
    used_mcu_twist && in_open_field && pose_lead_time_sec_ > 1e-6 &&
    max_pose_lead_dist_m_ > 1e-6 && !use_costmap_los_clamp_)
  {
    const Point2D lead_offset{
      v_meas_base.x * pose_lead_time_sec_, v_meas_base.y * pose_lead_time_sec_};
    plan_points = shiftAndPrunePathForPoseLead(
      unshifted_plan_points, lead_offset, max_pose_lead_dist_m_);
    cumulative_arc_lengths_mutable = computeCumulativeArcLengths(plan_points);
  }

  // Find velocity-scaled lookahead distance and clamp carrot by chord deviation & costmap LOS
  geometry_msgs::msg::Twist la_vel = velocity;
  if (used_mcu_twist) {
    la_vel.linear.x = v_meas_base.x;
    la_vel.linear.y = v_meas_base.y;
  }
  double lookahead_dist = getLookAheadDistance(la_vel);

  LookaheadParams lookahead_params;
  lookahead_params.lookahead_dist = lookahead_dist;
  lookahead_params.max_chord_deviation = max_chord_deviation_;
  lookahead_params.use_interpolation = use_interpolation_;
  lookahead_params.use_costmap_los_clamp = use_costmap_los_clamp_;
  lookahead_params.los_cost_threshold =
    static_cast<uint8_t>(std::clamp(los_cost_threshold_, 0, 253));
  lookahead_params.inscribed_cost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
  lookahead_params.los_step_size = std::max(costmap_->getResolution(), 0.02);

  const auto carrot_res = selectClampedLookaheadPoint(plan_points, lookahead_params, cost_query);
  geometry_msgs::msg::PoseStamped carrot_pose =
    transformed_plan.poses[std::min(carrot_res.segment_index, transformed_plan.poses.size() - 1)];
  carrot_pose.header = transformed_plan.header;
  carrot_pose.pose.position.x = carrot_res.point.x;
  carrot_pose.pose.position.y = carrot_res.point.y;
  carrot_pose.pose.position.z = 0.0;
  carrot_pub_->publish(createCarrotMsg(carrot_pose));

  const double remaining_goal_dist =
    cumulative_arc_lengths.empty() ? 0.0 : cumulative_arc_lengths.back();
  double lin_dist = hypot(carrot_pose.pose.position.x, carrot_pose.pose.position.y);
  double theta_dist = atan2(carrot_pose.pose.position.y, carrot_pose.pose.position.x);
  double angle_to_goal = tf2::getYaw(carrot_pose.pose.orientation);

  bool rotating_in_place = false;
  if (use_rotate_to_heading_) {
    angle_to_goal = tf2::getYaw(transformed_plan.poses.back().pose.orientation);
    if (fabs(angle_to_goal) > use_rotate_to_heading_treshold_) {
      lin_dist = 0.0;
      rotating_in_place = true;
    }
  }

  if (!rotating_in_place && lin_dist < 0.05 && plan_points.size() >= 2) {
    Point2D heading_pt = plan_points.back();
    const size_t start_idx = std::min(carrot_res.segment_index, plan_points.size() - 1);
    for (size_t i = start_idx; i < plan_points.size(); ++i) {
      if (hypot(plan_points[i].x, plan_points[i].y) >= 0.05) {
        heading_pt = plan_points[i];
        break;
      }
    }
    if (hypot(heading_pt.x, heading_pt.y) > 1e-4) {
      theta_dist = atan2(heading_pt.y, heading_pt.x);
    }
  }

  if (was_tunnel_override_) {
    was_tunnel_override_ = false;
    if (move_pid_) {
      move_pid_->reset();
    }
    if (heading_pid_) {
      heading_pid_->reset();
    }
  }

  auto lin_vel = std::max(0.0, move_pid_->calculate(lin_dist, 0));
  if (
    !rotating_in_place && remaining_goal_dist > 0.25 &&
    (carrot_res.clamped_by_chord || carrot_res.clamped_by_los || lin_dist < 0.20))
  {
    lin_vel = std::max(lin_vel, min_curvature_linear_velocity_);
  }
  auto angular_vel = enable_rotation_ ? heading_pid_->calculate(angle_to_goal, 0) : 0.0;

  applyCurvatureLimitation(
    plan_points, cumulative_arc_lengths, carrot_res.arc_length, transformed_plan.header,
    current_speed, transformed_plan_reaches_goal_, lin_vel);

  if (!cumulative_arc_lengths.empty() && cumulative_arc_lengths.back() < approach_velocity_scaling_dist_) {
    const double distance_to_last_pose = std::hypot(plan_points.back().x, plan_points.back().y);
    const double velocity_scaling =
      (approach_velocity_scaling_dist_ > 1e-6)
        ? (distance_to_last_pose / approach_velocity_scaling_dist_)
        : 1.0;
    const double unbounded_vel = lin_vel * velocity_scaling;
    const double approach_vel =
      (unbounded_vel < min_approach_linear_velocity_) ? min_approach_linear_velocity_ : unbounded_vel;
    lin_vel = std::min(lin_vel, approach_vel);
  }

  // Check actual robot->carrot motion segment and forward path prefix against inscribed obstacles
  double vx = lin_vel * cos(theta_dist);
  double vy = lin_vel * sin(theta_dist);
  bool using_detour = false;

  if (enable_collision_check_ && isMotionCollisionDetected(unshifted_plan_points, carrot_res.point, cost_query)) {
    if (
      in_open_field && !rotating_in_place && enable_open_field_detour_ &&
      (lin_vel > 1e-4 || remaining_goal_dist > 0.25) &&
      cost_query && detour_active_sec_ < detour_max_duration_sec_)
    {
      OpenFieldDetourParams dp;
      dp.probe_dist_m = detour_probe_dist_m_;
      dp.short_probe_dist_m = std::min(0.35, 0.65 * detour_probe_dist_m_);
      dp.step_size_m = std::max(costmap_->getResolution(), 0.02);
      dp.inscribed_cost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      dp.max_detour_speed = detour_max_speed_;
      dp.max_evade_speed = detour_evade_speed_;
      const double detour_desired_speed =
        std::max(lin_vel, std::min(detour_evade_speed_, 0.45));
      const OpenFieldDetourResult detour = selectOpenFieldDetourVelocity(
        theta_dist, detour_desired_speed, prev_detour_side_sign_, cost_query, dp);
      if (detour.found) {
        detour_active_sec_ += control_duration_;
        if (detour.side_sign != 0) {
          prev_detour_side_sign_ = detour.side_sign;
        }
        vx = detour.vel.x;
        vy = detour.vel.y;
        using_detour = true;
        RCLCPP_INFO_THROTTLE(
          logger_, *clock_, 2000,
          "Open-field detour active (evade=%d side=%d v=(%.2f, %.2f) t=%.2fs/%.2fs).",
          detour.evasive_retreat ? 1 : 0, detour.side_sign, vx, vy,
          detour_active_sec_, detour_max_duration_sec_);
      }
    }
    if (!using_detour) {
      prev_detour_side_sign_ = 0;
      throw nav2_core::PlannerException("Collision detected in the trajectory. Stopping the robot!");
    }
  } else {
    detour_active_sec_ = 0.0;
    prev_detour_side_sign_ = 0;
  }

  // Add bounded perpendicular cross-track error (CTE) restoring velocity for omni chassis
  if (!using_detour && !rotating_in_place && lin_vel > 1e-4 && cte_kp_ > 0.0 && max_cte_vel_ > 0.0) {
    const auto cte = computeCrossTrackVector(plan_points, std::max(lookahead_dist, 1.0));
    double cte_vx = cte_kp_ * cte.perpendicular_error.x;
    double cte_vy = cte_kp_ * cte.perpendicular_error.y;
    const double cte_speed = hypot(cte_vx, cte_vy);
    if (cte_speed > max_cte_vel_) {
      const double scale = max_cte_vel_ / cte_speed;
      cte_vx *= scale;
      cte_vy *= scale;
    }
    vx += cte_vx;
    vy += cte_vy;
  }

  // Open-field soft costmap repulsion: gently glide away from dynamic obstacles / inflated walls
  // (strictly disabled during tunnel approach/crossing, tapered smoothly to 0 near the final goal
  // to avoid GNRON lockups, and guarded against pushing into collision).
  const double goal_repel_scale =
    computeGoalProximityRepulsionScale(remaining_goal_dist, 0.90, 0.25);
  const double base_speed = hypot(vx, vy);
  if (
    !using_detour && !rotating_in_place && base_speed > 1e-4 && in_open_field &&
    goal_repel_scale > 1e-4 && enable_soft_costmap_repulsion_ && cost_query)
  {
    SoftRepulsionParams rp;
    rp.sample_radius_m = repulsion_sample_radius_m_;
    rp.cost_threshold = static_cast<uint8_t>(std::clamp(repulsion_cost_threshold_, 1, 252));
    rp.inscribed_cost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    rp.gain = repulsion_gain_ * goal_repel_scale;
    rp.max_vel = std::min(max_repulsion_vel_, 0.65 * base_speed) * goal_repel_scale;
    const Point2D repel = computeSoftCostmapRepulsion(cost_query, rp);
    const double cand_vx = vx + repel.x;
    const double cand_vy = vy + repel.y;
    const double cand_spd = hypot(cand_vx, cand_vy);
    if (cand_spd > 1e-4) {
      const double probe_len = std::min(0.25, cand_spd * 0.25);
      const Point2D probe_pt{cand_vx / cand_spd * probe_len, cand_vy / cand_spd * probe_len};
      if (!isSegmentInCollision(
            Point2D{0.0, 0.0}, probe_pt, cost_query, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE,
            std::max(costmap_->getResolution(), 0.02), true))
      {
        vx = cand_vx;
        vy = cand_vy;
      }
    }
  }

  // Preserve curvature/approach speed limit while steering back toward centerline / away from walls
  if (!rotating_in_place && lin_vel > 1e-4) {
    const double combined_speed = hypot(vx, vy);
    const double speed_cap = min(v_linear_max_, lin_vel);
    if (combined_speed > speed_cap && combined_speed > 1e-9) {
      const double scale = speed_cap / combined_speed;
      vx *= scale;
      vy *= scale;
    }
  }

  // Active reverse counter-braking: runs AFTER speed_cap so low end-of-path target speeds
  // never clip negative braking authority on finish-line stops or downhill ramps.
  if (
    !using_detour && !rotating_in_place && in_open_field &&
    enable_active_reverse_braking_ && have_v_meas)
  {
    ActiveReverseBrakeParams bp;
    bp.enabled = true;
    bp.kp = active_reverse_brake_kp_;
    bp.overspeed_deadband = active_reverse_brake_deadband_;
    bp.min_meas_speed = active_reverse_brake_min_speed_;
    bp.max_reverse_vel = active_reverse_brake_max_vel_;
    bp.max_total_vel = v_linear_max_;
    const Point2D braked = applyActiveReverseBraking(Point2D{vx, vy}, v_meas_base, bp);
    vx = braked.x;
    vy = braked.y;
  }

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header = pose.header;
  cmd_vel.twist.linear.x = vx;
  cmd_vel.twist.linear.y = vy;
  cmd_vel.twist.angular.z = angular_vel;

  if (tunnel_assist_ && tunnel_assist_->isEnabled()) {
    tunnel_assist_->publishDiagnosticsHud(vx, vy);
  }

  return cmd_vel;
}

void OmniPidPursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  if (!path.poses.empty()) {
    const double gx = path.poses.back().pose.position.x;
    const double gy = path.poses.back().pose.position.y;
    if (!has_prev_goal_pos_ || std::hypot(gx - prev_goal_x_, gy - prev_goal_y_) > 0.25) {
      detour_active_sec_ = 0.0;
      prev_detour_side_sign_ = 0;
      prev_goal_x_ = gx;
      prev_goal_y_ = gy;
      has_prev_goal_pos_ = true;
    }
  }
  if (tunnel_assist_ && tunnel_assist_->isEnabled()) {
    tunnel_assist_->onNewGlobalPlan(path);
  }
}

void OmniPidPursuitController::setSpeedLimit(
  const double & /*speed_limit*/, const bool & /*percentage*/)
{
  RCLCPP_WARN(logger_, "Speed limit is not implemented in this controller.");
}

nav_msgs::msg::Path OmniPidPursuitController::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  if (global_plan_.poses.empty()) {
    throw nav2_core::PlannerException("Received plan with zero length");
  }

  // let's get the pose of the robot in the frame of the plan
  geometry_msgs::msg::PoseStamped robot_pose;
  if (!transformPose(global_plan_.header.frame_id, pose, robot_pose)) {
    throw nav2_core::PlannerException("Unable to transform robot pose into global plan's frame");
  }

  // We'll discard points on the plan that are outside the local costmap
  double max_costmap_extent = getCostmapMaxExtent();

  auto closest_pose_upper_bound = nav2_util::geometry_utils::first_after_integrated_distance(
    global_plan_.poses.begin(), global_plan_.poses.end(), max_robot_pose_search_dist_);

  // First find the closest pose on the path to the robot
  // bounded by when the path turns around (if it does) so we don't get a pose from a later
  // portion of the path
  auto transformation_begin = nav2_util::geometry_utils::min_by(
    global_plan_.poses.begin(), closest_pose_upper_bound,
    [&robot_pose](const geometry_msgs::msg::PoseStamped & ps) {
      return euclidean_distance(robot_pose, ps);
    });

  // Find points up to max_transform_dist so we only transform them.
  auto transformation_end = std::find_if(
    transformation_begin, global_plan_.poses.end(),
    [&](const auto & pose) { return euclidean_distance(pose, robot_pose) > max_costmap_extent; });
  transformed_plan_reaches_goal_ = (transformation_end == global_plan_.poses.end());

  // Look up global_plan -> robot base transform ONCE instead of repeating up to ~60 TF lookups
  // per control tick (eliminates redundant lookups, discarded errors, and multi-second stalls).
  const std::string base_frame = costmap_ros_->getBaseFrameID();
  geometry_msgs::msg::TransformStamped tf_base_from_global;
  try {
    tf_base_from_global = tf_->lookupTransform(
      base_frame, global_plan_.header.frame_id, tf2_ros::fromMsg(robot_pose.header.stamp),
      transform_tolerance_);
  } catch (const tf2::TransformException & ex) {
    throw nav2_core::PlannerException(
      std::string("Unable to transform global plan into base frame: ") + ex.what());
  }

  // Transform the near part of the global plan into the robot's frame of reference in memory.
  nav_msgs::msg::Path transformed_plan;
  transformed_plan.header.frame_id = base_frame;
  transformed_plan.header.stamp = robot_pose.header.stamp;
  transformed_plan.poses.reserve(
    static_cast<size_t>(std::distance(transformation_begin, transformation_end)));
  for (auto it = transformation_begin; it != transformation_end; ++it) {
    geometry_msgs::msg::PoseStamped transformed_pose;
    transformed_pose.header = transformed_plan.header;
    tf2::doTransform(it->pose, transformed_pose.pose, tf_base_from_global);
    transformed_pose.pose.position.z = 0.0;
    transformed_plan.poses.push_back(std::move(transformed_pose));
  }

  // Remove the portion of the global plan that we've already passed so we don't
  // process it on the next iteration (this is called path pruning)
  global_plan_.poses.erase(begin(global_plan_.poses), transformation_begin);
  local_path_pub_->publish(transformed_plan);

  if (transformed_plan.poses.empty()) {
    throw nav2_core::PlannerException("Resulting plan has 0 poses in it.");
  }

  return transformed_plan;
}

std::unique_ptr<geometry_msgs::msg::PointStamped> OmniPidPursuitController::createCarrotMsg(
  const geometry_msgs::msg::PoseStamped & carrot_pose)
{
  auto carrot_msg = std::make_unique<geometry_msgs::msg::PointStamped>();
  carrot_msg->header = carrot_pose.header;
  carrot_msg->point.x = carrot_pose.pose.position.x;
  carrot_msg->point.y = carrot_pose.pose.position.y;
  carrot_msg->point.z = 0.01;  // publish right over map to stand out
  return carrot_msg;
}

geometry_msgs::msg::PoseStamped OmniPidPursuitController::getLookAheadPoint(
  const double & lookahead_dist, const nav_msgs::msg::Path & transformed_plan)
{
  // Find the first pose which is at a distance greater than the lookahead distance
  auto goal_pose_it = std::find_if(
    transformed_plan.poses.begin(), transformed_plan.poses.end(), [&](const auto & ps) {
      return hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist;
    });

  // If the no pose is not far enough, take the last pose
  if (goal_pose_it == transformed_plan.poses.end()) {
    goal_pose_it = std::prev(transformed_plan.poses.end());
  } else if (use_interpolation_ && goal_pose_it != transformed_plan.poses.begin()) {
    // Find the point on the line segment between the two poses
    // that is exactly the lookahead distance away from the robot pose (the origin)
    // This can be found with a closed form for the intersection of a segment and a circle
    // Because of the way we did the std::find_if, prev_pose is guaranteed to be inside the circle,
    // and goal_pose is guaranteed to be outside the circle.
    auto prev_pose_it = std::prev(goal_pose_it);
    auto point = circleSegmentIntersection(
      prev_pose_it->pose.position, goal_pose_it->pose.position, lookahead_dist);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = prev_pose_it->header.frame_id;
    pose.header.stamp = goal_pose_it->header.stamp;
    pose.pose.position = point;
    return pose;
  }

  return *goal_pose_it;
}

geometry_msgs::msg::Point OmniPidPursuitController::circleSegmentIntersection(
  const geometry_msgs::msg::Point & p1, const geometry_msgs::msg::Point & p2, double r)
{
  // Formula for intersection of a line with a circle centered at the origin,
  // modified to always return the point that is on the segment between the two points.
  // https://mathworld.wolfram.com/Circle-LineIntersection.html
  // This works because the poses are transformed into the robot frame.
  // This can be derived from solving the system of equations of a line and a circle
  // which results in something that is just a reformulation of the quadratic formula.
  // Interactive illustration in doc/circle-segment-intersection.ipynb as well as at
  // https://www.desmos.com/calculator/td5cwbuocd
  double x1 = p1.x;
  double x2 = p2.x;
  double y1 = p1.y;
  double y2 = p2.y;

  double dx = x2 - x1;
  double dy = y2 - y1;
  double dr2 = dx * dx + dy * dy;
  double d = x1 * y2 - x2 * y1;

  // Augmentation to only return point within segment
  double d1 = x1 * x1 + y1 * y1;
  double d2 = x2 * x2 + y2 * y2;
  double dd = d2 - d1;

  geometry_msgs::msg::Point p;
  double sqrt_term = std::sqrt(r * r * dr2 - d * d);
  p.x = (d * dy + std::copysign(1.0, dd) * dx * sqrt_term) / dr2;
  p.y = (-d * dx + std::copysign(1.0, dd) * dy * sqrt_term) / dr2;
  return p;
}

double OmniPidPursuitController::getCostmapMaxExtent() const
{
  const double max_costmap_dim_meters =
    std::max(costmap_->getSizeInMetersX(), costmap_->getSizeInMetersY());
  return max_costmap_dim_meters / 2.0;
}
bool OmniPidPursuitController::transformPose(
  const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose,
  geometry_msgs::msg::PoseStamped & out_pose) const
{
  if (in_pose.header.frame_id == frame) {
    out_pose = in_pose;
    return true;
  }

  try {
    tf_->transform(in_pose, out_pose, frame, transform_tolerance_);
    return true;
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(logger_, "Exception in transformPose: %s", ex.what());
  }
  return false;
}

CostQuery OmniPidPursuitController::makeRobotFrameCostQuery(
  const geometry_msgs::msg::PoseStamped & robot_pose_in_costmap) const
{
  const double rx = robot_pose_in_costmap.pose.position.x;
  const double ry = robot_pose_in_costmap.pose.position.y;
  const double ryaw = tf2::getYaw(robot_pose_in_costmap.pose.orientation);
  const double cos_y = std::cos(ryaw);
  const double sin_y = std::sin(ryaw);
  auto * costmap = costmap_;

  return [rx, ry, cos_y, sin_y, costmap](const Point2D & pt) -> std::optional<uint8_t> {
    const double wx = rx + cos_y * pt.x - sin_y * pt.y;
    const double wy = ry + sin_y * pt.x + cos_y * pt.y;
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(wx, wy, mx, my)) {
      return std::nullopt;
    }
    return costmap->getCost(mx, my);
  };
}

bool OmniPidPursuitController::isMotionCollisionDetected(
  const std::vector<Point2D> & path_points, const Point2D & carrot_point,
  const CostQuery & cost_query) const
{
  if (!cost_query) {
    return false;
  }
  const double step = std::max(costmap_->getResolution(), 0.02);
  constexpr uint8_t kInscribed = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;

  // 1. Check the actual straight motion segment from robot (0,0) to the selected carrot point.
  if (isSegmentInCollision(Point2D{0.0, 0.0}, carrot_point, cost_query, kInscribed, step, true)) {
    return true;
  }

  // 2. Check the immediate forward prefix of the local plan up to collision_check_dist_.
  double checked_dist = 0.0;
  for (size_t i = 0; i + 1 < path_points.size() && checked_dist < collision_check_dist_; ++i) {
    const double seg_len =
      hypot(path_points[i + 1].x - path_points[i].x, path_points[i + 1].y - path_points[i].y);
    if (isSegmentInCollision(
          path_points[i], path_points[i + 1], cost_query, kInscribed, step, i == 0))
    {
      return true;
    }
    checked_dist += seg_len;
  }
  return false;
}

bool OmniPidPursuitController::isCollisionDetected(const nav_msgs::msg::Path & path)
{
  auto costmap = costmap_ros_->getCostmap();
  for (const auto & pose_stamped : path.poses) {
    const auto & pose = pose_stamped.pose;
    unsigned int mx, my;
    if (costmap->worldToMap(pose.position.x, pose.position.y, mx, my)) {
      const unsigned char c = costmap->getCost(mx, my);
      if (c != nav2_costmap_2d::NO_INFORMATION && c >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        return true;
      }
    } else {
      return false;
    }
  }
  return false;
}

double OmniPidPursuitController::getLookAheadDistance(const geometry_msgs::msg::Twist & speed)
{
  // If using velocity-scaled look ahead distances, filter & rate-limit against odom velocity spikes.
  // Else, use the static look ahead distance directly.
  if (!use_velocity_scaled_lookahead_dist_) {
    filtered_lookahead_dist_ = lookahead_dist_;
    lookahead_dist_initialized_ = false;
    return lookahead_dist_;
  }

  const double raw_lookahead = std::clamp(
    hypot(speed.linear.x, speed.linear.y) * lookahead_time_, min_lookahead_dist_,
    max_lookahead_dist_);
  if (!lookahead_dist_initialized_) {
    filtered_lookahead_dist_ = raw_lookahead;
    lookahead_dist_initialized_ = true;
    return filtered_lookahead_dist_;
  }

  filtered_lookahead_dist_ = smoothLookaheadDistance(
    raw_lookahead, filtered_lookahead_dist_, lookahead_dist_filter_alpha_,
    max_lookahead_dist_rate_, control_duration_, min_lookahead_dist_, max_lookahead_dist_);
  return filtered_lookahead_dist_;
}

double OmniPidPursuitController::approachVelocityScalingFactor(
  const nav_msgs::msg::Path & transformed_path) const
{
  // Waiting to apply the threshold based on integrated distance ensures we don't
  // erroneously apply approach scaling on curvy paths that are contained in a large local costmap.
  double remaining_distance = nav2_util::geometry_utils::calculate_path_length(transformed_path);
  if (remaining_distance < approach_velocity_scaling_dist_) {
    auto & last = transformed_path.poses.back();
    // Here we will use a regular euclidean distance from the robot frame (origin)
    // to get smooth scaling, regardless of path density.
    double distance_to_last_pose = std::hypot(last.pose.position.x, last.pose.position.y);
    return distance_to_last_pose / approach_velocity_scaling_dist_;
  } else {
    return 1.0;
  }
}

void OmniPidPursuitController::applyApproachVelocityScaling(
  const nav_msgs::msg::Path & path, double & linear_vel) const
{
  double approach_vel = linear_vel;
  double velocity_scaling = approachVelocityScalingFactor(path);
  double unbounded_vel = approach_vel * velocity_scaling;
  if (unbounded_vel < min_approach_linear_velocity_) {
    approach_vel = min_approach_linear_velocity_;
  } else {
    approach_vel *= velocity_scaling;
  }

  // Use the lowest velocity between approach and other constraints, if all overlapping
  linear_vel = std::min(linear_vel, approach_vel);
}

bool OmniPidPursuitController::getMeasuredBaseVelocity(
  const geometry_msgs::msg::PoseStamped & robot_pose_in_costmap, Point2D & v_meas_base,
  bool * used_mcu_twist)
{
  if (used_mcu_twist) {
    *used_mcu_twist = false;
  }
  const rclcpp::Time stamp(
    robot_pose_in_costmap.header.stamp, clock_->get_clock_type());
  const double px = robot_pose_in_costmap.pose.position.x;
  const double py = robot_pose_in_costmap.pose.position.y;
  if (has_prev_pose_vel_) {
    const double dt = (stamp - prev_pose_stamp_).seconds();
    if (dt > 0.005 && dt < 0.25) {
      const double vx_w = (px - prev_pose_x_) / dt;
      const double vy_w = (py - prev_pose_y_) / dt;
      constexpr double kAlpha = 0.55;
      if (has_pose_vel_) {
        pose_vx_world_ = pose_vx_world_ * (1.0 - kAlpha) + vx_w * kAlpha;
        pose_vy_world_ = pose_vy_world_ * (1.0 - kAlpha) + vy_w * kAlpha;
      } else {
        pose_vx_world_ = vx_w;
        pose_vy_world_ = vy_w;
        has_pose_vel_ = true;
      }
      prev_pose_x_ = px;
      prev_pose_y_ = py;
      prev_pose_stamp_ = stamp;
    } else if (dt >= 0.25 || dt < -0.5) {
      has_pose_vel_ = false;
      pose_vx_world_ = 0.0;
      pose_vy_world_ = 0.0;
      prev_pose_x_ = px;
      prev_pose_y_ = py;
      prev_pose_stamp_ = stamp;
    }
  } else {
    has_prev_pose_vel_ = true;
    prev_pose_x_ = px;
    prev_pose_y_ = py;
    prev_pose_stamp_ = stamp;
  }

  // Primary: 100 Hz low-lag MCU wheel twist rotated into controller base frame
  {
    bool fresh = false;
    double cvx = 0.0;
    double cvy = 0.0;
    std::string frame_id;
    {
      std::lock_guard<std::mutex> lock(chassis_twist_mtx_);
      if (has_chassis_twist_) {
        const double age = std::abs((clock_->now() - last_chassis_twist_recv_).seconds());
        if (age <= chassis_twist_timeout_sec_) {
          fresh = true;
          cvx = chassis_vx_;
          cvy = chassis_vy_;
          frame_id = chassis_twist_frame_;
        }
      }
    }
    if (fresh) {
      try {
        const auto tf_msg = tf_->lookupTransform(
          costmap_ros_->getBaseFrameID(), frame_id, tf2::TimePointZero);
        const double yaw = tf2::getYaw(tf_msg.transform.rotation);
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        v_meas_base = Point2D{c * cvx - s * cvy, s * cvx + c * cvy};
        if (used_mcu_twist) {
          *used_mcu_twist = true;
        }
        return true;
      } catch (const tf2::TransformException &) {
        // Fall through to pose finite-difference velocity
      }
    }
  }

  // Fallback: rotate world-frame pose finite-diff velocity into base frame
  if (has_pose_vel_) {
    const double ryaw = tf2::getYaw(robot_pose_in_costmap.pose.orientation);
    const double c = std::cos(ryaw);
    const double s = std::sin(ryaw);
    v_meas_base = Point2D{
      c * pose_vx_world_ + s * pose_vy_world_,
      -s * pose_vx_world_ + c * pose_vy_world_};
    return true;
  }

  return false;
}

void OmniPidPursuitController::applyCurvatureLimitation(
  const std::vector<Point2D> & path_points, const std::vector<double> & cumulative_arc_lengths,
  double carrot_arc_length, const std_msgs::msg::Header & header, double current_speed,
  bool reaches_goal, double & linear_vel)
{
  const auto curv_res = computeArcLengthCurvature(
    path_points, cumulative_arc_lengths, carrot_arc_length, curvature_backward_dist_,
    curvature_forward_dist_);

  geometry_msgs::msg::PoseStamped backward_pose;
  backward_pose.header = header;
  backward_pose.pose.position.x = curv_res.backward_point.x;
  backward_pose.pose.position.y = curv_res.backward_point.y;
  backward_pose.pose.orientation.w = 1.0;

  geometry_msgs::msg::PoseStamped forward_pose;
  forward_pose.header = header;
  forward_pose.pose.position.x = curv_res.forward_point.x;
  forward_pose.pose.position.y = curv_res.forward_point.y;
  forward_pose.pose.orientation.w = 1.0;
  visualizeCurvaturePoints(backward_pose, forward_pose);

  // T2.1: when enabled, replace the legacy single-point curvature clamp with the physics-based
  // backward-integrated lookahead braking envelope (v_curve = sqrt(a_lat_max / kappa),
  // v[i] = min(v[i], sqrt(v[i+1]^2 + 2*a_decel*ds))). This preserves full cruise speed on mild
  // bends while smoothly braking BEFORE sharp 90-deg turns instead of double-clamping.
  if (enable_lookahead_velocity_profile_) {
    const bool enforce_goal_stop = enable_goal_braking_profile_ && reaches_goal;
    const double profile_floor =
      enforce_goal_stop ? std::min(min_curvature_linear_velocity_, min_approach_linear_velocity_)
                        : min_curvature_linear_velocity_;
    if (linear_vel > profile_floor) {
      LookaheadVelocityProfileParams vp;
      vp.max_vel = v_linear_max_;
      vp.min_vel = min_curvature_linear_velocity_;
      vp.curvature_min = curvature_min_;
      vp.max_lat_accel = profile_max_lat_accel_;
      vp.max_decel = profile_max_decel_;
      vp.horizon_m = profile_horizon_m_;
      vp.backward_dist = curvature_backward_dist_;
      vp.forward_dist = curvature_forward_dist_;
      vp.brake_lead_dist_m = profile_brake_lead_dist_m_;
      vp.brake_lead_time_sec = profile_brake_lead_time_sec_;
      vp.current_speed = current_speed;
      vp.enforce_end_stop = enforce_goal_stop;
      vp.goal_max_decel = profile_goal_max_decel_;
      vp.end_vel = min_approach_linear_velocity_;
      vp.goal_stop_margin_m = profile_goal_stop_margin_m_;
      const double profile_cap =
        computeLookaheadVelocityLimit(path_points, cumulative_arc_lengths, vp);
      linear_vel = std::min(linear_vel, profile_cap);
    }
    return;
  }

  double target_ratio = 1.0;
  if (curv_res.curvature > curvature_min_) {
    if (curv_res.curvature >= curvature_max_) {
      target_ratio = reduction_ratio_at_high_curvature_;
    } else {
      target_ratio = 1.0 - (curv_res.curvature - curvature_min_) /
                             (curvature_max_ - curvature_min_) *
                             (1.0 - reduction_ratio_at_high_curvature_);
    }
  }

  // Rate-limit the dimensionless scaling factor smoothly in [reduction_ratio, 1.0].
  const double max_step = std::max(max_velocity_scaling_factor_rate_, 0.0) * control_duration_;
  const double current_factor =
    (max_step > 0.0)
      ? (last_velocity_scaling_factor_ +
         std::clamp(target_ratio - last_velocity_scaling_factor_, -max_step, max_step))
      : target_ratio;
  last_velocity_scaling_factor_ = std::clamp(current_factor, 0.0, 1.0);

  if (linear_vel > min_curvature_linear_velocity_) {
    const double scaled_linear_vel =
      std::max(linear_vel * last_velocity_scaling_factor_, min_curvature_linear_velocity_);
    linear_vel = std::min(linear_vel, scaled_linear_vel);
  }
}

double OmniPidPursuitController::calculateCurvature(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::PoseStamped & lookahead_pose,
  double forward_dist, double backward_dist) const
{
  geometry_msgs::msg::PoseStamped backward_pose, forward_pose;
  std::vector<double> cumulative_distances = calculateCumulativeDistances(path);

  double lookahead_pose_cumulative_distance = 0.0;
  geometry_msgs::msg::PoseStamped robot_base_frame_pose;
  robot_base_frame_pose.pose = geometry_msgs::msg::Pose();
  lookahead_pose_cumulative_distance =
    nav2_util::geometry_utils::euclidean_distance(robot_base_frame_pose, lookahead_pose);

  backward_pose = findPoseAtDistance(
    path, cumulative_distances, lookahead_pose_cumulative_distance - backward_dist);

  forward_pose = findPoseAtDistance(
    path, cumulative_distances, lookahead_pose_cumulative_distance + forward_dist);

  double curvature_radius = calculateCurvatureRadius(
    backward_pose.pose.position, lookahead_pose.pose.position, forward_pose.pose.position);
  double curvature = 1.0 / curvature_radius;
  visualizeCurvaturePoints(backward_pose, forward_pose);
  return curvature;
}

double OmniPidPursuitController::calculateCurvatureRadius(
  const geometry_msgs::msg::Point & near_point, const geometry_msgs::msg::Point & current_point,
  const geometry_msgs::msg::Point & far_point) const
{
  const double ax = near_point.x - current_point.x;
  const double ay = near_point.y - current_point.y;
  const double bx = far_point.x - current_point.x;
  const double by = far_point.y - current_point.y;
  const double twice_area = std::abs(ax * by - ay * bx);
  if (twice_area < 1e-9) {
    return 1e9;
  }
  const double a = std::hypot(ax, ay);
  const double b = std::hypot(bx, by);
  const double c = std::hypot(ax - bx, ay - by);
  const double radius = (a * b * c) / (2.0 * twice_area);
  if (std::isnan(radius) || std::isinf(radius) || radius < 1e-9) {
    return 1e9;
  }
  return radius;
}

void OmniPidPursuitController::visualizeCurvaturePoints(
  const geometry_msgs::msg::PoseStamped & backward_pose,
  const geometry_msgs::msg::PoseStamped & forward_pose) const
{
  visualization_msgs::msg::MarkerArray marker_array;

  visualization_msgs::msg::Marker near_marker;
  near_marker.header = backward_pose.header;
  near_marker.ns = "curvature_points";
  near_marker.id = 0;
  near_marker.type = visualization_msgs::msg::Marker::SPHERE;
  near_marker.action = visualization_msgs::msg::Marker::ADD;
  near_marker.pose = backward_pose.pose;
  near_marker.scale.x = near_marker.scale.y = near_marker.scale.z = 0.1;
  near_marker.color.g = 1.0;
  near_marker.color.a = 1.0;

  visualization_msgs::msg::Marker far_marker;
  far_marker.header = forward_pose.header;
  far_marker.ns = "curvature_points";
  far_marker.id = 1;
  far_marker.type = visualization_msgs::msg::Marker::SPHERE;
  far_marker.action = visualization_msgs::msg::Marker::ADD;
  far_marker.pose = forward_pose.pose;
  far_marker.scale.x = far_marker.scale.y = far_marker.scale.z = 0.1;
  far_marker.color.r = 1.0;
  far_marker.color.a = 1.0;

  marker_array.markers.push_back(near_marker);
  marker_array.markers.push_back(far_marker);

  curvature_points_pub_->publish(marker_array);
}

std::vector<double> OmniPidPursuitController::calculateCumulativeDistances(
  const nav_msgs::msg::Path & path) const
{
  std::vector<double> cumulative_distances;
  cumulative_distances.push_back(0.0);

  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & prev_pose = path.poses[i - 1].pose.position;
    const auto & curr_pose = path.poses[i].pose.position;
    double distance = hypot(curr_pose.x - prev_pose.x, curr_pose.y - prev_pose.y);
    cumulative_distances.push_back(cumulative_distances.back() + distance);
  }
  return cumulative_distances;
}

geometry_msgs::msg::PoseStamped OmniPidPursuitController::findPoseAtDistance(
  const nav_msgs::msg::Path & path, const std::vector<double> & cumulative_distances,
  double target_distance) const
{
  if (path.poses.empty() || cumulative_distances.empty()) {
    return geometry_msgs::msg::PoseStamped();
  }
  if (target_distance <= 0.0) {
    return path.poses.front();
  }
  if (target_distance >= cumulative_distances.back()) {
    return path.poses.back();
  }
  auto it =
    std::lower_bound(cumulative_distances.begin(), cumulative_distances.end(), target_distance);
  size_t index = std::distance(cumulative_distances.begin(), it);

  if (index == 0) {
    return path.poses.front();
  }

  double ratio = (target_distance - cumulative_distances[index - 1]) /
                 (cumulative_distances[index] - cumulative_distances[index - 1]);
  geometry_msgs::msg::PoseStamped pose1 = path.poses[index - 1];
  geometry_msgs::msg::PoseStamped pose2 = path.poses[index];

  geometry_msgs::msg::PoseStamped interpolated_pose;
  interpolated_pose.header = pose2.header;
  interpolated_pose.pose.position.x =
    pose1.pose.position.x + ratio * (pose2.pose.position.x - pose1.pose.position.x);
  interpolated_pose.pose.position.y =
    pose1.pose.position.y + ratio * (pose2.pose.position.y - pose1.pose.position.y);
  interpolated_pose.pose.position.z =
    pose1.pose.position.z + ratio * (pose2.pose.position.z - pose1.pose.position.z);
  interpolated_pose.pose.orientation = pose2.pose.orientation;

  return interpolated_pose;
}

rcl_interfaces::msg::SetParametersResult OmniPidPursuitController::dynamicParametersCallback(
  std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  bool move_pid_changed = false;
  bool heading_pid_changed = false;

  for (const auto & parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == plugin_name_ + ".translation_kp") {
        translation_kp_ = parameter.as_double();
        move_pid_changed = true;
      } else if (name == plugin_name_ + ".translation_ki") {
        translation_ki_ = parameter.as_double();
        move_pid_changed = true;
      } else if (name == plugin_name_ + ".translation_kd") {
        translation_kd_ = parameter.as_double();
        move_pid_changed = true;
      } else if (name == plugin_name_ + ".rotation_kp") {
        rotation_kp_ = parameter.as_double();
        heading_pid_changed = true;
      } else if (name == plugin_name_ + ".rotation_ki") {
        rotation_ki_ = parameter.as_double();
        heading_pid_changed = true;
      } else if (name == plugin_name_ + ".rotation_kd") {
        rotation_kd_ = parameter.as_double();
        heading_pid_changed = true;
      } else if (name == plugin_name_ + ".transform_tolerance") {
        double transform_tolerance = parameter.as_double();
        transform_tolerance_ = tf2::durationFromSec(transform_tolerance);
      } else if (name == plugin_name_ + ".min_max_sum_error") {
        min_max_sum_error_ = parameter.as_double();
      } else if (name == plugin_name_ + ".lookahead_dist") {
        lookahead_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".min_lookahead_dist") {
        min_lookahead_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_lookahead_dist") {
        max_lookahead_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".lookahead_time") {
        lookahead_time_ = parameter.as_double();
      } else if (name == plugin_name_ + ".use_rotate_to_heading_treshold") {
        use_rotate_to_heading_treshold_ = parameter.as_double();
      } else if (name == plugin_name_ + ".min_approach_linear_velocity") {
        min_approach_linear_velocity_ = parameter.as_double();
      } else if (name == plugin_name_ + ".approach_velocity_scaling_dist") {
        approach_velocity_scaling_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".v_linear_max") {
        v_linear_max_ = parameter.as_double();
        move_pid_changed = true;
      } else if (name == plugin_name_ + ".v_linear_min") {
        v_linear_min_ = parameter.as_double();
        move_pid_changed = true;
      } else if (name == plugin_name_ + ".v_angular_max") {
        v_angular_max_ = parameter.as_double();
        heading_pid_changed = true;
      } else if (name == plugin_name_ + ".v_angular_min") {
        v_angular_min_ = parameter.as_double();
        heading_pid_changed = true;
      } else if (name == plugin_name_ + ".curvature_min") {
        curvature_min_ = parameter.as_double();
      } else if (name == plugin_name_ + ".curvature_max") {
        curvature_max_ = parameter.as_double();
      } else if (name == plugin_name_ + ".reduction_ratio_at_high_curvature") {
        reduction_ratio_at_high_curvature_ = parameter.as_double();
      } else if (name == plugin_name_ + ".curvature_forward_dist") {
        curvature_forward_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".curvature_backward_dist") {
        curvature_backward_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_velocity_scaling_factor_rate") {
        max_velocity_scaling_factor_rate_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_chord_deviation") {
        max_chord_deviation_ = parameter.as_double();
      } else if (name == plugin_name_ + ".cte_kp") {
        cte_kp_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_cte_vel") {
        max_cte_vel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".min_curvature_linear_velocity") {
        min_curvature_linear_velocity_ = parameter.as_double();
      } else if (name == plugin_name_ + ".collision_check_dist") {
        collision_check_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".lookahead_dist_filter_alpha") {
        lookahead_dist_filter_alpha_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_lookahead_dist_rate") {
        max_lookahead_dist_rate_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_max_lat_accel") {
        profile_max_lat_accel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_max_decel") {
        profile_max_decel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_horizon_m") {
        profile_horizon_m_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_brake_lead_dist_m") {
        profile_brake_lead_dist_m_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_brake_lead_time_sec") {
        profile_brake_lead_time_sec_ = parameter.as_double();
      } else if (name == plugin_name_ + ".pose_lead_time_sec") {
        pose_lead_time_sec_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_pose_lead_dist_m") {
        max_pose_lead_dist_m_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_goal_max_decel") {
        profile_goal_max_decel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".profile_goal_stop_margin_m") {
        profile_goal_stop_margin_m_ = parameter.as_double();
      } else if (name == plugin_name_ + ".active_reverse_brake_kp") {
        active_reverse_brake_kp_ = parameter.as_double();
      } else if (name == plugin_name_ + ".active_reverse_brake_deadband") {
        active_reverse_brake_deadband_ = parameter.as_double();
      } else if (name == plugin_name_ + ".active_reverse_brake_min_speed") {
        active_reverse_brake_min_speed_ = parameter.as_double();
      } else if (name == plugin_name_ + ".active_reverse_brake_max_vel") {
        active_reverse_brake_max_vel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".chassis_twist_timeout_sec") {
        chassis_twist_timeout_sec_ = parameter.as_double();
      } else if (name == plugin_name_ + ".repulsion_sample_radius_m") {
        repulsion_sample_radius_m_ = parameter.as_double();
      } else if (name == plugin_name_ + ".repulsion_gain") {
        repulsion_gain_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_repulsion_vel") {
        max_repulsion_vel_ = parameter.as_double();
      }
    } else if (type == ParameterType::PARAMETER_INTEGER) {
      if (name == plugin_name_ + ".los_cost_threshold") {
        los_cost_threshold_ = static_cast<int>(parameter.as_int());
      } else if (name == plugin_name_ + ".repulsion_cost_threshold") {
        repulsion_cost_threshold_ = static_cast<int>(parameter.as_int());
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == plugin_name_ + ".use_velocity_scaled_lookahead_dist") {
        use_velocity_scaled_lookahead_dist_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".use_interpolation") {
        use_interpolation_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".use_rotate_to_heading") {
        use_rotate_to_heading_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".use_costmap_los_clamp") {
        use_costmap_los_clamp_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".enable_lookahead_velocity_profile") {
        enable_lookahead_velocity_profile_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".enable_goal_braking_profile") {
        enable_goal_braking_profile_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".enable_active_reverse_braking") {
        enable_active_reverse_braking_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".enable_soft_costmap_repulsion") {
        enable_soft_costmap_repulsion_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".enable_collision_check") {
        enable_collision_check_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".enable_open_field_detour") {
        enable_open_field_detour_ = parameter.as_bool();
      }
    }
  }
  if (move_pid_changed) {
    move_pid_ = std::make_shared<PID>(
      control_duration_, v_linear_max_, v_linear_min_, translation_kp_, translation_kd_,
      translation_ki_);
  }
  if (heading_pid_changed) {
    heading_pid_ = std::make_shared<PID>(
      control_duration_, v_angular_max_, v_angular_min_, rotation_kp_, rotation_kd_, rotation_ki_);
  }
  result.successful = true;
  return result;
}

};  // namespace pb_omni_pid_pursuit_controller
// Register this controller as a nav2_core plugin
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  pb_omni_pid_pursuit_controller::OmniPidPursuitController, nav2_core::Controller)
