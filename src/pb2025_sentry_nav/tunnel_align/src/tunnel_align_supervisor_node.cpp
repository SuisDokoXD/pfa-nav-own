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

#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tunnel_align/action/cross_tunnel.hpp"
#include "tunnel_align/tunnel_geometry.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace tunnel_align
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

enum class State
{
  IDLE = 0,
  STOP_AND_ALIGN_GIMBAL = 1,
  APPROACH_DOORWAY = 2,
  ALIGN_TUNNEL = 3,
  LOWER_CHASSIS = 4,
  HOLD_ALIGNED = 5,
  TRAVERSE = 6,
  BACK_OUT = 7,
  RAISE_CHASSIS = 8,
  RESTORE = 9,
};

const char * stateName(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::STOP_AND_ALIGN_GIMBAL: return "STOP_AND_ALIGN_GIMBAL";
    case State::APPROACH_DOORWAY: return "APPROACH_DOORWAY";
    case State::ALIGN_TUNNEL: return "ALIGN_TUNNEL";
    case State::LOWER_CHASSIS: return "LOWER_CHASSIS";
    case State::HOLD_ALIGNED: return "HOLD_ALIGNED";
    case State::TRAVERSE: return "TRAVERSE";
    case State::BACK_OUT: return "BACK_OUT";
    case State::RAISE_CHASSIS: return "RAISE_CHASSIS";
    case State::RESTORE: return "RESTORE";
  }
  return "UNKNOWN";
}

}  // namespace

class TunnelAlignSupervisorNode : public rclcpp::Node
{
public:
  TunnelAlignSupervisorNode()
  : Node("tunnel_align_supervisor")
  {
    // Topics
    const auto trigger_topic = declare_parameter<std::string>("trigger_topic", "tunnel_align_trigger");
    const auto align_only_topic =
      declare_parameter<std::string>("align_only_trigger_topic", "tunnel_align_only");
    const auto wall_cloud_topic =
      declare_parameter<std::string>("wall_cloud_topic", "registered_scan");
    const auto extra_wall_cloud_topic =
      declare_parameter<std::string>("extra_wall_cloud_topic", "");
    const auto terrain_map_topic = declare_parameter<std::string>("terrain_map_topic", "terrain_map");
    const auto plan_topic = declare_parameter<std::string>("plan_topic", "plan");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "odometry");
    const auto lidar_odom_topic = declare_parameter<std::string>("lidar_odom_topic", "lidar_odometry");
    const auto lifter_state_topic = declare_parameter<std::string>("lifter_state_topic", "lifter_state");
    const auto lifter_cmd_topic = declare_parameter<std::string>("lifter_cmd_topic", "lifter_cmd");
    const auto gimbal_state_topic = declare_parameter<std::string>("gimbal_state_topic", "gimbal_state");
    const auto cmd_spin_topic = declare_parameter<std::string>("cmd_spin_topic", "cmd_spin");
    const auto override_active_topic =
      declare_parameter<std::string>("override_active_topic", "cmd_vel_override_active");
    const auto override_cmd_vel_topic =
      declare_parameter<std::string>("override_cmd_vel_topic", "cmd_vel_override");
    const auto tunnel_align_topic = declare_parameter<std::string>("tunnel_align_topic", "tunnel_align");
    const auto status_topic = declare_parameter<std::string>("status_topic", "tunnel_align_status");
    const auto marker_topic = declare_parameter<std::string>("marker_topic", "tunnel_align_markers");
    const auto low_clearance_topic =
      declare_parameter<std::string>("low_clearance_map_topic", "low_clearance_map");
    const auto tunnel_mask_topic =
      declare_parameter<std::string>("tunnel_mask_topic", "tunnel_mask_map");
    const auto ahead_hint_topic =
      declare_parameter<std::string>("tunnel_ahead_hint_topic", "tunnel_ahead_hint");
    const auto cross_tunnel_action_name =
      declare_parameter<std::string>("cross_tunnel_action_name", "cross_tunnel");

    // Frames
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    gimbal_frame_ = declare_parameter<std::string>("gimbal_frame", "gimbal_yaw");
    chassis_frame_ = declare_parameter<std::string>("chassis_frame", "base_footprint");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "");
    use_dynamic_lidar_tf_ = declare_parameter<bool>("use_dynamic_lidar_tf", true);

    // Contract parameters
    const auto mode_str = declare_parameter<std::string>("align_angle_mode", "relative_gimbal");
    align_mode_ = (mode_str == "imu_world") ? AlignAngleMode::IMU_WORLD : AlignAngleMode::RELATIVE_GIMBAL;
    align_angle_sign_ = declare_parameter<double>("align_angle_sign", 1.0);
    chassis_symmetry_fold_ = declare_parameter<int>("chassis_symmetry_fold", 4);

    // Timing & motion parameters
    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 20.0);
    resume_spin_speed_ = declare_parameter<double>("resume_spin_speed", 3.14);
    align_gimbal_first_ = declare_parameter<bool>("align_gimbal_first", true);
    stop_linear_vel_threshold_ = declare_parameter<double>("stop_linear_vel_threshold", 0.15);
    min_stage_settle_sec_ = declare_parameter<double>("min_stage_settle_sec", 0.12);
    align_timeout_sec_ = declare_parameter<double>("align_timeout_sec", 4.0);
    restore_settle_sec_ = declare_parameter<double>("restore_settle_sec", 0.08);

    traverse_speed_ = declare_parameter<double>("traverse_speed", 0.75);
    traverse_accel_time_sec_ = declare_parameter<double>("traverse_accel_time_sec", 0.35);
    lateral_kp_ = declare_parameter<double>("lateral_kp", 2.0);
    lateral_kd_ = declare_parameter<double>("lateral_kd", 0.30);
    lateral_max_decel_ = declare_parameter<double>("lateral_max_decel", 1.8);
    max_lateral_speed_ = declare_parameter<double>("max_lateral_speed", 0.38);
    min_entry_lateral_speed_ = declare_parameter<double>("min_entry_lateral_speed", 0.16);
    entry_centering_timeout_sec_ = declare_parameter<double>("entry_centering_timeout_sec", 1.5);
    lateral_ema_alpha_ = declare_parameter<double>("lateral_ema_alpha", 0.55);
    lateral_deadband_m_ = declare_parameter<double>("lateral_deadband_m", 0.005);
    lateral_entry_tol_m_ = declare_parameter<double>("lateral_entry_tol_m", 0.018);
    lateral_cruise_slow_m_ = declare_parameter<double>("lateral_cruise_slow_m", 0.032);
    max_traverse_distance_ = declare_parameter<double>("max_traverse_distance", 6.0);
    exit_on_corridor_open_ = declare_parameter<bool>("exit_on_corridor_open", true);
    exit_clear_distance_ = declare_parameter<double>("exit_clear_distance", 0.35);
    require_wall_fit_to_traverse_ = declare_parameter<bool>("require_wall_fit_to_traverse", true);
    wall_obstacle_min_intensity_ = declare_parameter<double>("wall_obstacle_min_intensity", 0.1);
    wall_cloud_use_z_band_ = declare_parameter<bool>("wall_cloud_use_z_band", true);
    wall_cloud_pre_filtered_ = declare_parameter<bool>("wall_cloud_pre_filtered", false);
    wall_z_min_rel_ = declare_parameter<double>("wall_z_min_rel", 0.08);
    wall_z_max_rel_ = declare_parameter<double>("wall_z_max_rel", 0.34);
    lidar_z_offset_ = declare_parameter<double>("lidar_z_offset", 0.256);
    lidar_z_offset_high_ = declare_parameter<double>("lidar_z_offset_high", lidar_z_offset_);
    lidar_z_offset_low_ = declare_parameter<double>("lidar_z_offset_low", lidar_z_offset_);
    enable_lifter_control_ = declare_parameter<bool>("enable_lifter_control", false);
    lifter_lower_only_on_low_clearance_ =
      declare_parameter<bool>("lifter_lower_only_on_low_clearance", true);
    stop_for_mid_traverse_raise_ =
      declare_parameter<bool>("stop_for_mid_traverse_raise", true);
    enable_tunnel_memory_ =
      declare_parameter<bool>("enable_tunnel_memory", false);
    trigger_only_on_tunnel_mask_ =
      declare_parameter<bool>("trigger_only_on_tunnel_mask", true);
    lifter_timeout_sec_ = declare_parameter<double>("lifter_timeout_sec", 4.0);
    raise_clearance_radius_m_ = declare_parameter<double>("raise_clearance_radius_m", 0.55);
    wall_cloud_decay_sec_ = declare_parameter<double>("wall_cloud_decay_sec", 3.0);
    front_obstacle_decay_sec_ = declare_parameter<double>("front_obstacle_decay_sec", 0.5);
    wall_voxel_size_ = declare_parameter<double>("wall_voxel_size", 0.02);
    wall_self_filter_radius_ = declare_parameter<double>("wall_self_filter_radius", 0.22);
    wall_max_range_ = declare_parameter<double>("wall_max_range", 5.0);
    plan_timeout_sec_ = declare_parameter<double>("plan_timeout_sec", 3.0);

    // Doorway-gap approach parameters (used when off-center/far so one inner wall is occluded)
    enable_doorway_approach_ = declare_parameter<bool>("enable_doorway_approach", true);
    doorway_stage_dist_m_ = declare_parameter<double>("doorway_stage_dist_m", 0.65);
    approach_speed_ = declare_parameter<double>("approach_speed", 0.65);
    approach_kp_ = declare_parameter<double>("approach_kp", 3.0);
    approach_kd_ = declare_parameter<double>("approach_kd", 0.32);
    approach_max_decel_ = declare_parameter<double>("approach_max_decel", 1.6);
    approach_timeout_sec_ = declare_parameter<double>("approach_timeout_sec", 8.0);
    approach_settle_wait_sec_ = declare_parameter<double>("approach_settle_wait_sec", 0.60);
    discovery_roi_max_x_ = declare_parameter<double>("discovery_roi_max_x", 4.5);

    // Nav2 BT integration: auto-trigger along /plan + Option 1 blocked-in-tunnel back-out escape
    path_trigger_params_.min_lookahead_m =
      declare_parameter<double>("auto_trigger_min_lookahead_m", 0.25);
    path_trigger_params_.max_lookahead_m =
      declare_parameter<double>("auto_trigger_max_lookahead_m", 1.25);
    path_trigger_params_.sample_step_m =
      declare_parameter<double>("auto_trigger_sample_step_m", 0.20);
    path_trigger_params_.min_remaining_after_trigger_m =
      declare_parameter<double>("auto_trigger_min_remaining_m", 0.50);
    path_trigger_params_.max_narrow_corridor_width_m =
      declare_parameter<double>("auto_trigger_max_width_m", 0.72);
    path_trigger_params_.min_low_clearance_hits =
      declare_parameter<int>("auto_trigger_min_lc_hits", 2);
    path_trigger_confirm_ticks_ = declare_parameter<int>("auto_trigger_confirm_ticks", 3);
    post_crossing_cooldown_sec_ = declare_parameter<double>("post_crossing_cooldown_sec", 2.0);
    blocked_abort_sec_ = declare_parameter<double>("blocked_abort_sec", 2.5);
    blocked_clear_resume_sec_ = declare_parameter<double>("blocked_clear_resume_sec", 0.40);
    back_out_speed_ = declare_parameter<double>("back_out_speed", 0.45);
    enable_blocked_back_out_ = declare_parameter<bool>("enable_blocked_back_out", true);

    // Estimator parameters
    est_params_.roi_min_x = declare_parameter<double>("roi_min_x", -0.6);
    est_params_.roi_max_x = declare_parameter<double>("roi_max_x", 3.2);
    est_params_.min_half_width = declare_parameter<double>("min_half_width", 0.28);
    est_params_.max_half_width = declare_parameter<double>("max_half_width", 1.00);
    est_params_.min_corridor_width = declare_parameter<double>("min_corridor_width", 0.40);
    est_params_.max_corridor_width = declare_parameter<double>("max_corridor_width", 1.30);
    est_params_.slice_length = declare_parameter<double>("slice_length", 0.20);
    est_params_.wall_inlier_band = declare_parameter<double>("wall_inlier_band", 0.30);
    est_params_.min_slices_per_side = declare_parameter<int>("min_slices_per_side", 3);
    est_params_.max_heading_correction_deg =
      declare_parameter<double>("max_heading_correction_deg", 40.0);
    est_params_.min_elongation_ratio = declare_parameter<double>("min_elongation_ratio", 3.0);
    est_params_.min_wall_length = declare_parameter<double>("min_wall_length", 0.40);
    est_params_.min_bilateral_overlap = declare_parameter<double>("min_bilateral_overlap", 0.35);
    est_params_.max_side_rms = declare_parameter<double>("max_side_rms", 0.08);
    est_params_.max_side_angle_diff_deg =
      declare_parameter<double>("max_side_angle_diff_deg", 16.0);
    est_params_.interior_margin_m = declare_parameter<double>("interior_margin_m", 0.09);
    est_params_.max_interior_block_points =
      declare_parameter<int>("max_interior_block_points", 5);
    est_params_.doorway_min_wall_dist = declare_parameter<double>("doorway_min_wall_dist", 0.30);
    est_params_.doorway_max_wall_dist = declare_parameter<double>("doorway_max_wall_dist", 4.80);
    est_params_.doorway_wall_band_m = declare_parameter<double>("doorway_wall_band_m", 0.12);
    est_params_.doorway_min_flank_length =
      declare_parameter<double>("doorway_min_flank_length", 0.30);
    est_params_.doorway_min_flank_points =
      declare_parameter<int>("doorway_min_flank_points", 4);
    est_params_.doorway_depth_min_behind =
      declare_parameter<double>("doorway_depth_min_behind", 0.22);
    est_params_.doorway_depth_max_behind =
      declare_parameter<double>("doorway_depth_max_behind", 2.80);
    est_params_.doorway_min_depth_span =
      declare_parameter<double>("doorway_min_depth_span", 0.30);
    est_params_.doorway_min_depth_points =
      declare_parameter<int>("doorway_min_depth_points", 4);
    est_params_.front_obstacle_min_x = declare_parameter<double>("front_obstacle_min_x", 0.15);
    est_params_.front_obstacle_check_dist =
      declare_parameter<double>("front_obstacle_check_dist", 0.42);
    est_params_.front_obstacle_half_width =
      declare_parameter<double>("front_obstacle_half_width", 0.24);
    est_params_.front_obstacle_min_points =
      declare_parameter<int>("front_obstacle_min_points", 3);
    est_params_.spin_clear_half_length =
      declare_parameter<double>("spin_clear_half_length", 0.45);
    est_params_.spin_clear_half_width =
      declare_parameter<double>("spin_clear_half_width", 0.42);
    est_params_.spin_clear_min_points =
      declare_parameter<int>("spin_clear_min_points", 3);

    est_params_discovery_ = est_params_;
    est_params_discovery_.roi_max_x = std::max(est_params_.roi_max_x, discovery_roi_max_x_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    auto sensor_qos = rclcpp::SensorDataQoS().keep_last(5);

    trigger_sub_ = create_subscription<std_msgs::msg::Bool>(
      trigger_topic, 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        handleTrigger(msg->data, false);
      });
    align_only_sub_ = create_subscription<std_msgs::msg::Bool>(
      align_only_topic, 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        handleTrigger(msg->data, true);
      });
    wall_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      wall_cloud_topic, sensor_qos,
      std::bind(&TunnelAlignSupervisorNode::wallCloudCallback, this, std::placeholders::_1));
    if (!extra_wall_cloud_topic.empty()) {
      extra_wall_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        extra_wall_cloud_topic, sensor_qos,
        std::bind(&TunnelAlignSupervisorNode::wallCloudCallback, this, std::placeholders::_1));
      RCLCPP_INFO(
        get_logger(), "Subscribed extra LiDAR wall cloud topic: %s",
        extra_wall_cloud_topic.c_str());
    }
    terrain_map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      terrain_map_topic, sensor_qos,
      std::bind(&TunnelAlignSupervisorNode::terrainMapCallback, this, std::placeholders::_1));
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      plan_topic, sensor_qos, [this](const nav_msgs::msg::Path::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(data_mtx_);
        latest_plan_ = *msg;
        latest_plan_stamp_ = now();
        has_plan_ = !msg->poses.empty();
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, sensor_qos, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(data_mtx_);
        const rclcpp::Time odom_stamp =
          (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
          ? rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type())
          : now();
        const Point2D new_pos{msg->pose.pose.position.x, msg->pose.pose.position.y};
        if (has_odom_) {
          const double dt = (odom_stamp - last_odom_vel_stamp_).seconds();
          if (dt > 1e-3 && dt < 0.5) {
            const double raw_vx = (new_pos.x - last_odom_vel_pos_.x) / dt;
            const double raw_vy = (new_pos.y - last_odom_vel_pos_.y) / dt;
            if (std::hypot(raw_vx, raw_vy) < 4.0) {
              est_vel_odom_.vx = 0.55 * est_vel_odom_.vx + 0.45 * raw_vx;
              est_vel_odom_.vy = 0.55 * est_vel_odom_.vy + 0.45 * raw_vy;
              has_est_vel_odom_ = true;
            }
            last_odom_vel_pos_ = new_pos;
            last_odom_vel_stamp_ = odom_stamp;
          }
        } else {
          last_odom_vel_pos_ = new_pos;
          last_odom_vel_stamp_ = odom_stamp;
        }
        latest_odom_ = *msg;
        has_odom_ = true;
      });
    lidar_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      lidar_odom_topic, sensor_qos, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(data_mtx_);
        double z_off = (lifter_pos_ == 1) ? lidar_z_offset_low_ : lidar_z_offset_high_;
        if (use_dynamic_lidar_tf_ && !lidar_frame_.empty()) {
          try {
            const auto tf = tf_buffer_->lookupTransform(
              chassis_frame_, lidar_frame_, tf2::TimePointZero, tf2::durationFromSec(0.02));
            if (std::isfinite(tf.transform.translation.z)) {
              z_off = tf.transform.translation.z;
            }
          } catch (const tf2::TransformException &) {
            // Fallback to lifter_state high/low offset
          }
        }
        base_z_odom_ = msg->pose.pose.position.z - z_off;
        has_lidar_odom_ = true;
      });
    lifter_state_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      lifter_state_topic, 10, [this](const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(data_mtx_);
        if (msg->data.size() >= 4) {
          lifter_pos_ = msg->data[0];
          lifter_stationary_ = (msg->data[1] != 0);
          tunnel_yaw_aligned_ = (msg->data[3] != 0);
          has_lifter_state_ = true;
        }
      });
    gimbal_state_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      gimbal_state_topic, 10, [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(data_mtx_);
        gimbal_imu_yaw_rad_ = tf2::getYaw(msg->orientation);
        has_gimbal_imu_ = true;
      });
    low_clearance_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      low_clearance_topic, 5, [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(data_mtx_);
        latest_low_clearance_map_ = *msg;
        latest_lc_stamp_ = now();
        has_low_clearance_map_ = !msg->data.empty();
      });
    if (!tunnel_mask_topic.empty()) {
      tunnel_mask_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        tunnel_mask_topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(data_mtx_);
          latest_tunnel_mask_ = *msg;
          has_tunnel_mask_ =
            (!msg->data.empty() && msg->info.width > 0 && msg->info.height > 0 &&
             msg->info.resolution > 1e-6f);
          if (has_tunnel_mask_) {
            int painted = 0;
            for (const int8_t v : msg->data) {
              if (v >= 50) {
                ++painted;
              }
            }
            RCLCPP_INFO(
              get_logger(),
              "Loaded static tunnel_mask_map (%ux%u res=%.3fm frame=%s painted_cells=%d) -> using prior tunnel mask.",
              msg->info.width, msg->info.height, msg->info.resolution,
              msg->header.frame_id.c_str(), painted);
          }
        });
    }

    cmd_spin_pub_ = create_publisher<example_interfaces::msg::Float32>(cmd_spin_topic, 10);
    override_active_pub_ = create_publisher<std_msgs::msg::Bool>(override_active_topic, 10);
    override_cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(override_cmd_vel_topic, 10);
    tunnel_align_pub_ = create_publisher<geometry_msgs::msg::Vector3>(tunnel_align_topic, 10);
    lifter_cmd_pub_ = create_publisher<std_msgs::msg::UInt8>(lifter_cmd_topic, 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic, 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(marker_topic, 5);
    ahead_hint_pub_ =
      create_publisher<geometry_msgs::msg::Vector3Stamped>(ahead_hint_topic, 10);

    cross_tunnel_server_ = rclcpp_action::create_server<CrossTunnelAction>(
      this, cross_tunnel_action_name,
      std::bind(&TunnelAlignSupervisorNode::handleCrossTunnelGoal, this,
                std::placeholders::_1, std::placeholders::_2),
      std::bind(&TunnelAlignSupervisorNode::handleCrossTunnelCancel, this, std::placeholders::_1),
      std::bind(&TunnelAlignSupervisorNode::handleCrossTunnelAccepted, this, std::placeholders::_1));

    const auto period_ms =
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(2.0, control_rate_hz_)));
    timer_ = create_wall_timer(period_ms, std::bind(&TunnelAlignSupervisorNode::controlStep, this));

    RCLCPP_INFO(
      get_logger(),
      "tunnel_align_supervisor started: mode=%s sign=%.0f symmetry=%d trigger=%s",
      (align_mode_ == AlignAngleMode::IMU_WORLD) ? "imu_world" : "relative_gimbal",
      align_angle_sign_, chassis_symmetry_fold_, trigger_topic.c_str());
  }

private:
  using CrossTunnelAction = tunnel_align::action::CrossTunnel;
  using GoalHandleCrossTunnel = rclcpp_action::ServerGoalHandle<CrossTunnelAction>;

  struct GoalCompletion
  {
    std::shared_ptr<GoalHandleCrossTunnel> handle;
    bool canceled = false;
    bool success = false;
    double traveled_m = 0.0;
    std::string message;
  };

  rclcpp_action::GoalResponse handleCrossTunnelGoal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    std::shared_ptr<const CrossTunnelAction::Goal> /*goal*/)
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    if (active_goal_handle_ != nullptr) {
      RCLCPP_WARN(get_logger(), "Rejecting CrossTunnel goal: another CrossTunnel goal is active.");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCrossTunnelCancel(
    const std::shared_ptr<GoalHandleCrossTunnel> /*goal_handle*/)
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    action_cancel_requested_ = true;
    RCLCPP_INFO(get_logger(), "CrossTunnel cancel requested by client.");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleCrossTunnelAccepted(const std::shared_ptr<GoalHandleCrossTunnel> goal_handle)
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    const auto goal = goal_handle->get_goal();
    active_goal_handle_ = goal_handle;
    action_cancel_requested_ = false;
    pending_action_success_ = false;
    pending_action_canceled_ = false;
    pending_action_msg_.clear();
    last_traveled_m_ = 0.0;
    align_only_mode_ = false;

    if (!goal->path.poses.empty()) {
      latest_plan_ = goal->path;
      latest_plan_stamp_ = now();
      has_plan_ = true;
    }
    has_action_seed_heading_ = goal->use_expected_heading;
    action_seed_heading_odom_ = static_cast<double>(goal->expected_heading_rad);

    enterStateLocked(State::STOP_AND_ALIGN_GIMBAL);
    RCLCPP_INFO(
      get_logger(),
      "CrossTunnel Action accepted (use_seed=%s seed=%.1fdeg plan_poses=%zu) -> STOP_AND_ALIGN_GIMBAL.",
      has_action_seed_heading_ ? "true" : "false",
      action_seed_heading_odom_ * 180.0 / kPi, goal->path.poses.size());
  }

  void handleTrigger(bool enable, bool align_only)
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    if (enable) {
      align_only_mode_ = align_only;
      has_action_seed_heading_ = false;
      if (state_ == State::IDLE || state_ == State::RESTORE) {
        enterStateLocked(State::STOP_AND_ALIGN_GIMBAL);
        RCLCPP_INFO(
          get_logger(), "Tunnel align triggered (align_only=%s): stopping spin & aligning chassis to gimbal.",
          align_only ? "true" : "false");
      } else if (!align_only && state_ == State::HOLD_ALIGNED) {
        // Allow transitioning directly from HOLD_ALIGNED into TRAVERSE when full trigger arrives.
        entry_centered_ = false;
        entry_centered_ticks_ = 0;
        has_filtered_lat_ = false;
        filtered_lat_err_ = 0.0;
        cruise_start_time_ = now();
        enterStateLocked(State::TRAVERSE);
        RCLCPP_INFO(get_logger(), "Full trigger received in HOLD_ALIGNED -> entering TRAVERSE.");
      }
    } else {
      if (state_ != State::IDLE && state_ != State::RESTORE) {
        pending_action_canceled_ = (active_goal_handle_ != nullptr);
        pending_action_msg_ = "Manual release";
        enterStateLocked(State::RESTORE);
        RCLCPP_INFO(get_logger(), "Tunnel align release signal received -> restoring normal navigation.");
      }
    }
  }

  void wallCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!wall_cloud_use_z_band_ && !wall_cloud_pre_filtered_) {
      return;
    }
    int x_off = -1, y_off = -1, z_off = -1, i_off = -1;
    for (const auto & f : msg->fields) {
      if (f.name == "x") {
        x_off = static_cast<int>(f.offset);
      } else if (f.name == "y") {
        y_off = static_cast<int>(f.offset);
      } else if (f.name == "z") {
        z_off = static_cast<int>(f.offset);
      } else if (f.name == "intensity") {
        i_off = static_cast<int>(f.offset);
      }
    }
    if (x_off < 0 || y_off < 0 || (!wall_cloud_pre_filtered_ && z_off < 0)) {
      return;
    }

    const size_t n_pts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    const size_t step = static_cast<size_t>(msg->point_step);
    if (step == 0 || msg->data.size() < n_pts * step) {
      return;
    }

    // Transform secondary sensor-frame clouds into odom_frame_ dynamically if needed
    bool need_tf = (!msg->header.frame_id.empty() && msg->header.frame_id != odom_frame_);
    tf2::Transform tf_odom_to_src = tf2::Transform::getIdentity();
    if (need_tf) {
      try {
        geometry_msgs::msg::TransformStamped tf_stamped;
        try {
          tf_stamped = tf_buffer_->lookupTransform(
            odom_frame_, msg->header.frame_id, msg->header.stamp, tf2::durationFromSec(0.03));
        } catch (const tf2::ExtrapolationException &) {
          tf_stamped = tf_buffer_->lookupTransform(
            odom_frame_, msg->header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.03));
        }
        tf2::fromMsg(tf_stamped.transform, tf_odom_to_src);
      } catch (const tf2::TransformException &) {
        return;
      }
    }

    std::lock_guard<std::mutex> lk(data_mtx_);
    // Pause ingesting transient wall clouds while chassis is actively lifting/lowering vertically
    if (enable_lifter_control_ && has_lifter_state_ && !lifter_stationary_) {
      return;
    }
    const double rx = has_odom_ ? latest_odom_.pose.pose.position.x : 0.0;
    const double ry = has_odom_ ? latest_odom_.pose.pose.position.y : 0.0;

    // Pre-filtered 3D terrain-aware wall cloud from voxel_clearance (clearance_wall_cloud):
    // already excludes flat ground, ramps, multi-elevation highlands, and LOW_CLEARANCE beams,
    // and encodes live hits (<= 0.40 s) via intensity >= 1.5.
    if (wall_cloud_pre_filtered_) {
      std::vector<Point2D> merged;
      std::vector<Point2D> merged_live;
      merged.reserve(n_pts + 16);
      merged_live.reserve(n_pts / 2 + 16);
      for (size_t idx = 0; idx < n_pts; ++idx) {
        const uint8_t * ptr = msg->data.data() + idx * step;
        float x = 0.0f, y = 0.0f, z = 0.0f, inten = 2.0f;
        std::memcpy(&x, ptr + x_off, sizeof(float));
        std::memcpy(&y, ptr + y_off, sizeof(float));
        if (z_off >= 0) {
          std::memcpy(&z, ptr + z_off, sizeof(float));
        }
        if (i_off >= 0) {
          std::memcpy(&inten, ptr + i_off, sizeof(float));
        }
        if (!std::isfinite(x) || !std::isfinite(y)) {
          continue;
        }
        double px = static_cast<double>(x);
        double py = static_cast<double>(y);
        if (need_tf) {
          const tf2::Vector3 p_odom = tf_odom_to_src * tf2::Vector3(px, py, static_cast<double>(z));
          px = p_odom.x();
          py = p_odom.y();
        }
        const double dist = std::hypot(px - rx, py - ry);
        if (dist < wall_self_filter_radius_ || dist > wall_max_range_) {
          continue;
        }
        merged.push_back({px, py});
        if (inten >= 1.5f) {
          merged_live.push_back({px, py});
        }
      }
      wall_points_3d_odom_ = std::move(merged);
      live_wall_points_3d_odom_ = std::move(merged_live);
      received_wall_cloud_3d_ = true;
      return;
    }
    double base_z = has_lidar_odom_ ? base_z_odom_ : 0.0;
    if (need_tf) {
      // Sensor-frame clouds transformed via odom->...->sensor TF sit on the 2D-flattened TF floor
      // (z=0.0), NOT on 3D lidar_odometry's drifted/pitched Z! Matching the floor reference to
      // TF odom->chassis_frame_ prevents floor points from leaking into wall_z_min_rel at far X.
      base_z = 0.0;
      try {
        const auto tf_c = tf_buffer_->lookupTransform(
          odom_frame_, chassis_frame_, tf2::TimePointZero, tf2::durationFromSec(0.01));
        if (std::isfinite(tf_c.transform.translation.z)) {
          base_z = tf_c.transform.translation.z;
        }
      } catch (const tf2::TransformException &) {
        base_z = 0.0;
      }
    }
    const double z_lo = base_z + wall_z_min_rel_;
    const double z_hi = base_z + wall_z_max_rel_;

    std::vector<Point2D> frame_pts;
    frame_pts.reserve(n_pts / 4 + 16);
    for (size_t idx = 0; idx < n_pts; ++idx) {
      const uint8_t * ptr = msg->data.data() + idx * step;
      float x = 0.0f, y = 0.0f, z = 0.0f;
      std::memcpy(&x, ptr + x_off, sizeof(float));
      std::memcpy(&y, ptr + y_off, sizeof(float));
      std::memcpy(&z, ptr + z_off, sizeof(float));
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      double px = static_cast<double>(x);
      double py = static_cast<double>(y);
      double pz = static_cast<double>(z);
      if (need_tf) {
        const tf2::Vector3 p_odom = tf_odom_to_src * tf2::Vector3(px, py, pz);
        px = p_odom.x();
        py = p_odom.y();
        pz = p_odom.z();
      }
      if (pz < z_lo || pz > z_hi) {
        continue;
      }
      const double dist = std::hypot(px - rx, py - ry);
      if (dist < wall_self_filter_radius_ || dist > wall_max_range_) {
        continue;
      }
      frame_pts.push_back({px, py});
    }

    const rclcpp::Time t_now = now();
    wall_cloud_buffer_.push_back({t_now, std::move(frame_pts)});
    while (
      !wall_cloud_buffer_.empty() &&
      (t_now - wall_cloud_buffer_.front().stamp).seconds() > wall_cloud_decay_sec_)
    {
      wall_cloud_buffer_.pop_front();
    }

    // Deduplicate rolling 3D Z-band slice into:
    //  1) wall_points_3d_odom_ (full rolling window for wall fitting & spin-clearance envelope)
    //  2) live_wall_points_3d_odom_ (short <=0.5s live window for front_blocked safety check,
    //     immune to multi-second Point-LIO odometry drift creating ghost side-wall hits ahead!)
    const double inv_res = 1.0 / std::max(wall_voxel_size_, 0.01);
    std::unordered_set<int64_t> seen;
    std::unordered_set<int64_t> seen_live;
    std::vector<Point2D> merged;
    std::vector<Point2D> merged_live;
    merged.reserve(1024);
    merged_live.reserve(256);
    for (const auto & frame : wall_cloud_buffer_) {
      const bool is_live = (t_now - frame.stamp).seconds() <= front_obstacle_decay_sec_;
      for (const auto & p : frame.points) {
        const int64_t ix = static_cast<int64_t>(std::floor(p.x * inv_res));
        const int64_t iy = static_cast<int64_t>(std::floor(p.y * inv_res));
        const int64_t key = (ix << 32) ^ (iy & 0xFFFFFFFFLL);
        if (seen.insert(key).second) {
          merged.push_back(p);
        }
        if (is_live && seen_live.insert(key).second) {
          merged_live.push_back(p);
        }
      }
    }
    wall_points_3d_odom_ = std::move(merged);
    live_wall_points_3d_odom_ = std::move(merged_live);
    received_wall_cloud_3d_ = true;
  }

  void terrainMapCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    int x_off = -1, y_off = -1, i_off = -1;
    for (const auto & f : msg->fields) {
      if (f.name == "x") {
        x_off = static_cast<int>(f.offset);
      } else if (f.name == "y") {
        y_off = static_cast<int>(f.offset);
      } else if (f.name == "intensity") {
        i_off = static_cast<int>(f.offset);
      }
    }
    if (x_off < 0 || y_off < 0) {
      return;
    }

    std::vector<Point2D> walls;
    const size_t n_pts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    walls.reserve(n_pts / 4 + 16);
    const size_t step = static_cast<size_t>(msg->point_step);
    if (step == 0 || msg->data.size() < n_pts * step) {
      return;
    }

    for (size_t idx = 0; idx < n_pts; ++idx) {
      const uint8_t * ptr = msg->data.data() + idx * step;
      float x = 0.0f, y = 0.0f, inten = 1.0f;
      std::memcpy(&x, ptr + x_off, sizeof(float));
      std::memcpy(&y, ptr + y_off, sizeof(float));
      if (i_off >= 0) {
        std::memcpy(&inten, ptr + i_off, sizeof(float));
      }
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      if (static_cast<double>(inten) >= wall_obstacle_min_intensity_) {
        walls.push_back({static_cast<double>(x), static_cast<double>(y)});
      }
    }

    std::lock_guard<std::mutex> lk(data_mtx_);
    wall_points_odom_ = std::move(walls);
  }

  bool lookupRobotPoseOdom(
    Point2D & pos_odom, double & gimbal_odom_rad, double & chassis_odom_rad)
  {
    bool got_gimbal = false;
    try {
      const auto tf_g = tf_buffer_->lookupTransform(
        odom_frame_, gimbal_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
      pos_odom.x = tf_g.transform.translation.x;
      pos_odom.y = tf_g.transform.translation.y;
      gimbal_odom_rad = tf2::getYaw(tf_g.transform.rotation);
      got_gimbal = true;
    } catch (const tf2::TransformException &) {
      if (has_odom_) {
        pos_odom.x = latest_odom_.pose.pose.position.x;
        pos_odom.y = latest_odom_.pose.pose.position.y;
        gimbal_odom_rad = tf2::getYaw(latest_odom_.pose.pose.orientation);
        got_gimbal = true;
      }
    }
    if (!got_gimbal) {
      return false;
    }

    chassis_odom_rad = gimbal_odom_rad;
    try {
      const auto tf_c = tf_buffer_->lookupTransform(
        odom_frame_, chassis_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
      chassis_odom_rad = tf2::getYaw(tf_c.transform.rotation);
    } catch (const tf2::TransformException &) {
      // Fallback to gimbal heading if independent chassis frame is unavailable.
    }
    return true;
  }

  bool transformPlanToOdomLocked(std::vector<Point2D> & pts)
  {
    pts.clear();
    if (!has_plan_ || latest_plan_.poses.size() < 2) {
      return false;
    }
    if ((now() - latest_plan_stamp_).seconds() > plan_timeout_sec_) {
      return false;
    }

    geometry_msgs::msg::TransformStamped tf_plan_to_odom;
    bool need_tf = (!latest_plan_.header.frame_id.empty() && latest_plan_.header.frame_id != odom_frame_);
    if (need_tf) {
      try {
        tf_plan_to_odom = tf_buffer_->lookupTransform(
          odom_frame_, latest_plan_.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.05));
      } catch (const tf2::TransformException &) {
        return false;
      }
    }

    pts.reserve(latest_plan_.poses.size());
    for (const auto & ps : latest_plan_.poses) {
      geometry_msgs::msg::PoseStamped out = ps;
      if (need_tf) {
        tf2::doTransform(ps, out, tf_plan_to_odom);
      }
      pts.push_back({out.pose.position.x, out.pose.position.y});
    }
    return pts.size() >= 2;
  }

  void refreshTunnelMaskTransformLocked()
  {
    if (!has_tunnel_mask_) {
      has_mask_tf_ = false;
      return;
    }
    const std::string mask_frame =
      latest_tunnel_mask_.header.frame_id.empty()
      ? std::string("map") : latest_tunnel_mask_.header.frame_id;
    if (mask_frame == odom_frame_) {
      tf_mask_from_odom_.setIdentity();
      has_mask_tf_ = true;
      return;
    }
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        mask_frame, odom_frame_, tf2::TimePointZero, tf2::durationFromSec(0.02));
      tf2::fromMsg(tf_msg.transform, tf_mask_from_odom_);
      has_mask_tf_ = true;
    } catch (const tf2::TransformException &) {
      has_mask_tf_ = false;
    }
  }

  bool usingStaticTunnelMaskLocked() const
  {
    return has_tunnel_mask_ && has_mask_tf_;
  }

  bool hasActiveLowClearanceSourceLocked(double max_age_sec = 3.0) const
  {
    if (usingStaticTunnelMaskLocked()) {
      return true;
    }
    return has_low_clearance_map_ && ((now() - latest_lc_stamp_).seconds() <= max_age_sec);
  }

  bool queryLowClearanceOdomLocked(const Point2D & pt_odom, int * out_cell_idx = nullptr) const
  {
    if (usingStaticTunnelMaskLocked()) {
      const auto & info = latest_tunnel_mask_.info;
      if (info.resolution <= 0.0f) {
        return false;
      }
      const tf2::Vector3 pm = tf_mask_from_odom_ * tf2::Vector3(pt_odom.x, pt_odom.y, 0.0);
      const int gx = static_cast<int>(std::floor(
        (pm.x() - info.origin.position.x) / static_cast<double>(info.resolution)));
      const int gy = static_cast<int>(std::floor(
        (pm.y() - info.origin.position.y) / static_cast<double>(info.resolution)));
      if (gx < 0 || gy < 0 ||
          gx >= static_cast<int>(info.width) || gy >= static_cast<int>(info.height))
      {
        return false;
      }
      const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(info.width) +
        static_cast<size_t>(gx);
      if (out_cell_idx) {
        *out_cell_idx = static_cast<int>(idx);
      }
      return idx < latest_tunnel_mask_.data.size() && latest_tunnel_mask_.data[idx] >= 50;
    }
    if (!has_low_clearance_map_ || latest_low_clearance_map_.info.resolution <= 0.0f) {
      return false;
    }
    const auto & info = latest_low_clearance_map_.info;
    const int gx = static_cast<int>(std::floor(
      (pt_odom.x - info.origin.position.x) / static_cast<double>(info.resolution)));
    const int gy = static_cast<int>(std::floor(
      (pt_odom.y - info.origin.position.y) / static_cast<double>(info.resolution)));
    if (gx < 0 || gy < 0 ||
        gx >= static_cast<int>(info.width) || gy >= static_cast<int>(info.height))
    {
      return false;
    }
    const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(info.width) +
      static_cast<size_t>(gx);
    if (out_cell_idx) {
      *out_cell_idx = static_cast<int>(idx);
    }
    return idx < latest_low_clearance_map_.data.size() &&
           latest_low_clearance_map_.data[idx] >= 50;
  }

  bool hasLowClearanceAlongAxisLocked(
    const Point2D & origin_odom, double heading_rad,
    double min_dist_m, double max_dist_m, double half_width_m,
    int min_unique_cells = 2) const
  {
    if (!hasActiveLowClearanceSourceLocked(3.0)) {
      return false;
    }
    const double res = usingStaticTunnelMaskLocked()
      ? static_cast<double>(latest_tunnel_mask_.info.resolution)
      : static_cast<double>(latest_low_clearance_map_.info.resolution);
    if (res <= 1e-6) {
      return false;
    }
    const double c = std::cos(heading_rad);
    const double s = std::sin(heading_rad);
    const double nx = -s;
    const double ny = c;
    const double step = std::max(0.04, std::min(0.08, res));
    std::vector<int> hit_cells;
    for (double d = min_dist_m; d <= max_dist_m + 1e-6; d += step) {
      for (double l = -half_width_m; l <= half_width_m + 1e-6; l += step) {
        const Point2D p{origin_odom.x + d * c + l * nx, origin_odom.y + d * s + l * ny};
        int idx = -1;
        if (queryLowClearanceOdomLocked(p, &idx) && idx >= 0) {
          if (std::find(hit_cells.begin(), hit_cells.end(), idx) == hit_cells.end()) {
            hit_cells.push_back(idx);
            if (static_cast<int>(hit_cells.size()) >= std::max(1, min_unique_cells)) {
              return true;
            }
          }
        }
      }
    }
    return false;
  }

  bool hasLowClearanceAroundRobotLocked(const Point2D & robot_odom, double radius_m) const
  {
    if (!hasActiveLowClearanceSourceLocked(3.0)) {
      return false;
    }
    const double res = usingStaticTunnelMaskLocked()
      ? static_cast<double>(latest_tunnel_mask_.info.resolution)
      : static_cast<double>(latest_low_clearance_map_.info.resolution);
    const double step = std::max(0.04, (res > 1e-6) ? std::min(0.08, res) : 0.08);
    const double r2 = radius_m * radius_m;
    for (double dy = -radius_m; dy <= radius_m + 1e-6; dy += step) {
      for (double dx = -radius_m; dx <= radius_m + 1e-6; dx += step) {
        if (dx * dx + dy * dy > r2) {
          continue;
        }
        if (queryLowClearanceOdomLocked({robot_odom.x + dx, robot_odom.y + dy})) {
          return true;
        }
      }
    }
    return false;
  }

  void publishLifterCmd(uint8_t pos_cmd)
  {
    std_msgs::msg::UInt8 msg;
    msg.data = pos_cmd;
    lifter_cmd_pub_->publish(msg);
  }

  enum class BeamPhase
  {
    BEFORE_BEAM = 0,
    UNDER_BEAM = 1,
    PAST_BEAM = 2,
  };

  struct RememberedTunnel
  {
    Point2D entry_odom{0.0, 0.0};
    Point2D exit_odom{0.0, 0.0};
    double axis_rad{0.0};
    double width_m{0.96};
    bool needs_lower{true};
    bool has_beam_span{false};
    double beam_min_s{0.0};
    double beam_max_s{0.0};
  };

  void recordRememberedTunnelLocked(
    const Point2D & entry_odom, const Point2D & exit_odom, double fallback_axis_rad,
    double width_m, bool needs_lower,
    bool has_beam_span = false, double beam_min_s = 0.0, double beam_max_s = 0.0)
  {
    if (!enable_tunnel_memory_ || usingStaticTunnelMaskLocked()) {
      return;
    }
    const double dx = exit_odom.x - entry_odom.x;
    const double dy = exit_odom.y - entry_odom.y;
    const double len = std::hypot(dx, dy);
    if (len < 1.2) {
      return;
    }
    const double ux = dx / len;
    const double uy = dy / len;
    const double chord_axis = std::atan2(dy, dx);
    const double axis_rad =
      (std::abs(normalizeAngleRad(fallback_axis_rad - chord_axis)) <= 12.0 * kPi / 180.0)
      ? chord_axis : fallback_axis_rad;
    const Point2D mid{0.5 * (entry_odom.x + exit_odom.x), 0.5 * (entry_odom.y + exit_odom.y)};

    double clamped_min_s = 0.0;
    double clamped_max_s = 0.0;
    if (has_beam_span && beam_max_s >= beam_min_s) {
      clamped_min_s = std::clamp(beam_min_s, 0.0, len);
      clamped_max_s = std::clamp(beam_max_s, clamped_min_s, len);
    } else {
      has_beam_span = false;
    }

    for (auto & t : remembered_tunnels_) {
      const Point2D tmid{0.5 * (t.entry_odom.x + t.exit_odom.x), 0.5 * (t.entry_odom.y + t.exit_odom.y)};
      if (std::hypot(mid.x - tmid.x, mid.y - tmid.y) <= 1.2) {
        // Preserve previously proven beam world coordinates if this pass did not directly observe it.
        bool keep_beam = has_beam_span;
        double new_bmin = clamped_min_s;
        double new_bmax = clamped_max_s;
        if (!keep_beam && t.has_beam_span) {
          const double old_len = std::hypot(t.exit_odom.x - t.entry_odom.x, t.exit_odom.y - t.entry_odom.y);
          if (old_len >= 1.0) {
            const double oux = (t.exit_odom.x - t.entry_odom.x) / old_len;
            const double ouy = (t.exit_odom.y - t.entry_odom.y) / old_len;
            const Point2D p1{t.entry_odom.x + t.beam_min_s * oux, t.entry_odom.y + t.beam_min_s * ouy};
            const Point2D p2{t.entry_odom.x + t.beam_max_s * oux, t.entry_odom.y + t.beam_max_s * ouy};
            const double s1 = (p1.x - entry_odom.x) * ux + (p1.y - entry_odom.y) * uy;
            const double s2 = (p2.x - entry_odom.x) * ux + (p2.y - entry_odom.y) * uy;
            new_bmin = std::clamp(std::min(s1, s2), 0.0, len);
            new_bmax = std::clamp(std::max(s1, s2), new_bmin, len);
            keep_beam = true;
          }
        }
        t.entry_odom = entry_odom;
        t.exit_odom = exit_odom;
        t.axis_rad = axis_rad;
        if (width_m > 0.5) {
          t.width_m = width_m;
        }
        t.needs_lower = t.needs_lower || needs_lower;
        t.has_beam_span = keep_beam;
        t.beam_min_s = new_bmin;
        t.beam_max_s = new_bmax;
        RCLCPP_INFO(
          get_logger(),
          "Updated remembered tunnel corridor: entry=(%.2f,%.2f) exit=(%.2f,%.2f) axis=%.1fdeg len=%.2fm lower=%d beam=[%.2f,%.2f]",
          t.entry_odom.x, t.entry_odom.y, t.exit_odom.x, t.exit_odom.y,
          t.axis_rad * 180.0 / kPi, len, t.needs_lower ? 1 : 0,
          t.has_beam_span ? t.beam_min_s : -1.0, t.has_beam_span ? t.beam_max_s : -1.0);
        return;
      }
    }
    RememberedTunnel rec;
    rec.entry_odom = entry_odom;
    rec.exit_odom = exit_odom;
    rec.axis_rad = axis_rad;
    rec.width_m = (width_m > 0.5) ? width_m : 0.96;
    rec.needs_lower = needs_lower;
    rec.has_beam_span = has_beam_span;
    rec.beam_min_s = clamped_min_s;
    rec.beam_max_s = clamped_max_s;
    remembered_tunnels_.push_back(rec);
    RCLCPP_INFO(
      get_logger(),
      "Remembered traversed tunnel corridor #%zu: entry=(%.2f,%.2f) exit=(%.2f,%.2f) axis=%.1fdeg len=%.2fm lower=%d beam=[%.2f,%.2f]",
      remembered_tunnels_.size(), rec.entry_odom.x, rec.entry_odom.y,
      rec.exit_odom.x, rec.exit_odom.y, rec.axis_rad * 180.0 / kPi, len, rec.needs_lower ? 1 : 0,
      rec.has_beam_span ? rec.beam_min_s : -1.0, rec.has_beam_span ? rec.beam_max_s : -1.0);
  }

  bool matchRememberedTunnelAlongPathLocked(
    const std::vector<Point2D> & path_odom, const Point2D & robot_odom,
    double & out_heading_rad, double & out_dist_m,
    Point2D & out_stage_odom, Point2D & out_mouth_odom,
    Point2D & out_exit_odom,
    double & out_width_m, bool & out_needs_lower,
    bool & out_has_beam_span, double & out_beam_start_s, double & out_beam_end_s) const
  {
    out_has_beam_span = false;
    out_beam_start_s = 0.0;
    out_beam_end_s = 0.0;
    if (!enable_tunnel_memory_ || usingStaticTunnelMaskLocked() ||
        remembered_tunnels_.empty() || path_odom.size() < 2)
    {
      return false;
    }
    size_t idx0 = 0;
    double best_d2 = 1e18;
    for (size_t i = 0; i < path_odom.size(); ++i) {
      const double dx = path_odom[i].x - robot_odom.x;
      const double dy = path_odom[i].y - robot_odom.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        idx0 = i;
      }
    }
    const double max_look = std::max(2.6, path_trigger_params_.max_lookahead_m + 0.4);
    double total_rem = 0.0;
    for (size_t i = idx0; i + 1 < path_odom.size(); ++i) {
      total_rem += std::hypot(
        path_odom[i + 1].x - path_odom[i].x, path_odom[i + 1].y - path_odom[i].y);
    }
    if (total_rem < path_trigger_params_.min_remaining_after_trigger_m) {
      return false;
    }

    double accum_s = 0.0;
    for (size_t i = idx0; i + 1 < path_odom.size() && accum_s <= max_look; ++i) {
      accum_s += std::hypot(
        path_odom[i + 1].x - path_odom[i].x, path_odom[i + 1].y - path_odom[i].y);
      if (accum_s < 0.20) {
        continue;
      }
      const Point2D & p = path_odom[i + 1];
      const size_t j = std::min(path_odom.size() - 1, i + 5);
      const double tdx = path_odom[j].x - path_odom[i].x;
      const double tdy = path_odom[j].y - path_odom[i].y;
      const double tlen = std::hypot(tdx, tdy);
      if (tlen < 0.08) {
        continue;
      }
      const double tux = tdx / tlen;
      const double tuy = tdy / tlen;

      for (const auto & t : remembered_tunnels_) {
        const double abx = t.exit_odom.x - t.entry_odom.x;
        const double aby = t.exit_odom.y - t.entry_odom.y;
        const double L = std::hypot(abx, aby);
        if (L < 1.0) {
          continue;
        }
        const double ux = abx / L;
        const double uy = aby / L;
        const double px = p.x - t.entry_odom.x;
        const double py = p.y - t.entry_odom.y;
        const double proj = px * ux + py * uy;
        const double perp = std::abs(-px * uy + py * ux);
        if (proj < -0.25 || proj > L + 0.25 || perp > 0.55) {
          continue;
        }
        const double dir_dot = tux * ux + tuy * uy;
        if (std::abs(dir_dot) < 0.50) {
          continue;
        }
        const bool forward = (dir_dot > 0.0);
        const double dir_ux = forward ? ux : -ux;
        const double dir_uy = forward ? uy : -uy;
        const Point2D start_end = forward ? t.entry_odom : t.exit_odom;
        const Point2D finish_end = forward ? t.exit_odom : t.entry_odom;

        // Do not re-trigger if robot is already past the far exit end!
        const double dist_past_finish =
          (robot_odom.x - finish_end.x) * dir_ux + (robot_odom.y - finish_end.y) * dir_uy;
        if (dist_past_finish > -0.35) {
          continue;
        }
        // Only match when the planned goal actually lies past the corridor in this direction
        // (prevents matching backwards during a local Nav2 replanning wiggle).
        const double goal_proj =
          (path_odom.back().x - start_end.x) * dir_ux + (path_odom.back().y - start_end.y) * dir_uy;
        if (goal_proj < 0.35 * L) {
          continue;
        }
        // Only trigger once robot is approaching the near entrance end (within max_look + 0.5m)
        const double dist_before_start =
          (start_end.x - robot_odom.x) * dir_ux + (start_end.y - robot_odom.y) * dir_uy;
        if (dist_before_start > max_look + 0.5) {
          continue;
        }

        out_heading_rad = std::atan2(dir_uy, dir_ux);
        out_dist_m = accum_s;
        if (dist_before_start < 0.0) {
          // Robot is already past start_end inside the remembered corridor -> stage perpendicularly
          // on the centerline at current longitudinal position instead of backing out!
          const double cur_proj =
            (robot_odom.x - start_end.x) * dir_ux + (robot_odom.y - start_end.y) * dir_uy;
          out_stage_odom = {
            start_end.x + cur_proj * dir_ux,
            start_end.y + cur_proj * dir_uy};
        } else {
          out_stage_odom = start_end;
        }
        out_mouth_odom = {
          out_stage_odom.x + doorway_stage_dist_m_ * dir_ux,
          out_stage_odom.y + doorway_stage_dist_m_ * dir_uy};
        out_exit_odom = finish_end;
        out_width_m = t.width_m;
        out_needs_lower = t.needs_lower;
        if (t.has_beam_span) {
          const Point2D bp1{t.entry_odom.x + t.beam_min_s * ux, t.entry_odom.y + t.beam_min_s * uy};
          const Point2D bp2{t.entry_odom.x + t.beam_max_s * ux, t.entry_odom.y + t.beam_max_s * uy};
          const double s1 = (bp1.x - out_stage_odom.x) * dir_ux + (bp1.y - out_stage_odom.y) * dir_uy;
          const double s2 = (bp2.x - out_stage_odom.x) * dir_ux + (bp2.y - out_stage_odom.y) * dir_uy;
          out_has_beam_span = true;
          out_beam_start_s = std::min(s1, s2);
          out_beam_end_s = std::max(s1, s2);
        }
        return true;
      }
    }
    return false;
  }

  void startTraverseLocked(
    const Point2D & robot_odom, const TunnelEstimate & est, double cmd_deg,
    bool from_centered_stage = false)
  {
    traverse_start_odom_ = robot_odom;
    was_in_corridor_ = est.valid || est.spin_zone_blocked;
    entered_physical_tunnel_ = est.spin_zone_blocked;
    started_from_centered_stage_ = from_centered_stage;
    corridor_open_dist_ = 0.0;
    last_traverse_odom_ = robot_odom;
    traverse_progress_odom_ = robot_odom;
    traverse_last_progress_time_ = now();
    last_traveled_m_ = 0.0;
    ever_lowered_during_traverse_ = (lifter_pos_ == 1);
    beam_phase_ = BeamPhase::BEFORE_BEAM;
    stall_unstick_count_ = 0;
    stall_unstick_active_ = false;
    stall_unstick_odom_ = robot_odom;
    mid_traverse_lower_resume_ = false;
    mid_traverse_raise_resume_ = false;
    observed_beam_span_ = false;
    observed_beam_min_s_ = 1e9;
    observed_beam_max_s_ = -1e9;
    // If robot already aligned square & centered at APPROACH_DOORWAY/LOWER_CHASSIS, start moving
    // straight forward immediately without stopping to micro-wiggle at the doorway!
    entry_centered_ = from_centered_stage;
    entry_centered_ticks_ = from_centered_stage ? 2 : 0;
    has_filtered_lat_ = false;
    filtered_lat_err_ = 0.0;
    cruise_start_time_ = now();
    RCLCPP_INFO(
      get_logger(),
      "Tunnel ready (cmd=%.1fdeg lifter_pos=%d centered_stage=%d) -> TRAVERSE along %.1fdeg (speed=%.2fm/s, start=(%.2f,%.2f)).",
      cmd_deg, lifter_pos_, from_centered_stage ? 1 : 0, locked_tunnel_heading_odom_ * 180.0 / kPi,
      traverse_speed_, robot_odom.x, robot_odom.y);
    enterStateLocked(State::TRAVERSE);
  }

  void publishAheadHint(bool active, double heading_rad, double dist_m)
  {
    geometry_msgs::msg::Vector3Stamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = odom_frame_;
    msg.vector.x = heading_rad;
    msg.vector.y = dist_m;
    msg.vector.z = active ? 1.0 : 0.0;
    ahead_hint_pub_->publish(msg);
  }

  void updateTunnelAheadHintLocked(const Point2D & robot_odom)
  {
    if (now() < cooldown_until_) {
      ahead_confirm_ticks_ = 0;
      publishAheadHint(false, 0.0, 0.0);
      return;
    }

    std::vector<Point2D> path_odom;
    if (!transformPlanToOdomLocked(path_odom)) {
      ahead_confirm_ticks_ = 0;
      publishAheadHint(false, 0.0, 0.0);
      return;
    }

    // Priority 0: Check remembered traversed tunnel corridors first (100% reliable on return trips
    // down ramps or from elevated highlands where the beam/walls are partially occluded!).
    // Require 2 consecutive ticks (100 ms) to suppress single-tick Nav2 replanning wiggles.
    {
      double mem_heading = 0.0;
      double mem_dist = 0.0;
      Point2D mem_stage{0.0, 0.0};
      Point2D mem_mouth{0.0, 0.0};
      Point2D mem_exit{0.0, 0.0};
      double mem_width = 0.96;
      bool mem_lower = true;
      bool mem_has_beam = false;
      double mem_beam_s0 = 0.0;
      double mem_beam_s1 = 0.0;
      if (matchRememberedTunnelAlongPathLocked(
            path_odom, robot_odom, mem_heading, mem_dist, mem_stage, mem_mouth, mem_exit,
            mem_width, mem_lower, mem_has_beam, mem_beam_s0, mem_beam_s1))
      {
        ahead_confirm_ticks_++;
        if (ahead_confirm_ticks_ >= 2) {
          publishAheadHint(true, mem_heading, mem_dist);
        } else {
          publishAheadHint(false, 0.0, 0.0);
        }
        return;
      }
    }

    const auto & pts =
      ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
      ? wall_points_3d_odom_ : wall_points_odom_;
    const bool lc_fresh = hasActiveLowClearanceSourceLocked(2.0);
    std::function<bool(const Point2D &)> lc_query;
    if (lc_fresh) {
      lc_query = [this](const Point2D & p) { return queryLowClearanceOdomLocked(p); };
    }

    PathTriggerParams trig_cfg = path_trigger_params_;
    if (usingStaticTunnelMaskLocked() && trigger_only_on_tunnel_mask_) {
      trig_cfg.trigger_by_narrow_walls = false;
      trig_cfg.min_low_clearance_hits = std::min(2, std::max(1, trig_cfg.min_low_clearance_hits));
    }
    const PathTunnelTrigger trig = detectTunnelAlongPath(
      path_odom, robot_odom, pts, est_params_, trig_cfg, lc_query);
    bool trig_los_clear = true;
    if (trig.triggered) {
      const double ch = std::cos(trig.tunnel_heading_rad);
      const double sh = std::sin(trig.tunnel_heading_rad);
      const Point2D stage_pt{
        trig.trigger_point_odom.x - doorway_stage_dist_m_ * ch,
        trig.trigger_point_odom.y - doorway_stage_dist_m_ * sh};
      const double stage_dv = std::abs(
        -(stage_pt.x - robot_odom.x) * sh + (stage_pt.y - robot_odom.y) * ch);
      trig_los_clear = (stage_dv <= 0.85) && hasClearSegmentOdom(robot_odom, stage_pt, pts);
    }
    if (trig.triggered && trig_los_clear) {
      ahead_confirm_ticks_++;
      if (ahead_confirm_ticks_ >= std::max(1, path_trigger_confirm_ticks_)) {
        publishAheadHint(true, trig.tunnel_heading_rad, trig.dist_along_path_m);
        return;
      }
    } else {
      ahead_confirm_ticks_ = 0;
    }
    publishAheadHint(false, 0.0, 0.0);
  }

  static bool hasClearSegmentOdom(
    const Point2D & a, const Point2D & b, const std::vector<Point2D> & pts)
  {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len = std::hypot(dx, dy);
    if (len < 0.40) {
      return true;
    }
    const double ux = dx / len;
    const double uy = dy / len;
    int blocked_pts = 0;
    for (const auto & p : pts) {
      const double rx = p.x - a.x;
      const double ry = p.y - a.y;
      const double along = rx * ux + ry * uy;
      if (along < 0.35 || along > len - 0.15) {
        continue;
      }
      const double lat = std::abs(-rx * uy + ry * ux);
      if (lat <= 0.18) {
        if (++blocked_pts >= 3) {
          return false;
        }
      }
    }
    return true;
  }

  bool computePlanHeadingOdom(const Point2D & robot_odom, double & heading_odom_rad)
  {
    std::vector<Point2D> pts;
    if (!transformPlanToOdomLocked(pts)) {
      return false;
    }

    // Find closest point on plan to robot
    size_t closest_idx = 0;
    double best_d2 = 1e18;
    for (size_t i = 0; i < pts.size(); ++i) {
      const double dx = pts[i].x - robot_odom.x;
      const double dy = pts[i].y - robot_odom.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        closest_idx = i;
      }
    }

    // Find a forward point ~1.0 m ahead along the path
    size_t fwd_idx = closest_idx;
    double accum = 0.0;
    while (fwd_idx + 1 < pts.size() && accum < 1.0) {
      accum += std::hypot(pts[fwd_idx + 1].x - pts[fwd_idx].x, pts[fwd_idx + 1].y - pts[fwd_idx].y);
      ++fwd_idx;
    }
    if (fwd_idx == closest_idx && closest_idx > 0) {
      closest_idx--;
    }
    const double dx = pts[fwd_idx].x - pts[closest_idx].x;
    const double dy = pts[fwd_idx].y - pts[closest_idx].y;
    if (std::hypot(dx, dy) < 0.15) {
      return false;
    }
    heading_odom_rad = std::atan2(dy, dx);
    return true;
  }

  TunnelEstimate detectCorridorOdom(
    const Point2D & robot_odom, double seed_heading_rad, bool full_angle_search,
    bool use_discovery_roi = false) const
  {
    // Once 3D Z-band registered_scan has been received, NEVER fall back to 2D terrain_map
    // when the 3D slice temporarily empties at a tunnel exit (terrain_map projects low roofs
    // onto the centerline and would falsely trigger front_blocked!).
    const auto & pts =
      ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
      ? wall_points_3d_odom_ : wall_points_odom_;
    const auto & params = use_discovery_roi ? est_params_discovery_ : est_params_;
    return estimateTunnelFromWalls(pts, robot_odom, seed_heading_rad, params, full_angle_search);
  }

  DoorwayEstimate detectDoorwayOdom(const Point2D & robot_odom) const
  {
    const auto & pts =
      ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
      ? wall_points_3d_odom_ : wall_points_odom_;
    return detectDoorwayOpening(pts, robot_odom, est_params_discovery_);
  }

  TunnelEstimate evaluateLockedCorridorOdom(
    const Point2D & robot_odom, double locked_heading_rad, bool use_discovery_roi = false) const
  {
    const auto & pts =
      ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
      ? wall_points_3d_odom_ : wall_points_odom_;
    const auto & params = use_discovery_roi ? est_params_discovery_ : est_params_;
    return evaluateTunnelAtLockedHeading(pts, robot_odom, locked_heading_rad, params);
  }

  bool isLiveFrontBlockedOdom(const Point2D & robot_odom, double locked_heading_rad) const
  {
    const auto & pts =
      ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
      ? live_wall_points_3d_odom_ : wall_points_odom_;
    return isFrontPathBlocked(pts, robot_odom, locked_heading_rad, est_params_);
  }

  void enterStateLocked(State next)
  {
    state_ = next;
    state_enter_time_ = now();
    if (next == State::LOWER_CHASSIS) {
      lower_settled_ = false;
    } else if (next == State::RAISE_CHASSIS) {
      raise_settled_ = false;
    } else if (next == State::STOP_AND_ALIGN_GIMBAL) {
      has_stop_align_target_ = false;
      mid_traverse_lower_resume_ = false;
      mid_traverse_raise_resume_ = false;
    } else if (next == State::IDLE || next == State::BACK_OUT || next == State::RESTORE) {
      mid_traverse_lower_resume_ = false;
      mid_traverse_raise_resume_ = false;
    }
  }

  void publishSpin(double wz)
  {
    example_interfaces::msg::Float32 msg;
    msg.data = static_cast<float>(wz);
    cmd_spin_pub_->publish(msg);
  }

  void publishOverride(bool active, double vx_odom, double vy_odom)
  {
    std_msgs::msg::Bool flag;
    flag.data = active;
    override_active_pub_->publish(flag);

    geometry_msgs::msg::Twist tw;
    tw.linear.x = vx_odom;
    tw.linear.y = vy_odom;
    tw.angular.z = 0.0;
    override_cmd_vel_pub_->publish(tw);
  }

  void publishTunnelAlign(bool active, double angle_deg)
  {
    geometry_msgs::msg::Vector3 msg;
    msg.x = angle_deg;
    msg.y = active ? 1.0 : 0.0;
    msg.z = 0.0;
    tunnel_align_pub_->publish(msg);
  }

  void publishStatus(const std::string & detail)
  {
    std_msgs::msg::String msg;
    msg.data = detail;
    status_pub_->publish(msg);
  }

  void publishMarkers(const Point2D & robot_odom, const TunnelEstimate & est, double axis_rad)
  {
    visualization_msgs::msg::MarkerArray arr;
    const auto stamp = now();

    // Centerline arrow
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = odom_frame_;
    arrow.header.stamp = stamp;
    arrow.ns = "tunnel_align";
    arrow.id = 0;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.06;
    arrow.scale.y = 0.14;
    arrow.scale.z = 0.14;
    arrow.color.r = est.valid ? 0.1f : 0.9f;
    arrow.color.g = est.valid ? 0.95f : 0.7f;
    arrow.color.b = 0.2f;
    arrow.color.a = 0.95f;

    const double nx = -std::sin(axis_rad);
    const double ny = std::cos(axis_rad);
    // Centerline origin shifted by -lateral_offset_m along corridor normal
    const double cx = robot_odom.x - (est.valid ? est.lateral_offset_m * nx : 0.0);
    const double cy = robot_odom.y - (est.valid ? est.lateral_offset_m * ny : 0.0);

    geometry_msgs::msg::Point p0, p1;
    p0.x = cx;
    p0.y = cy;
    p0.z = 0.35;
    p1.x = cx + 1.8 * std::cos(axis_rad);
    p1.y = cy + 1.8 * std::sin(axis_rad);
    p1.z = 0.35;
    arrow.points.push_back(p0);
    arrow.points.push_back(p1);
    arr.markers.push_back(arrow);

    // Left / right fitted walls if valid
    for (int side = 0; side < 2; ++side) {
      visualization_msgs::msg::Marker line;
      line.header.frame_id = odom_frame_;
      line.header.stamp = stamp;
      line.ns = "tunnel_align";
      line.id = side + 1;
      line.type = visualization_msgs::msg::Marker::LINE_STRIP;
      line.action = est.valid ? visualization_msgs::msg::Marker::ADD : visualization_msgs::msg::Marker::DELETE;
      line.scale.x = 0.04;
      line.color.r = 1.0f;
      line.color.g = 0.85f;
      line.color.b = 0.1f;
      line.color.a = 0.9f;
      if (est.valid) {
        const double signed_d = (side == 0) ? est.left_wall_dist_m : -est.right_wall_dist_m;
        const double wx = robot_odom.x + signed_d * nx;
        const double wy = robot_odom.y + signed_d * ny;
        geometry_msgs::msg::Point a, b;
        a.x = wx - 0.5 * std::cos(axis_rad);
        a.y = wy - 0.5 * std::sin(axis_rad);
        a.z = 0.30;
        b.x = wx + 2.2 * std::cos(axis_rad);
        b.y = wy + 2.2 * std::sin(axis_rad);
        b.z = 0.30;
        line.points.push_back(a);
        line.points.push_back(b);
      }
      arr.markers.push_back(line);
    }

    marker_pub_->publish(arr);
  }

  void controlStep()
  {
    GoalCompletion finish;
    std::shared_ptr<GoalHandleCrossTunnel> fb_handle;
    auto fb_msg = std::make_shared<CrossTunnelAction::Feedback>();
    bool send_fb = false;

    {
      std::lock_guard<std::mutex> lk(data_mtx_);
      controlStepLocked(finish, fb_handle, *fb_msg, send_fb);
    }

    if (send_fb && fb_handle && fb_handle->is_active()) {
      fb_handle->publish_feedback(fb_msg);
    }
    if (finish.handle && finish.handle->is_active()) {
      auto res = std::make_shared<CrossTunnelAction::Result>();
      res->success = finish.success;
      res->traveled_distance_m = static_cast<float>(finish.traveled_m);
      res->message = finish.message;
      if (finish.canceled) {
        finish.handle->canceled(res);
      } else if (finish.success) {
        finish.handle->succeed(res);
      } else {
        finish.handle->abort(res);
      }
    }
  }

  void controlStepLocked(
    GoalCompletion & finish,
    std::shared_ptr<GoalHandleCrossTunnel> & fb_handle,
    CrossTunnelAction::Feedback & fb_msg,
    bool & send_fb)
  {
    Point2D robot_odom{0.0, 0.0};
    double gimbal_odom_rad = 0.0;
    double chassis_odom_rad = 0.0;
    const bool has_pose = lookupRobotPoseOdom(robot_odom, gimbal_odom_rad, chassis_odom_rad);
    refreshTunnelMaskTransformLocked();

    // Continuously calibrate map/odom-minus-IMU yaw offset for Option B
    if (has_pose && has_gimbal_imu_) {
      offset_filter_.update(normalizeAngleRad(gimbal_odom_rad - gimbal_imu_yaw_rad_));
    }

    const double linear_speed = has_odom_
      ? std::hypot(latest_odom_.twist.twist.linear.x, latest_odom_.twist.twist.linear.y)
      : 0.0;

    // Publish auto-trigger hint for Nav2 BT IsTunnelAhead when IDLE (or parked safely in HOLD_ALIGNED
    // after a mid-tunnel cancellation so a newly clicked Nav2 goal can immediately re-enter CrossTunnel).
    if (has_pose &&
        (state_ == State::IDLE ||
         (state_ == State::HOLD_ALIGNED && !align_only_mode_ && active_goal_handle_ == nullptr)))
    {
      updateTunnelAheadHintLocked(robot_odom);
    } else {
      ahead_confirm_ticks_ = 0;
      publishAheadHint(false, 0.0, 0.0);
    }

    // Handle active CrossTunnel Action cancellation safely (NEVER resume spinning inside tight tunnel!)
    if (action_cancel_requested_ && active_goal_handle_ != nullptr) {
      action_cancel_requested_ = false;
      const TunnelEstimate cancel_est =
        has_pose ? evaluateLockedCorridorOdom(robot_odom, locked_tunnel_heading_odom_) : TunnelEstimate{};
      const bool overhead_low =
        has_pose && hasLowClearanceAroundRobotLocked(robot_odom, raise_clearance_radius_m_);
      if ((cancel_est.spin_zone_blocked || (lifter_pos_ == 1 && overhead_low)) &&
          (state_ == State::TRAVERSE || state_ == State::BACK_OUT ||
           state_ == State::HOLD_ALIGNED || state_ == State::LOWER_CHASSIS))
      {
        RCLCPP_WARN(
          get_logger(),
          "CrossTunnel canceled inside tight/low tunnel (spin_pts=%d low_overhead=%d) -> holding aligned safely!",
          cancel_est.spin_zone_points, overhead_low ? 1 : 0);
        publishSpin(0.0);
        publishOverride(true, 0.0, 0.0);
        enterStateLocked(State::HOLD_ALIGNED);
        finish.handle = active_goal_handle_;
        active_goal_handle_.reset();
        finish.canceled = true;
        finish.success = false;
        finish.traveled_m = last_traveled_m_;
        finish.message = "Canceled inside tunnel (holding aligned safely with spin off)";
        cooldown_until_ = now() + rclcpp::Duration::from_seconds(1.0);
        publishStatus("CANCELED_IN_TUNNEL -> HOLD_ALIGNED");
        return;
      } else {
        pending_action_canceled_ = true;
        pending_action_success_ = false;
        pending_action_msg_ = "Canceled before entering tight tunnel";
        if (enable_lifter_control_ && lifter_pos_ != 0 && !overhead_low) {
          enterStateLocked(State::RAISE_CHASSIS);
        } else {
          enterStateLocked(State::RESTORE);
        }
      }
    }

    if (active_goal_handle_ != nullptr) {
      feedback_counter_++;
      if (feedback_counter_ % 4 == 0) {
        fb_handle = active_goal_handle_;
        fb_msg.state = stateName(state_);
        fb_msg.traveled_distance_m = static_cast<float>(last_traveled_m_);
        fb_msg.lateral_error_m = static_cast<float>(filtered_lat_err_);
        send_fb = true;
      }
    }

    if (state_ == State::IDLE) {
      publishStatus("IDLE");
      return;
    }

    if (!has_pose) {
      publishOverride(true, 0.0, 0.0);
      publishSpin(0.0);
      publishStatus(std::string(stateName(state_)) + " (waiting for TF/odom)");
      return;
    }

    const double elapsed = (now() - state_enter_time_).seconds();

    if (state_ == State::STOP_AND_ALIGN_GIMBAL) {
      publishSpin(0.0);
      publishOverride(true, 0.0, 0.0);

      // Step 1: Stop spin, and immediately latch the nearest symmetric target heading ONCE
      // so decelerating across a ±45 deg symmetry boundary never jumps 90 deg and resets alignment!
      if (align_gimbal_first_) {
        if (!has_stop_align_target_) {
          const double target_align_rad =
            has_action_seed_heading_ ? action_seed_heading_odom_ : gimbal_odom_rad;
          stop_align_target_odom_ = selectNearestSymmetricHeading(
            target_align_rad, chassis_odom_rad, chassis_symmetry_fold_);
          has_stop_align_target_ = true;
        }
        const double cmd_deg = computeTunnelAlignAngleDeg(
          align_mode_, stop_align_target_odom_, gimbal_odom_rad, stop_align_target_odom_,
          offset_filter_.value(), 1, align_angle_sign_);
        publishTunnelAlign(true, cmd_deg);
      } else {
        publishTunnelAlign(false, 0.0);
      }

      const bool stopped = (linear_speed <= stop_linear_vel_threshold_);
      const bool aligned = !align_gimbal_first_ || (has_lifter_state_ && tunnel_yaw_aligned_);
      if ((elapsed >= min_stage_settle_sec_ && stopped && aligned) || elapsed >= align_timeout_sec_) {
        if (elapsed >= align_timeout_sec_) {
          RCLCPP_WARN(
            get_logger(),
            "STOP_AND_ALIGN_GIMBAL timed out (speed=%.2f aligned=%d); proceeding to ALIGN_TUNNEL.",
            linear_speed, aligned ? 1 : 0);
        }
        // Priority 0: If /plan enters a previously traversed RememberedTunnel corridor, reuse its
        // exact proven centerline, mouth, axis (forward or 180-deg reversed), and beam span!
        using_remembered_tunnel_ = false;
        remembered_needs_lower_ = false;
        remembered_has_beam_span_ = false;
        remembered_beam_start_s_ = 0.0;
        remembered_beam_end_s_ = 0.0;
        if (!align_only_mode_) {
          std::vector<Point2D> mem_path_odom;
          double mem_heading = 0.0;
          double mem_dist = 0.0;
          Point2D mem_stage{0.0, 0.0};
          Point2D mem_mouth{0.0, 0.0};
          Point2D mem_exit{0.0, 0.0};
          double mem_width = 0.96;
          bool mem_lower = true;
          bool mem_has_beam = false;
          double mem_beam_s0 = 0.0;
          double mem_beam_s1 = 0.0;
          if (transformPlanToOdomLocked(mem_path_odom) &&
              matchRememberedTunnelAlongPathLocked(
                mem_path_odom, robot_odom, mem_heading, mem_dist, mem_stage, mem_mouth, mem_exit,
                mem_width, mem_lower, mem_has_beam, mem_beam_s0, mem_beam_s1))
          {
            using_remembered_tunnel_ = true;
            remembered_needs_lower_ = mem_lower;
            remembered_has_beam_span_ = mem_has_beam;
            remembered_beam_start_s_ = mem_beam_s0;
            remembered_beam_end_s_ = mem_beam_s1;
            remembered_stage_odom_ = mem_stage;
            remembered_exit_odom_ = mem_exit;
            approach_doorway_ = DoorwayEstimate{};
            approach_doorway_.valid = true;
            approach_doorway_.center_odom = mem_mouth;
            approach_doorway_.axis_heading_rad = mem_heading;
            approach_doorway_.opening_width_m = mem_width;
            approach_doorway_.depth_span_m = mem_dist;
            approach_doorway_.depth_support_points = 10;
            approach_stage_odom_ = mem_stage;
            approach_arrived_ = false;
            approach_from_plan_ = true;
            approach_best_dist_ = std::hypot(
              approach_stage_odom_.x - robot_odom.x, approach_stage_odom_.y - robot_odom.y);
            approach_last_progress_time_ = now();
            locked_tunnel_heading_odom_ = mem_heading;
            initial_tunnel_heading_odom_ = mem_heading;
            initial_corridor_width_m_ = mem_width;
            locked_chassis_target_odom_ = selectNearestSymmetricHeading(
              mem_heading, chassis_odom_rad, chassis_symmetry_fold_);
            RCLCPP_INFO(
              get_logger(),
              "Matched remembered tunnel corridor -> APPROACH_DOORWAY: axis=%.1fdeg stage=(%.2f,%.2f) mouth=(%.2f,%.2f) lower=%d beam=[%.2f,%.2f]",
              mem_heading * 180.0 / kPi, mem_stage.x, mem_stage.y, mem_mouth.x, mem_mouth.y,
              mem_lower ? 1 : 0, mem_has_beam ? mem_beam_s0 : -1.0, mem_has_beam ? mem_beam_s1 : -1.0);
            enterStateLocked(State::APPROACH_DOORWAY);
            publishStatus("REMEMBERED_TUNNEL -> APPROACH_DOORWAY");
            return;
          }
        }

        // Seed tunnel axis from CrossTunnel Action expected heading, fresh Nav2 plan, or 360-deg search
        double seed_heading = gimbal_odom_rad;
        bool has_seed_heading = false;
        if (has_action_seed_heading_) {
          seed_heading = action_seed_heading_odom_;
          has_seed_heading = true;
        } else {
          has_seed_heading = computePlanHeadingOdom(robot_odom, seed_heading);
        }
        TunnelEstimate est = detectCorridorOdom(robot_odom, seed_heading, !has_seed_heading, true);
        // If narrow seed search failed to see a corridor, try full 360-deg search.
        if (!est.valid && has_seed_heading) {
          est = detectCorridorOdom(robot_odom, seed_heading, true, true);
        }
        // Strict hemisphere lock: NEVER allow 360-deg fallback to flip 180 deg backwards opposite
        // to the planned tunnel traversal direction!
        if (est.valid && has_seed_heading) {
          const double err_to_seed = std::abs(normalizeAngleRad(est.axis_heading_rad - seed_heading));
          if (err_to_seed > 90.0 * kPi / 180.0) {
            const double flipped = normalizeAngleRad(est.axis_heading_rad + kPi);
            if (std::abs(normalizeAngleRad(flipped - seed_heading)) <= 40.0 * kPi / 180.0) {
              est.axis_heading_rad = flipped;
              std::swap(est.left_wall_dist_m, est.right_wall_dist_m);
              est.lateral_offset_m = -est.lateral_offset_m;
            } else {
              est.valid = false;
            }
          } else if (err_to_seed > 45.0 * kPi / 180.0) {
            est.valid = false;
          }
        }

        // Layer 2 approach: route through APPROACH_DOORWAY whenever bilateral walls are occluded
        // OR when the robot is still outside the tight tunnel (`!est.spin_zone_blocked`) and
        // significantly off-center (`|lat| > 0.14 m`) so we glide smoothly onto the centerline
        // staging point BEFORE aligning/lowering/traversing (never dash off-center into the jamb!).
        const bool need_offcenter_approach =
          est.valid && !est.spin_zone_blocked && std::abs(est.lateral_offset_m) > 0.14;
        if ((!est.valid || need_offcenter_approach) && enable_doorway_approach_ && !align_only_mode_) {
          DoorwayEstimate dw = detectDoorwayOdom(robot_odom);
          // When CrossTunnel was seeded by Nav2 BT IsTunnelAhead along /plan, discard any random
          // 360-deg wall gap whose normal disagrees with the planned tunnel direction (> 12 deg)!
          if (
            dw.valid && has_action_seed_heading_ &&
            std::abs(normalizeAngleRad(dw.axis_heading_rad - action_seed_heading_odom_)) >
            12.0 * kPi / 180.0)
          {
            dw.valid = false;
          }
          bool from_plan = false;
          bool from_bilateral_centerline = false;
          // If bilateral walls are already locked while off-center, keep only a doorway opening
          // consistent with the fitted corridor axis; otherwise project robot directly onto the
          // fitted corridor centerline so it centers cleanly before approaching!
          if (need_offcenter_approach) {
            const bool dw_matches_axis =
              dw.valid &&
              (std::abs(normalizeAngleRad(dw.axis_heading_rad - est.axis_heading_rad)) <=
               15.0 * kPi / 180.0);
            if (!dw_matches_axis) {
              const double ax = est.axis_heading_rad;
              const double nx = -std::sin(ax);
              const double ny = std::cos(ax);
              // Exact perpendicular projection of robot_odom onto the fitted corridor centerline
              const Point2D stage_on_centerline{
                robot_odom.x - est.lateral_offset_m * nx,
                robot_odom.y - est.lateral_offset_m * ny};
              dw.valid = true;
              dw.axis_heading_rad = ax;
              dw.opening_width_m = est.corridor_width_m;
              dw.center_odom = {
                stage_on_centerline.x + doorway_stage_dist_m_ * std::cos(ax),
                stage_on_centerline.y + doorway_stage_dist_m_ * std::sin(ax)};
              dw.depth_span_m = est.bilateral_overlap_m;
              dw.depth_support_points = est.left_inliers + est.right_inliers;
              from_bilateral_centerline = true;
            }
          }
          if (!dw.valid) {
            std::vector<Point2D> path_odom;
            if (transformPlanToOdomLocked(path_odom)) {
              const auto & pts =
                ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
                ? wall_points_3d_odom_ : wall_points_odom_;
              const bool lc_fresh = hasActiveLowClearanceSourceLocked(3.0);
              std::function<bool(const Point2D &)> lc_query;
              if (lc_fresh) {
                lc_query = [this](const Point2D & p) { return queryLowClearanceOdomLocked(p); };
              }
              PathTriggerParams relaxed = path_trigger_params_;
              relaxed.min_lookahead_m = 0.15;
              relaxed.max_lookahead_m = std::max(3.0, path_trigger_params_.max_lookahead_m + 1.5);
              relaxed.min_low_clearance_hits = std::max(2, path_trigger_params_.min_low_clearance_hits);
              if (usingStaticTunnelMaskLocked() && trigger_only_on_tunnel_mask_) {
                relaxed.trigger_by_narrow_walls = false;
                relaxed.min_low_clearance_hits = 2;
              }
              const PathTunnelTrigger trig = detectTunnelAlongPath(
                path_odom, robot_odom, pts, est_params_, relaxed, lc_query);
              if (trig.triggered) {
                dw.valid = true;
                dw.center_odom = trig.trigger_point_odom;
                dw.axis_heading_rad = has_action_seed_heading_
                  ? action_seed_heading_odom_ : trig.tunnel_heading_rad;
                dw.opening_width_m =
                  (trig.corridor_width_m > 0.1) ? trig.corridor_width_m : 0.90;
                dw.depth_span_m = trig.dist_along_path_m;
                dw.depth_support_points = 0;
                from_plan = true;
              } else if (has_action_seed_heading_ && path_odom.size() >= 2) {
                // Nav2 BT IsTunnelAhead confirmed a tunnel along /plan with action_seed_heading_odom_.
                // Never select an open-room point: require either low_clearance hit OR nearby wall
                // points flanking the path point so stage never pulls the robot backward into open space!
                size_t idx0 = 0;
                double best_d2 = 1e18;
                for (size_t i = 0; i < path_odom.size(); ++i) {
                  const double d2 =
                    (path_odom[i].x - robot_odom.x) * (path_odom[i].x - robot_odom.x) +
                    (path_odom[i].y - robot_odom.y) * (path_odom[i].y - robot_odom.y);
                  if (d2 < best_d2) {
                    best_d2 = d2;
                    idx0 = i;
                  }
                }
                double accum_s = 0.0;
                const double cs = std::cos(action_seed_heading_odom_);
                const double ss = std::sin(action_seed_heading_odom_);
                const double max_narrow_w = path_trigger_params_.max_narrow_corridor_width_m;
                int lc_seq_hits = 0;
                Point2D first_lc_pt{0.0, 0.0};
                double first_lc_s = 0.0;
                for (size_t i = idx0; i + 1 < path_odom.size() && accum_s <= 3.6; ++i) {
                  accum_s += std::hypot(
                    path_odom[i + 1].x - path_odom[i].x, path_odom[i + 1].y - path_odom[i].y);
                  if (accum_s < 0.35) {
                    continue;
                  }
                  const size_t j = std::min(path_odom.size() - 1, i + 4);
                  const double tx = path_odom[j].x - path_odom[i].x;
                  const double ty = path_odom[j].y - path_odom[i].y;
                  if (std::hypot(tx, ty) < 0.10) {
                    continue;
                  }
                  const double tang = std::atan2(ty, tx);
                  if (std::abs(normalizeAngleRad(tang - action_seed_heading_odom_)) > 25.0 * kPi / 180.0) {
                    continue;
                  }
                  const bool has_lc = lc_fresh && queryLowClearanceOdomLocked(path_odom[i]);
                  if (has_lc) {
                    if (lc_seq_hits == 0) {
                      first_lc_pt = path_odom[i];
                      first_lc_s = accum_s;
                    }
                    lc_seq_hits++;
                    if (lc_seq_hits >= std::max(2, path_trigger_params_.min_low_clearance_hits)) {
                      dw.valid = true;
                      dw.center_odom = first_lc_pt;
                      dw.axis_heading_rad = action_seed_heading_odom_;
                      dw.opening_width_m = 0.85;
                      dw.depth_span_m = first_lc_s;
                      dw.depth_support_points = lc_seq_hits;
                      from_plan = true;
                      break;
                    }
                  }
                  // Strict narrow-wall check: require >= 3 points per side AND total width <= max_narrow_w
                  // (never accept a single stray point or 1.8 m wide open ramp/room!)
                  int left_cnt = 0;
                  int right_cnt = 0;
                  double min_left_v = 1e9;
                  double min_right_v = 1e9;
                  for (const auto & wp : pts) {
                    const double dx = wp.x - path_odom[i].x;
                    const double dy = wp.y - path_odom[i].y;
                    const double u = dx * cs + dy * ss;
                    const double v = -dx * ss + dy * cs;
                    if (std::abs(u) <= 0.45 && std::abs(v) >= 0.25 && std::abs(v) <= 0.65) {
                      if (v > 0.0) {
                        left_cnt++;
                        min_left_v = std::min(min_left_v, v);
                      } else {
                        right_cnt++;
                        min_right_v = std::min(min_right_v, -v);
                      }
                    }
                  }
                  if (left_cnt >= 3 && right_cnt >= 3 && (min_left_v + min_right_v) <= max_narrow_w) {
                    dw.valid = true;
                    dw.center_odom = path_odom[i];
                    dw.axis_heading_rad = action_seed_heading_odom_;
                    dw.opening_width_m = min_left_v + min_right_v;
                    dw.depth_span_m = accum_s;
                    dw.depth_support_points = left_cnt + right_cnt;
                    from_plan = true;
                    break;
                  }
                }
              }
            }
          }
          if (dw.valid) {
            const auto & los_wall_pts =
              ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
              ? wall_points_3d_odom_ : wall_points_odom_;
            const Point2D candidate_stage{
              dw.center_odom.x - doorway_stage_dist_m_ * std::cos(dw.axis_heading_rad),
              dw.center_odom.y - doorway_stage_dist_m_ * std::sin(dw.axis_heading_rad)};
            if (!hasClearSegmentOdom(robot_odom, candidate_stage, los_wall_pts)) {
              RCLCPP_INFO(
                get_logger(),
                "Candidate doorway stage=(%.2f,%.2f) separated from robot=(%.2f,%.2f) by solid wall -> skipping APPROACH_DOORWAY.",
                candidate_stage.x, candidate_stage.y, robot_odom.x, robot_odom.y);
              dw.valid = false;
            }
          }
          if (dw.valid) {
            approach_doorway_ = dw;
            approach_stage_odom_ = {
              dw.center_odom.x - doorway_stage_dist_m_ * std::cos(dw.axis_heading_rad),
              dw.center_odom.y - doorway_stage_dist_m_ * std::sin(dw.axis_heading_rad)};
            approach_arrived_ = false;
            approach_from_plan_ = from_plan;
            approach_best_dist_ = std::hypot(
              approach_stage_odom_.x - robot_odom.x, approach_stage_odom_.y - robot_odom.y);
            approach_last_progress_time_ = now();
            locked_tunnel_heading_odom_ = dw.axis_heading_rad;
            locked_chassis_target_odom_ = selectNearestSymmetricHeading(
              dw.axis_heading_rad, chassis_odom_rad, chassis_symmetry_fold_);

            TunnelEstimate marker_est;
            marker_est.valid = true;
            marker_est.axis_heading_rad = dw.axis_heading_rad;
            marker_est.left_wall_dist_m = 0.5 * dw.opening_width_m;
            marker_est.right_wall_dist_m = 0.5 * dw.opening_width_m;
            publishMarkers(dw.center_odom, marker_est, dw.axis_heading_rad);

            RCLCPP_INFO(
              get_logger(),
              "%s -> APPROACH_DOORWAY (%s): center=(%.2f,%.2f) axis=%.1fdeg width=%.2fm depth=%.2fm(%dpts) stage=(%.2f,%.2f)",
              need_offcenter_approach ? "Off-center bilateral lock" : "Bilateral walls occluded",
              from_bilateral_centerline ? "centerline-proj" : (from_plan ? "plan-seeded" : "doorway-gap"),
              dw.center_odom.x, dw.center_odom.y, dw.axis_heading_rad * 180.0 / kPi,
              dw.opening_width_m, dw.depth_span_m, dw.depth_support_points,
              approach_stage_odom_.x, approach_stage_odom_.y);
            enterStateLocked(State::APPROACH_DOORWAY);
            publishStatus("APPROACH_DOORWAY");
            return;
          }
        }

        if (!est.valid && require_wall_fit_to_traverse_ && !align_only_mode_) {
          RCLCPP_WARN(
            get_logger(),
            "No valid tunnel or doorway opening detected within %.1fm around (%.2f,%.2f) -> aborting to RESTORE.",
            wall_max_range_, robot_odom.x, robot_odom.y);
          pending_action_success_ = false;
          pending_action_msg_ = "No valid tunnel or doorway opening detected";
          enterStateLocked(State::RESTORE);
          publishStatus("NO_TUNNEL_FOUND -> RESTORE");
          return;
        }
        locked_tunnel_heading_odom_ = est.axis_heading_rad;
        initial_tunnel_heading_odom_ = est.axis_heading_rad;
        initial_corridor_width_m_ = est.valid ? est.corridor_width_m : 0.0;
        // Latch nearest symmetric target heading ONCE so ±45 deg boundary never chatters
        locked_chassis_target_odom_ = selectNearestSymmetricHeading(
          locked_tunnel_heading_odom_, chassis_odom_rad, chassis_symmetry_fold_);
        publishMarkers(robot_odom, est, locked_tunnel_heading_odom_);

        RCLCPP_INFO(
          get_logger(),
          "Chassis ready -> ALIGN_TUNNEL: method=%s axis=%.1fdeg target_chassis=%.1fdeg width=%.2fm overlap=%.2fm lat=%.2fm",
          est.valid ? "bilateral" : "fallback", locked_tunnel_heading_odom_ * 180.0 / kPi,
          locked_chassis_target_odom_ * 180.0 / kPi, est.corridor_width_m,
          est.bilateral_overlap_m, est.lateral_offset_m);
        enterStateLocked(State::ALIGN_TUNNEL);
      }
      publishStatus("STOP_AND_ALIGN_GIMBAL");
      return;
    }

    if (state_ == State::APPROACH_DOORWAY) {
      publishSpin(0.0);

      // STRICT ALIGN-BEFORE-APPROACH: Always lock chassis square to the tunnel axis FIRST
      // (shrinking robot width from 1.11 m diagonal to 0.786 m square) BEFORE translating toward
      // the doorway! Never drive an oblique chassis into a narrow doorway mouth.
      const double cmd_deg = computeTunnelAlignAngleDeg(
        align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
        offset_filter_.value(), 1, align_angle_sign_);
      publishTunnelAlign(true, cmd_deg);

      const bool yaw_ready = !has_lifter_state_ || tunnel_yaw_aligned_;
      const double ax = approach_doorway_.axis_heading_rad;
      const double c_ax = std::cos(ax);
      const double s_ax = std::sin(ax);
      const double dx = approach_stage_odom_.x - robot_odom.x;
      const double dy = approach_stage_odom_.y - robot_odom.y;
      // Decompose (stage - robot) in tunnel frame:
      //  du > 0: stage is ahead along tunnel axis; du < 0: robot is closer to doorway than stage.
      //  dv: lateral offset from robot to tunnel centerline (+left, -right).
      const double du = dx * c_ax + dy * s_ax;
      const double dv = -dx * s_ax + dy * c_ax;
      const double dist_to_stage = std::hypot(dx, dy);

      // Phase 1 of APPROACH_DOORWAY: Hold completely stationary until chassis is square to tunnel!
      // If chassis was already touching a doorway pillar when triggered so rotation stalls > 1.5s,
      // gently back straight out along -axis until free to snap square.
      if (!yaw_ready) {
        approach_arrived_ = false;
        approach_last_progress_time_ = now();
        if (elapsed >= align_timeout_sec_) {
          RCLCPP_WARN(
            get_logger(),
            "APPROACH_DOORWAY chassis pre-align timed out (%.1fs, cmd=%.1fdeg) -> BACK_OUT/RESTORE.",
            elapsed, cmd_deg);
          publishOverride(true, 0.0, 0.0);
          pending_action_success_ = false;
          pending_action_msg_ = "Chassis failed to align square before doorway approach";
          const TunnelEstimate est_chk =
            detectCorridorOdom(robot_odom, ax, false, true);
          if (est_chk.spin_zone_blocked && enable_blocked_back_out_) {
            back_out_start_odom_ = robot_odom;
            last_back_out_odom_ = robot_odom;
            back_out_open_dist_ = 0.0;
            back_out_heading_odom_ = normalizeAngleRad(ax + kPi);
            enterStateLocked(State::BACK_OUT);
            publishStatus("PRE_ALIGN_TIMEOUT -> BACK_OUT");
          } else {
            enterStateLocked(State::RESTORE);
            publishStatus("PRE_ALIGN_TIMEOUT -> RESTORE");
          }
          return;
        }
        if (elapsed > 1.5) {
          // Gently pull back along -axis so wedged diagonal corners clear doorway posts to rotate!
          publishOverride(true, -0.25 * c_ax, -0.25 * s_ax);
          publishStatus("APPROACH_UNWEDGE_ALIGN cmd_deg=" + std::to_string(static_cast<int>(std::round(cmd_deg))));
        } else {
          publishOverride(true, 0.0, 0.0);
          publishStatus("APPROACH_PRE_ALIGN cmd_deg=" + std::to_string(static_cast<int>(std::round(cmd_deg))));
        }
        return;
      }

      // Continuously check whether both inner tunnel walls are now visible along the doorway axis.
      const TunnelEstimate est =
        detectCorridorOdom(robot_odom, ax, false, true);
      const double dist_to_doorway = std::hypot(
        approach_doorway_.center_odom.x - robot_odom.x,
        approach_doorway_.center_odom.y - robot_odom.y);
      const double axis_err_deg =
        std::abs(normalizeAngleRad(est.axis_heading_rad - ax)) * 180.0 / kPi;

      // Only allow early bilateral lock once chassis is ALREADY aligned square, near the tunnel
      // centerline (|lat| <= 0.10 m) and heading agrees tightly (skip when following an exact
      // remembered corridor so return trips always stage cleanly on the flat highland!).
      if (
        !using_remembered_tunnel_ && est.valid && axis_err_deg <= 8.0 &&
        std::abs(est.lateral_offset_m) <= 0.10 && dist_to_doorway <= 1.8 &&
        dist_to_stage <= 0.45)
      {
        locked_tunnel_heading_odom_ = est.axis_heading_rad;
        initial_tunnel_heading_odom_ = est.axis_heading_rad;
        initial_corridor_width_m_ = est.corridor_width_m;
        locked_chassis_target_odom_ = selectNearestSymmetricHeading(
          locked_tunnel_heading_odom_, chassis_odom_rad, chassis_symmetry_fold_);
        publishMarkers(robot_odom, est, locked_tunnel_heading_odom_);
        if (axis_err_deg <= 3.5 && yaw_ready) {
          const double refined_cmd_deg = computeTunnelAlignAngleDeg(
            align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
            offset_filter_.value(), 1, align_angle_sign_);
          publishTunnelAlign(true, refined_cmd_deg);
          const bool low_ahead_now = hasLowClearanceAlongAxisLocked(
            robot_odom, locked_tunnel_heading_odom_, -0.20, 0.62, 0.24, 2);
          if (enable_lifter_control_ && (!lifter_lower_only_on_low_clearance_ || low_ahead_now) &&
              lifter_pos_ != 1)
          {
            lower_peek_from_stage_ = true;
            publishOverride(true, 0.0, 0.0);
            RCLCPP_INFO(
              get_logger(),
              "APPROACH_DOORWAY locked bilateral tunnel walls (axis=%.1fdeg width=%.2fm lat=%.2fm, beam <=0.62m) -> LOWER_CHASSIS.",
              est.axis_heading_rad * 180.0 / kPi, est.corridor_width_m, est.lateral_offset_m);
            publishLifterCmd(1U);
            enterStateLocked(State::LOWER_CHASSIS);
            publishStatus("APPROACH_LOCKED -> LOWER_CHASSIS");
          } else {
            RCLCPP_INFO(
              get_logger(),
              "APPROACH_DOORWAY locked bilateral tunnel walls (axis=%.1fdeg width=%.2fm lat=%.2fm, already aligned) -> TRAVERSE.",
              est.axis_heading_rad * 180.0 / kPi, est.corridor_width_m, est.lateral_offset_m);
            startTraverseLocked(robot_odom, est, refined_cmd_deg, true);
            publishStatus("APPROACH_LOCKED -> TRAVERSE");
          }
          return;
        }
        lower_peek_from_stage_ = true;
        publishOverride(true, 0.0, 0.0);
        RCLCPP_INFO(
          get_logger(),
          "APPROACH_DOORWAY locked bilateral tunnel walls (axis=%.1fdeg width=%.2fm overlap=%.2fm lat=%.2fm) -> ALIGN_TUNNEL.",
          est.axis_heading_rad * 180.0 / kPi, est.corridor_width_m,
          est.bilateral_overlap_m, est.lateral_offset_m);
        enterStateLocked(State::ALIGN_TUNNEL);
        publishStatus("APPROACH_LOCKED -> ALIGN_TUNNEL");
        return;
      }

      // Never blindly strafe across walls/retaining cliffs into a different lane (|dv| > 0.90 m),
      // and abort early if APPROACH_CENTER / APPROACH_STAGE stalls against a side curb > 2.2 s!
      const double approach_stall_sec = (now() - approach_last_progress_time_).seconds();
      if (std::abs(dv) > 0.90 || (elapsed >= 2.2 && approach_stall_sec >= 2.2 && !approach_arrived_)) {
        RCLCPP_WARN(
          get_logger(),
          "APPROACH_DOORWAY aborted early (dv=%.2fm stall=%.1fs) -> RESTORE so Nav2 routes cleanly.",
          dv, approach_stall_sec);
        publishOverride(true, 0.0, 0.0);
        pending_action_success_ = false;
        pending_action_msg_ = "Approach doorway lateral offset too large or blocked";
        enterStateLocked(State::RESTORE);
        publishStatus("APPROACH_ABORT -> RESTORE");
        return;
      }

      if (elapsed >= approach_timeout_sec_) {
        const bool low_ahead_to = hasLowClearanceAlongAxisLocked(robot_odom, ax, -0.15, 1.35, 0.24, 2);
        const bool confirmed_to =
          using_remembered_tunnel_ || (approach_doorway_.depth_support_points >= 4);
        if (enable_lifter_control_ && low_ahead_to && confirmed_to && std::abs(dv) <= 0.14) {
          RCLCPP_INFO(
            get_logger(),
            "APPROACH_DOORWAY timed out near centerline (du=%.2fm dv=%.2fm) with low/confirmed tunnel -> LOWER_CHASSIS.",
            du, dv);
          locked_tunnel_heading_odom_ = ax;
          initial_tunnel_heading_odom_ = ax;
          initial_corridor_width_m_ = approach_doorway_.opening_width_m;
          lower_peek_from_stage_ = true;
          publishOverride(true, 0.0, 0.0);
          if (lifter_pos_ != 1) {
            publishLifterCmd(1U);
          }
          enterStateLocked(State::LOWER_CHASSIS);
          publishStatus("APPROACH_TIMEOUT_CENTERED -> LOWER_CHASSIS");
          return;
        }
        RCLCPP_WARN(
          get_logger(),
          "APPROACH_DOORWAY timed out (%.1fs, du=%.2fm dv=%.2fm) without bilateral tunnel lock -> %s.",
          elapsed, du, dv, (est.spin_zone_blocked && enable_blocked_back_out_) ? "BACK_OUT" : "RESTORE");
        publishOverride(true, 0.0, 0.0);
        pending_action_success_ = false;
        pending_action_msg_ = "Approach doorway timed out";
        if (est.spin_zone_blocked && enable_blocked_back_out_) {
          back_out_start_odom_ = robot_odom;
          last_back_out_odom_ = robot_odom;
          back_out_open_dist_ = 0.0;
          back_out_heading_odom_ = normalizeAngleRad(ax + kPi);
          enterStateLocked(State::BACK_OUT);
          publishStatus("APPROACH_TIMEOUT -> BACK_OUT");
        } else {
          enterStateLocked(State::RESTORE);
          publishStatus("APPROACH_TIMEOUT -> RESTORE");
        }
        return;
      }

      // Phase 2 of APPROACH_DOORWAY (chassis is ALREADY aligned square!):
      // Smooth proportional centering without high-floor ping-pong overshoot:
      //  - When safely ahead of the doorway (du > 0.25 m) and only moderately off-center (|dv| <= 0.22 m),
      //    glide diagonally onto the centerline staging point in one smooth sweep.
      //  - When close to the mouth (du <= 0.25 m) or heavily off-center (|dv| > 0.22 m), center
      //    laterally first (zero forward push) so corners never clip doorway jambs.
      const bool arrived_at_stage = (std::abs(dv) <= 0.065 && du <= 0.20 && du >= -0.35);
      if (!arrived_at_stage) {
        approach_arrived_ = false;
        if (dist_to_stage < approach_best_dist_ - 0.03) {
          approach_best_dist_ = dist_to_stage;
          approach_last_progress_time_ = now();
        }
        const double stall_sec = (now() - approach_last_progress_time_).seconds();
        // Only apply a static-friction breakaway floor when genuinely stalled (>0.35s);
        // during normal motion let proportional speed decay smoothly to zero near centerline!
        const double breakaway_floor = (stall_sec > 0.35)
          ? std::min(0.45, std::max(0.12, min_entry_lateral_speed_) + 0.35 * (stall_sec - 0.35))
          : 0.0;

        double v_u = 0.0;
        double v_v = 0.0;
        const Vec2D vel_meas =
          (has_est_vel_odom_ && (now() - last_odom_vel_stamp_).seconds() <= 0.35)
          ? est_vel_odom_ : Vec2D{0.0, 0.0};
        const double v_u_meas = vel_meas.vx * c_ax + vel_meas.vy * s_ax;
        const double v_v_meas = -vel_meas.vx * s_ax + vel_meas.vy * c_ax;
        const bool need_pure_lateral =
          (std::abs(dv) > 0.22) || (du <= 0.25 && std::abs(dv) > 0.08);
        if (need_pure_lateral) {
          approach_centering_mode_ = true;
        } else if (std::abs(dv) <= 0.05 || (du > 0.30 && std::abs(dv) <= 0.18)) {
          approach_centering_mode_ = false;
        }
        if (approach_centering_mode_) {
          v_v = computeSqrtDampedVelocity1D(
            dv, v_v_meas, approach_kp_, approach_kd_, approach_max_decel_,
            std::min(approach_speed_, 0.65));
          if (breakaway_floor > 0.0 && std::abs(dv) > 0.05 && std::abs(v_v) < breakaway_floor) {
            v_v = (dv > 0.0) ? breakaway_floor : -breakaway_floor;
          }
          if (du < -0.35) {
            v_u = computeSqrtDampedVelocity1D(
              du, v_u_meas, 2.0, approach_kd_, approach_max_decel_, 0.35);
          }
        } else {
          // Smooth blended longitudinal + lateral sqrt-damped approach onto the centerline stage!
          if (du > 0.06 || du < -0.35) {
            v_u = computeSqrtDampedVelocity1D(
              du, v_u_meas, 2.2, approach_kd_, approach_max_decel_, approach_speed_);
            if (breakaway_floor > 0.0 && std::abs(du) > 0.10 && std::abs(v_u) < breakaway_floor) {
              v_u = (du >= 0.0) ? breakaway_floor : -breakaway_floor;
            }
          }
          if (std::abs(dv) > 0.012) {
            v_v = computeSqrtDampedVelocity1D(
              dv, v_v_meas, approach_kp_, approach_kd_, approach_max_decel_, 0.55);
            if (breakaway_floor > 0.0 && std::abs(dv) > 0.05 && std::abs(v_v) < breakaway_floor) {
              v_v = (dv > 0.0) ? breakaway_floor : -breakaway_floor;
            }
          }
        }

        const double vx_odom = v_u * c_ax - v_v * s_ax;
        const double vy_odom = v_u * s_ax + v_v * c_ax;
        const double move_heading = std::atan2(vy_odom, vx_odom);
        if (v_u > 0.05 && isLiveFrontBlockedOdom(robot_odom, move_heading)) {
          RCLCPP_WARN(
            get_logger(),
            "APPROACH_DOORWAY forward path blocked along %.1fdeg -> aborting safely.",
            move_heading * 180.0 / kPi);
          publishOverride(true, 0.0, 0.0);
          pending_action_success_ = false;
          pending_action_msg_ = "Approach doorway path blocked";
          if (est.spin_zone_blocked && enable_blocked_back_out_) {
            back_out_start_odom_ = robot_odom;
            last_back_out_odom_ = robot_odom;
            back_out_open_dist_ = 0.0;
            back_out_heading_odom_ = normalizeAngleRad(ax + kPi);
            enterStateLocked(State::BACK_OUT);
            publishStatus("APPROACH_BLOCKED -> BACK_OUT");
          } else {
            enterStateLocked(State::RESTORE);
            publishStatus("APPROACH_BLOCKED -> RESTORE");
          }
          return;
        }
        publishOverride(true, vx_odom, vy_odom);
        publishStatus(
          std::string(std::abs(dv) > 0.06 ? "APPROACH_CENTER dv=" : "APPROACH_STAGE du=") +
          std::to_string(std::abs(dv) > 0.06 ? dv : du).substr(0, 5) + "m");
      } else {
        publishOverride(true, 0.0, 0.0);
        if (!approach_arrived_) {
          approach_arrived_ = true;
          approach_arrive_time_ = now();
        } else if ((now() - approach_arrive_time_).seconds() >= approach_settle_wait_sec_) {
          // On lifting sentries where the TOP LiDAR (0.403 m) sits above a low tunnel header (0.350 m),
          // bilateral inner tunnel walls may be occluded until the chassis lowers to BOTTOM!
          // Lower to peek under the header whenever low_clearance is present OR a confirmed doorway/
          // plan-seeded tunnel is ahead; LOWER_CHASSIS verifies walls at BOTTOM before traversing.
          const double stage_cur_s = using_remembered_tunnel_
            ? ((robot_odom.x - remembered_stage_odom_.x) * c_ax +
               (robot_odom.y - remembered_stage_odom_.y) * s_ax)
            : 0.0;
          const bool remembered_beam_near_stage =
            using_remembered_tunnel_ && remembered_has_beam_span_ &&
            (stage_cur_s >= remembered_beam_start_s_ - 0.62) &&
            (stage_cur_s <= remembered_beam_end_s_ + 0.15);
          const bool low_ahead_near =
            hasLowClearanceAlongAxisLocked(robot_odom, ax, -0.20, 0.62, 0.24, 2) ||
            remembered_beam_near_stage;
          const bool low_ahead =
            hasLowClearanceAlongAxisLocked(robot_odom, ax, 0.10, 2.80, 0.26, 2) ||
            (using_remembered_tunnel_ && remembered_has_beam_span_);
          const bool confirmed_doorway =
            using_remembered_tunnel_ || (approach_doorway_.depth_support_points >= 4);
          // If low beam is right ahead (<= 0.62 m), lower immediately before entering.
          if (enable_lifter_control_ && low_ahead_near) {
            locked_tunnel_heading_odom_ = ax;
            initial_tunnel_heading_odom_ = ax;
            initial_corridor_width_m_ = approach_doorway_.opening_width_m;
            lower_peek_from_stage_ = true;
            RCLCPP_INFO(
              get_logger(),
              "APPROACH_DOORWAY reached centered stage (%.2f,%.2f, beam <=0.62m ahead, lifter_pos=%d); entering LOWER_CHASSIS.",
              robot_odom.x, robot_odom.y, lifter_pos_);
            if (lifter_pos_ != 1) {
              publishLifterCmd(1U);
            }
            enterStateLocked(State::LOWER_CHASSIS);
            publishStatus("APPROACH_LOW_TUNNEL -> LOWER_CHASSIS");
            return;
          }
          // Otherwise, if a confirmed tunnel/beam lies farther ahead (> 0.62 m, e.g. across an
          // approach ramp), launch TRAVERSE at TOP (+96 mm belly clearance) and let the 3-phase
          // beam controller drop to BOTTOM right before the beam (<= 0.62 m)!
          if (using_remembered_tunnel_ || low_ahead || confirmed_doorway) {
            locked_tunnel_heading_odom_ = ax;
            initial_tunnel_heading_odom_ = ax;
            initial_corridor_width_m_ = approach_doorway_.opening_width_m;
            RCLCPP_INFO(
              get_logger(),
              "APPROACH_DOORWAY reached centered stage (%.2f,%.2f, beam >0.62m away) -> TRAVERSE at TOP until beam nears.",
              robot_odom.x, robot_odom.y);
            startTraverseLocked(robot_odom, est, cmd_deg, true);
            publishStatus("APPROACH_TOP_UNTIL_BEAM -> TRAVERSE");
            return;
          }
          RCLCPP_WARN(
            get_logger(),
            "APPROACH_DOORWAY reached stage (%.2f,%.2f) but no bilateral tunnel walls appeared -> RESTORE.",
            robot_odom.x, robot_odom.y);
          pending_action_success_ = false;
          pending_action_msg_ = "No bilateral tunnel walls at doorway stage";
          enterStateLocked(State::RESTORE);
          publishStatus("APPROACH_NO_WALLS -> RESTORE");
          return;
        }
        publishStatus("APPROACH_DOORWAY settling");
      }
      return;
    }

    if (state_ == State::ALIGN_TUNNEL || state_ == State::HOLD_ALIGNED) {
      publishSpin(0.0);
      publishOverride(true, 0.0, 0.0);

      // Compute fresh tunnel_align_angle_deg against live gimbal heading
      const double cmd_deg = computeTunnelAlignAngleDeg(
        align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
        offset_filter_.value(), 1, align_angle_sign_);
      publishTunnelAlign(true, cmd_deg);

      const TunnelEstimate est =
        (state_ == State::HOLD_ALIGNED)
        ? evaluateLockedCorridorOdom(robot_odom, locked_tunnel_heading_odom_)
        : detectCorridorOdom(robot_odom, locked_tunnel_heading_odom_, false);
      publishMarkers(robot_odom, est, locked_tunnel_heading_odom_);

      if (state_ == State::ALIGN_TUNNEL) {
        const bool aligned = !has_lifter_state_ || tunnel_yaw_aligned_;
        if (elapsed >= min_stage_settle_sec_ && aligned) {
          if (align_only_mode_) {
            RCLCPP_INFO(
              get_logger(), "Tunnel alignment locked (cmd=%.1fdeg) -> HOLD_ALIGNED.", cmd_deg);
            enterStateLocked(State::HOLD_ALIGNED);
          } else {
            // Only lower immediately if a real low beam (>= 2 cells) is within 0.62 m ahead in our
            // own lane (so crossing a convex ramp crest & concave ramp foot stays at TOP with
            // +96 mm belly clearance, then lowers once on flat ground right before the beam!).
            const bool low_ahead = hasLowClearanceAlongAxisLocked(
              robot_odom, locked_tunnel_heading_odom_, -0.20, 0.62, 0.24, 2);
            const bool need_lower =
              enable_lifter_control_ && (!lifter_lower_only_on_low_clearance_ || low_ahead);
            if (need_lower && lifter_pos_ != 1) {
              RCLCPP_INFO(
                get_logger(),
                "Tunnel alignment locked (cmd=%.1fdeg, low_overhead=%s) -> LOWER_CHASSIS (BOTTOM).",
                cmd_deg, low_ahead ? "true" : "false");
              publishLifterCmd(1U);
              enterStateLocked(State::LOWER_CHASSIS);
            } else {
              const bool from_stage = lower_peek_from_stage_;
              lower_peek_from_stage_ = false;
              startTraverseLocked(robot_odom, est, cmd_deg, from_stage);
            }
          }
        } else if (elapsed >= align_timeout_sec_) {
          // NEVER lower or enter a tight tunnel while the chassis is still oblique!
          RCLCPP_WARN(
            get_logger(),
            "ALIGN_TUNNEL timed out (%.1fs, cmd=%.1fdeg, yaw_aligned=false); refusing oblique tunnel entry -> RESTORE.",
            elapsed, cmd_deg);
          pending_action_success_ = false;
          pending_action_msg_ = "Chassis yaw failed to align before tunnel entry";
          enterStateLocked(State::RESTORE);
          publishStatus("ALIGN_TIMEOUT -> RESTORE");
          return;
        }
      } else if (!align_only_mode_ && active_goal_handle_ != nullptr) {
        // HOLD_ALIGNED triggered by front obstacle during an active Nav2 CrossTunnel Action:
        // 1) If obstacle clears for >= blocked_clear_resume_sec_, automatically resume TRAVERSE.
        // 2) If persistently blocked >= blocked_abort_sec_:
        //    - If physically inside narrow tunnel (spin_zone_blocked): Option 1 straight centered BACK_OUT!
        //    - Otherwise (outside entrance): RESTORE & ABORT so Nav2 can replan around.
        const bool still_blocked = isLiveFrontBlockedOdom(robot_odom, locked_tunnel_heading_odom_);
        if (!still_blocked) {
          if (!blocked_clear_started_) {
            blocked_clear_started_ = true;
            blocked_clear_time_ = now();
          } else if ((now() - blocked_clear_time_).seconds() >= blocked_clear_resume_sec_) {
            RCLCPP_INFO(get_logger(), "Front obstacle cleared in HOLD_ALIGNED -> resuming TRAVERSE.");
            blocked_clear_started_ = false;
            cruise_start_time_ = now();
            enterStateLocked(State::TRAVERSE);
            publishStatus("OBSTACLE_CLEARED -> TRAVERSE");
            return;
          }
        } else {
          blocked_clear_started_ = false;
          if (elapsed >= blocked_abort_sec_) {
            if (est.spin_zone_blocked && enable_blocked_back_out_) {
              back_out_start_odom_ = robot_odom;
              last_back_out_odom_ = robot_odom;
              back_out_open_dist_ = 0.0;
              back_out_heading_odom_ = normalizeAngleRad(locked_tunnel_heading_odom_ + kPi);
              has_filtered_lat_ = false;
              filtered_lat_err_ = 0.0;
              RCLCPP_WARN(
                get_logger(),
                "Persistently blocked inside narrow tunnel (%.1fs) -> BACK_OUT along %.1fdeg (spin kept off).",
                elapsed, back_out_heading_odom_ * 180.0 / kPi);
              enterStateLocked(State::BACK_OUT);
              publishStatus("BLOCKED_IN_TUNNEL -> BACK_OUT");
              return;
            } else if (!est.spin_zone_blocked) {
              RCLCPP_WARN(
                get_logger(),
                "Tunnel entrance persistently blocked (%.1fs) -> %s & ABORT CrossTunnel.",
                elapsed,
                (enable_lifter_control_ && lifter_pos_ != 0) ? "RAISE_CHASSIS" : "RESTORE");
              pending_action_success_ = false;
              pending_action_msg_ = "Tunnel entrance blocked";
              if (enable_lifter_control_ && lifter_pos_ != 0) {
                publishLifterCmd(0U);
                enterStateLocked(State::RAISE_CHASSIS);
                publishStatus("ENTRANCE_BLOCKED -> RAISE_CHASSIS");
              } else {
                enterStateLocked(State::RESTORE);
                publishStatus("ENTRANCE_BLOCKED -> RESTORE");
              }
              return;
            } else {
              // Back-out disabled while inside tight tunnel: abort action while keeping spin safely OFF
              finish.handle = active_goal_handle_;
              active_goal_handle_.reset();
              finish.success = false;
              finish.traveled_m = last_traveled_m_;
              finish.message = "Blocked inside narrow tunnel (holding aligned safely with spin off)";
              cooldown_until_ = now() + rclcpp::Duration::from_seconds(post_crossing_cooldown_sec_);
            }
          }
        }
      }
      publishStatus(
        std::string(stateName(state_)) + " cmd_deg=" + std::to_string(static_cast<int>(std::round(cmd_deg))));
      return;
    }

    if (state_ == State::LOWER_CHASSIS) {
      publishSpin(0.0);
      publishOverride(true, 0.0, 0.0);
      const double cmd_deg = computeTunnelAlignAngleDeg(
        align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
        offset_filter_.value(), 1, align_angle_sign_);
      publishTunnelAlign(true, cmd_deg);
      publishLifterCmd(1U);

      const bool lowered = has_lifter_state_ && lifter_pos_ == 1 && lifter_stationary_;
      const bool yaw_aligned = !has_lifter_state_ || tunnel_yaw_aligned_;
      if (lowered && yaw_aligned) {
        if (!lower_settled_) {
          lower_settled_ = true;
          lower_settled_time_ = now();
        }
      } else {
        lower_settled_ = false;
      }
      const bool post_lower_ready =
        lower_settled_ && ((now() - lower_settled_time_).seconds() >= 0.15);
      if ((elapsed >= min_stage_settle_sec_ && post_lower_ready) || elapsed >= lifter_timeout_sec_) {
        lower_settled_ = false;
        if (!lowered || !yaw_aligned) {
          RCLCPP_WARN(
            get_logger(),
            "LOWER_CHASSIS timed out (%.1fs, pos=%d stationary=%d yaw_aligned=%d); aborting safely to RAISE/RESTORE.",
            elapsed, lifter_pos_, lifter_stationary_ ? 1 : 0, yaw_aligned ? 1 : 0);
          pending_action_success_ = false;
          pending_action_msg_ = !lowered
            ? "Lifter failed to reach BOTTOM posture before tunnel"
            : "Chassis yaw lost alignment during LOWER_CHASSIS";
          enterStateLocked(lifter_pos_ != 0 ? State::RAISE_CHASSIS : State::RESTORE);
          publishStatus("LOWER_TIMEOUT -> ABORT");
          return;
        }
        // Flush stale pre-lift live wall points so freshly-landed posture never false-triggers front_blocked
        live_wall_points_3d_odom_.clear();
        lifter_landed_time_ = now();
        const TunnelEstimate est =
          detectCorridorOdom(robot_odom, locked_tunnel_heading_odom_, false, true);
        if (mid_traverse_lower_resume_) {
          mid_traverse_lower_resume_ = false;
          ever_lowered_during_traverse_ = true;
          entry_centered_ = true;
          entry_centered_ticks_ = 2;
          cruise_start_time_ = now();
          traverse_progress_odom_ = robot_odom;
          traverse_last_progress_time_ = now();
          RCLCPP_INFO(
            get_logger(),
            "Mid-traverse LOWER_CHASSIS complete (lifter_pos=%d) -> resuming TRAVERSE along %.1fdeg.",
            lifter_pos_, locked_tunnel_heading_odom_ * 180.0 / kPi);
          enterStateLocked(State::TRAVERSE);
          publishStatus("MID_LOWER_DONE -> TRAVERSE");
          return;
        }
        const bool from_stage = lower_peek_from_stage_ || using_remembered_tunnel_ || has_action_seed_heading_;
        lower_peek_from_stage_ = false;
        if (!using_remembered_tunnel_ && est.valid && est.bilateral_overlap_m >= 0.45) {
          const double h_delta =
            std::abs(normalizeAngleRad(est.axis_heading_rad - locked_tunnel_heading_odom_));
          if (h_delta <= 12.0 * kPi / 180.0) {
            locked_tunnel_heading_odom_ = est.axis_heading_rad;
            initial_tunnel_heading_odom_ = est.axis_heading_rad;
            initial_corridor_width_m_ = est.corridor_width_m;
            locked_chassis_target_odom_ = selectNearestSymmetricHeading(
              locked_tunnel_heading_odom_, chassis_odom_rad, chassis_symmetry_fold_);
            if (h_delta > 2.0 * kPi / 180.0) {
              // Heading refined significantly at BOTTOM -> align chassis cleanly before entering!
              lower_peek_from_stage_ = true;
              RCLCPP_INFO(
                get_logger(),
                "LOWER_CHASSIS refined tunnel axis by %.1fdeg (overlap=%.2fm) -> ALIGN_TUNNEL before TRAVERSE.",
                h_delta * 180.0 / kPi, est.bilateral_overlap_m);
              enterStateLocked(State::ALIGN_TUNNEL);
              publishStatus("LOWER_REFINED -> ALIGN_TUNNEL");
              return;
            }
          }
        } else if (est.valid) {
          initial_corridor_width_m_ = est.corridor_width_m;
        }
        startTraverseLocked(robot_odom, est, cmd_deg, from_stage);
      }
      publishStatus("LOWER_CHASSIS");
      return;
    }

    if (state_ == State::TRAVERSE) {
      publishSpin(0.0);

      // Strictly evaluate along locked travel heading (no ±40 deg oblique sweep that could
      // latch onto perpendicular exit-doorway room walls and trigger oblique front_blocked).
      // Before physically entering the tunnel, use discovery ROI (5.0 m) so bilateral wall
      // tracking never drops out across the 3.5 m vs 5.0 m transition!
      const TunnelEstimate est =
        evaluateLockedCorridorOdom(robot_odom, locked_tunnel_heading_odom_, !entered_physical_tunnel_);
      const bool width_consistent =
        (initial_corridor_width_m_ <= 0.0) ||
        (std::abs(est.corridor_width_m - initial_corridor_width_m_) <= 0.12);
      const bool corridor_walls_present = (est.valid && width_consistent);
      const double traveled = std::hypot(
        robot_odom.x - traverse_start_odom_.x, robot_odom.y - traverse_start_odom_.y);
      last_traveled_m_ = traveled;
      if (est.spin_zone_blocked || (corridor_walls_present && traveled >= 1.5)) {
        entered_physical_tunnel_ = true;
      }
      if (corridor_walls_present || est.spin_zone_blocked) {
        was_in_corridor_ = true;
        corridor_open_dist_ = 0.0;
        // Refine heading whenever BOTH side walls have solid bilateral support so any initial
        // 3..5 deg seed tilt converges tightly back to true 0 deg wall parallelism!
        if (corridor_walls_present && est.left_inliers >= 4 && est.right_inliers >= 4 &&
            est.bilateral_overlap_m >= 0.45)
        {
          const double heading_diff =
            normalizeAngleRad(est.axis_heading_rad - locked_tunnel_heading_odom_);
          const double candidate =
            normalizeAngleRad(locked_tunnel_heading_odom_ + 0.25 * heading_diff);
          const double max_drift_rad = 12.0 * kPi / 180.0;
          const double drift = normalizeAngleRad(candidate - initial_tunnel_heading_odom_);
          locked_tunnel_heading_odom_ = normalizeAngleRad(
            initial_tunnel_heading_odom_ + std::clamp(drift, -max_drift_rad, max_drift_rad));
          locked_chassis_target_odom_ = selectNearestSymmetricHeading(
            locked_tunnel_heading_odom_, locked_chassis_target_odom_, chassis_symmetry_fold_);
        }
      } else if (entered_physical_tunnel_) {
        corridor_open_dist_ += std::hypot(
          robot_odom.x - last_traverse_odom_.x, robot_odom.y - last_traverse_odom_.y);
      }
      last_traverse_odom_ = robot_odom;

      const double cmd_deg = computeTunnelAlignAngleDeg(
        align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
        offset_filter_.value(), 1, align_angle_sign_);
      publishTunnelAlign(true, cmd_deg);
      publishMarkers(robot_odom, est, locked_tunnel_heading_odom_);

      double raw_lat_err = corridor_walls_present ? est.lateral_offset_m : 0.0;
      bool has_lat_signal = corridor_walls_present;
      if (using_remembered_tunnel_ && !entered_physical_tunnel_) {
        // On a remembered tunnel return (e.g. approaching a ramp top across open highland), track
        // the exact proven remembered centerline instead of noisy flared highland walls!
        const double c_h = std::cos(locked_tunnel_heading_odom_);
        const double s_h = std::sin(locked_tunnel_heading_odom_);
        const double dx_m = robot_odom.x - remembered_stage_odom_.x;
        const double dy_m = robot_odom.y - remembered_stage_odom_.y;
        raw_lat_err = -dx_m * s_h + dy_m * c_h;
        has_lat_signal = true;
      } else if (entered_physical_tunnel_) {
        // Inner-face bilateral / single-wall centering: measures the INNER-MOST wall surface on
        // each side (ignoring outer sloped retaining-wall thickness) so asymmetric ramp walls never
        // bias the centerline toward one wall or let a corner rub during climb/descent!
        const auto & wall_pts =
          ((wall_cloud_use_z_band_ || wall_cloud_pre_filtered_) && received_wall_cloud_3d_)
          ? wall_points_3d_odom_ : wall_points_odom_;
        const double c_h = std::cos(locked_tunnel_heading_odom_);
        const double s_h = std::sin(locked_tunnel_heading_odom_);
        std::vector<double> left_ys;
        std::vector<double> right_ys;
        for (const auto & pt : wall_pts) {
          const double dx = pt.x - robot_odom.x;
          const double dy = pt.y - robot_odom.y;
          const double xr = dx * c_h + dy * s_h;
          const double yr = -dx * s_h + dy * c_h;
          if (xr < -0.45 || xr > 0.90) {
            continue;
          }
          const double ayr = std::abs(yr);
          if (ayr < 0.30 || ayr > 0.65) {
            continue;
          }
          if (yr > 0.0) {
            left_ys.push_back(ayr);
          } else {
            right_ys.push_back(ayr);
          }
        }
        auto robustInnerFace = [](std::vector<double> & v) -> double {
          std::sort(v.begin(), v.end());
          const size_t idx = std::min<size_t>(std::max<size_t>(1, v.size() / 6), v.size() - 1);
          return v[idx];
        };
        if (left_ys.size() >= 3 && right_ys.size() >= 3) {
          const double ly = robustInnerFace(left_ys);
          const double ry = robustInnerFace(right_ys);
          const double span = ly + ry;
          // Only override with inner-face midpoint when both walls form a plausible corridor (<= 1.20m)
          if (span >= 0.72 && span <= 1.20) {
            raw_lat_err = 0.5 * (ry - ly);
            has_lat_signal = true;
          }
        } else if (!corridor_walls_present && left_ys.size() >= 3) {
          const double ly = robustInnerFace(left_ys);
          if (ly < 0.47) {
            raw_lat_err = 0.47 - ly;
            has_lat_signal = true;
          }
        } else if (!corridor_walls_present && right_ys.size() >= 3) {
          const double ry = robustInnerFace(right_ys);
          if (ry < 0.47) {
            raw_lat_err = -(0.47 - ry);
            has_lat_signal = true;
          }
        }
      }
      if (has_lat_signal) {
        if (!has_filtered_lat_) {
          filtered_lat_err_ = raw_lat_err;
          has_filtered_lat_ = true;
        } else {
          filtered_lat_err_ =
            (1.0 - lateral_ema_alpha_) * filtered_lat_err_ + lateral_ema_alpha_ * raw_lat_err;
        }
      } else {
        filtered_lat_err_ *= 0.7;
      }

      const double lat_err = (std::abs(filtered_lat_err_) > lateral_deadband_m_) ? filtered_lat_err_ : 0.0;
      const double abs_lat = std::abs(filtered_lat_err_);

      // Adaptive precision mode for ultra-tight competition lanes (< 0.85 m wide, e.g. 0.795 m lane
      // vs 0.786 m chassis = 4.5 mm/side): tighten centering tol, enforce yaw alignment, and glide
      // smoothly with higher lateral stiffness; wider corridors (>= 0.85 m) keep full cruise speed.
      const double active_width =
        (corridor_walls_present && est.corridor_width_m > 0.1)
        ? est.corridor_width_m : initial_corridor_width_m_;
      const bool tight_precision_mode = (active_width > 0.1 && active_width < 0.70);
      const double eff_entry_tol = tight_precision_mode
        ? std::min(lateral_entry_tol_m_, 0.008) : lateral_entry_tol_m_;
      const double eff_traverse_speed = tight_precision_mode
        ? std::min(traverse_speed_, 0.90) : traverse_speed_;
      const double eff_lat_kp = tight_precision_mode
        ? std::max(lateral_kp_, 4.8) : lateral_kp_;
      const double eff_cruise_slow = tight_precision_mode
        ? std::min(lateral_cruise_slow_m_, 0.015) : lateral_cruise_slow_m_;
      const bool yaw_aligned_ok = !tight_precision_mode || !has_lifter_state_ || tunnel_yaw_aligned_;

      // Two-stage centering gate:
      // 1) Before entry_centered_ latches: damped pure-lateral centering (fwd=0) until settled
      //    inside <= eff_entry_tol for 2 consecutive ticks (prevents lateral momentum
      //    overshoot into the doorframe when accelerating forward).
      //    Only permit wall-blind launch after 0.40 s if we already staged cleanly on the doorway
      //    centerline (`started_from_centered_stage_`) or are already physically inside the tunnel!
      // 2) Once latched: smooth cruise at eff_traverse_speed without stuttering on minor jitter;
      //    only gently throttle down if error ever grows past eff_cruise_slow.
      if (!entry_centered_) {
        const bool blind_launch_allowed = started_from_centered_stage_ || entered_physical_tunnel_;
        const bool within_tol =
          (corridor_walls_present && yaw_aligned_ok && abs_lat <= eff_entry_tol) ||
          (!corridor_walls_present && blind_launch_allowed && yaw_aligned_ok && elapsed >= 0.40);
        const bool safe_timeout =
          (corridor_walls_present && elapsed >= entry_centering_timeout_sec_ &&
           abs_lat <= (tight_precision_mode ? 0.018 : 0.055)) ||
          (blind_launch_allowed && elapsed >= 2.2 * entry_centering_timeout_sec_ && !est.spin_zone_blocked);
        if (within_tol || safe_timeout) {
          entry_centered_ticks_++;
          if (safe_timeout || entry_centered_ticks_ >= 2) {
            entry_centered_ = true;
            cruise_start_time_ = now();
          }
        } else {
          entry_centered_ticks_ = 0;
          if (!corridor_walls_present && !blind_launch_allowed &&
              elapsed >= std::max(3.0, 2.5 * entry_centering_timeout_sec_))
          {
            RCLCPP_WARN(
              get_logger(),
              "TRAVERSE centering lost bilateral walls for %.1fs before entering tunnel -> aborting safely.",
              elapsed);
            publishOverride(true, 0.0, 0.0);
            pending_action_success_ = false;
            pending_action_msg_ = "Lost bilateral walls before centering for tunnel entry";
            if (enable_lifter_control_ && lifter_pos_ != 0) {
              publishLifterCmd(0U);
              enterStateLocked(State::RAISE_CHASSIS);
            } else {
              enterStateLocked(State::RESTORE);
            }
            publishStatus("TRAVERSE_CENTER_TIMEOUT -> ABORT");
            return;
          }
        }
      }

      if (lifter_pos_ == 1) {
        ever_lowered_during_traverse_ = true;
        if (traveled >= 0.80) {
          entered_physical_tunnel_ = true;
        }
      }
      const double c_trav = std::cos(locked_tunnel_heading_odom_);
      const double s_trav = std::sin(locked_tunnel_heading_odom_);
      const double proj_s =
        (robot_odom.x - traverse_start_odom_.x) * c_trav +
        (robot_odom.y - traverse_start_odom_.y) * s_trav;
      const double mem_cur_s = using_remembered_tunnel_
        ? ((robot_odom.x - remembered_stage_odom_.x) * c_trav +
           (robot_odom.y - remembered_stage_odom_.y) * s_trav)
        : 0.0;
      const bool remembered_beam_near =
        using_remembered_tunnel_ && remembered_has_beam_span_ &&
        (mem_cur_s >= remembered_beam_start_s_ - 0.82) &&
        (mem_cur_s <= remembered_beam_end_s_ + 0.15);
      const bool remembered_under_beam =
        using_remembered_tunnel_ && remembered_has_beam_span_ &&
        (mem_cur_s >= remembered_beam_start_s_ - 0.22) &&
        (mem_cur_s <= remembered_beam_end_s_ + 0.22);
      const bool remembered_past_beam =
        !using_remembered_tunnel_ || !remembered_has_beam_span_ ||
        (mem_cur_s >= remembered_beam_end_s_ + 0.35);
      const bool remembered_beam_still_ahead =
        using_remembered_tunnel_ && remembered_has_beam_span_ &&
        (mem_cur_s < remembered_beam_end_s_ + 0.25);

      const bool overhead_still_low =
        enable_lifter_control_ && lifter_pos_ == 1 &&
        hasLowClearanceAroundRobotLocked(robot_odom, raise_clearance_radius_m_);
      if (overhead_still_low) {
        observed_beam_span_ = true;
        observed_beam_min_s_ = std::min(observed_beam_min_s_, proj_s);
        observed_beam_max_s_ = std::max(observed_beam_max_s_, proj_s);
      }

      // Clean 3-phase low-beam lifecycle: BEFORE_BEAM -> UNDER_BEAM -> PAST_BEAM.
      // Guarantees: (1) an emergency pre-beam ramp unstick never locks out lowering for the real
      // beam; (2) after clearing the beam and raising to TOP for an exit ramp, it never oscillates.
      if (beam_phase_ == BeamPhase::BEFORE_BEAM && lifter_pos_ == 1 &&
          (overhead_still_low || remembered_under_beam))
      {
        beam_phase_ = BeamPhase::UNDER_BEAM;
      }
      if (beam_phase_ == BeamPhase::UNDER_BEAM && !overhead_still_low && remembered_past_beam &&
          !hasLowClearanceAlongAxisLocked(robot_odom, locked_tunnel_heading_odom_, -0.35, 1.35, 0.26, 1))
      {
        beam_phase_ = BeamPhase::PAST_BEAM;
      }

      // Dynamic mid-traverse lower: allowed ONLY in BEFORE_BEAM when at TOP.
      // Triggers within 0.62 m ahead in own lane (or tightened to 0.40 m immediately after a
      // ramp-crest stall-unstick until the robot advances >= 0.25 m past the crest, preventing
      // any raise<->lower oscillation loop on an approach ramp!).
      if (stall_unstick_active_ &&
          std::hypot(robot_odom.x - stall_unstick_odom_.x,
                     robot_odom.y - stall_unstick_odom_.y) >= 0.25)
      {
        stall_unstick_active_ = false;
      }
      const double lower_lookahead_m = stall_unstick_active_ ? 0.40 : 0.62;
      const bool live_beam_entering = hasLowClearanceAlongAxisLocked(
        robot_odom, locked_tunnel_heading_odom_, -0.20, lower_lookahead_m, 0.24, 2);
      if (enable_lifter_control_ && lifter_pos_ == 0 &&
          beam_phase_ == BeamPhase::BEFORE_BEAM && entry_centered_ &&
          (live_beam_entering || (!stall_unstick_active_ && remembered_beam_near)))
      {
        RCLCPP_INFO(
          get_logger(),
          "Low overhead beam entering within %.2fm during TOP TRAVERSE (live=%d mem=%d) -> LOWER_CHASSIS.",
          lower_lookahead_m, live_beam_entering ? 1 : 0, remembered_beam_near ? 1 : 0);
        publishOverride(true, 0.0, 0.0);
        mid_traverse_lower_resume_ = true;
        publishLifterCmd(1U);
        enterStateLocked(State::LOWER_CHASSIS);
        publishStatus("TRAVERSE_LOW_AHEAD -> LOWER_CHASSIS");
        return;
      }

      // Post-beam raise to TOP before climbing any narrow walled exit ramp (5.1 mm BOTTOM belly
      // clearance < 22.4 mm breakover intrusion on 11.8 deg ramp!). Keeps chassis aligned & spin OFF!
      if (enable_lifter_control_ && lifter_pos_ == 1 &&
          beam_phase_ == BeamPhase::PAST_BEAM && traveled >= 0.65 && !overhead_still_low)
      {
        if (stop_for_mid_traverse_raise_) {
          RCLCPP_INFO(
            get_logger(),
            "Cleared low beam during TRAVERSE (traveled=%.2fm) -> stationary RAISE_CHASSIS to TOP before exit ramp.",
            traveled);
          publishOverride(true, 0.0, 0.0);
          mid_traverse_raise_resume_ = true;
          publishLifterCmd(0U);
          enterStateLocked(State::RAISE_CHASSIS);
          publishStatus("TRAVERSE_POST_BEAM -> RAISE_CHASSIS");
          return;
        }
        RCLCPP_INFO(
          get_logger(),
          "Cleared low beam during TRAVERSE (traveled=%.2fm) -> raising chassis to TOP on-the-fly.",
          traveled);
        publishLifterCmd(0U);
      }

      double fwd_speed = 0.0;
      if (entry_centered_) {
        const double ramp_t = std::max(traverse_accel_time_sec_, 0.05);
        const double ramp = std::clamp((now() - cruise_start_time_).seconds() / ramp_t, 0.45, 1.0);
        fwd_speed = eff_traverse_speed * ramp;
        // Once aligned square and cruising straight through, NEVER stop or reverse for minor
        // lateral jitter (which causes mid-tunnel micro-wiggling); gently throttle to >= 55%
        // while live lateral control steers smoothly back to center!
        if (has_lat_signal && abs_lat > eff_cruise_slow) {
          const double excess = abs_lat - eff_cruise_slow;
          const double slow_scale = std::clamp(1.0 - excess / 0.12, 0.55, 1.0);
          fwd_speed *= slow_scale;
        }
      }

      // Only trigger front_blocked from fresh/live scans (<=0.5s) when actually pushing forward,
      // and give 0.35s grace right after a stationary lifter stroke so fresh low/high scans replace
      // any frozen pre-lift beam/wall points.
      const bool post_lifter_grace =
        (lifter_landed_time_.nanoseconds() > 0) &&
        ((now() - lifter_landed_time_).seconds() < 0.35);
      const bool live_front_blocked =
        !post_lifter_grace && isLiveFrontBlockedOdom(robot_odom, locked_tunnel_heading_odom_);
      if (live_front_blocked && fwd_speed > 0.05) {
        // Hold aligned at zero velocity (do NOT resume spinning inside a tight tunnel!).
        RCLCPP_WARN(
          get_logger(),
          "Live front obstacle detected inside corridor during TRAVERSE (odom=(%.2f,%.2f)) -> HOLD_ALIGNED (spin kept off).",
          robot_odom.x, robot_odom.y);
        publishOverride(true, 0.0, 0.0);
        blocked_clear_started_ = false;
        enterStateLocked(State::HOLD_ALIGNED);
        publishStatus("TRAVERSE_BLOCKED -> HOLD_ALIGNED");
        return;
      }

      // Never allow corridor-exit RESTORE/RAISE before physically entering the tunnel, OR while
      // wall points remain inside the spin-clearance envelope, OR while overhead remains low,
      // OR while an uncrossed low beam still lies directly ahead in BEFORE_BEAM!
      const bool low_beam_ahead_block_exit =
        (beam_phase_ == BeamPhase::BEFORE_BEAM) &&
        (remembered_beam_still_ahead ||
         hasLowClearanceAlongAxisLocked(robot_odom, locked_tunnel_heading_odom_, -0.20, 1.40, 0.24, 2));
      const double past_remembered_exit = using_remembered_tunnel_
        ? ((robot_odom.x - remembered_exit_odom_.x) * c_trav +
           (robot_odom.y - remembered_exit_odom_.y) * s_trav)
        : -1e9;
      const bool exited_remembered =
        using_remembered_tunnel_ && !overhead_still_low && !low_beam_ahead_block_exit &&
        ((past_remembered_exit >= 0.15 && !est.spin_zone_blocked) ||
         (past_remembered_exit >= 0.40));
      const bool exited_corridor =
        exited_remembered ||
        (exit_on_corridor_open_ && entered_physical_tunnel_ && !est.spin_zone_blocked &&
         !overhead_still_low && !low_beam_ahead_block_exit &&
         (corridor_open_dist_ >= exit_clear_distance_));

      // Progress / stall watchdog during active cruise so a grazed ramp wall, flared exit wall,
      // or snag can never hang TRAVERSE indefinitely (regardless of whether fwd_speed was throttled).
      if (!entry_centered_) {
        traverse_progress_odom_ = robot_odom;
        traverse_last_progress_time_ = now();
      } else if (std::hypot(
                   robot_odom.x - traverse_progress_odom_.x,
                   robot_odom.y - traverse_progress_odom_.y) >= 0.08)
      {
        traverse_progress_odom_ = robot_odom;
        traverse_last_progress_time_ = now();
      }
      const double stall_sec = (now() - traverse_last_progress_time_).seconds();
      // Belly-crest unstick: if slowed/stalled > 1.2s at BOTTOM with clear overhead (and NOT under
      // or right against a low roof), raise to TOP at most twice while tightening re-lower range
      // to 0.40 m so the robot can advance cleanly off the ramp crest without ever bobbing!
      const bool roof_too_close_for_unstick = hasLowClearanceAlongAxisLocked(
        robot_odom, locked_tunnel_heading_odom_, -0.25, 0.42, 0.24, 1);
      if (entry_centered_ && stall_sec >= 1.2 && enable_lifter_control_ &&
          lifter_pos_ == 1 && !overhead_still_low && !remembered_under_beam &&
          !roof_too_close_for_unstick && stall_unstick_count_ < 2)
      {
        stall_unstick_count_++;
        stall_unstick_active_ = true;
        stall_unstick_odom_ = robot_odom;
        traverse_last_progress_time_ = now();
        RCLCPP_WARN(
          get_logger(),
          "TRAVERSE slow/stalled %.1fs at BOTTOM with clear overhead (unstick #%d) -> raising to TOP to clear ramp crest!",
          stall_sec, stall_unstick_count_);
        if (stop_for_mid_traverse_raise_) {
          publishOverride(true, 0.0, 0.0);
          mid_traverse_raise_resume_ = true;
          publishLifterCmd(0U);
          enterStateLocked(State::RAISE_CHASSIS);
          publishStatus("TRAVERSE_STALL_UNSTICK -> RAISE_CHASSIS");
          return;
        }
        publishLifterCmd(0U);
      }
      if (entry_centered_ && stall_sec >= 4.0) {
        // STRICT SAFETY RULE: NEVER raise & restore spin while wall points remain inside the
        // spin-clearance envelope (`est.spin_zone_blocked`), e.g. halfway up a narrow ramp!
        if (!overhead_still_low && !est.spin_zone_blocked && !low_beam_ahead_block_exit && traveled >= 1.5) {
          const bool need_raise = enable_lifter_control_ && lifter_pos_ != 0;
          RCLCPP_WARN(
            get_logger(),
            "TRAVERSE stalled %.1fs after clearing tunnel & walls (traveled=%.2fm) -> %s cleanly.",
            stall_sec, traveled, need_raise ? "RAISE_CHASSIS" : "RESTORE");
          recordRememberedTunnelLocked(
            traverse_start_odom_, robot_odom, locked_tunnel_heading_odom_,
            initial_corridor_width_m_, ever_lowered_during_traverse_,
            observed_beam_span_, observed_beam_min_s_, observed_beam_max_s_);
          publishOverride(true, 0.0, 0.0);
          pending_action_success_ = true;
          pending_action_msg_ = "Tunnel cleared; handing off safely in open space";
          if (need_raise) {
            publishLifterCmd(0U);
            enterStateLocked(State::RAISE_CHASSIS);
            publishStatus("TRAVERSE_OPEN_HANDOFF -> RAISE_CHASSIS");
          } else {
            enterStateLocked(State::RESTORE);
            publishStatus("TRAVERSE_OPEN_HANDOFF -> RESTORE");
          }
          return;
        }
        if (enable_blocked_back_out_) {
          RCLCPP_WARN(
            get_logger(),
            "TRAVERSE stalled %.1fs inside narrow tunnel/ramp (traveled=%.2fm spin_pts=%d overhead=%d) -> BACK_OUT (spin OFF).",
            stall_sec, traveled, est.spin_zone_points, overhead_still_low ? 1 : 0);
          publishOverride(true, 0.0, 0.0);
          back_out_start_odom_ = robot_odom;
          last_back_out_odom_ = robot_odom;
          back_out_open_dist_ = 0.0;
          back_out_heading_odom_ = normalizeAngleRad(locked_tunnel_heading_odom_ + kPi);
          enterStateLocked(State::BACK_OUT);
          publishStatus("TRAVERSE_STALL -> BACK_OUT");
          return;
        }
      }

      if (traveled >= max_traverse_distance_ || exited_corridor) {
        const bool need_raise = enable_lifter_control_ && lifter_pos_ != 0;
        if (exited_corridor && traveled >= 1.5) {
          recordRememberedTunnelLocked(
            traverse_start_odom_, robot_odom, locked_tunnel_heading_odom_,
            initial_corridor_width_m_, ever_lowered_during_traverse_,
            observed_beam_span_, observed_beam_min_s_, observed_beam_max_s_);
        }
        RCLCPP_INFO(
          get_logger(),
          "TRAVERSE complete (traveled=%.2fm exited=%s end=(%.2f,%.2f) open=%.2fm spin_pts=%d) -> %s.",
          traveled, exited_corridor ? "true" : "false", robot_odom.x, robot_odom.y,
          corridor_open_dist_, est.spin_zone_points, need_raise ? "RAISE_CHASSIS" : "RESTORE");
        publishOverride(true, 0.0, 0.0);
        pending_action_success_ = true;
        pending_action_msg_ = "Tunnel traversal completed safely";
        if (need_raise) {
          publishLifterCmd(0U);
          enterStateLocked(State::RAISE_CHASSIS);
          publishStatus("TRAVERSE_DONE -> RAISE_CHASSIS");
        } else {
          enterStateLocked(State::RESTORE);
          publishStatus("TRAVERSE_DONE -> RESTORE");
        }
        return;
      }

      Vec2D vel_odom{0.0, 0.0};
      const Vec2D vel_meas_trav =
        (has_est_vel_odom_ && (now() - last_odom_vel_stamp_).seconds() <= 0.35)
        ? est_vel_odom_ : Vec2D{0.0, 0.0};
      const double v_lat_meas_trav =
        -vel_meas_trav.vx * s_trav + vel_meas_trav.vy * c_trav;
      if (!entry_centered_) {
        // Stationary pure-lateral centering: sqrt-deceleration + velocity-damped PD prevents
        // overshooting ±2.8 cm; ramp a gentle breakaway floor only if stalled > 0.35 s.
        if (corridor_walls_present && abs_lat > eff_entry_tol) {
          const double min_spd = tight_precision_mode
            ? std::min(std::abs(min_entry_lateral_speed_), 0.10)
            : std::min(std::abs(min_entry_lateral_speed_), 0.14);
          const double max_spd = std::abs(max_lateral_speed_);
          const double stall_boost = (elapsed > 0.35)
            ? std::min(max_spd, min_spd + 0.30 * (elapsed - 0.35))
            : 0.0;
          double v_lat = computeSqrtDampedVelocity1D(
            -filtered_lat_err_, v_lat_meas_trav, eff_lat_kp, lateral_kd_,
            lateral_max_decel_, max_spd);
          if (stall_boost > 0.0 && std::abs(v_lat) < stall_boost) {
            v_lat = (filtered_lat_err_ > 0.0) ? -stall_boost : stall_boost;
          }
          vel_odom = {-v_lat * s_trav, v_lat * c_trav};
        }
      } else {
        vel_odom = computeCenteredTraverseVelocity(
          locked_tunnel_heading_odom_, lat_err, fwd_speed, eff_lat_kp, max_lateral_speed_,
          lateral_kd_, v_lat_meas_trav, lateral_max_decel_);
      }
      publishOverride(true, vel_odom.vx, vel_odom.vy);
      publishStatus(
        "TRAVERSE dist=" + std::to_string(traveled).substr(0, 4) +
        "m lat_err=" + std::to_string(filtered_lat_err_).substr(0, 5) +
        "m fwd=" + std::to_string(fwd_speed).substr(0, 4));
      return;
    }

    if (state_ == State::BACK_OUT) {
      publishSpin(0.0);
      // Keep chassis aligned to the locked tunnel orientation while backing straight out.
      const double cmd_deg = computeTunnelAlignAngleDeg(
        align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
        offset_filter_.value(), 1, align_angle_sign_);
      publishTunnelAlign(true, cmd_deg);

      const TunnelEstimate est = evaluateLockedCorridorOdom(robot_odom, back_out_heading_odom_);
      publishMarkers(robot_odom, est, back_out_heading_odom_);

      const bool rear_blocked = isLiveFrontBlockedOdom(robot_odom, back_out_heading_odom_);
      if (rear_blocked) {
        RCLCPP_WARN(
          get_logger(),
          "BACK_OUT also blocked at rear inside tunnel -> HOLD_ALIGNED (spin kept off) & ABORT.");
        publishOverride(true, 0.0, 0.0);
        enterStateLocked(State::HOLD_ALIGNED);
        if (active_goal_handle_ != nullptr) {
          finish.handle = active_goal_handle_;
          active_goal_handle_.reset();
          finish.success = false;
          finish.traveled_m = last_traveled_m_;
          finish.message = "Blocked both front and rear inside tunnel";
          cooldown_until_ = now() + rclcpp::Duration::from_seconds(post_crossing_cooldown_sec_);
        }
        publishStatus("BACK_OUT_BLOCKED -> HOLD_ALIGNED");
        return;
      }

      if (est.spin_zone_blocked) {
        back_out_open_dist_ = 0.0;
      } else {
        back_out_open_dist_ += std::hypot(
          robot_odom.x - last_back_out_odom_.x, robot_odom.y - last_back_out_odom_.y);
      }
      last_back_out_odom_ = robot_odom;

      const double back_traveled = std::hypot(
        robot_odom.x - back_out_start_odom_.x, robot_odom.y - back_out_start_odom_.y);

      const bool back_overhead_low =
        enable_lifter_control_ && lifter_pos_ == 1 &&
        hasLowClearanceAroundRobotLocked(robot_odom, raise_clearance_radius_m_);
      if ((!est.spin_zone_blocked && !back_overhead_low && back_out_open_dist_ >= exit_clear_distance_) ||
          back_traveled >= max_traverse_distance_ || elapsed >= 6.0)
      {
        const bool need_raise = enable_lifter_control_ && lifter_pos_ != 0 && !back_overhead_low;
        RCLCPP_INFO(
          get_logger(),
          "BACK_OUT exited tunnel safely (back_dist=%.2fm open=%.2fm) -> %s & ABORT CrossTunnel.",
          back_traveled, back_out_open_dist_, need_raise ? "RAISE_CHASSIS" : "RESTORE");
        publishOverride(true, 0.0, 0.0);
        pending_action_success_ = false;
        pending_action_msg_ = "Blocked inside tunnel -> backed out safely";
        if (need_raise) {
          publishLifterCmd(0U);
          enterStateLocked(State::RAISE_CHASSIS);
          publishStatus("BACK_OUT_DONE -> RAISE_CHASSIS");
        } else {
          enterStateLocked(State::RESTORE);
          publishStatus("BACK_OUT_DONE -> RESTORE");
        }
        return;
      }

      const bool width_ok =
        est.valid && ((initial_corridor_width_m_ <= 0.0) ||
                      (std::abs(est.corridor_width_m - initial_corridor_width_m_) <= 0.12));
      const double raw_lat = width_ok ? est.lateral_offset_m : 0.0;
      if (width_ok) {
        filtered_lat_err_ = has_filtered_lat_
          ? ((1.0 - lateral_ema_alpha_) * filtered_lat_err_ + lateral_ema_alpha_ * raw_lat)
          : raw_lat;
        has_filtered_lat_ = true;
      } else {
        filtered_lat_err_ *= 0.7;
      }
      const double lat_err = (std::abs(filtered_lat_err_) > lateral_deadband_m_) ? filtered_lat_err_ : 0.0;
      const Vec2D vel_meas_back =
        (has_est_vel_odom_ && (now() - last_odom_vel_stamp_).seconds() <= 0.35)
        ? est_vel_odom_ : Vec2D{0.0, 0.0};
      const double v_lat_meas_back =
        -vel_meas_back.vx * std::sin(back_out_heading_odom_) +
        vel_meas_back.vy * std::cos(back_out_heading_odom_);
      const Vec2D vel_odom = computeCenteredTraverseVelocity(
        back_out_heading_odom_, lat_err, back_out_speed_, lateral_kp_, max_lateral_speed_,
        lateral_kd_, v_lat_meas_back, lateral_max_decel_);
      publishOverride(true, vel_odom.vx, vel_odom.vy);
      publishStatus("BACK_OUT dist=" + std::to_string(back_traveled).substr(0, 4) + "m");
      return;
    }

    if (state_ == State::RAISE_CHASSIS) {
      publishSpin(0.0);
      publishOverride(true, 0.0, 0.0);
      const double cmd_deg = computeTunnelAlignAngleDeg(
        align_mode_, locked_chassis_target_odom_, gimbal_odom_rad, locked_chassis_target_odom_,
        offset_filter_.value(), 1, align_angle_sign_);
      publishTunnelAlign(true, cmd_deg);

      // Final overhead safety check: never raise chassis into a low ceiling!
      if (hasLowClearanceAroundRobotLocked(robot_odom, raise_clearance_radius_m_)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "RAISE_CHASSIS blocked: low overhead detected within %.2fm -> holding BOTTOM safely!",
          raise_clearance_radius_m_);
        publishStatus("RAISE_BLOCKED_OVERHEAD");
        if (elapsed >= lifter_timeout_sec_) {
          enterStateLocked(State::HOLD_ALIGNED);
          if (active_goal_handle_ != nullptr) {
            finish.handle = active_goal_handle_;
            active_goal_handle_.reset();
            finish.success = false;
            finish.traveled_m = last_traveled_m_;
            finish.message = "Overhead still low after tunnel exit; holding BOTTOM safely";
            cooldown_until_ = now() + rclcpp::Duration::from_seconds(post_crossing_cooldown_sec_);
          }
        }
        return;
      }

      publishLifterCmd(0U);
      const bool raised = has_lifter_state_ && lifter_pos_ == 0 && lifter_stationary_;
      if (raised) {
        if (!raise_settled_) {
          raise_settled_ = true;
          raise_settled_time_ = now();
        }
      } else {
        raise_settled_ = false;
      }
      const bool post_raise_ready =
        raise_settled_ && ((now() - raise_settled_time_).seconds() >= 0.15);
      if ((elapsed >= min_stage_settle_sec_ && post_raise_ready) || elapsed >= lifter_timeout_sec_) {
        raise_settled_ = false;
        if (raised && mid_traverse_raise_resume_) {
          mid_traverse_raise_resume_ = false;
          live_wall_points_3d_odom_.clear();
          lifter_landed_time_ = now();
          entry_centered_ = true;
          entry_centered_ticks_ = 2;
          cruise_start_time_ = now();
          traverse_progress_odom_ = robot_odom;
          traverse_last_progress_time_ = now();
          RCLCPP_INFO(
            get_logger(),
            "Mid-traverse RAISE_CHASSIS complete (TOP) -> resuming TRAVERSE along %.1fdeg (spin OFF).",
            locked_tunnel_heading_odom_ * 180.0 / kPi);
          enterStateLocked(State::TRAVERSE);
          publishStatus("MID_RAISE_DONE -> TRAVERSE");
          return;
        }
        mid_traverse_raise_resume_ = false;
        if (!raised) {
          const TunnelEstimate est_chk =
            evaluateLockedCorridorOdom(robot_odom, locked_tunnel_heading_odom_);
          if (lifter_pos_ != 0 && est_chk.spin_zone_blocked) {
            RCLCPP_WARN(
              get_logger(),
              "RAISE_CHASSIS timed out inside narrow tunnel (%.1fs, pos=%d spin_pts=%d) -> HOLD_ALIGNED safely (refusing spin at BOTTOM!).",
              elapsed, lifter_pos_, est_chk.spin_zone_points);
            enterStateLocked(State::HOLD_ALIGNED);
            if (active_goal_handle_ != nullptr) {
              finish.handle = active_goal_handle_;
              active_goal_handle_.reset();
              finish.success = false;
              finish.traveled_m = last_traveled_m_;
              finish.message = "Lifter failed to raise inside tight tunnel; holding aligned safely";
              cooldown_until_ = now() + rclcpp::Duration::from_seconds(post_crossing_cooldown_sec_);
            }
            publishStatus("RAISE_TIMEOUT_IN_TUNNEL -> HOLD_ALIGNED");
            return;
          }
          RCLCPP_WARN(
            get_logger(),
            "RAISE_CHASSIS timed out (%.1fs, pos=%d stationary=%d); proceeding to RESTORE.",
            elapsed, lifter_pos_, lifter_stationary_ ? 1 : 0);
        } else {
          RCLCPP_INFO(get_logger(), "Chassis raised to TOP -> RESTORE.");
        }
        enterStateLocked(State::RESTORE);
      }
      publishStatus("RAISE_CHASSIS");
      return;
    }

    if (state_ == State::RESTORE) {
      publishOverride(true, 0.0, 0.0);
      if (elapsed >= restore_settle_sec_) {
        publishTunnelAlign(false, 0.0);
        publishOverride(false, 0.0, 0.0);
        publishSpin(resume_spin_speed_);
        has_action_seed_heading_ = false;
        cooldown_until_ = now() + rclcpp::Duration::from_seconds(post_crossing_cooldown_sec_);
        enterStateLocked(State::IDLE);
        if (active_goal_handle_ != nullptr) {
          finish.handle = active_goal_handle_;
          active_goal_handle_.reset();
          finish.canceled = pending_action_canceled_;
          finish.success = pending_action_success_;
          finish.traveled_m = last_traveled_m_;
          finish.message = pending_action_msg_.empty()
            ? (pending_action_success_ ? "Succeeded" : "Aborted")
            : pending_action_msg_;
        }
        RCLCPP_INFO(
          get_logger(), "Restored normal navigation (spin=%.2f rad/s).", resume_spin_speed_);
      }
      publishStatus("RESTORE");
    }
  }

  struct TimedWallFrame
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    std::vector<Point2D> points;
  };

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr trigger_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr align_only_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr wall_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr extra_wall_cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr lifter_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gimbal_state_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr low_clearance_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr tunnel_mask_sub_;

  rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr cmd_spin_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr override_active_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr override_cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr tunnel_align_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr lifter_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr ahead_hint_pub_;
  rclcpp_action::Server<CrossTunnelAction>::SharedPtr cross_tunnel_server_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string odom_frame_;
  std::string gimbal_frame_;
  std::string chassis_frame_;
  std::string lidar_frame_;
  bool use_dynamic_lidar_tf_{true};
  AlignAngleMode align_mode_{AlignAngleMode::RELATIVE_GIMBAL};
  double align_angle_sign_{1.0};
  int chassis_symmetry_fold_{4};
  double control_rate_hz_{20.0};
  double resume_spin_speed_{3.14};
  bool align_gimbal_first_{true};
  double stop_linear_vel_threshold_{0.15};
  double min_stage_settle_sec_{0.12};
  double align_timeout_sec_{4.0};
  double restore_settle_sec_{0.08};
  double traverse_speed_{0.85};
  double traverse_accel_time_sec_{0.30};
  double lateral_kp_{2.0};
  double lateral_kd_{0.30};
  double lateral_max_decel_{1.8};
  double max_lateral_speed_{0.38};
  double min_entry_lateral_speed_{0.16};
  double entry_centering_timeout_sec_{1.5};
  double lateral_ema_alpha_{0.55};
  double lateral_deadband_m_{0.005};
  double lateral_entry_tol_m_{0.022};
  double lateral_cruise_slow_m_{0.038};
  double max_traverse_distance_{5.0};
  bool exit_on_corridor_open_{true};
  double exit_clear_distance_{0.95};
  bool require_wall_fit_to_traverse_{true};
  double wall_obstacle_min_intensity_{0.1};
  bool wall_cloud_use_z_band_{true};
  bool wall_cloud_pre_filtered_{false};
  double wall_z_min_rel_{0.08};
  double wall_z_max_rel_{0.38};
  double lidar_z_offset_{0.256};
  double lidar_z_offset_high_{0.256};
  double lidar_z_offset_low_{0.256};
  bool enable_lifter_control_{false};
  bool lifter_lower_only_on_low_clearance_{true};
  bool stop_for_mid_traverse_raise_{true};
  bool enable_tunnel_memory_{false};
  bool trigger_only_on_tunnel_mask_{true};
  double lifter_timeout_sec_{4.0};
  double raise_clearance_radius_m_{0.55};
  double wall_cloud_decay_sec_{3.0};
  double front_obstacle_decay_sec_{0.5};
  double wall_voxel_size_{0.02};
  double wall_self_filter_radius_{0.22};
  double wall_max_range_{5.0};
  double plan_timeout_sec_{3.0};
  bool enable_doorway_approach_{true};
  double doorway_stage_dist_m_{0.65};
  double approach_speed_{0.65};
  double approach_kp_{3.0};
  double approach_kd_{0.32};
  double approach_max_decel_{1.6};
  double approach_timeout_sec_{8.0};
  double approach_settle_wait_sec_{0.60};
  double discovery_roi_max_x_{4.5};
  PathTriggerParams path_trigger_params_;
  int path_trigger_confirm_ticks_{3};
  double post_crossing_cooldown_sec_{2.0};
  double blocked_abort_sec_{2.5};
  double blocked_clear_resume_sec_{0.40};
  double back_out_speed_{0.45};
  bool enable_blocked_back_out_{true};
  TunnelEstimatorParams est_params_;
  TunnelEstimatorParams est_params_discovery_;

  std::mutex data_mtx_;
  State state_{State::IDLE};
  bool align_only_mode_{false};
  rclcpp::Time state_enter_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time cooldown_until_{0, 0, RCL_ROS_TIME};
  int ahead_confirm_ticks_{0};
  nav_msgs::msg::OccupancyGrid latest_low_clearance_map_;
  rclcpp::Time latest_lc_stamp_{0, 0, RCL_ROS_TIME};
  bool has_low_clearance_map_{false};
  nav_msgs::msg::OccupancyGrid latest_tunnel_mask_;
  bool has_tunnel_mask_{false};
  bool has_mask_tf_{false};
  tf2::Transform tf_mask_from_odom_{tf2::Transform::getIdentity()};
  std::shared_ptr<GoalHandleCrossTunnel> active_goal_handle_;
  bool action_cancel_requested_{false};
  bool pending_action_success_{false};
  bool pending_action_canceled_{false};
  std::string pending_action_msg_;
  bool has_action_seed_heading_{false};
  double action_seed_heading_odom_{0.0};
  double last_traveled_m_{0.0};
  uint64_t feedback_counter_{0};
  bool blocked_clear_started_{false};
  rclcpp::Time blocked_clear_time_{0, 0, RCL_ROS_TIME};
  Point2D back_out_start_odom_{0.0, 0.0};
  Point2D last_back_out_odom_{0.0, 0.0};
  double back_out_open_dist_{0.0};
  double back_out_heading_odom_{0.0};
  std::deque<TimedWallFrame> wall_cloud_buffer_;
  std::vector<Point2D> wall_points_3d_odom_;
  std::vector<Point2D> live_wall_points_3d_odom_;
  bool received_wall_cloud_3d_{false};
  std::vector<Point2D> wall_points_odom_;
  nav_msgs::msg::Path latest_plan_;
  rclcpp::Time latest_plan_stamp_{0, 0, RCL_ROS_TIME};
  bool has_plan_{false};
  DoorwayEstimate approach_doorway_;
  Point2D approach_stage_odom_{0.0, 0.0};
  bool approach_arrived_{false};
  bool approach_centering_mode_{false};
  bool approach_from_plan_{false};
  double approach_best_dist_{0.0};
  rclcpp::Time approach_last_progress_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time approach_arrive_time_{0, 0, RCL_ROS_TIME};
  bool lower_peek_from_stage_{false};
  nav_msgs::msg::Odometry latest_odom_;
  bool has_odom_{false};
  Point2D last_odom_vel_pos_{0.0, 0.0};
  rclcpp::Time last_odom_vel_stamp_{0, 0, RCL_ROS_TIME};
  Vec2D est_vel_odom_{0.0, 0.0};
  bool has_est_vel_odom_{false};
  double base_z_odom_{0.0};
  bool has_lidar_odom_{false};
  int lifter_pos_{0};
  bool lifter_stationary_{true};
  bool tunnel_yaw_aligned_{false};
  bool has_lifter_state_{false};
  double gimbal_imu_yaw_rad_{0.0};
  bool has_gimbal_imu_{false};
  CircularOffsetFilter offset_filter_{0.2};

  double locked_tunnel_heading_odom_{0.0};
  double initial_tunnel_heading_odom_{0.0};
  double initial_corridor_width_m_{0.0};
  double locked_chassis_target_odom_{0.0};
  bool has_stop_align_target_{false};
  double stop_align_target_odom_{0.0};
  rclcpp::Time lifter_landed_time_{0, 0, RCL_ROS_TIME};
  Point2D traverse_start_odom_{0.0, 0.0};
  Point2D last_traverse_odom_{0.0, 0.0};
  Point2D traverse_progress_odom_{0.0, 0.0};
  rclcpp::Time traverse_last_progress_time_{0, 0, RCL_ROS_TIME};
  bool was_in_corridor_{false};
  bool entered_physical_tunnel_{false};
  bool started_from_centered_stage_{false};
  bool ever_lowered_during_traverse_{false};
  BeamPhase beam_phase_{BeamPhase::BEFORE_BEAM};
  int stall_unstick_count_{0};
  bool stall_unstick_active_{false};
  Point2D stall_unstick_odom_{0.0, 0.0};
  bool mid_traverse_lower_resume_{false};
  bool mid_traverse_raise_resume_{false};
  bool observed_beam_span_{false};
  double observed_beam_min_s_{1e9};
  double observed_beam_max_s_{-1e9};
  double corridor_open_dist_{0.0};
  bool entry_centered_{false};
  int entry_centered_ticks_{0};
  bool lower_settled_{false};
  rclcpp::Time lower_settled_time_{0, 0, RCL_ROS_TIME};
  bool raise_settled_{false};
  rclcpp::Time raise_settled_time_{0, 0, RCL_ROS_TIME};
  bool has_filtered_lat_{false};
  double filtered_lat_err_{0.0};
  rclcpp::Time cruise_start_time_{0, 0, RCL_ROS_TIME};
  std::vector<RememberedTunnel> remembered_tunnels_;
  bool using_remembered_tunnel_{false};
  bool remembered_needs_lower_{false};
  bool remembered_has_beam_span_{false};
  double remembered_beam_start_s_{0.0};
  double remembered_beam_end_s_{0.0};
  Point2D remembered_stage_odom_{0.0, 0.0};
  Point2D remembered_exit_odom_{0.0, 0.0};
};

}  // namespace tunnel_align

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tunnel_align::TunnelAlignSupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
