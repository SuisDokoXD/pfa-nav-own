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
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tunnel_align/tunnel_geometry.hpp"

namespace tunnel_align
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr uint8_t kLifterNoChange = 0xFFU;

}  // namespace

/// Simulation drop-in emulator for the C-board + gimbal_bridge tunnel/lifter protocol.
/// Consumes `/tunnel_align` and `/lifter_cmd`, closes chassis yaw alignment via `cmd_align_wz`
/// into `fake_vel_transform`, and publishes `/lifter_state` + `/gimbal_state` identically to
/// `gimbal_bridge_node`.
class SimCBoardEmulatorNode : public rclcpp::Node
{
public:
  SimCBoardEmulatorNode()
  : Node("sim_cboard_emulator")
  {
    const auto tunnel_align_topic = declare_parameter<std::string>("tunnel_align_topic", "tunnel_align");
    const auto lifter_cmd_topic = declare_parameter<std::string>("lifter_cmd_topic", "lifter_cmd");
    const auto joint_states_topic = declare_parameter<std::string>("joint_states_topic", "joint_states");
    const auto align_wz_active_topic =
      declare_parameter<std::string>("align_wz_active_topic", "cmd_align_wz_active");
    const auto align_wz_topic = declare_parameter<std::string>("align_wz_topic", "cmd_align_wz");
    const auto override_active_topic =
      declare_parameter<std::string>("override_active_topic", "cmd_vel_override_active");
    const auto gimbal_spin_topic =
      declare_parameter<std::string>("gimbal_spin_topic", "cmd_gimbal_spin");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "odometry");
    const auto tunnel_axis_topic =
      declare_parameter<std::string>("tunnel_axis_topic", "tunnel_axis_odom_rad");
    const auto lifter_state_topic = declare_parameter<std::string>("lifter_state_topic", "lifter_state");
    const auto gimbal_state_topic = declare_parameter<std::string>("gimbal_state_topic", "gimbal_state");
    const auto lifter_joint_cmd_topic =
      declare_parameter<std::string>("lifter_joint_cmd_topic", "lifter_joint_cmd_pos");
    const auto lifter_carrier_cmd_topic =
      declare_parameter<std::string>("lifter_carrier_cmd_topic", "lifter_carrier_cmd_pos");

    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    gimbal_frame_ = declare_parameter<std::string>("gimbal_frame", "gimbal_yaw");
    chassis_frame_ = declare_parameter<std::string>("chassis_frame", "base_footprint");
    gimbal_yaw_joint_name_ = declare_parameter<std::string>("gimbal_yaw_joint_name", "gimbal_yaw_joint");
    lifter_joint_name_ = declare_parameter<std::string>("lifter_joint_name", "lifter_joint");
    lifter_pos_top_m_ = declare_parameter<double>("lifter_pos_top_m", 0.0);
    lifter_pos_bottom_m_ = declare_parameter<double>("lifter_pos_bottom_m", -0.19179);
    lifter_pos_middle_m_ = declare_parameter<double>("lifter_pos_middle_m", -0.095895);
    lifter_pos_tol_m_ = declare_parameter<double>("lifter_pos_tol_m", 0.008);
    lifter_vel_tol_m_s_ = declare_parameter<double>("lifter_vel_tol_m_s", 0.04);
    lifter_cmd_z_m_ = lifter_pos_top_m_;
    lifter_target_z_m_ = lifter_pos_top_m_;
    lifter_start_z_m_ = lifter_pos_top_m_;

    const auto mode_str = declare_parameter<std::string>("align_angle_mode", "relative_gimbal");
    align_mode_ = (mode_str == "imu_world") ? AlignAngleMode::IMU_WORLD : AlignAngleMode::RELATIVE_GIMBAL;
    align_angle_sign_ = declare_parameter<double>("align_angle_sign", 1.0);
    imu_yaw_offset_rad_ = declare_parameter<double>("imu_yaw_offset_deg", 0.0) * kPi / 180.0;

    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
    yaw_kp_ = declare_parameter<double>("yaw_kp", 6.5);
    yaw_kd_ = declare_parameter<double>("yaw_kd", 0.18);
    yaw_max_decel_ = declare_parameter<double>("yaw_max_decel", 18.0);
    max_wz_ = declare_parameter<double>("max_wz", 4.8);
    min_align_wz_ = declare_parameter<double>("min_align_wz", 0.28);
    aligned_angle_tol_rad_ = declare_parameter<double>("aligned_angle_tol_deg", 2.5) * kPi / 180.0;
    aligned_vel_tol_rad_s_ = declare_parameter<double>("aligned_vel_tol_rad_s", 0.15);
    aligned_hold_sec_ = declare_parameter<double>("aligned_hold_sec", 0.18);
    lifter_stroke_duration_sec_ = declare_parameter<double>("lifter_stroke_duration_sec", 1.2);
    gimbal_spin_speed_rad_s_ = declare_parameter<double>("gimbal_spin_speed_rad_s", 0.0);
    gimbal_spin_startup_delay_sec_ = declare_parameter<double>("gimbal_spin_startup_delay_sec", 1.0);
    align_gimbal_parallel_in_tunnel_ =
      declare_parameter<bool>("align_gimbal_parallel_in_tunnel", true);
    gimbal_tunnel_yaw_offset_rad_ =
      declare_parameter<double>("gimbal_tunnel_yaw_offset_deg", 0.0) * kPi / 180.0;
    gimbal_tunnel_align_kp_ = declare_parameter<double>("gimbal_tunnel_align_kp", 5.5);
    gimbal_tunnel_align_kd_ = declare_parameter<double>("gimbal_tunnel_align_kd", 0.08);
    gimbal_tunnel_max_decel_ = declare_parameter<double>("gimbal_tunnel_max_decel", 18.0);
    gimbal_tunnel_max_wz_ = declare_parameter<double>("gimbal_tunnel_max_wz", 5.5);
    gimbal_tunnel_min_wz_ = declare_parameter<double>("gimbal_tunnel_min_wz", 0.28);
    gimbal_tunnel_align_tol_rad_ =
      declare_parameter<double>("gimbal_tunnel_align_tol_deg", 1.5) * kPi / 180.0;
    gimbal_tunnel_hold_sec_ = declare_parameter<double>("gimbal_tunnel_hold_sec", 0.04);
    gimbal_tunnel_timeout_sec_ = declare_parameter<double>("gimbal_tunnel_timeout_sec", 2.5);
    gimbal_lock_settle_sec_ = declare_parameter<double>("gimbal_lock_settle_sec", 0.10);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    tunnel_align_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
      tunnel_align_topic, 10, [this](const geometry_msgs::msg::Vector3::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const bool new_active = (msg->y != 0.0);
        const double new_deg = msg->x;
        // Clear latched aligned flag whenever target changes meaningfully or reactivates
        if (new_active && !align_active_) {
          align_activated_time_ = now();
        }
        if (new_active != align_active_ || std::abs(normalizeAngleDeg(new_deg - target_angle_deg_)) > 3.5) {
          aligned_hold_accum_ = 0.0;
          tunnel_yaw_aligned_ = false;
        }
        align_active_ = new_active;
        target_angle_deg_ = new_deg;
        if (align_active_ && gimbal_spin_active_ && gimbal_spin_pub_) {
          example_interfaces::msg::Float32 stop_msg;
          stop_msg.data = 0.0f;
          gimbal_spin_pub_->publish(stop_msg);
          gimbal_spin_active_ = false;
          RCLCPP_INFO(get_logger(), "Gimbal continuous spin PAUSED (tunnel align active).");
        }
      });

    override_active_sub_ = create_subscription<std_msgs::msg::Bool>(
      override_active_topic, 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        override_active_ = msg->data;
        if (override_active_ && gimbal_spin_active_ && gimbal_spin_pub_) {
          example_interfaces::msg::Float32 stop_msg;
          stop_msg.data = 0.0f;
          gimbal_spin_pub_->publish(stop_msg);
          gimbal_spin_active_ = false;
          RCLCPP_INFO(get_logger(), "Gimbal continuous spin PAUSED (tunnel override active).");
        }
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const double new_yaw = tf2::getYaw(msg->pose.pose.orientation);
        const rclcpp::Time stamp =
          (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
          ? rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type())
          : now();
        if (has_odom_gimbal_yaw_) {
          const double dt_g = (stamp - last_odom_gimbal_stamp_).seconds();
          if (dt_g > 1e-4 && dt_g < 0.5) {
            const double raw_gwz = normalizeAngleRad(new_yaw - odom_gimbal_yaw_rad_) / dt_g;
            if (std::abs(raw_gwz) < 12.0) {
              odom_gimbal_wz_ = 0.35 * odom_gimbal_wz_ + 0.65 * raw_gwz;
            }
          }
        }
        odom_gimbal_yaw_rad_ = new_yaw;
        last_odom_gimbal_stamp_ = stamp;
        has_odom_gimbal_yaw_ = true;
      });

    tunnel_axis_sub_ = create_subscription<example_interfaces::msg::Float32>(
      tunnel_axis_topic, 10, [this](const example_interfaces::msg::Float32::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const double new_axis = normalizeAngleRad(static_cast<double>(msg->data));
        tunnel_axis_odom_rad_ = new_axis;
        has_tunnel_axis_ = true;
        // If tunnel axis refines (e.g. from noisy /plan seed to exact mask/wall centerline)
        // while still at TOP before lowering, re-trim gimbal cleanly to the refined centerline.
        const double retrim_thresh = std::max(gimbal_tunnel_align_tol_rad_ * 1.35, 2.0 * kPi / 180.0);
        if (
          align_gimbal_parallel_in_tunnel_ && has_gimbal_tunnel_target_ &&
          !lifter_moving_ && lifter_current_pos_ == 0 &&
          (align_active_ || override_active_) &&
          std::abs(normalizeAngleRad(new_axis - gimbal_locked_axis_rad_)) > retrim_thresh)
        {
          gimbal_locked_axis_rad_ = new_axis;
          gimbal_tunnel_target_odom_ = normalizeAngleRad(new_axis + gimbal_tunnel_yaw_offset_rad_);
          gimbal_tunnel_aligned_ = false;
          gimbal_tunnel_hold_accum_ = 0.0;
          gimbal_tunnel_align_start_ = now();
          aligned_hold_accum_ = 0.0;
          tunnel_yaw_aligned_ = false;
        }
      });

    lifter_cmd_sub_ = create_subscription<std_msgs::msg::UInt8>(
      lifter_cmd_topic, 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const uint8_t target = msg->data;
        if (target == kLifterNoChange || target > 2U) {
          return;
        }
        if (static_cast<int>(target) != lifter_target_pos_) {
          lifter_target_pos_ = static_cast<int>(target);
          lifter_target_z_m_ = lifterPosToMeters(lifter_target_pos_);
          lifter_start_z_m_ = has_lifter_joint_ ? lifter_joint_pos_ : lifter_cmd_z_m_;
          lifter_moving_ = true;
          lifter_settled_accum_ = 0.0;
          lifter_pos_hold_accum_ = 0.0;
          lifter_progress_ = 0.0;
          lifter_start_time_ = now();
          RCLCPP_INFO(
            get_logger(),
            "sim_cboard_emulator lifter_cmd=%u -> target_z=%.5fm (physical_joint=%s)",
            target, lifter_target_z_m_, has_lifter_joint_ ? "true" : "false");
        }
      });

    joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, rclcpp::SensorDataQoS().keep_last(5),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const rclcpp::Time js_stamp =
          (msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0)
          ? rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type())
          : now();
        for (size_t i = 0; i < msg->name.size(); ++i) {
          if (msg->name[i] == gimbal_yaw_joint_name_) {
            if (i < msg->position.size()) {
              const double new_pos = msg->position[i];
              if (has_joint_state_) {
                const double dt_js = (js_stamp - last_joint_stamp_).seconds();
                if (dt_js > 1e-4 && dt_js < 0.5) {
                  const double raw_wz = normalizeAngleRad(-(new_pos - joint_yaw_pos_)) / dt_js;
                  joint_chassis_wz_est_ = 0.65 * joint_chassis_wz_est_ + 0.35 * raw_wz;
                  has_joint_wz_est_ = true;
                }
              }
              joint_yaw_pos_ = new_pos;
              last_joint_stamp_ = js_stamp;
              has_joint_state_ = true;
              joint_yaw_history_.emplace_back(js_stamp, new_pos);
              while (joint_yaw_history_.size() > 60 &&
                     (js_stamp - joint_yaw_history_.front().first).seconds() > 0.90)
              {
                joint_yaw_history_.pop_front();
              }
            }
            if (i < msg->velocity.size()) {
              joint_yaw_vel_ = msg->velocity[i];
            }
          } else if (msg->name[i] == lifter_joint_name_) {
            if (i < msg->position.size()) {
              lifter_joint_pos_ = msg->position[i];
              has_lifter_joint_ = true;
            }
            if (i < msg->velocity.size()) {
              lifter_joint_vel_ = msg->velocity[i];
            }
          }
        }
      });

    align_wz_active_pub_ = create_publisher<std_msgs::msg::Bool>(align_wz_active_topic, 10);
    align_wz_pub_ = create_publisher<example_interfaces::msg::Float32>(align_wz_topic, 10);
    gimbal_spin_pub_ = create_publisher<example_interfaces::msg::Float32>(gimbal_spin_topic, 10);
    lifter_state_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>(lifter_state_topic, 10);
    gimbal_state_pub_ = create_publisher<sensor_msgs::msg::Imu>(gimbal_state_topic, 10);
    lifter_joint_cmd_pub_ = create_publisher<std_msgs::msg::Float64>(lifter_joint_cmd_topic, 10);
    lifter_carrier_cmd_pub_ = create_publisher<std_msgs::msg::Float64>(lifter_carrier_cmd_topic, 10);

    const auto period_ms =
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(5.0, control_rate_hz_)));
    timer_ = create_wall_timer(period_ms, std::bind(&SimCBoardEmulatorNode::step, this));

    RCLCPP_INFO(
      get_logger(),
      "sim_cboard_emulator started: mode=%s sign=%.0f imu_offset=%.1fdeg gimbal_spin=%.2frad/s (delay=%.1fs)",
      (align_mode_ == AlignAngleMode::IMU_WORLD) ? "imu_world" : "relative_gimbal",
      align_angle_sign_, imu_yaw_offset_rad_ * 180.0 / kPi,
      gimbal_spin_speed_rad_s_, gimbal_spin_startup_delay_sec_);
  }

private:
  void step()
  {
    std::lock_guard<std::mutex> lk(mtx_);

    const auto t_now = now();
    double dt = 1.0 / std::max(5.0, control_rate_hz_);
    if (last_step_time_.nanoseconds() > 0) {
      const double measured_dt = (t_now - last_step_time_).seconds();
      if (measured_dt > 1e-4 && measured_dt < 0.5) {
        dt = measured_dt;
      }
    }
    last_step_time_ = t_now;

    // Ramp and publish Gazebo physical lifter_joint command position
    const double full_stroke = std::max(0.01, std::abs(lifter_pos_top_m_ - lifter_pos_bottom_m_));
    const double max_step = (full_stroke / std::max(lifter_stroke_duration_sec_, 0.1)) * dt;
    const double diff_z = lifter_target_z_m_ - lifter_cmd_z_m_;
    if (std::abs(diff_z) <= max_step) {
      lifter_cmd_z_m_ = lifter_target_z_m_;
    } else {
      lifter_cmd_z_m_ += (diff_z > 0.0 ? max_step : -max_step);
    }
    std_msgs::msg::Float64 cmd_pos_msg;
    cmd_pos_msg.data = lifter_cmd_z_m_;
    lifter_joint_cmd_pub_->publish(cmd_pos_msg);
    std_msgs::msg::Float64 carrier_cmd_msg;
    carrier_cmd_msg.data = -lifter_cmd_z_m_;
    lifter_carrier_cmd_pub_->publish(carrier_cmd_msg);

    // Update lifter progress & completion (use real Gazebo lifter_joint displacement when present)
    if (lifter_moving_) {
      const double elapsed = (t_now - lifter_start_time_).seconds();
      if (has_lifter_joint_) {
        const double total_span = std::abs(lifter_target_z_m_ - lifter_start_z_m_);
        const double frac = (total_span > 1e-4)
          ? std::clamp(std::abs(lifter_joint_pos_ - lifter_start_z_m_) / total_span, 0.0, 1.0)
          : 1.0;
        lifter_progress_ = frac * 100.0;
        const bool pos_ok =
          std::abs(lifter_joint_pos_ - lifter_target_z_m_) <= lifter_pos_tol_m_;
        const bool near_target =
          pos_ok && std::abs(lifter_joint_vel_) <= lifter_vel_tol_m_s_;
        if (near_target) {
          lifter_settled_accum_ += dt;
        } else {
          lifter_settled_accum_ = 0.0;
        }
        // Position-only dwell guard: Gazebo ODE contact jitter at joint stops can spike
        // instantaneous |vel| above lifter_vel_tol_m_s_ even while the joint rests on target,
        // preventing false 3.0 s fallback stalls without releasing physically stuck joints.
        if (pos_ok) {
          lifter_pos_hold_accum_ += dt;
        } else {
          lifter_pos_hold_accum_ = 0.0;
        }
        if (
          lifter_settled_accum_ >= 0.08 ||
          lifter_pos_hold_accum_ >= 0.22 ||
          elapsed >= std::max(lifter_stroke_duration_sec_ * 2.5, 3.0))
        {
          lifter_current_pos_ = lifter_target_pos_;
          lifter_moving_ = false;
          lifter_progress_ = 100.0;
          lifter_settled_accum_ = 0.0;
          lifter_pos_hold_accum_ = 0.0;
        }
      } else {
        const double frac = std::clamp(elapsed / std::max(lifter_stroke_duration_sec_, 0.1), 0.0, 1.0);
        lifter_progress_ = frac * 100.0;
        if (frac >= 1.0) {
          lifter_current_pos_ = lifter_target_pos_;
          lifter_moving_ = false;
        }
      }
    }

    // Read gimbal and chassis orientations:
    //  - Direct gimbal_frame_ -> chassis_frame_ TF bypasses 10 Hz Point-LIO odom stepping!
    //  - odom_frame_ -> gimbal_frame_ / chassis_frame_ TF is still read for simulated IMU & IMU_WORLD mode.
    double gimbal_odom_rad = 0.0;
    double chassis_odom_rad = 0.0;
    double chassis_rel_gimbal_rad = 0.0;
    bool has_odom_tf = false;
    bool has_rel_tf = false;
    rclcpp::Time chassis_tf_stamp(0, 0, get_clock()->get_clock_type());
    try {
      const auto tf_rel = tf_buffer_->lookupTransform(
        gimbal_frame_, chassis_frame_, tf2::TimePointZero, tf2::durationFromSec(0.02));
      chassis_rel_gimbal_rad = tf2::getYaw(tf_rel.transform.rotation);
      has_rel_tf = true;
    } catch (const tf2::TransformException &) {
      has_rel_tf = false;
    }
    try {
      const auto tf_g = tf_buffer_->lookupTransform(
        odom_frame_, gimbal_frame_, tf2::TimePointZero, tf2::durationFromSec(0.03));
      const auto tf_c = tf_buffer_->lookupTransform(
        odom_frame_, chassis_frame_, tf2::TimePointZero, tf2::durationFromSec(0.03));
      gimbal_odom_rad = tf2::getYaw(tf_g.transform.rotation);
      chassis_odom_rad = tf2::getYaw(tf_c.transform.rotation);
      chassis_tf_stamp = rclcpp::Time(tf_c.header.stamp, get_clock()->get_clock_type());
      if (!has_rel_tf) {
        chassis_rel_gimbal_rad = normalizeAngleRad(chassis_odom_rad - gimbal_odom_rad);
        has_rel_tf = true;
      }
      has_odom_tf = true;
    } catch (const tf2::TransformException &) {
      has_odom_tf = false;
    }

    // Publish simulated gimbal IMU (identical to gimbal_bridge /gimbal_state)
    if (has_odom_tf) {
      if (!odom_ready_) {
        odom_ready_ = true;
        odom_ready_time_ = t_now;
      }
      const double gimbal_imu_yaw = normalizeAngleRad(gimbal_odom_rad - imu_yaw_offset_rad_);
      sensor_msgs::msg::Imu imu_msg;
      imu_msg.header.stamp = t_now;
      imu_msg.header.frame_id = "gimbal";
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, gimbal_imu_yaw);
      imu_msg.orientation = tf2::toMsg(q);
      gimbal_state_pub_->publish(imu_msg);

      // Only differentiate TF yaw when the TF timestamp actually advances (prevents 5x spikes from 10 Hz Point-LIO!)
      if (has_prev_chassis_yaw_) {
        const double dt_tf = (chassis_tf_stamp - prev_chassis_tf_stamp_).seconds();
        if (dt_tf > 1e-4 && dt_tf < 0.5) {
          const double raw_wz = normalizeAngleRad(chassis_odom_rad - prev_chassis_yaw_) / dt_tf;
          est_chassis_wz_ = 0.65 * est_chassis_wz_ + 0.35 * raw_wz;
          prev_chassis_yaw_ = chassis_odom_rad;
          prev_chassis_tf_stamp_ = chassis_tf_stamp;
        }
      } else {
        prev_chassis_yaw_ = chassis_odom_rad;
        prev_chassis_tf_stamp_ = chassis_tf_stamp;
        has_prev_chassis_yaw_ = true;
      }
    }

    // Step 1: Continuous gimbal yaw spin outside tunnels & forward-lock inside tunnels.
    // Evaluated BEFORE chassis yaw PD so chassis holds wz=0 while the gimbal slews!
    // Without this decoupling, mixing 10 Hz (~100 ms stale) gimbal_odom_rad in cmd_deg with
    // 50 Hz zero-lag joint_states creates a +-26 deg phantom error AND joint_chassis_wz_est_
    // = (w_c - w_g) feeds -yaw_kd * (-w_g) = +2.9 rad/s positive-feedback yaw whipping.
    bool hold_chassis_for_gimbal = false;
    if (std::abs(gimbal_spin_speed_rad_s_) > 1e-4) {
      const bool startup_ready =
        odom_ready_ && (t_now - odom_ready_time_).seconds() >= gimbal_spin_startup_delay_sec_;
      const bool in_tunnel_or_lowered =
        align_active_ || override_active_ || lifter_moving_ || lifter_current_pos_ != 0;

      float cmd_spin = 0.0f;
      bool should_spin_patrol = false;
      bool gimbal_aligning_to_tunnel = false;

      if (!in_tunnel_or_lowered) {
        gimbal_tunnel_aligned_ = false;
        has_gimbal_tunnel_target_ = false;
        has_tunnel_axis_ = false;
        gimbal_tunnel_hold_accum_ = 0.0;
        should_spin_patrol = startup_ready;
        cmd_spin = should_spin_patrol ? static_cast<float>(gimbal_spin_speed_rad_s_) : 0.0f;
      } else if (
        align_gimbal_parallel_in_tunnel_ && !gimbal_tunnel_aligned_ &&
        !lifter_moving_ && lifter_current_pos_ == 0 &&
        (align_active_ || override_active_) &&
        has_tunnel_axis_ && (has_odom_gimbal_yaw_ || has_odom_tf))
      {
        const double raw_g_yaw = has_odom_gimbal_yaw_ ? odom_gimbal_yaw_rad_ : gimbal_odom_rad;
        // Zero-lag 50 Hz encoder phase-lead across 10 Hz Point-LIO latency:
        // While chassis is held stationary (hold_chassis_for_gimbal -> cmd_align_wz=0), the physical
        // gimbal_yaw_joint displacement since last_odom_gimbal_stamp_ gives exact world yaw delta
        // without command-window truncation or actuator-lag error!
        double pred_dyaw = 0.0;
        const double odom_age = has_odom_gimbal_yaw_
          ? (t_now - last_odom_gimbal_stamp_).seconds() : 0.0;
        bool used_encoder_lead = false;
        if (has_odom_gimbal_yaw_ && has_joint_state_ && !joint_yaw_history_.empty() &&
            odom_age > 0.0 && odom_age <= 0.60)
        {
          const rclcpp::Time & t_ref = last_odom_gimbal_stamp_;
          double j_at_ref = joint_yaw_history_.front().second;
          if (t_ref >= joint_yaw_history_.back().first) {
            j_at_ref = joint_yaw_history_.back().second;
          } else if (t_ref > joint_yaw_history_.front().first) {
            for (size_t i = 0; i + 1 < joint_yaw_history_.size(); ++i) {
              const auto & a = joint_yaw_history_[i];
              const auto & b = joint_yaw_history_[i + 1];
              if (t_ref >= a.first && t_ref <= b.first) {
                const double span = (b.first - a.first).seconds();
                const double alpha = (span > 1e-6) ? ((t_ref - a.first).seconds() / span) : 0.0;
                j_at_ref = a.second + alpha * (b.second - a.second);
                break;
              }
            }
          }
          pred_dyaw = joint_yaw_pos_ - j_at_ref;
          used_encoder_lead = true;
        }
        const double pred_g_yaw = normalizeAngleRad(raw_g_yaw + pred_dyaw);

        if (!has_gimbal_tunnel_target_) {
          gimbal_locked_axis_rad_ = normalizeAngleRad(tunnel_axis_odom_rad_);
          gimbal_tunnel_target_odom_ =
            normalizeAngleRad(gimbal_locked_axis_rad_ + gimbal_tunnel_yaw_offset_rad_);
          has_gimbal_tunnel_target_ = true;
          gimbal_tunnel_hold_accum_ = 0.0;
          gimbal_tunnel_align_start_ = t_now;
        }
        const double raw_g_err = normalizeAngleRad(gimbal_tunnel_target_odom_ - raw_g_yaw);
        const double g_err = normalizeAngleRad(gimbal_tunnel_target_odom_ - pred_g_yaw);
        const double abs_g_err = std::abs(g_err);
        const double g_elapsed = (t_now - gimbal_tunnel_align_start_).seconds();
        // Once patrol spin has stopped (g_elapsed >= 0.14s, w_c ~= 0), -joint_chassis_wz_est_ is
        // exact 50 Hz zero-lag world gimbal angular velocity!
        const double gimbal_wz_odom =
          (has_odom_gimbal_yaw_ && odom_age <= 0.35) ? odom_gimbal_wz_ : 0.0;
        const double gimbal_wz =
          (used_encoder_lead && has_joint_wz_est_ && g_elapsed >= 0.14)
          ? (-joint_chassis_wz_est_) : gimbal_wz_odom;
        const bool raw_ok = (odom_age <= 0.20)
          ? (std::abs(raw_g_err) <= std::max(gimbal_tunnel_align_tol_rad_ * 2.0, 3.0 * kPi / 180.0))
          : true;
        const bool g_in_tol =
          (abs_g_err <= gimbal_tunnel_align_tol_rad_) &&
          (std::abs(gimbal_wz) <= 0.40) &&
          raw_ok &&
          (g_elapsed >= 0.12 || std::abs(raw_g_err) <= gimbal_tunnel_align_tol_rad_);
        if (g_in_tol) {
          gimbal_tunnel_hold_accum_ += dt;
        } else {
          gimbal_tunnel_hold_accum_ = 0.0;
        }
        if (
          gimbal_tunnel_hold_accum_ >= gimbal_tunnel_hold_sec_ ||
          g_elapsed >= gimbal_tunnel_timeout_sec_)
        {
          gimbal_tunnel_aligned_ = true;
          gimbal_locked_time_ = t_now;
          cmd_spin = 0.0f;
          RCLCPP_INFO(
            get_logger(),
            "Gimbal forward-locked to tunnel (axis=%.1fdeg target=%.1fdeg cur=%.1fdeg err=%.1fdeg, %.2fs).",
            gimbal_locked_axis_rad_ * 180.0 / kPi,
            gimbal_tunnel_target_odom_ * 180.0 / kPi,
            pred_g_yaw * 180.0 / kPi,
            g_err * 180.0 / kPi, g_elapsed);
        } else {
          double gwz = 0.0;
          if (abs_g_err > gimbal_tunnel_align_tol_rad_) {
            gwz = computeSqrtDampedVelocity1D(
              g_err, gimbal_wz, gimbal_tunnel_align_kp_, gimbal_tunnel_align_kd_,
              gimbal_tunnel_max_decel_, gimbal_tunnel_max_wz_);
            const double fine_band =
              std::max(gimbal_tunnel_align_tol_rad_ * 4.0, 6.0 * kPi / 180.0);
            const double eff_min = (abs_g_err < fine_band)
              ? (0.12 + (gimbal_tunnel_min_wz_ - 0.12) *
                 ((abs_g_err - gimbal_tunnel_align_tol_rad_) /
                  std::max(fine_band - gimbal_tunnel_align_tol_rad_, 1e-4)))
              : gimbal_tunnel_min_wz_;
            gwz = applyBreakawayFloor1D(
              g_err, gwz, gimbal_wz, eff_min, gimbal_tunnel_align_tol_rad_, 0.22);
          }
          cmd_spin = static_cast<float>(gwz);
          gimbal_aligning_to_tunnel = true;
        }
      }

      if (gimbal_aligning_to_tunnel) {
        hold_chassis_for_gimbal = true;
      } else if (
        align_gimbal_parallel_in_tunnel_ && gimbal_tunnel_aligned_ &&
        gimbal_locked_time_.nanoseconds() > 0 &&
        (t_now - gimbal_locked_time_).seconds() < gimbal_lock_settle_sec_)
      {
        // Wait ~1.5 Point-LIO odom frames after gimbal hard-lock so tunnel_align_supervisor's
        // cmd_deg reflects the locked stationary gimbal with zero residual lag step.
        hold_chassis_for_gimbal = true;
      } else if (
        align_gimbal_parallel_in_tunnel_ && align_active_ && !gimbal_tunnel_aligned_ &&
        !has_tunnel_axis_ && !lifter_moving_ && lifter_current_pos_ == 0 &&
        align_activated_time_.nanoseconds() > 0 &&
        (t_now - align_activated_time_).seconds() < 0.08)
      {
        // Avoid a 1-tick chassis kick if tunnel_align arrives milliseconds before tunnel_axis_odom_rad.
        hold_chassis_for_gimbal = true;
      }

      if (should_spin_patrol != gimbal_spin_active_) {
        gimbal_spin_active_ = should_spin_patrol;
        RCLCPP_INFO(
          get_logger(),
          "Gimbal continuous spin %s (cmd=%.2f rad/s).",
          should_spin_patrol ? "ACTIVE" : "PAUSED", cmd_spin);
      }
      example_interfaces::msg::Float32 spin_msg;
      spin_msg.data = cmd_spin;
      gimbal_spin_pub_->publish(spin_msg);
    }

    // Step 2: Chassis yaw alignment (runs cleanly once gimbal is stationary and locked).
    // In RELATIVE_GIMBAL mode with locked gimbal (w_g == 0), joint_chassis_wz_est_ == w_c is exact
    // zero-LIO-lag 50 Hz chassis yaw rate.
    const double active_chassis_wz =
      (align_mode_ == AlignAngleMode::RELATIVE_GIMBAL && has_joint_wz_est_)
      ? joint_chassis_wz_est_
      : est_chassis_wz_;

    std_msgs::msg::Bool active_msg;
    active_msg.data = align_active_;
    align_wz_active_pub_->publish(active_msg);

    const bool has_align_feedback =
      (align_mode_ == AlignAngleMode::RELATIVE_GIMBAL) ? has_rel_tf : has_odom_tf;
    if (align_active_ && hold_chassis_for_gimbal) {
      // Actively hold chassis wz=0 to damp patrol spin smoothly while gimbal snaps forward.
      aligned_hold_accum_ = 0.0;
      tunnel_yaw_aligned_ = false;
      example_interfaces::msg::Float32 wz_msg;
      wz_msg.data = 0.0f;
      align_wz_pub_->publish(wz_msg);
    } else if (align_active_ && has_align_feedback) {
      const double signed_target_rad =
        normalizeAngleRad(align_angle_sign_ * target_angle_deg_ * kPi / 180.0);
      double err_rad = 0.0;
      if (align_mode_ == AlignAngleMode::RELATIVE_GIMBAL) {
        err_rad = normalizeAngleRad(signed_target_rad - chassis_rel_gimbal_rad);
      } else {
        const double chassis_imu_yaw = normalizeAngleRad(chassis_odom_rad - imu_yaw_offset_rad_);
        err_rad = normalizeAngleRad(signed_target_rad - chassis_imu_yaw);
      }

      double wz = computeSqrtDampedVelocity1D(
        err_rad, active_chassis_wz, yaw_kp_, yaw_kd_, yaw_max_decel_, max_wz_);
      // Apply gentle breakaway speed only when genuinely creeping outside angle tolerance.
      const double abs_err = std::abs(err_rad);
      if (abs_err > aligned_angle_tol_rad_) {
        const double fine_band = std::max(aligned_angle_tol_rad_ * 2.5, 6.0 * kPi / 180.0);
        const double eff_min_wz = (abs_err < fine_band)
          ? (0.12 + (min_align_wz_ - 0.12) * ((abs_err - aligned_angle_tol_rad_) /
             std::max(fine_band - aligned_angle_tol_rad_, 1e-4)))
          : min_align_wz_;
        wz = applyBreakawayFloor1D(
          err_rad, wz, active_chassis_wz, eff_min_wz, aligned_angle_tol_rad_, 0.22);
      }
      example_interfaces::msg::Float32 wz_msg;
      wz_msg.data = static_cast<float>(wz);
      align_wz_pub_->publish(wz_msg);

      if (
        std::abs(err_rad) <= aligned_angle_tol_rad_ &&
        std::abs(active_chassis_wz) <= aligned_vel_tol_rad_s_)
      {
        aligned_hold_accum_ += dt;
        if (aligned_hold_accum_ >= aligned_hold_sec_) {
          tunnel_yaw_aligned_ = true;
        }
      } else {
        aligned_hold_accum_ = 0.0;
        const double release_tol = std::max(aligned_angle_tol_rad_ * 2.8, 6.0 * kPi / 180.0);
        if (std::abs(err_rad) > release_tol) {
          tunnel_yaw_aligned_ = false;
        }
      }
    } else if (!align_active_) {
      aligned_hold_accum_ = 0.0;
      tunnel_yaw_aligned_ = false;
      example_interfaces::msg::Float32 wz_msg;
      wz_msg.data = 0.0f;
      align_wz_pub_->publish(wz_msg);
    }

    // Publish /lifter_state matching gimbal_bridge layout:
    // [lifter_current_pos, is_transformable, transform_state_centi, tunnel_yaw_aligned]
    std_msgs::msg::Int32MultiArray state_msg;
    state_msg.data.resize(4);
    state_msg.data[0] = lifter_current_pos_;
    state_msg.data[1] = lifter_moving_ ? 0 : 1;
    state_msg.data[2] = static_cast<int32_t>(std::round(lifter_progress_ * 100.0));
    state_msg.data[3] = tunnel_yaw_aligned_ ? 1 : 0;
    lifter_state_pub_->publish(state_msg);
  }

  double lifterPosToMeters(int pos) const
  {
    if (pos == 1) {
      return lifter_pos_bottom_m_;
    }
    if (pos == 2) {
      return lifter_pos_middle_m_;
    }
    return lifter_pos_top_m_;
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr tunnel_align_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr override_active_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr tunnel_axis_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr lifter_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr align_wz_active_pub_;
  rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr align_wz_pub_;
  rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr gimbal_spin_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr lifter_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr gimbal_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lifter_joint_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lifter_carrier_cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string odom_frame_;
  std::string gimbal_frame_;
  std::string chassis_frame_;
  std::string gimbal_yaw_joint_name_;
  std::string lifter_joint_name_;
  AlignAngleMode align_mode_{AlignAngleMode::RELATIVE_GIMBAL};
  double align_angle_sign_{1.0};
  double imu_yaw_offset_rad_{0.0};
  double control_rate_hz_{50.0};
  double yaw_kp_{4.5};
  double yaw_kd_{0.65};
  double yaw_max_decel_{7.5};
  double max_wz_{4.0};
  double min_align_wz_{0.16};
  double aligned_angle_tol_rad_{0.0436};
  double aligned_vel_tol_rad_s_{0.15};
  double aligned_hold_sec_{0.18};
  double lifter_stroke_duration_sec_{1.2};
  double gimbal_spin_speed_rad_s_{0.0};
  double gimbal_spin_startup_delay_sec_{1.0};
  bool align_gimbal_parallel_in_tunnel_{true};
  double gimbal_tunnel_yaw_offset_rad_{0.0};
  double gimbal_tunnel_align_kp_{3.5};
  double gimbal_tunnel_align_kd_{0.35};
  double gimbal_tunnel_max_decel_{6.5};
  double gimbal_tunnel_max_wz_{4.5};
  double gimbal_tunnel_min_wz_{0.16};
  double gimbal_tunnel_align_tol_rad_{0.02618};
  double gimbal_tunnel_hold_sec_{0.06};
  double gimbal_tunnel_timeout_sec_{2.5};
  double gimbal_lock_settle_sec_{0.15};
  double lifter_pos_top_m_{0.0};
  double lifter_pos_bottom_m_{-0.19179};
  double lifter_pos_middle_m_{-0.095895};
  double lifter_pos_tol_m_{0.008};
  double lifter_vel_tol_m_s_{0.04};

  std::mutex mtx_;
  bool align_active_{false};
  bool override_active_{false};
  bool odom_ready_{false};
  rclcpp::Time odom_ready_time_{0, 0, RCL_ROS_TIME};
  bool gimbal_spin_active_{false};
  bool has_odom_gimbal_yaw_{false};
  double odom_gimbal_yaw_rad_{0.0};
  double odom_gimbal_wz_{0.0};
  rclcpp::Time last_odom_gimbal_stamp_{0, 0, RCL_ROS_TIME};
  bool has_tunnel_axis_{false};
  double tunnel_axis_odom_rad_{0.0};
  bool has_gimbal_tunnel_target_{false};
  double gimbal_locked_axis_rad_{0.0};
  double gimbal_tunnel_target_odom_{0.0};
  double gimbal_tunnel_hold_accum_{0.0};
  bool gimbal_tunnel_aligned_{false};
  rclcpp::Time gimbal_tunnel_align_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time gimbal_locked_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time align_activated_time_{0, 0, RCL_ROS_TIME};
  std::deque<std::pair<rclcpp::Time, double>> joint_yaw_history_;
  double target_angle_deg_{0.0};
  double aligned_hold_accum_{0.0};
  bool tunnel_yaw_aligned_{false};

  bool has_joint_state_{false};
  double joint_yaw_pos_{0.0};
  double joint_yaw_vel_{0.0};
  double joint_chassis_wz_est_{0.0};
  bool has_joint_wz_est_{false};
  rclcpp::Time last_joint_stamp_{0, 0, RCL_ROS_TIME};
  bool has_lifter_joint_{false};
  double lifter_joint_pos_{0.0};
  double lifter_joint_vel_{0.0};
  double lifter_cmd_z_m_{0.0};
  double lifter_target_z_m_{0.0};
  double lifter_start_z_m_{0.0};
  double lifter_settled_accum_{0.0};
  double lifter_pos_hold_accum_{0.0};
  bool has_prev_chassis_yaw_{false};
  double prev_chassis_yaw_{0.0};
  rclcpp::Time prev_chassis_tf_stamp_{0, 0, RCL_ROS_TIME};
  double est_chassis_wz_{0.0};
  rclcpp::Time last_step_time_{0, 0, RCL_ROS_TIME};

  int lifter_current_pos_{0};
  int lifter_target_pos_{0};
  bool lifter_moving_{false};
  double lifter_progress_{100.0};
  rclcpp::Time lifter_start_time_{0, 0, RCL_ROS_TIME};
};

}  // namespace tunnel_align

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<tunnel_align::SimCBoardEmulatorNode>());
  rclcpp::shutdown();
  return 0;
}
