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
#include <memory>
#include <mutex>
#include <string>

#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/vector3.hpp"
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
    yaw_kp_ = declare_parameter<double>("yaw_kp", 4.5);
    yaw_kd_ = declare_parameter<double>("yaw_kd", 0.35);
    max_wz_ = declare_parameter<double>("max_wz", 3.0);
    min_align_wz_ = declare_parameter<double>("min_align_wz", 0.45);
    aligned_angle_tol_rad_ = declare_parameter<double>("aligned_angle_tol_deg", 2.5) * kPi / 180.0;
    aligned_vel_tol_rad_s_ = declare_parameter<double>("aligned_vel_tol_rad_s", 0.15);
    aligned_hold_sec_ = declare_parameter<double>("aligned_hold_sec", 0.18);
    lifter_stroke_duration_sec_ = declare_parameter<double>("lifter_stroke_duration_sec", 1.2);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    tunnel_align_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
      tunnel_align_topic, 10, [this](const geometry_msgs::msg::Vector3::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        const bool new_active = (msg->y != 0.0);
        const double new_deg = msg->x;
        // Clear latched aligned flag whenever target changes meaningfully or reactivates
        if (new_active != align_active_ || std::abs(normalizeAngleDeg(new_deg - target_angle_deg_)) > 3.5) {
          aligned_hold_accum_ = 0.0;
          tunnel_yaw_aligned_ = false;
        }
        align_active_ = new_active;
        target_angle_deg_ = new_deg;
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
    lifter_state_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>(lifter_state_topic, 10);
    gimbal_state_pub_ = create_publisher<sensor_msgs::msg::Imu>(gimbal_state_topic, 10);
    lifter_joint_cmd_pub_ = create_publisher<std_msgs::msg::Float64>(lifter_joint_cmd_topic, 10);
    lifter_carrier_cmd_pub_ = create_publisher<std_msgs::msg::Float64>(lifter_carrier_cmd_topic, 10);

    const auto period_ms =
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(5.0, control_rate_hz_)));
    timer_ = create_wall_timer(period_ms, std::bind(&SimCBoardEmulatorNode::step, this));

    RCLCPP_INFO(
      get_logger(),
      "sim_cboard_emulator started: mode=%s sign=%.0f imu_offset=%.1fdeg",
      (align_mode_ == AlignAngleMode::IMU_WORLD) ? "imu_world" : "relative_gimbal",
      align_angle_sign_, imu_yaw_offset_rad_ * 180.0 / kPi);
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

    // In RELATIVE_GIMBAL mode prefer the high-rate, zero-LIO-lag gimbal_yaw_joint velocity estimate
    const double active_chassis_wz =
      (align_mode_ == AlignAngleMode::RELATIVE_GIMBAL && has_joint_wz_est_)
      ? joint_chassis_wz_est_
      : est_chassis_wz_;

    // Chassis yaw alignment PID when align_active_ is true
    std_msgs::msg::Bool active_msg;
    active_msg.data = align_active_;
    align_wz_active_pub_->publish(active_msg);

    const bool has_align_feedback =
      (align_mode_ == AlignAngleMode::RELATIVE_GIMBAL) ? has_rel_tf : has_odom_tf;
    if (align_active_ && has_align_feedback) {
      const double signed_target_rad =
        normalizeAngleRad(align_angle_sign_ * target_angle_deg_ * kPi / 180.0);
      double err_rad = 0.0;
      if (align_mode_ == AlignAngleMode::RELATIVE_GIMBAL) {
        err_rad = normalizeAngleRad(signed_target_rad - chassis_rel_gimbal_rad);
      } else {
        const double chassis_imu_yaw = normalizeAngleRad(chassis_odom_rad - imu_yaw_offset_rad_);
        err_rad = normalizeAngleRad(signed_target_rad - chassis_imu_yaw);
      }

      double wz = std::clamp(yaw_kp_ * err_rad - yaw_kd_ * active_chassis_wz, -max_wz_, max_wz_);
      // Apply gentle breakaway speed only outside angle tolerance (ramping smoothly down to 0.06 rad/s
      // near the tolerance edge so the chassis settles crisply without ±3 deg limit-cycle oscillation).
      const double abs_err = std::abs(err_rad);
      if (abs_err > aligned_angle_tol_rad_) {
        const double fine_band = std::max(aligned_angle_tol_rad_ * 2.5, 6.0 * kPi / 180.0);
        const double eff_min_wz = (abs_err < fine_band)
          ? (0.06 + (min_align_wz_ - 0.06) * ((abs_err - aligned_angle_tol_rad_) /
             std::max(fine_band - aligned_angle_tol_rad_, 1e-4)))
          : min_align_wz_;
        if (std::abs(wz) < eff_min_wz) {
          wz = (err_rad >= 0.0) ? eff_min_wz : -eff_min_wz;
        }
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
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr lifter_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr align_wz_active_pub_;
  rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr align_wz_pub_;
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
  double yaw_kd_{0.35};
  double max_wz_{3.0};
  double min_align_wz_{0.45};
  double aligned_angle_tol_rad_{0.0436};
  double aligned_vel_tol_rad_s_{0.15};
  double aligned_hold_sec_{0.18};
  double lifter_stroke_duration_sec_{1.2};
  double lifter_pos_top_m_{0.0};
  double lifter_pos_bottom_m_{-0.19179};
  double lifter_pos_middle_m_{-0.095895};
  double lifter_pos_tol_m_{0.008};
  double lifter_vel_tol_m_s_{0.04};

  std::mutex mtx_;
  bool align_active_{false};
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
