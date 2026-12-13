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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "voxel_clearance/lifter_height_mapper.hpp"

namespace voxel_clearance
{

/// Real-robot dynamic LiDAR TF helper: maps real C-board `/lifter_joint_rad` (preferred,
/// continuous 4-leg mean hip angle) or `/lifter_state` (`[pos, is_transformable,
/// transform_state_centi, tunnel_yaw_aligned]`) into a continuous `lifter_joint` displacement
/// published on `joint_states` so `robot_state_publisher` keeps
/// `chassis -> lifter_platform -> gimbal_yaw -> livox_*_link` TF exact in real time.
/// In Gazebo simulation, Ignition's JointStatePublisher already publishes physical `lifter_joint`.
class LifterPoseTfNode : public rclcpp::Node
{
public:
  LifterPoseTfNode()
  : Node("lifter_pose_tf")
  {
    lifter_state_topic_ = declare_parameter<std::string>("lifter_state_topic", "lifter_state");
    lifter_joint_rad_topic_ =
      declare_parameter<std::string>("lifter_joint_rad_topic", "lifter_joint_rad");
    gimbal_rel_yaw_topic_ =
      declare_parameter<std::string>("gimbal_rel_yaw_topic", "gimbal_rel_yaw");
    joint_states_topic_ = declare_parameter<std::string>("joint_states_topic", "joint_states");
    lifter_joint_name_ = declare_parameter<std::string>("lifter_joint_name", "lifter_joint");
    publish_four_bar_joints_ = declare_parameter<bool>("publish_four_bar_joints", true);
    four_bar_q_bottom_rad_ = declare_parameter<double>("four_bar_q_bottom_rad", 0.040);
    four_bar_q_top_rad_ = declare_parameter<double>("four_bar_q_top_rad", 1.234);
    gimbal_yaw_joint_name_ =
      declare_parameter<std::string>("gimbal_yaw_joint_name", "gimbal_yaw_joint");
    gimbal_yaw_sign_ = declare_parameter<double>("gimbal_yaw_sign", 1.0);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 50.0);

    LifterHeightMapperConfig cfg;
    cfg.pos_top_m = declare_parameter<double>("lifter_pos_top_m", 0.0);
    cfg.pos_bottom_m = declare_parameter<double>("lifter_pos_bottom_m", -0.19179);
    cfg.pos_middle_m = declare_parameter<double>("lifter_pos_middle_m", -0.095895);
    cfg.hip_q_min_rad = declare_parameter<double>("hip_q_min_rad", -1.2602);
    cfg.hip_q_max_rad = declare_parameter<double>("hip_q_max_rad", 0.0);
    cfg.hip_angle_timeout_sec = declare_parameter<double>("hip_angle_timeout_sec", 0.5);
    cfg.transform_state_is_absolute_height =
      declare_parameter<bool>("transform_state_is_absolute_height", true);
    mapper_ = LifterHeightMapper(cfg);

    state_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      lifter_state_topic_, 10,
      std::bind(&LifterPoseTfNode::lifterStateCallback, this, std::placeholders::_1));
    if (!lifter_joint_rad_topic_.empty()) {
      hip_sub_ = create_subscription<std_msgs::msg::Float32>(
        lifter_joint_rad_topic_, 10,
        std::bind(&LifterPoseTfNode::hipAngleCallback, this, std::placeholders::_1));
    }
    if (!gimbal_rel_yaw_topic_.empty() && !gimbal_yaw_joint_name_.empty()) {
      gimbal_yaw_sub_ = create_subscription<std_msgs::msg::Float32>(
        gimbal_rel_yaw_topic_, 20,
        std::bind(&LifterPoseTfNode::gimbalRelYawCallback, this, std::placeholders::_1));
    }
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(joint_states_topic_, 10);

    const auto period_ms =
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(5.0, publish_rate_hz_)));
    timer_ = create_wall_timer(period_ms, std::bind(&LifterPoseTfNode::publishLoop, this));

    RCLCPP_INFO(
      get_logger(),
      "lifter_pose_tf started: hip='%s' state='%s' gimbal_yaw='%s' -> joints=('%s','%s') on '%s' "
      "(TOP=%.5fm BOTTOM=%.5fm abs_height=%s)",
      lifter_joint_rad_topic_.c_str(), lifter_state_topic_.c_str(),
      gimbal_rel_yaw_topic_.c_str(), lifter_joint_name_.c_str(),
      gimbal_yaw_joint_name_.c_str(), joint_states_topic_.c_str(),
      cfg.pos_top_m, cfg.pos_bottom_m,
      cfg.transform_state_is_absolute_height ? "true" : "false");
  }

private:
  void hipAngleCallback(const std_msgs::msg::Float32::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    mapper_.updateHipAngle(static_cast<double>(msg->data), now().seconds());
  }

  void gimbalRelYawCallback(const std_msgs::msg::Float32::ConstSharedPtr msg)
  {
    if (!std::isfinite(msg->data)) {
      return;
    }
    bool should_pub = false;
    const auto steady_now = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lk(mtx_);
      gimbal_rel_yaw_rad_ = gimbal_yaw_sign_ * static_cast<double>(msg->data);
      has_gimbal_rel_yaw_ = true;
      // Event-driven publish (capped at 200 Hz) eliminates 20 ms timer lag on real-robot spin TF.
      if (!has_last_pub_steady_ ||
          std::chrono::duration<double>(steady_now - last_pub_steady_).count() >= 0.005)
      {
        last_pub_steady_ = steady_now;
        has_last_pub_steady_ = true;
        should_pub = true;
      }
    }
    if (should_pub) {
      publishJointStates();
    }
  }

  void lifterStateCallback(const std_msgs::msg::Int32MultiArray::ConstSharedPtr msg)
  {
    if (msg->data.size() < 2) {
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    const int pos = msg->data[0];
    const bool stationary = (msg->data[1] != 0);
    const bool has_progress = (msg->data.size() >= 3);
    const int progress_centi = has_progress ? msg->data[2] : 0;
    mapper_.updateLifterState(pos, stationary, has_progress, progress_centi);
  }

  void publishLoop()
  {
    publishJointStates();
  }

  void publishJointStates()
  {
    const auto stamp = now();
    double z_val = 0.0;
    double q_four_bar = four_bar_q_top_rad_;
    bool pub_yaw = false;
    double yaw_val = 0.0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      z_val = mapper_.currentPositionMeters(stamp.seconds());
      q_four_bar =
        mapper_.currentFourBarAngleRad(stamp.seconds(), four_bar_q_bottom_rad_, four_bar_q_top_rad_);
      pub_yaw = has_gimbal_rel_yaw_ && !gimbal_yaw_joint_name_.empty();
      yaw_val = gimbal_rel_yaw_rad_;
    }
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    if (publish_four_bar_joints_) {
      // Exact 12 Dongbu 4-bar parallelogram leg joints in new_sentry_robot.sdf.xmacro
      static constexpr const char * kLegPrefixes[4] = {"fl", "fr", "rl", "rr"};
      js.name.reserve(13);
      js.position.reserve(13);
      for (const char * p : kLegPrefixes) {
        js.name.emplace_back(std::string(p) + "_lift_joint");
        js.position.push_back(q_four_bar);
        js.name.emplace_back(std::string(p) + "_lower_arm_joint");
        js.position.push_back(q_four_bar);
        js.name.emplace_back(std::string(p) + "_carrier_joint");
        js.position.push_back(-q_four_bar);
      }
    } else if (!lifter_joint_name_.empty()) {
      js.name.push_back(lifter_joint_name_);
      js.position.push_back(z_val);
    }
    if (pub_yaw) {
      js.name.push_back(gimbal_yaw_joint_name_);
      js.position.push_back(yaw_val);
    }
    if (!js.name.empty()) {
      joint_pub_->publish(js);
    }
  }

  std::string lifter_state_topic_;
  std::string lifter_joint_rad_topic_;
  std::string gimbal_rel_yaw_topic_;
  std::string joint_states_topic_;
  std::string lifter_joint_name_;
  bool publish_four_bar_joints_{true};
  double four_bar_q_bottom_rad_{0.040};
  double four_bar_q_top_rad_{1.234};
  std::string gimbal_yaw_joint_name_;
  double gimbal_yaw_sign_{1.0};
  double publish_rate_hz_{50.0};

  std::mutex mtx_;
  LifterHeightMapper mapper_;
  bool has_gimbal_rel_yaw_{false};
  double gimbal_rel_yaw_rad_{0.0};
  bool has_last_pub_steady_{false};
  std::chrono::steady_clock::time_point last_pub_steady_{};

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr hip_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gimbal_yaw_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace voxel_clearance

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<voxel_clearance::LifterPoseTfNode>());
  rclcpp::shutdown();
  return 0;
}
