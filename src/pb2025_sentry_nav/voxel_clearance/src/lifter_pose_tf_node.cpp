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
    joint_states_topic_ = declare_parameter<std::string>("joint_states_topic", "joint_states");
    lifter_joint_name_ = declare_parameter<std::string>("lifter_joint_name", "lifter_joint");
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
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(joint_states_topic_, 10);

    const auto period_ms =
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(5.0, publish_rate_hz_)));
    timer_ = create_wall_timer(period_ms, std::bind(&LifterPoseTfNode::publishLoop, this));

    RCLCPP_INFO(
      get_logger(),
      "lifter_pose_tf started: hip='%s' state='%s' -> joint='%s' on '%s' "
      "(TOP=%.5fm BOTTOM=%.5fm abs_height=%s)",
      lifter_joint_rad_topic_.c_str(), lifter_state_topic_.c_str(),
      lifter_joint_name_.c_str(), joint_states_topic_.c_str(),
      cfg.pos_top_m, cfg.pos_bottom_m,
      cfg.transform_state_is_absolute_height ? "true" : "false");
  }

private:
  void hipAngleCallback(const std_msgs::msg::Float32::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    mapper_.updateHipAngle(static_cast<double>(msg->data), now().seconds());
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
    const auto stamp = now();
    double z_val = 0.0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      z_val = mapper_.currentPositionMeters(stamp.seconds());
    }
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name.push_back(lifter_joint_name_);
    js.position.push_back(z_val);
    joint_pub_->publish(js);
  }

  std::string lifter_state_topic_;
  std::string lifter_joint_rad_topic_;
  std::string joint_states_topic_;
  std::string lifter_joint_name_;
  double publish_rate_hz_{50.0};

  std::mutex mtx_;
  LifterHeightMapper mapper_;

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr hip_sub_;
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
