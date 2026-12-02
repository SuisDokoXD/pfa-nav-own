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
#include "std_msgs/msg/int32_multi_array.hpp"

namespace voxel_clearance
{

/// Real-robot dynamic LiDAR TF helper: maps C-board `/lifter_state`
/// (`[pos, is_transformable, progress_centi, tunnel_yaw_aligned]`) into a continuous
/// `lifter_joint` displacement published on `joint_states` so `robot_state_publisher`
/// keeps `chassis -> lifter_platform -> gimbal_yaw -> livox_*_link` TF exact in real time.
/// In Gazebo simulation, Ignition's JointStatePublisher already publishes physical `lifter_joint`.
class LifterPoseTfNode : public rclcpp::Node
{
public:
  LifterPoseTfNode()
  : Node("lifter_pose_tf")
  {
    lifter_state_topic_ = declare_parameter<std::string>("lifter_state_topic", "lifter_state");
    joint_states_topic_ = declare_parameter<std::string>("joint_states_topic", "joint_states");
    lifter_joint_name_ = declare_parameter<std::string>("lifter_joint_name", "lifter_joint");
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 50.0);
    pos_top_m_ = declare_parameter<double>("lifter_pos_top_m", 0.0);
    pos_bottom_m_ = declare_parameter<double>("lifter_pos_bottom_m", -0.19179);
    pos_middle_m_ = declare_parameter<double>("lifter_pos_middle_m", -0.095895);

    current_z_m_ = pos_top_m_;
    prev_steady_z_m_ = pos_top_m_;
    target_z_m_ = pos_top_m_;

    state_sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      lifter_state_topic_, 10,
      std::bind(&LifterPoseTfNode::lifterStateCallback, this, std::placeholders::_1));
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>(joint_states_topic_, 10);

    const auto period_ms =
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(5.0, publish_rate_hz_)));
    timer_ = create_wall_timer(period_ms, std::bind(&LifterPoseTfNode::publishLoop, this));

    RCLCPP_INFO(
      get_logger(),
      "lifter_pose_tf started: state=%s -> joint=%s on %s (TOP=%.5fm BOTTOM=%.5fm)",
      lifter_state_topic_.c_str(), lifter_joint_name_.c_str(), joint_states_topic_.c_str(),
      pos_top_m_, pos_bottom_m_);
  }

private:
  double posIndexToMeters(int pos) const
  {
    if (pos == 1) {
      return pos_bottom_m_;
    }
    if (pos == 2) {
      return pos_middle_m_;
    }
    return pos_top_m_;
  }

  void lifterStateCallback(const std_msgs::msg::Int32MultiArray::ConstSharedPtr msg)
  {
    if (msg->data.size() < 2) {
      return;
    }
    std::lock_guard<std::mutex> lk(mtx_);
    const int pos = msg->data[0];
    const bool stationary = (msg->data[1] != 0);
    const double progress = (msg->data.size() >= 3)
      ? std::clamp(static_cast<double>(msg->data[2]) / 10000.0, 0.0, 1.0)
      : (stationary ? 1.0 : 0.5);

    if (stationary) {
      current_z_m_ = posIndexToMeters(pos);
      prev_steady_z_m_ = current_z_m_;
      target_z_m_ = current_z_m_;
      moving_ = false;
    } else {
      if (!moving_) {
        prev_steady_z_m_ = current_z_m_;
        // Infer destination when C-board reports old pos while moving
        target_z_m_ = (pos == 0) ? pos_bottom_m_ : pos_top_m_;
        moving_ = true;
      }
      current_z_m_ = prev_steady_z_m_ + progress * (target_z_m_ - prev_steady_z_m_);
    }
  }

  void publishLoop()
  {
    double z_val = 0.0;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      z_val = current_z_m_;
    }
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    js.name.push_back(lifter_joint_name_);
    js.position.push_back(z_val);
    joint_pub_->publish(js);
  }

  std::string lifter_state_topic_;
  std::string joint_states_topic_;
  std::string lifter_joint_name_;
  double publish_rate_hz_{50.0};
  double pos_top_m_{0.0};
  double pos_bottom_m_{-0.19179};
  double pos_middle_m_{-0.095895};

  std::mutex mtx_;
  double current_z_m_{0.0};
  double prev_steady_z_m_{0.0};
  double target_z_m_{0.0};
  bool moving_{false};

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr state_sub_;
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
