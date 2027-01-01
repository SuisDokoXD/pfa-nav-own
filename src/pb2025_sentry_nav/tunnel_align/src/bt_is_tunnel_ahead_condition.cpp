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

#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace tunnel_align
{

class IsTunnelAheadCondition : public BT::ConditionNode
{
public:
  IsTunnelAheadCondition(
    const std::string & condition_name, const BT::NodeConfiguration & conf)
  : BT::ConditionNode(condition_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(
      callback_group_, node_->get_node_base_interface());

    std::string hint_topic = "tunnel_ahead_hint";
    std::string align_topic;
    getInput("hint_topic", hint_topic);
    getInput("align_topic", align_topic);
    getInput("max_hint_age_sec", max_hint_age_sec_);

    rclcpp::SubscriptionOptions sub_opt;
    sub_opt.callback_group = callback_group_;
    hint_sub_ = node_->create_subscription<geometry_msgs::msg::Vector3Stamped>(
      hint_topic, rclcpp::QoS(10),
      [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        last_hint_ = *msg;
        last_hint_recv_time_ = node_->now();
        has_hint_ = true;
      },
      sub_opt);

    if (!align_topic.empty()) {
      align_sub_ = node_->create_subscription<geometry_msgs::msg::Vector3>(
        align_topic, rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Vector3::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(mtx_);
          last_align_active_ = std::isfinite(msg->y) && (msg->y > 0.5);
          last_align_recv_time_ = node_->now();
          has_align_ = true;
        },
        sub_opt);
    }
  }

  IsTunnelAheadCondition() = delete;

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();

    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.size() < 2) {
      return BT::NodeStatus::FAILURE;
    }

    std::lock_guard<std::mutex> lk(mtx_);
    const auto now = node_->now();
    const bool hint_active =
      has_hint_ && ((now - last_hint_recv_time_).seconds() <= max_hint_age_sec_) &&
      (last_hint_.vector.z >= 0.5);
    const bool align_active =
      has_align_ && ((now - last_align_recv_time_).seconds() <= max_hint_age_sec_) &&
      last_align_active_;
    if (!hint_active && !align_active) {
      return BT::NodeStatus::FAILURE;
    }

    setOutput("tunnel_axis_heading", hint_active ? last_hint_.vector.x : 0.0);
    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "Current global Nav2 path"),
      BT::InputPort<std::string>(
        "hint_topic", "tunnel_ahead_hint", "Topic published by tunnel_align_supervisor"),
      BT::InputPort<std::string>(
        "align_topic", "", "Optional tunnel_align Vector3 topic (y > 0.5 means active)"),
      BT::InputPort<double>(
        "max_hint_age_sec", 0.5, "Maximum age of tunnel_ahead_hint before considered stale"),
      BT::OutputPort<double>(
        "tunnel_axis_heading", "Estimated tunnel heading (rad in odom frame)"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr hint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr align_sub_;

  std::mutex mtx_;
  geometry_msgs::msg::Vector3Stamped last_hint_;
  rclcpp::Time last_hint_recv_time_{0, 0, RCL_ROS_TIME};
  bool has_hint_{false};
  bool last_align_active_{false};
  rclcpp::Time last_align_recv_time_{0, 0, RCL_ROS_TIME};
  bool has_align_{false};
  double max_hint_age_sec_{0.5};
};

}  // namespace tunnel_align

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<tunnel_align::IsTunnelAheadCondition>("IsTunnelAhead");
}
