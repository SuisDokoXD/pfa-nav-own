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

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tunnel_align/tunnel_geometry.hpp"

namespace tunnel_align
{

/// Clamps out-of-bounds goals into the active global_costmap bounding box along the ray from the
/// robot pose to the goal. Prevents ROS 2 Humble SmacPlanner2D from wrapping out-of-map SLAM goals
/// modulo map width and driving backwards. In-bounds goals pass through completely untouched.
class ClampGoalToCostmapAction : public BT::SyncActionNode
{
public:
  ClampGoalToCostmapAction(
    const std::string & xml_tag_name, const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(xml_tag_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    try {
      tf_buffer_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    } catch (const std::exception &) {
      tf_buffer_.reset();
    }

    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(
      callback_group_, node_->get_node_base_interface());

    std::string costmap_topic = "global_costmap/costmap_raw";
    getInput("costmap_topic", costmap_topic);
    getInput("robot_base_frame", robot_base_frame_);
    getInput("inset", inset_m_);
    getInput("frontier_reached_tol", frontier_reached_tol_m_);
    getInput("max_costmap_age_sec", max_costmap_age_sec_);

    rclcpp::SubscriptionOptions sub_opt;
    sub_opt.callback_group = callback_group_;

    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        std::lock_guard<std::mutex> lk(mtx_);
        last_costmap_ = *msg;
        last_costmap_recv_time_ = node_->now();
        has_costmap_ = true;
      },
      sub_opt);
  }

  ClampGoalToCostmapAction() = delete;

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();

    geometry_msgs::msg::PoseStamped input_goal;
    if (!getInput("input_goal", input_goal)) {
      return BT::NodeStatus::FAILURE;
    }

    nav2_msgs::msg::Costmap costmap;
    bool costmap_valid = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (has_costmap_ &&
          (node_->now() - last_costmap_recv_time_).seconds() <= max_costmap_age_sec_ &&
          last_costmap_.metadata.resolution > 0.0f &&
          last_costmap_.metadata.size_x > 0 && last_costmap_.metadata.size_y > 0)
      {
        costmap = last_costmap_;
        costmap_valid = true;
      }
    }

    if (!costmap_valid) {
      setOutput("output_goal", input_goal);
      return BT::NodeStatus::SUCCESS;
    }

    const std::string & cm_frame = costmap.header.frame_id;
    geometry_msgs::msg::PoseStamped goal_cm = input_goal;
    const bool need_goal_tf =
      !input_goal.header.frame_id.empty() && !cm_frame.empty() &&
      input_goal.header.frame_id != cm_frame;
    if (need_goal_tf) {
      if (!tf_buffer_) {
        setOutput("output_goal", input_goal);
        return BT::NodeStatus::SUCCESS;
      }
      try {
        const auto tf = tf_buffer_->lookupTransform(
          cm_frame, input_goal.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.05));
        tf2::doTransform(input_goal, goal_cm, tf);
      } catch (const tf2::TransformException &) {
        setOutput("output_goal", input_goal);
        return BT::NodeStatus::SUCCESS;
      }
    }

    const double min_x = costmap.metadata.origin.position.x;
    const double min_y = costmap.metadata.origin.position.y;
    const double max_x = min_x + static_cast<double>(costmap.metadata.size_x) *
      static_cast<double>(costmap.metadata.resolution);
    const double max_y = min_y + static_cast<double>(costmap.metadata.size_y) *
      static_cast<double>(costmap.metadata.resolution);

    // Fast path: in-bounds goals pass through completely untouched.
    if (goal_cm.pose.position.x >= min_x && goal_cm.pose.position.x <= max_x &&
        goal_cm.pose.position.y >= min_y && goal_cm.pose.position.y <= max_y)
    {
      setOutput("output_goal", input_goal);
      return BT::NodeStatus::SUCCESS;
    }

    Point2D robot_cm{0.5 * (min_x + max_x), 0.5 * (min_y + max_y)};
    bool have_robot_pose = false;
    if (tf_buffer_ && !cm_frame.empty() && !robot_base_frame_.empty()) {
      try {
        const auto tf_r = tf_buffer_->lookupTransform(
          cm_frame, robot_base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
        robot_cm = {tf_r.transform.translation.x, tf_r.transform.translation.y};
        have_robot_pose = true;
      } catch (const tf2::TransformException &) {
      }
    }

    const GoalClampResult clamped = clampGoalToBounds(
      robot_cm, {goal_cm.pose.position.x, goal_cm.pose.position.y},
      min_x, min_y, max_x, max_y, inset_m_);

    if (have_robot_pose &&
        std::hypot(clamped.goal.x - robot_cm.x, clamped.goal.y - robot_cm.y) <= frontier_reached_tol_m_)
    {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "ClampGoalToCostmap: goal (%.2f, %.2f) remains outside global_costmap "
        "[%.2f..%.2f, %.2f..%.2f] at frontier -> failing cleanly.",
        goal_cm.pose.position.x, goal_cm.pose.position.y, min_x, max_x, min_y, max_y);
      return BT::NodeStatus::FAILURE;
    }

    geometry_msgs::msg::PoseStamped out_goal = goal_cm;
    out_goal.header.frame_id = cm_frame;
    out_goal.pose.position.x = clamped.goal.x;
    out_goal.pose.position.y = clamped.goal.y;
    setOutput("output_goal", out_goal);

    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "ClampGoalToCostmap: OOB goal (%.2f, %.2f) clamped to SLAM frontier (%.2f, %.2f) "
      "within [%.2f..%.2f, %.2f..%.2f].",
      goal_cm.pose.position.x, goal_cm.pose.position.y,
      clamped.goal.x, clamped.goal.y, min_x, max_x, min_y, max_y);
    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("input_goal", "Target navigation goal"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("output_goal", "In-bounds clamped goal"),
      BT::InputPort<std::string>(
        "costmap_topic", "global_costmap/costmap_raw", "Raw Nav2 global costmap topic"),
      BT::InputPort<std::string>(
        "robot_base_frame", "gimbal_yaw_fake", "Robot base frame in TF"),
      BT::InputPort<double>("inset", 0.25, "Inset margin (m) inside global_costmap bounds"),
      BT::InputPort<double>(
        "frontier_reached_tol", 0.35, "Fail cleanly if robot is already at frontier while goal OOB"),
      BT::InputPort<double>("max_costmap_age_sec", 2.0, "Maximum age (s) of global costmap"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;

  std::mutex mtx_;
  nav2_msgs::msg::Costmap last_costmap_;
  rclcpp::Time last_costmap_recv_time_{0, 0, RCL_ROS_TIME};
  bool has_costmap_{false};

  std::string robot_base_frame_{"gimbal_yaw_fake"};
  double inset_m_{0.25};
  double frontier_reached_tol_m_{0.35};
  double max_costmap_age_sec_{2.0};
};

}  // namespace tunnel_align

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<tunnel_align::ClampGoalToCostmapAction>("ClampGoalToCostmap");
}
