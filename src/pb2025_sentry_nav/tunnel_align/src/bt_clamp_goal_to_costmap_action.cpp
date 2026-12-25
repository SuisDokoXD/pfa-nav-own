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
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorator_node.h"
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
    getInput("snap_search_radius", snap_search_radius_);

    rclcpp::SubscriptionOptions sub_opt;
    sub_opt.callback_group = callback_group_;

    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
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
      setOutput("goal_clamped", false);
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
        setOutput("goal_clamped", false);
        return BT::NodeStatus::SUCCESS;
      }
      try {
        const auto tf = tf_buffer_->lookupTransform(
          cm_frame, input_goal.header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.05));
        tf2::doTransform(input_goal, goal_cm, tf);
      } catch (const tf2::TransformException &) {
        setOutput("output_goal", input_goal);
        setOutput("goal_clamped", false);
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
      setOutput("goal_clamped", false);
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

    const Point2D raw_goal_pt{goal_cm.pose.position.x, goal_cm.pose.position.y};
    const GoalClampResult clamped = clampGoalToBounds(
      robot_cm, raw_goal_pt, min_x, min_y, max_x, max_y, inset_m_);

    if (have_robot_pose &&
        std::hypot(clamped.goal.x - robot_cm.x, clamped.goal.y - robot_cm.y) <= frontier_reached_tol_m_)
    {
      setOutput("goal_clamped", true);
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "ClampGoalToCostmap: goal (%.2f, %.2f) remains outside global_costmap "
        "[%.2f..%.2f, %.2f..%.2f] at frontier -> failing cleanly.",
        goal_cm.pose.position.x, goal_cm.pose.position.y, min_x, max_x, min_y, max_y);
      return BT::NodeStatus::FAILURE;
    }

    const double margin = std::max(0.0, inset_m_);
    const double x_lo = (max_x - min_x > 2.0 * margin) ? (min_x + margin) : 0.5 * (min_x + max_x);
    const double x_hi = (max_x - min_x > 2.0 * margin) ? (max_x - margin) : 0.5 * (min_x + max_x);
    const double y_lo = (max_y - min_y > 2.0 * margin) ? (min_y + margin) : 0.5 * (min_y + max_y);
    const double y_hi = (max_y - min_y > 2.0 * margin) ? (max_y - margin) : 0.5 * (min_y + max_y);

    const uint32_t size_x = costmap.metadata.size_x;
    const uint32_t size_y = costmap.metadata.size_y;
    const double res = static_cast<double>(costmap.metadata.resolution);
    const bool has_data =
      costmap.data.size() == static_cast<size_t>(size_x) * static_cast<size_t>(size_y);
    auto cost_query = [&costmap, has_data, min_x, min_y, res, size_x, size_y](
      const Point2D & p) -> std::optional<uint8_t>
    {
      if (!has_data) {
        return std::nullopt;
      }
      const int mx = static_cast<int>(std::floor((p.x - min_x) / res));
      const int my = static_cast<int>(std::floor((p.y - min_y) / res));
      if (mx < 0 || my < 0 || mx >= static_cast<int>(size_x) || my >= static_cast<int>(size_y)) {
        return std::nullopt;
      }
      return costmap.data[static_cast<size_t>(my) * size_x + static_cast<size_t>(mx)];
    };

    FrontierSnapParams snap_params;
    snap_params.search_radius_m = snap_search_radius_;
    snap_params.search_step_m = std::max(0.15, res * 3.0);
    snap_params.min_dist_from_start_m = have_robot_pose ? frontier_reached_tol_m_ : 0.0;
    const Point2D final_pt = snapFrontierGoalToTraversable(
      robot_cm, raw_goal_pt, clamped.goal, x_lo, y_lo, x_hi, y_hi, cost_query, snap_params);

    geometry_msgs::msg::PoseStamped out_goal = goal_cm;
    out_goal.header.frame_id = cm_frame;
    out_goal.pose.position.x = final_pt.x;
    out_goal.pose.position.y = final_pt.y;
    setOutput("output_goal", out_goal);
    setOutput("goal_clamped", true);

    if (std::hypot(final_pt.x - clamped.goal.x, final_pt.y - clamped.goal.y) > 1e-3) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "ClampGoalToCostmap: OOB goal (%.2f, %.2f) clamped to (%.2f, %.2f) and snapped off "
        "obstacle to (%.2f, %.2f) within [%.2f..%.2f, %.2f..%.2f].",
        goal_cm.pose.position.x, goal_cm.pose.position.y,
        clamped.goal.x, clamped.goal.y, final_pt.x, final_pt.y, min_x, max_x, min_y, max_y);
    } else {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "ClampGoalToCostmap: OOB goal (%.2f, %.2f) clamped to SLAM frontier (%.2f, %.2f) "
        "within [%.2f..%.2f, %.2f..%.2f].",
        goal_cm.pose.position.x, goal_cm.pose.position.y,
        final_pt.x, final_pt.y, min_x, max_x, min_y, max_y);
    }
    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("input_goal", "Target navigation goal"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("output_goal", "In-bounds clamped goal"),
      BT::OutputPort<bool>("goal_clamped", "True when input_goal was clamped to SLAM frontier"),
      BT::InputPort<std::string>(
        "costmap_topic", "global_costmap/costmap_raw", "Raw Nav2 global costmap topic"),
      BT::InputPort<std::string>(
        "robot_base_frame", "gimbal_yaw_fake", "Robot base frame in TF"),
      BT::InputPort<double>("inset", 0.25, "Inset margin (m) inside global_costmap bounds"),
      BT::InputPort<double>(
        "frontier_reached_tol", 0.35, "Fail cleanly if robot is already at frontier while goal OOB"),
      BT::InputPort<double>("max_costmap_age_sec", 2.0, "Maximum age (s) of global costmap"),
      BT::InputPort<double>(
        "snap_search_radius", 3.0,
        "Detour search radius (m) when clamped frontier cell is occupied"),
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
  double snap_search_radius_{3.0};
};

/// Re-ticks its navigation subtree while `goal_clamped` stays true so reaching an intermediate
/// SLAM frontier triggers immediate re-planning toward the preserved original `{goal}`.
class RepeatWhileGoalClampedDecorator : public BT::DecoratorNode
{
public:
  RepeatWhileGoalClampedDecorator(
    const std::string & name, const BT::NodeConfiguration & conf)
  : BT::DecoratorNode(name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    try {
      tf_buffer_ = config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer");
    } catch (const std::exception &) {
      tf_buffer_.reset();
    }

    getInput("global_frame", global_frame_);
    getInput("robot_base_frame", robot_base_frame_);
    getInput("settle_sec", settle_sec_);
    getInput("max_frontier_hops", max_frontier_hops_);
    getInput("min_hop_progress", min_hop_progress_m_);
    getInput("max_stalled_hops", max_stalled_hops_);
  }

  RepeatWhileGoalClampedDecorator() = delete;

  BT::NodeStatus tick() override
  {
    if (waiting_) {
      if ((node_->now() - wait_start_time_).seconds() < settle_sec_) {
        return BT::NodeStatus::RUNNING;
      }
      waiting_ = false;
    }

    const BT::NodeStatus st = child_node_->executeTick();
    if (st == BT::NodeStatus::RUNNING) {
      return BT::NodeStatus::RUNNING;
    }
    if (st == BT::NodeStatus::FAILURE) {
      resetState();
      return BT::NodeStatus::FAILURE;
    }

    bool clamped = false;
    getInput("goal_clamped", clamped);
    if (!clamped) {
      resetState();
      return BT::NodeStatus::SUCCESS;
    }

    // Halt child (including RateController) so the next tick immediately re-clamps and replans.
    haltChild();

    if (tf_buffer_ && !global_frame_.empty() && !robot_base_frame_.empty()) {
      try {
        const auto tf_r = tf_buffer_->lookupTransform(
          global_frame_, robot_base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
        const Point2D cur{tf_r.transform.translation.x, tf_r.transform.translation.y};
        if (has_last_hop_pose_) {
          const double moved = std::hypot(cur.x - last_hop_pose_.x, cur.y - last_hop_pose_.y);
          if (moved < min_hop_progress_m_) {
            ++stalled_hops_;
          } else {
            stalled_hops_ = 0;
          }
        }
        last_hop_pose_ = cur;
        has_last_hop_pose_ = true;
      } catch (const tf2::TransformException &) {
      }
    }

    ++total_hops_;
    if (total_hops_ > max_frontier_hops_ || stalled_hops_ >= max_stalled_hops_) {
      RCLCPP_WARN(
        node_->get_logger(),
        "RepeatWhileGoalClamped: aborting frontier chase (hop %d/%d, stalled %d/%d).",
        total_hops_, max_frontier_hops_, stalled_hops_, max_stalled_hops_);
      resetState();
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_INFO(
      node_->get_logger(),
      "RepeatWhileGoalClamped: intermediate frontier reached (hop %d/%d, stalled %d/%d); "
      "waiting %.2fs for SLAM expansion.",
      total_hops_, max_frontier_hops_, stalled_hops_, max_stalled_hops_, settle_sec_);
    waiting_ = true;
    wait_start_time_ = node_->now();
    return BT::NodeStatus::RUNNING;
  }

  void halt() override
  {
    resetState();
    BT::DecoratorNode::halt();
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<bool>("goal_clamped", false, "True while goal is clamped to SLAM frontier"),
      BT::InputPort<std::string>(
        "global_frame", "map", "Global frame for frontier hop progress check"),
      BT::InputPort<std::string>("robot_base_frame", "gimbal_yaw_fake", "Robot base frame"),
      BT::InputPort<double>(
        "settle_sec", 0.30, "Wait (s) at frontier for SLAM/costmap expansion before re-planning"),
      BT::InputPort<int>(
        "max_frontier_hops", 25, "Max frontier-chase re-plan hops before failing"),
      BT::InputPort<double>(
        "min_hop_progress", 0.20, "Minimum robot travel (m) between consecutive frontier hops"),
      BT::InputPort<int>(
        "max_stalled_hops", 2, "Fail after this many consecutive zero-progress frontier hops"),
    };
  }

private:
  void resetState()
  {
    waiting_ = false;
    total_hops_ = 0;
    stalled_hops_ = 0;
    has_last_hop_pose_ = false;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  std::string global_frame_{"map"};
  std::string robot_base_frame_{"gimbal_yaw_fake"};
  double settle_sec_{0.30};
  int max_frontier_hops_{25};
  double min_hop_progress_m_{0.20};
  int max_stalled_hops_{2};

  bool waiting_{false};
  rclcpp::Time wait_start_time_{0, 0, RCL_ROS_TIME};
  int total_hops_{0};
  int stalled_hops_{0};
  bool has_last_hop_pose_{false};
  Point2D last_hop_pose_{0.0, 0.0};
};

}  // namespace tunnel_align

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<tunnel_align::ClampGoalToCostmapAction>("ClampGoalToCostmap");
  factory.registerNodeType<tunnel_align::RepeatWhileGoalClampedDecorator>(
    "RepeatWhileGoalClamped");
}
