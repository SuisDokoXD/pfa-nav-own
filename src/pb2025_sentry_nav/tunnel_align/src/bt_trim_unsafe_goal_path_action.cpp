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
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tunnel_align/tunnel_geometry.hpp"

namespace tunnel_align
{

class TrimUnsafeGoalPathAction : public BT::SyncActionNode
{
public:
  TrimUnsafeGoalPathAction(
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

    std::string costmap_topic = "local_costmap/costmap_raw";
    std::string hint_topic = "tunnel_ahead_hint";
    getInput("costmap_topic", costmap_topic);
    getInput("hint_topic", hint_topic);
    getInput("max_costmap_age_sec", max_costmap_age_sec_);
    getInput("max_hint_age_sec", max_hint_age_sec_);

    int unsafe_cost = 253;
    getInput("unsafe_cost_threshold", unsafe_cost);
    trim_params_.unsafe_cost_threshold = static_cast<uint8_t>(std::clamp(unsafe_cost, 1, 254));
    getInput("end_check_window_m", trim_params_.end_check_window_m);
    getInput("max_trim_distance", trim_params_.max_trim_distance_m);
    getInput("safety_margin", trim_params_.safety_margin_m);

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

    if (!hint_topic.empty()) {
      hint_sub_ = node_->create_subscription<geometry_msgs::msg::Vector3Stamped>(
        hint_topic, rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
          std::lock_guard<std::mutex> lk(mtx_);
          last_hint_ = *msg;
          last_hint_recv_time_ = node_->now();
          has_hint_ = true;
        },
        sub_opt);
    }
  }

  TrimUnsafeGoalPathAction() = delete;

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();

    nav_msgs::msg::Path input_path;
    if (!getInput("input_path", input_path) || input_path.poses.size() < 2) {
      setOutput("output_path", input_path);
      return BT::NodeStatus::SUCCESS;
    }

    nav2_msgs::msg::Costmap costmap;
    bool costmap_valid = false;
    bool tunnel_hint_active = false;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      const auto now_t = node_->now();
      if (has_hint_ && (now_t - last_hint_recv_time_).seconds() <= max_hint_age_sec_ &&
          last_hint_.vector.z >= 0.5)
      {
        tunnel_hint_active = true;
      }
      if (has_costmap_ && (now_t - last_costmap_recv_time_).seconds() <= max_costmap_age_sec_ &&
          last_costmap_.metadata.resolution > 0.0f &&
          last_costmap_.metadata.size_x > 0 && last_costmap_.metadata.size_y > 0 &&
          last_costmap_.data.size() >=
            static_cast<size_t>(last_costmap_.metadata.size_x) *
            static_cast<size_t>(last_costmap_.metadata.size_y))
      {
        costmap = last_costmap_;
        costmap_valid = true;
      }
    }

    if (tunnel_hint_active || !costmap_valid) {
      setOutput("output_path", input_path);
      return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::msg::TransformStamped tf_path_to_cm;
    const bool need_tf =
      !input_path.header.frame_id.empty() && !costmap.header.frame_id.empty() &&
      input_path.header.frame_id != costmap.header.frame_id;
    if (need_tf) {
      if (!tf_buffer_) {
        setOutput("output_path", input_path);
        return BT::NodeStatus::SUCCESS;
      }
      try {
        tf_path_to_cm = tf_buffer_->lookupTransform(
          costmap.header.frame_id, input_path.header.frame_id, tf2::TimePointZero,
          tf2::durationFromSec(0.05));
      } catch (const tf2::TransformException &) {
        setOutput("output_path", input_path);
        return BT::NodeStatus::SUCCESS;
      }
    }

    std::vector<Point2D> path_pts;
    path_pts.reserve(input_path.poses.size());
    for (const auto & ps : input_path.poses) {
      geometry_msgs::msg::PoseStamped out = ps;
      if (need_tf) {
        tf2::doTransform(ps, out, tf_path_to_cm);
      }
      path_pts.push_back({out.pose.position.x, out.pose.position.y});
    }

    const double origin_x = costmap.metadata.origin.position.x;
    const double origin_y = costmap.metadata.origin.position.y;
    const double res = static_cast<double>(costmap.metadata.resolution);
    const int sx = static_cast<int>(costmap.metadata.size_x);
    const int sy = static_cast<int>(costmap.metadata.size_y);

    auto cost_query = [&](const Point2D & pt) -> std::optional<uint8_t> {
      const int gx = static_cast<int>(std::floor((pt.x - origin_x) / res));
      const int gy = static_cast<int>(std::floor((pt.y - origin_y) / res));
      if (gx < 0 || gy < 0 || gx >= sx || gy >= sy) {
        return std::nullopt;
      }
      return costmap.data[static_cast<size_t>(gy) * static_cast<size_t>(sx) + static_cast<size_t>(gx)];
    };

    const GoalTrimResult trim_res = trimUnsafeGoalTail(path_pts, cost_query, trim_params_);
    if (!trim_res.trimmed) {
      setOutput("output_path", input_path);
      return BT::NodeStatus::SUCCESS;
    }

    nav_msgs::msg::Path trimmed_path = input_path;
    trimmed_path.poses.resize(trim_res.new_size);
    if (trimmed_path.poses.size() == 1) {
      trimmed_path.poses.push_back(trimmed_path.poses.front());
    }
    setOutput("output_path", trimmed_path);

    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "TrimUnsafeGoalPath: goal fell inside local_costmap inscribed zone -> backed off %.2fm "
      "(%zu -> %zu poses).",
      trim_res.trimmed_dist_m, input_path.poses.size(), trimmed_path.poses.size());

    return BT::NodeStatus::SUCCESS;
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("input_path", "Global Nav2 path to sanitize"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path", "Sanitized path for FollowPath"),
      BT::InputPort<std::string>(
        "costmap_topic", "local_costmap/costmap_raw", "Raw Nav2 local costmap topic"),
      BT::InputPort<std::string>(
        "hint_topic", "tunnel_ahead_hint", "Tunnel ahead hint topic (skip trimming when active)"),
      BT::InputPort<int>(
        "unsafe_cost_threshold", 253, "Minimum raw Nav2 cost considered unsafe (253=INSCRIBED)"),
      BT::InputPort<double>(
        "end_check_window_m", 0.10, "Tip window (m) checked for unsafe goal placement"),
      BT::InputPort<double>(
        "max_trim_distance", 0.70, "Maximum unsafe tail length (m) eligible for automatic backoff"),
      BT::InputPort<double>(
        "safety_margin", 0.08, "Additional safe backoff distance (m) outside inscribed boundary"),
      BT::InputPort<double>(
        "max_costmap_age_sec", 1.0, "Maximum age (s) of local costmap message"),
      BT::InputPort<double>(
        "max_hint_age_sec", 0.5, "Maximum age (s) of tunnel_ahead_hint message"),
    };
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;

  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr hint_sub_;

  std::mutex mtx_;
  nav2_msgs::msg::Costmap last_costmap_;
  rclcpp::Time last_costmap_recv_time_{0, 0, RCL_ROS_TIME};
  bool has_costmap_{false};

  geometry_msgs::msg::Vector3Stamped last_hint_;
  rclcpp::Time last_hint_recv_time_{0, 0, RCL_ROS_TIME};
  bool has_hint_{false};

  GoalTrimParams trim_params_;
  double max_costmap_age_sec_{1.0};
  double max_hint_age_sec_{0.5};
};

}  // namespace tunnel_align

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<tunnel_align::TrimUnsafeGoalPathAction>("TrimUnsafeGoalPath");
}
