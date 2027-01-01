// Copyright 2024 Polaris Xia
// Copyright 2025 Lihan Chen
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

#ifndef PB_NAV2_PLUGINS__BEHAVIORS__BACK_UP_FREE_SPACE_HPP_
#define PB_NAV2_PLUGINS__BEHAVIORS__BACK_UP_FREE_SPACE_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav2_behaviors/plugins/drive_on_heading.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using BackUpAction = nav2_msgs::action::BackUp;

namespace pb_nav2_behaviors
{

/**
 * @class pb_nav2_behaviors::BackUpFreeSpace
 * @brief An enhanced back_up action that move toward free space
 */
class BackUpFreeSpace : public nav2_behaviors::DriveOnHeading<nav2_msgs::action::BackUp>
{
public:
  BackUpFreeSpace() = default;

  /**
   * @brief Configuration of behavior action
   */
  void onConfigure() override;

  /**
   * @brief Cleanup server on lifecycle transition
   */
  void onCleanup() override;

  /**
   * @brief Initialization to run behavior
   * @param command Goal to execute
   * @return Status of behavior
   */
  nav2_behaviors::Status onRun(const std::shared_ptr<const BackUpAction::Goal> command) override;

  /**
   * @brief Loop function to run behavior
   * @return Status of behavior
   */
  nav2_behaviors::Status onCycleUpdate() override;

protected:
  /**
   * @brief Gather free points within a specified radius from the center in the costmap.
   *
   * This function iterates through the costmap and collects points that are free (costmap value is 0)
   * and within the specified radius from the given center coordinates (center_x, center_y).
   *
   * @param costmap The costmap to search for free points.
   * @param center_x The x-coordinate of the center point.
   * @param center_y The y-coordinate of the center point.
   * @param radius The radius within which to gather free points.
   * @return A vector of points that are free and within the specified radius.
   */
  std::vector<geometry_msgs::msg::Point> gatherFreePoints(
    const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius);

  struct DirectionResult
  {
    bool found{false};
    float angle{0.0f};
    float escape_distance{0.0f};
    float safe_distance{0.0f};
    float arc_start{0.0f};
    float arc_end{0.0f};
  };

  bool isOmniPathCollisionFree(double distance_traveled, const geometry_msgs::msg::Pose2D & pose);
  bool isUnsafePostureOrTunnel(std::string & reason);

  DirectionResult findBestDirectionDetailed(
    const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float start_angle,
    float end_angle, float radius, float angle_increment);

  float findBestDirection(
    const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float start_angle,
    float end_angle, float radius, float angle_increment);

  void visualize(
    geometry_msgs::msg::Pose2D pose, float radius, float first_safe_angle, float last_unsafe_angle);

  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr costmap_client_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr lifter_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr tunnel_align_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr tunnel_ahead_hint_sub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>>
    marker_pub_;
  double twist_x_{0.0}, twist_y_{0.0};
  double best_world_angle_{0.0};
  double backup_speed_{0.0};
  double escape_distance_{0.0};
  rclcpp::Time run_start_time_{0, 0, RCL_ROS_TIME};

  std::mutex state_mutex_;
  bool has_lifter_state_{false};
  int lifter_pos_{0};
  int lifter_is_transformable_{1};
  rclcpp::Time last_lifter_stamp_{0, 0, RCL_ROS_TIME};
  bool has_tunnel_align_{false};
  bool tunnel_align_active_{false};
  rclcpp::Time last_tunnel_align_stamp_{0, 0, RCL_ROS_TIME};
  bool has_tunnel_hint_{false};
  bool tunnel_hint_active_{false};
  rclcpp::Time last_tunnel_hint_stamp_{0, 0, RCL_ROS_TIME};

  // parameters
  std::string service_name_;
  std::string lifter_state_topic_{"lifter_state"};
  std::string tunnel_align_topic_{"tunnel_align"};
  std::string tunnel_ahead_hint_topic_{"tunnel_ahead_hint"};
  bool require_top_posture_{false};
  bool skip_when_already_clear_{false};
  int clear_cost_threshold_{180};
  double max_radius_{1.0};
  double min_clearance_radius_{0.35};
  double max_escape_blind_distance_{0.35};
  double stall_timeout_sec_{0.65};
  bool visualize_{false};
};

}  // namespace pb_nav2_behaviors

#endif  // PB_NAV2_PLUGINS__BEHAVIORS__BACK_UP_FREE_SPACE_HPP_
