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

#ifndef FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_
#define FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "message_filters/synchronizer.h"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace fake_vel_transform
{
class FakeVelTransform : public rclcpp::Node
{
public:
  explicit FakeVelTransform(const rclcpp::NodeOptions & options);

private:
  void syncCallback(
    const nav_msgs::msg::Odometry::ConstSharedPtr & odom,
    const nav_msgs::msg::Path::ConstSharedPtr & local_plan);
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr & msg);
  void localPlanCallback(const nav_msgs::msg::Path::ConstSharedPtr & msg);
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void cmdSpinCallback(example_interfaces::msg::Float32::SharedPtr msg);
  void overrideActiveCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void overrideCmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void alignWzActiveCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void alignWzCallback(const example_interfaces::msg::Float32::SharedPtr msg);
  void tunnelAlignCallback(const geometry_msgs::msg::Vector3::ConstSharedPtr & msg);
  void publishTransform();
  void sendFakeBaseTf(double angle_snapshot, const rclcpp::Time & stamp);
  double liveRobotBaseAngleLocked(double actuator_lead_sec = 0.0);
  bool isControllerFreshLocked(const rclcpp::Time & now_time, double timeout_sec) const;
  bool isControllerActiveLocked(const rclcpp::Time & now_time) const;
  bool isMotionCommandActiveLocked(const rclcpp::Time & now_time) const;
  bool isTunnelAlignActiveLocked(const rclcpp::Time & now_time) const;
  geometry_msgs::msg::Twist transformVelocity(
    const geometry_msgs::msg::Twist & twist, float yaw_diff, bool use_spin_speed) const;
  void publishActiveCommandLocked();

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr cmd_spin_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr override_active_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr override_cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr align_wz_active_sub_;
  rclcpp::Subscription<example_interfaces::msg::Float32>::SharedPtr align_wz_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr tunnel_align_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr direct_odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr direct_local_plan_sub_;

  message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_filter_;
  message_filters::Subscriber<nav_msgs::msg::Path> local_plan_sub_filter_;
  using SyncPolicy =
    message_filters::sync_policies::ApproximateTime<nav_msgs::msg::Odometry, nav_msgs::msg::Path>;
  std::unique_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_chassis_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr timer_;

  std::string robot_base_frame_;
  std::string fake_robot_base_frame_;
  std::string odom_topic_;
  std::string local_plan_topic_;
  std::string cmd_spin_topic_;
  std::string input_cmd_vel_topic_;
  std::string output_cmd_vel_topic_;
  std::string override_active_topic_;
  std::string override_cmd_vel_topic_;
  std::string align_wz_active_topic_;
  std::string align_wz_topic_;
  std::string tunnel_align_topic_;
  float spin_speed_{0.0f};
  double override_timeout_sec_{0.5};
  double spin_latency_lead_sec_{0.0};
  bool publish_cmd_vel_on_receive_{true};

  std::mutex cmd_vel_mutex_;
  geometry_msgs::msg::Twist::SharedPtr latest_cmd_vel_;
  geometry_msgs::msg::Twist override_cmd_vel_;
  bool override_active_{false};
  bool align_wz_active_{false};
  float align_wz_{0.0f};
  bool tunnel_align_active_{false};
  rclcpp::Time last_override_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_align_wz_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_tunnel_align_time_{0, 0, RCL_ROS_TIME};
  double current_robot_base_angle_{0.0};
  double current_robot_base_wz_{0.0};
  rclcpp::Time last_odom_stamp_{0, 0, RCL_ROS_TIME};
  bool has_odom_{false};
  bool has_controller_activate_{false};
  rclcpp::Time last_controller_activate_time_{0, 0, RCL_ROS_TIME};
  bool has_recent_cmd_vel_{false};
  rclcpp::Time last_cmd_vel_time_{0, 0, RCL_ROS_TIME};
  bool has_last_tf_stamp_{false};
  rclcpp::Time last_tf_stamp_{0, 0, RCL_ROS_TIME};
};

}  // namespace fake_vel_transform

#endif  // FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_
