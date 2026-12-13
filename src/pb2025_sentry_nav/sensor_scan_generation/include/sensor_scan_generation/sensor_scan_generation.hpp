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

#ifndef SENSOR_SCAN_GENERATION__SENSOR_SCAN_GENERATION_HPP_
#define SENSOR_SCAN_GENERATION__SENSOR_SCAN_GENERATION_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace sensor_scan_generation
{

class SensorScanGenerationNode : public rclcpp::Node
{
public:
  explicit SensorScanGenerationNode(const rclcpp::NodeOptions & options);

private:
  void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void fastOdometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void processOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr & msg, bool is_fast);
  void laserCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  bool getTransform(
    const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & time,
    tf2::Transform & out, bool fast_nonblocking = false);

  void publishTransform(
    const tf2::Transform & transform, const std::string & parent_frame,
    const std::string & child_frame, const rclcpp::Time & stamp);

  void publishOdometry(
    const tf2::Transform & transform, std::string parent_frame, const std::string & child_frame,
    const rclcpp::Time & stamp, const nav_msgs::msg::Odometry & raw_msg,
    const tf2::Transform & tf_lidar_to_robot_base, bool use_rigid_twist);

  // Force transform to 2D plane (z=0, roll=0, pitch=0)
  tf2::Transform flatten2D(const tf2::Transform & transform);

  std::string lidar_frame_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string fast_odom_topic_;
  bool force_2d_mode_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> br_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_chassis_odometry_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr fast_odometry_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr laser_cloud_sub_;

  tf2::Transform tf_lidar_to_robot_base_;
  bool has_cached_lidar_to_robot_base_{false};
  tf2::Transform cached_lidar_to_robot_base_{tf2::Transform::getIdentity()};
  bool has_cached_lidar_to_chassis_{false};
  tf2::Transform cached_lidar_to_chassis_{tf2::Transform::getIdentity()};
  bool lidar_to_robot_base_is_static_{false};

  std::mutex odom_mtx_;
  bool has_latest_odom_{false};
  tf2::Transform latest_tf_odom_to_lidar_{tf2::Transform::getIdentity()};
  bool has_fast_odom_{false};
  rclcpp::Time last_fast_odom_ros_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point last_fast_odom_steady_;

  bool has_prev_odom_{false};
  tf2::Transform prev_odom_tf_{tf2::Transform::getIdentity()};
  rclcpp::Time prev_odom_stamp_{0, 0, RCL_ROS_TIME};
  bool has_filt_twist_{false};
  tf2::Vector3 filt_body_lin_vel_{0.0, 0.0, 0.0};
  tf2::Vector3 filt_body_ang_vel_{0.0, 0.0, 0.0};
};

}  // namespace sensor_scan_generation

#endif  // SENSOR_SCAN_GENERATION__SENSOR_SCAN_GENERATION_HPP_
