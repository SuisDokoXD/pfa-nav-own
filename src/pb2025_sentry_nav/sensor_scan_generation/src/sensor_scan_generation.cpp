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

#include "sensor_scan_generation/sensor_scan_generation.hpp"

#include <cmath>

#include "pcl_ros/transforms.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sensor_scan_generation
{

SensorScanGenerationNode::SensorScanGenerationNode(const rclcpp::NodeOptions & options)
: Node("sensor_scan_generation", options)
{
  this->declare_parameter<std::string>("lidar_frame", "");
  this->declare_parameter<std::string>("base_frame", "");
  this->declare_parameter<std::string>("robot_base_frame", "");
  this->declare_parameter<std::string>("fast_odom_topic", "lidar_odometry_fast");
  this->declare_parameter<bool>("force_2d_mode", false);

  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("fast_odom_topic", fast_odom_topic_);
  this->get_parameter("force_2d_mode", force_2d_mode_);

  if (force_2d_mode_) {
    RCLCPP_INFO(this->get_logger(), "2D mode enabled: z, roll, pitch will be forced to 0");
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  pub_laser_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("sensor_scan", 2);
  pub_chassis_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry", 10);

  // Drive odom->base_footprint TF and /odometry from 50 Hz IMU-propagated lidar_odometry_fast
  // when active (falling back seamlessly to 10 Hz lidar_odometry if unavailable/timed out).
  // Lazy-gate sensor_scan transform so zero CPU/bandwidth is spent when unsubscribed.
  odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "lidar_odometry", 5,
    std::bind(&SensorScanGenerationNode::odometryHandler, this, std::placeholders::_1));
  if (!fast_odom_topic_.empty()) {
    fast_odometry_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      fast_odom_topic_, 10,
      std::bind(&SensorScanGenerationNode::fastOdometryHandler, this, std::placeholders::_1));
  }
  laser_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "registered_scan", 5,
    std::bind(&SensorScanGenerationNode::laserCloudHandler, this, std::placeholders::_1));
}

void SensorScanGenerationNode::odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  tf2::Transform tf_odom_to_lidar;
  tf2::fromMsg(msg->pose.pose, tf_odom_to_lidar);
  bool fast_active = false;
  {
    std::lock_guard<std::mutex> lock(odom_mtx_);
    latest_tf_odom_to_lidar_ = tf_odom_to_lidar;
    has_latest_odom_ = true;
    if (has_fast_odom_) {
      const double age =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - last_fast_odom_steady_)
          .count();
      fast_active = (age < 0.15);
    }
  }
  if (!fast_active) {
    processOdometry(msg, false);
  }
}

void SensorScanGenerationNode::fastOdometryHandler(
  const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(odom_mtx_);
    has_fast_odom_ = true;
    last_fast_odom_steady_ = std::chrono::steady_clock::now();
  }
  processOdometry(msg, true);
}

void SensorScanGenerationNode::processOdometry(
  const nav_msgs::msg::Odometry::ConstSharedPtr & msg, bool is_fast)
{
  const rclcpp::Time stamp(msg->header.stamp);
  if (has_prev_odom_) {
    const double dt_check = (stamp - prev_odom_stamp_).seconds();
    if (dt_check <= 1e-4 && dt_check > -0.5) {
      // Skip duplicate or slightly older timestamp when handing off between 50 Hz and 10 Hz odom
      return;
    }
  }

  tf2::Transform tf_odom_to_lidar;
  tf2::fromMsg(msg->pose.pose, tf_odom_to_lidar);

  tf_lidar_to_robot_base_ = getTransform(lidar_frame_, robot_base_frame_, stamp, is_fast);
  const tf2::Transform tf_lidar_to_chassis = getTransform(lidar_frame_, base_frame_, stamp, is_fast);

  const tf2::Transform tf_odom_to_chassis = tf_odom_to_lidar * tf_lidar_to_chassis;
  const tf2::Transform tf_odom_to_robot_base = tf_odom_to_lidar * tf_lidar_to_robot_base_;

  publishTransform(tf_odom_to_chassis, msg->header.frame_id, base_frame_, stamp);
  publishOdometry(tf_odom_to_robot_base, msg->header.frame_id, robot_base_frame_, stamp);
}

void SensorScanGenerationNode::laserCloudHandler(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr pcd_msg)
{
  if (!pub_laser_cloud_ || pub_laser_cloud_->get_subscription_count() == 0) {
    return;
  }

  tf2::Transform tf_odom_to_lidar;
  {
    std::lock_guard<std::mutex> lock(odom_mtx_);
    if (!has_latest_odom_) {
      return;
    }
    tf_odom_to_lidar = latest_tf_odom_to_lidar_;
  }

  auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
  pcl_ros::transformPointCloud(lidar_frame_, tf_odom_to_lidar.inverse(), *pcd_msg, *out);
  pub_laser_cloud_->publish(std::move(out));
}

tf2::Transform SensorScanGenerationNode::getTransform(
  const std::string & target_frame, const std::string & source_frame, const rclcpp::Time & time,
  bool fast_nonblocking)
{
  if (fast_nonblocking) {
    try {
      if (tf_buffer_->canTransform(target_frame, source_frame, time)) {
        auto tf_exact = tf_buffer_->lookupTransform(target_frame, source_frame, time);
        tf2::Transform transform;
        tf2::fromMsg(tf_exact.transform, transform);
        return transform;
      }
      auto latest = tf_buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero);
      tf2::Transform transform;
      tf2::fromMsg(latest.transform, transform);
      return transform;
    } catch (const tf2::TransformException &) {
      return tf2::Transform::getIdentity();
    }
  }
  try {
    auto transform_stamped = tf_buffer_->lookupTransform(
      target_frame, source_frame, time, rclcpp::Duration::from_seconds(0.5));
    tf2::Transform transform;
    tf2::fromMsg(transform_stamped.transform, transform);
    return transform;
  } catch (tf2::TransformException & ex) {
    try {
      auto latest = tf_buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero, tf2::durationFromSec(0.05));
      tf2::Transform transform;
      tf2::fromMsg(latest.transform, transform);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Exact TF lookup (%s->%s) failed (%s); falling back to latest TF.",
        target_frame.c_str(), source_frame.c_str(), ex.what());
      return transform;
    } catch (tf2::TransformException &) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "TF lookup failed: %s. Returning identity.", ex.what());
      return tf2::Transform::getIdentity();
    }
  }
}

tf2::Transform SensorScanGenerationNode::flatten2D(const tf2::Transform & transform)
{
  // Extract yaw only (ignore roll and pitch)
  tf2::Matrix3x3 mat(transform.getRotation());
  double roll, pitch, yaw;
  mat.getRPY(roll, pitch, yaw);

  // Create new transform with z=0, roll=0, pitch=0
  tf2::Transform flat;
  flat.setOrigin(tf2::Vector3(transform.getOrigin().x(), transform.getOrigin().y(), 0.0));
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  flat.setRotation(q);

  return flat;
}

void SensorScanGenerationNode::publishTransform(
  const tf2::Transform & transform, const std::string & parent_frame,
  const std::string & child_frame, const rclcpp::Time & stamp)
{
  tf2::Transform tf_out = force_2d_mode_ ? flatten2D(transform) : transform;

  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header.stamp = stamp;
  transform_msg.header.frame_id = parent_frame;
  transform_msg.child_frame_id = child_frame;
  transform_msg.transform = tf2::toMsg(tf_out);
  br_->sendTransform(transform_msg);
}

void SensorScanGenerationNode::publishOdometry(
  const tf2::Transform & transform, std::string parent_frame, const std::string & child_frame,
  const rclcpp::Time & stamp)
{
  tf2::Transform tf_out = force_2d_mode_ ? flatten2D(transform) : transform;

  auto out = std::make_unique<nav_msgs::msg::Odometry>();
  out->header.stamp = stamp;
  out->header.frame_id = parent_frame;
  out->child_frame_id = child_frame;

  const auto & origin = tf_out.getOrigin();
  out->pose.pose.position.x = origin.x();
  out->pose.pose.position.y = origin.y();
  out->pose.pose.position.z = origin.z();
  out->pose.pose.orientation = tf2::toMsg(tf_out.getRotation());

  if (has_prev_odom_) {
    const double dt = (stamp - prev_odom_stamp_).seconds();
    if (dt > 1e-4 && dt < 1.0) {
      // ROS nav_msgs/Odometry (REP-105) specifies twist in child_frame_id (body) frame.
      const tf2::Vector3 world_linear_vel =
        (tf_out.getOrigin() - prev_odom_tf_.getOrigin()) / dt;
      const tf2::Quaternion q_curr = tf_out.getRotation().normalized();
      const tf2::Quaternion q_prev = prev_odom_tf_.getRotation().normalized();
      const tf2::Vector3 body_linear_vel = tf2::quatRotate(q_curr.inverse(), world_linear_vel);

      // Body-frame shortest-arc angular velocity: R_prev^T * R_curr = exp([w_body]_x * dt).
      tf2::Quaternion q_rel = (q_prev.inverse() * q_curr).normalized();
      if (q_rel.w() < 0.0) {
        q_rel.setValue(-q_rel.x(), -q_rel.y(), -q_rel.z(), -q_rel.w());
      }
      const double sin_half = std::hypot(q_rel.x(), std::hypot(q_rel.y(), q_rel.z()));
      tf2::Vector3 body_angular_vel(0.0, 0.0, 0.0);
      if (sin_half > 1e-9) {
        const double angle = 2.0 * std::atan2(sin_half, q_rel.w());
        const double scale = angle / (sin_half * dt);
        body_angular_vel = tf2::Vector3(q_rel.x() * scale, q_rel.y() * scale, q_rel.z() * scale);
      }

      if (dt < 0.05 && has_filt_twist_) {
        constexpr double kAlpha = 0.55;
        filt_body_lin_vel_ =
          filt_body_lin_vel_ * (1.0 - kAlpha) + body_linear_vel * kAlpha;
        filt_body_ang_vel_ =
          filt_body_ang_vel_ * (1.0 - kAlpha) + body_angular_vel * kAlpha;
      } else {
        filt_body_lin_vel_ = body_linear_vel;
        filt_body_ang_vel_ = body_angular_vel;
        has_filt_twist_ = true;
      }

      out->twist.twist.linear.x = filt_body_lin_vel_.x();
      out->twist.twist.linear.y = filt_body_lin_vel_.y();
      out->twist.twist.linear.z = filt_body_lin_vel_.z();
      out->twist.twist.angular.x = filt_body_ang_vel_.x();
      out->twist.twist.angular.y = filt_body_ang_vel_.y();
      out->twist.twist.angular.z = filt_body_ang_vel_.z();
    } else if (dt < -0.5) {
      has_filt_twist_ = false;
    }
  }

  prev_odom_tf_ = tf_out;
  prev_odom_stamp_ = stamp;
  has_prev_odom_ = true;

  pub_chassis_odometry_->publish(std::move(out));
}

}  // namespace sensor_scan_generation

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_scan_generation::SensorScanGenerationNode)
