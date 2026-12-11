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

#include "loam_interface/loam_interface.hpp"

#include "loam_interface/fast_cloud_transform.hpp"
#include "loam_interface/spin_immune_anchor.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace loam_interface
{

LoamInterfaceNode::LoamInterfaceNode(const rclcpp::NodeOptions & options)
: Node("loam_interface", options)
{
  this->declare_parameter<std::string>("state_estimation_topic", "");
  this->declare_parameter<std::string>("fast_state_estimation_topic", "aft_mapped_fast");
  this->declare_parameter<std::string>("registered_scan_topic", "");
  this->declare_parameter<std::string>("static_scan_topic", "cloud_registered_static");
  this->declare_parameter<std::string>("dynamic_scan_topic", "cloud_registered_dynamic");
  this->declare_parameter<std::string>("odom_frame", "odom");
  this->declare_parameter<std::string>("base_frame", "");
  this->declare_parameter<std::string>("robot_base_frame", "");
  this->declare_parameter<std::string>("lidar_frame", "");

  this->get_parameter("state_estimation_topic", state_estimation_topic_);
  this->get_parameter("fast_state_estimation_topic", fast_state_estimation_topic_);
  this->get_parameter("registered_scan_topic", registered_scan_topic_);
  this->get_parameter("static_scan_topic", static_scan_topic_);
  this->get_parameter("dynamic_scan_topic", dynamic_scan_topic_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);

  base_frame_to_lidar_initialized_ = false;
  tf_odom_to_lidar_odom_.setIdentity();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  // tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  pcd_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("registered_scan", 5);
  static_pcd_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("registered_scan_static", 5);
  dynamic_pcd_pub_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>("registered_scan_dynamic", 5);
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("lidar_odometry", 5);
  fast_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("lidar_odometry_fast", 10);

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    registered_scan_topic_, 5,
    std::bind(&LoamInterfaceNode::pointCloudCallback, this, std::placeholders::_1));
  if (!static_scan_topic_.empty()) {
    static_pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      static_scan_topic_, 5,
      std::bind(&LoamInterfaceNode::staticPointCloudCallback, this, std::placeholders::_1));
  }
  if (!dynamic_scan_topic_.empty()) {
    dynamic_pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      dynamic_scan_topic_, 5,
      std::bind(&LoamInterfaceNode::dynamicPointCloudCallback, this, std::placeholders::_1));
  }
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    state_estimation_topic_, 5,
    std::bind(&LoamInterfaceNode::odometryCallback, this, std::placeholders::_1));
  if (!fast_state_estimation_topic_.empty()) {
    fast_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      fast_state_estimation_topic_, 10,
      std::bind(&LoamInterfaceNode::fastOdometryCallback, this, std::placeholders::_1));
  }
}

void LoamInterfaceNode::pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!base_frame_to_lidar_initialized_ || !pcd_pub_ || pcd_pub_->get_subscription_count() == 0) {
    return;
  }
  // NOTE: Input point cloud message is based on the `lidar_odom`
  // Here we transform it to the REAL `odom` frame and publish via unique_ptr for zero-copy IPC.
  auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
  fastTransformPointCloud2(odom_frame_, tf_odom_to_lidar_odom_, *msg, *out);
  pcd_pub_->publish(std::move(out));
}

void LoamInterfaceNode::staticPointCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (
    !base_frame_to_lidar_initialized_ || !static_pcd_pub_ ||
    static_pcd_pub_->get_subscription_count() == 0)
  {
    return;
  }
  auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
  fastTransformPointCloud2(odom_frame_, tf_odom_to_lidar_odom_, *msg, *out);
  static_pcd_pub_->publish(std::move(out));
}

void LoamInterfaceNode::dynamicPointCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (
    !base_frame_to_lidar_initialized_ || !dynamic_pcd_pub_ ||
    dynamic_pcd_pub_->get_subscription_count() == 0)
  {
    return;
  }
  auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
  fastTransformPointCloud2(odom_frame_, tf_odom_to_lidar_odom_, *msg, *out);
  dynamic_pcd_pub_->publish(std::move(out));
}

void LoamInterfaceNode::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  // NOTE: Input odometry message is based on the `lidar_odom`
  // Here we transform it to the `odom` frame
  if (!base_frame_to_lidar_initialized_) {
    try {
      tf2::Transform tf_base_frame_to_lidar;
      if (!robot_base_frame_.empty() && robot_base_frame_ != base_frame_) {
        auto tf_b_g_msg = tf_buffer_->lookupTransform(
          base_frame_, robot_base_frame_, msg->header.stamp, rclcpp::Duration::from_seconds(0.5));
        auto tf_g_l_msg = tf_buffer_->lookupTransform(
          robot_base_frame_, lidar_frame_, msg->header.stamp, rclcpp::Duration::from_seconds(0.5));
        tf2::Transform tf_b_g;
        tf2::Transform tf_g_l;
        tf2::fromMsg(tf_b_g_msg.transform, tf_b_g);
        tf2::fromMsg(tf_g_l_msg.transform, tf_g_l);
        tf_base_frame_to_lidar = composeSpinImmuneBaseToLidar(tf_b_g, tf_g_l);
      } else {
        auto tf_stamped = tf_buffer_->lookupTransform(
          base_frame_, lidar_frame_, msg->header.stamp, rclcpp::Duration::from_seconds(0.5));
        tf2::fromMsg(tf_stamped.transform, tf_base_frame_to_lidar);
      }

      // Capture point_lio's first lidar pose (= rot_init from gravity alignment).
      // Without this, when point_lio is gravity-aligned (gravity = [0,0,-9.81] in YAML),
      // the lidar's initial orientation in point_lio's world is rot_init, not identity.
      // We need to subtract this off so that downstream odom frame is anchored at base
      // exactly as URDF specifies, regardless of how the IMU/lidar is mounted.
      tf2::Transform tf_lidar_init;
      tf2::fromMsg(msg->pose.pose, tf_lidar_init);

      tf_odom_to_lidar_odom_ = tf_base_frame_to_lidar * tf_lidar_init.inverse();
      base_frame_to_lidar_initialized_ = true;

      const auto & orig = tf_base_frame_to_lidar.getOrigin();
      double r = 0.0, p = 0.0, y = 0.0;
      tf2::Matrix3x3(tf_base_frame_to_lidar.getRotation()).getRPY(r, p, y);
      RCLCPP_INFO(
        this->get_logger(),
        "Initialized odom anchor (%s -> %s%s): t=(%.4f, %.4f, %.4f) rpy=(%.4f, %.4f, %.4f)",
        base_frame_.c_str(), lidar_frame_.c_str(),
        (!robot_base_frame_.empty() && robot_base_frame_ != base_frame_)
          ? (" via spin-immune " + robot_base_frame_).c_str()
          : "",
        orig.x(), orig.y(), orig.z(), r, p, y);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
      return;
    }
  }

  publishTransformedOdometry(*msg, odom_pub_);
}

void LoamInterfaceNode::fastOdometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  if (
    !base_frame_to_lidar_initialized_ || !fast_odom_pub_ ||
    fast_odom_pub_->get_subscription_count() == 0)
  {
    return;
  }
  publishTransformedOdometry(*msg, fast_odom_pub_);
}

void LoamInterfaceNode::publishTransformedOdometry(
  const nav_msgs::msg::Odometry & msg,
  const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pub)
{
  // Transform the odometry_msg (based lidar_odom) to the odom frame
  tf2::Transform tf_lidar_odom_to_lidar;
  tf2::fromMsg(msg.pose.pose, tf_lidar_odom_to_lidar);
  tf2::Transform tf_odom_to_lidar = tf_odom_to_lidar_odom_ * tf_lidar_odom_to_lidar;

  auto out = std::make_unique<nav_msgs::msg::Odometry>();
  out->header.stamp = msg.header.stamp;
  out->header.frame_id = odom_frame_;
  out->child_frame_id = lidar_frame_;

  const auto & origin = tf_odom_to_lidar.getOrigin();
  out->pose.pose.position.x = origin.x();
  out->pose.pose.position.y = origin.y();
  out->pose.pose.position.z = origin.z();
  out->pose.pose.orientation = tf2::toMsg(tf_odom_to_lidar.getRotation());
  // Body-frame twist is invariant under rigid parent world frame change (camera_init -> odom)
  out->twist = msg.twist;

  pub->publish(std::move(out));

  // // Publish TF: odom -> base_footprint
  // geometry_msgs::msg::TransformStamped tf_msg;
  // tf_msg.header.stamp = msg->header.stamp;
  // tf_msg.header.frame_id = odom_frame_;
  // tf_msg.child_frame_id = base_frame_;

  // // Transform from odom to base_frame (lidar to base already stored in tf_odom_to_lidar_odom_)
  // tf2::Transform tf_odom_to_base = tf_odom_to_lidar * tf_odom_to_lidar_odom_.inverse();

  // const auto & base_origin = tf_odom_to_base.getOrigin();
  // tf_msg.transform.translation.x = base_origin.x();
  // tf_msg.transform.translation.y = base_origin.y();
  // tf_msg.transform.translation.z = base_origin.z();
  // tf_msg.transform.rotation = tf2::toMsg(tf_odom_to_base.getRotation());

  // tf_broadcaster_->sendTransform(tf_msg);
}

}  // namespace loam_interface

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(loam_interface::LoamInterfaceNode)
