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

#include "pb_omni_pid_pursuit_controller/tunnel_perception_cache.hpp"

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_set>
#include <utility>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pb_omni_pid_pursuit_controller
{

using tunnel_align::Point2D;

void TunnelPerceptionCache::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
  const TunnelPerceptionConfig & config)
{
  cfg_ = config;
  clock_ = node->get_clock();
  logger_ = node->get_logger();
  tf_buffer_ = tf_buffer;
  imu_offset_filter_ = tunnel_align::CircularOffsetFilter(cfg_.imu_offset_filter_alpha);

  const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(5);

  if (!cfg_.wall_cloud_topic.empty()) {
    wall_cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      cfg_.wall_cloud_topic, sensor_qos,
      std::bind(&TunnelPerceptionCache::wallCloudCallback, this, std::placeholders::_1));
  }
  if (!cfg_.odom_topic.empty()) {
    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      cfg_.odom_topic, sensor_qos,
      std::bind(&TunnelPerceptionCache::odomCallback, this, std::placeholders::_1));
  }
  if (!cfg_.lidar_odom_topic.empty()) {
    lidar_odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      cfg_.lidar_odom_topic, sensor_qos,
      std::bind(&TunnelPerceptionCache::lidarOdomCallback, this, std::placeholders::_1));
  }
  if (!cfg_.lifter_state_topic.empty()) {
    lifter_state_sub_ = node->create_subscription<std_msgs::msg::Int32MultiArray>(
      cfg_.lifter_state_topic, 10,
      std::bind(&TunnelPerceptionCache::lifterStateCallback, this, std::placeholders::_1));
  }
  if (!cfg_.gimbal_state_topic.empty()) {
    gimbal_state_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
      cfg_.gimbal_state_topic, 10,
      std::bind(&TunnelPerceptionCache::gimbalStateCallback, this, std::placeholders::_1));
  }
  if (!cfg_.gimbal_rel_yaw_topic.empty()) {
    gimbal_rel_yaw_sub_ = node->create_subscription<std_msgs::msg::Float32>(
      cfg_.gimbal_rel_yaw_topic, 20,
      std::bind(&TunnelPerceptionCache::gimbalRelYawCallback, this, std::placeholders::_1));
  }
  if (!cfg_.low_clearance_map_topic.empty()) {
    low_clearance_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      cfg_.low_clearance_map_topic, 5,
      std::bind(&TunnelPerceptionCache::lowClearanceCallback, this, std::placeholders::_1));
  }
  if (!cfg_.tunnel_mask_topic.empty()) {
    tunnel_mask_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      cfg_.tunnel_mask_topic, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&TunnelPerceptionCache::tunnelMaskCallback, this, std::placeholders::_1));
  }
}

void TunnelPerceptionCache::reset()
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  wall_cloud_buffer_.clear();
  wall_points_odom_.clear();
  live_wall_points_odom_.clear();
  received_wall_cloud_ = false;
  imu_offset_filter_.reset();
}

void TunnelPerceptionCache::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  const double yaw = tf2::getYaw(msg->pose.pose.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double vx_b = msg->twist.twist.linear.x;
  const double vy_b = msg->twist.twist.linear.y;
  // Convert child-frame body twist into odom frame for lateral velocity damping.
  vx_odom_ = c * vx_b - s * vy_b;
  vy_odom_ = s * vx_b + c * vy_b;
  latest_odom_ = *msg;
  has_odom_ = true;
}

void TunnelPerceptionCache::lidarOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  const double z_off = (lifter_.pos == 1)
    ? cfg_.lidar_z_offset_low
    : ((lifter_.pos == 2)
       ? 0.5 * (cfg_.lidar_z_offset_high + cfg_.lidar_z_offset_low)
       : cfg_.lidar_z_offset_high);
  base_z_odom_ = msg->pose.pose.position.z - z_off;

  const auto & q = msg->pose.pose.orientation;
  const double qnorm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (qnorm2 > 1e-6) {
    const double inv_q = 1.0 / qnorm2;
    const double rxz = 2.0 * (q.x * q.z + q.w * q.y) * inv_q;
    const double ryz = 2.0 * (q.y * q.z - q.w * q.x) * inv_q;
    const double rzz = std::clamp(1.0 - 2.0 * (q.x * q.x + q.y * q.y) * inv_q, -1.0, 1.0);
    const double tilt = std::acos(std::abs(rzz));
    robot_tilt_rad_ = has_lidar_odom_ ? (0.75 * robot_tilt_rad_ + 0.25 * tilt) : tilt;
    robot_body_z_x_ = has_lidar_odom_ ? (0.75 * robot_body_z_x_ + 0.25 * rxz) : rxz;
    robot_body_z_y_ = has_lidar_odom_ ? (0.75 * robot_body_z_y_ + 0.25 * ryz) : ryz;
  }
  has_lidar_odom_ = true;
}

void TunnelPerceptionCache::lifterStateCallback(const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (msg->data.size() >= 4) {
    const int pos = msg->data[0];
    // Wire protocol encodes pos == 3 as unknown (LIFTER_WIRE_NO_CHANGE); never treat it as lowered.
    if (pos < 0 || pos > 2) {
      lifter_.valid = false;
      return;
    }
    lifter_.pos = pos;
    lifter_.stationary = (msg->data[1] != 0);
    lifter_.state_centi = msg->data[2];
    lifter_.yaw_aligned = (msg->data[3] != 0);
    lifter_.valid = true;
  }
}

void TunnelPerceptionCache::gimbalStateCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  gimbal_imu_yaw_rad_ = tf2::getYaw(msg->orientation);
  has_gimbal_imu_ = true;
}

void TunnelPerceptionCache::gimbalRelYawCallback(const std_msgs::msg::Float32::SharedPtr msg)
{
  if (!std::isfinite(msg->data)) {
    return;
  }
  std::lock_guard<std::mutex> lk(data_mtx_);
  gimbal_rel_yaw_rad_ = cfg_.gimbal_rel_yaw_sign * static_cast<double>(msg->data);
  if (clock_) {
    latest_gimbal_rel_yaw_stamp_ = clock_->now();
  }
  has_gimbal_rel_yaw_ = true;
}

void TunnelPerceptionCache::lowClearanceCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  latest_low_clearance_map_ = *msg;
  latest_lc_stamp_ = clock_->now();
  has_low_clearance_map_ =
    (!msg->data.empty() && msg->info.width > 0 && msg->info.height > 0 &&
     msg->info.resolution > 1e-6f);
}

void TunnelPerceptionCache::tunnelMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  latest_tunnel_mask_ = *msg;
  has_tunnel_mask_ =
    (!msg->data.empty() && msg->info.width > 0 && msg->info.height > 0 &&
     msg->info.resolution > 1e-6f);
  if (has_tunnel_mask_) {
    int painted = 0;
    for (const int8_t v : msg->data) {
      if (v >= 50) {
        ++painted;
      }
    }
    RCLCPP_INFO(
      logger_,
      "TunnelPerceptionCache loaded static tunnel_mask_map (%ux%u @ %.3fm, %d painted cells, frame=%s)",
      msg->info.width, msg->info.height, msg->info.resolution, painted,
      msg->header.frame_id.c_str());
  }
}

void TunnelPerceptionCache::wallCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  int x_off = -1, y_off = -1, z_off = -1, i_off = -1;
  for (const auto & f : msg->fields) {
    if (f.name == "x") {
      x_off = static_cast<int>(f.offset);
    } else if (f.name == "y") {
      y_off = static_cast<int>(f.offset);
    } else if (f.name == "z") {
      z_off = static_cast<int>(f.offset);
    } else if (f.name == "intensity") {
      i_off = static_cast<int>(f.offset);
    }
  }
  if (x_off < 0 || y_off < 0 || (!cfg_.wall_cloud_pre_filtered && z_off < 0)) {
    return;
  }

  const size_t n_pts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
  const size_t step = static_cast<size_t>(msg->point_step);
  if (step == 0 || msg->data.size() < n_pts * step) {
    return;
  }

  tf2::Transform tf_odom_to_src = tf2::Transform::getIdentity();
  const bool need_tf =
    (!msg->header.frame_id.empty() && msg->header.frame_id != cfg_.odom_frame);
  if (need_tf) {
    if (!tf_buffer_) {
      return;
    }
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        cfg_.odom_frame, msg->header.frame_id, tf2::TimePointZero, tf2::durationFromSec(0.02));
      tf2::fromMsg(tf_msg.transform, tf_odom_to_src);
    } catch (const tf2::TransformException &) {
      return;
    }
  }

  std::lock_guard<std::mutex> lk(data_mtx_);
  // Pause ingesting wall cloud during active 4-bar lifter vertical stroke.
  if (cfg_.enable_lifter_control && lifter_.valid && !lifter_.stationary) {
    return;
  }

  const double rx = has_odom_ ? latest_odom_.pose.pose.position.x : 0.0;
  const double ry = has_odom_ ? latest_odom_.pose.pose.position.y : 0.0;
  const double min_r2 = (cfg_.wall_self_filter_radius > 0.0)
    ? (cfg_.wall_self_filter_radius * cfg_.wall_self_filter_radius) : 0.0;
  const double max_r2 = (cfg_.wall_max_range > 0.0)
    ? (cfg_.wall_max_range * cfg_.wall_max_range) : 0.0;

  if (cfg_.wall_cloud_pre_filtered) {
    wall_points_odom_.clear();
    live_wall_points_odom_.clear();
    if (wall_points_odom_.capacity() < n_pts) {
      wall_points_odom_.reserve(n_pts + 16);
    }
    if (live_wall_points_odom_.capacity() < n_pts / 2) {
      live_wall_points_odom_.reserve(n_pts / 2 + 16);
    }
    const uint8_t * ptr = msg->data.data();
    for (size_t idx = 0; idx < n_pts; ++idx, ptr += step) {
      float x = 0.0f, y = 0.0f, z = 0.0f, inten = 2.0f;
      std::memcpy(&x, ptr + x_off, sizeof(float));
      std::memcpy(&y, ptr + y_off, sizeof(float));
      if (need_tf && z_off >= 0) {
        std::memcpy(&z, ptr + z_off, sizeof(float));
      }
      if (i_off >= 0) {
        std::memcpy(&inten, ptr + i_off, sizeof(float));
      }
      if (!std::isfinite(x) || !std::isfinite(y)) {
        continue;
      }
      double px = static_cast<double>(x);
      double py = static_cast<double>(y);
      if (need_tf) {
        const tf2::Vector3 po = tf_odom_to_src * tf2::Vector3(px, py, static_cast<double>(z));
        px = po.x();
        py = po.y();
      }
      const double dx = px - rx;
      const double dy = py - ry;
      const double r2 = dx * dx + dy * dy;
      if (r2 < min_r2 || (max_r2 > 0.0 && r2 > max_r2)) {
        continue;
      }
      wall_points_odom_.push_back({px, py});
      if (inten >= 1.5f) {
        live_wall_points_odom_.push_back({px, py});
      }
    }
    received_wall_cloud_ = true;
    return;
  }

  // Raw Z-band wall cloud fallback
  const double base_z = has_lidar_odom_ ? base_z_odom_ : 0.0;
  const double z_lo = base_z + cfg_.wall_z_min_rel;
  const double z_hi = base_z + cfg_.wall_z_max_rel;

  std::vector<Point2D> frame_pts;
  frame_pts.reserve(n_pts / 4 + 16);
  const uint8_t * ptr = msg->data.data();
  for (size_t idx = 0; idx < n_pts; ++idx, ptr += step) {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    std::memcpy(&x, ptr + x_off, sizeof(float));
    std::memcpy(&y, ptr + y_off, sizeof(float));
    std::memcpy(&z, ptr + z_off, sizeof(float));
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }
    double px = static_cast<double>(x);
    double py = static_cast<double>(y);
    double pz = static_cast<double>(z);
    if (need_tf) {
      const tf2::Vector3 po = tf_odom_to_src * tf2::Vector3(px, py, pz);
      px = po.x();
      py = po.y();
      pz = po.z();
    }
    if (pz < z_lo || pz > z_hi) {
      continue;
    }
    const double dx = px - rx;
    const double dy = py - ry;
    const double r2 = dx * dx + dy * dy;
    if (r2 < min_r2 || (max_r2 > 0.0 && r2 > max_r2)) {
      continue;
    }
    frame_pts.push_back({px, py});
  }

  const rclcpp::Time t_now = clock_->now();
  wall_cloud_buffer_.push_back({t_now, std::move(frame_pts)});
  while (
    !wall_cloud_buffer_.empty() &&
    (t_now - wall_cloud_buffer_.front().stamp).seconds() > cfg_.wall_cloud_decay_sec)
  {
    wall_cloud_buffer_.pop_front();
  }

  const double inv_res = 1.0 / std::max(cfg_.wall_voxel_size, 0.01);
  std::unordered_set<int64_t> seen;
  std::unordered_set<int64_t> seen_live;
  std::vector<Point2D> merged;
  std::vector<Point2D> merged_live;
  merged.reserve(1024);
  merged_live.reserve(256);
  for (const auto & frame : wall_cloud_buffer_) {
    const bool is_live = (t_now - frame.stamp).seconds() <= cfg_.front_obstacle_decay_sec;
    for (const auto & p : frame.points) {
      const int64_t ix = static_cast<int64_t>(std::floor(p.x * inv_res));
      const int64_t iy = static_cast<int64_t>(std::floor(p.y * inv_res));
      const int64_t key = (ix << 32) ^ (iy & 0xFFFFFFFFLL);
      if (seen.insert(key).second) {
        merged.push_back(p);
      }
      if (is_live && seen_live.insert(key).second) {
        merged_live.push_back(p);
      }
    }
  }
  wall_points_odom_ = std::move(merged);
  live_wall_points_odom_ = std::move(merged_live);
  received_wall_cloud_ = true;
}

void TunnelPerceptionCache::refreshMaskTransform()
{
  std::string mask_frame;
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    if (!has_tunnel_mask_) {
      has_mask_tf_ = false;
      return;
    }
    mask_frame = latest_tunnel_mask_.header.frame_id.empty()
      ? std::string("map") : latest_tunnel_mask_.header.frame_id;
  }

  tf2::Transform tf_m2o = tf2::Transform::getIdentity();
  bool ok = false;
  if (mask_frame == cfg_.odom_frame) {
    ok = true;
  } else if (tf_buffer_) {
    try {
      if (tf_buffer_->canTransform(mask_frame, cfg_.odom_frame, tf2::TimePointZero)) {
        const auto tf_msg =
          tf_buffer_->lookupTransform(mask_frame, cfg_.odom_frame, tf2::TimePointZero);
        tf2::fromMsg(tf_msg.transform, tf_m2o);
        ok = true;
      }
    } catch (const tf2::TransformException &) {
      ok = false;
    }
  }

  std::lock_guard<std::mutex> lk(data_mtx_);
  if (ok) {
    tf_mask_from_odom_ = tf_m2o;
  }
  has_mask_tf_ = ok;
}

void TunnelPerceptionCache::getWallPoints(
  std::vector<Point2D> & out_wall_pts,
  std::vector<Point2D> & out_live_pts) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  out_wall_pts = wall_points_odom_;
  out_live_pts = live_wall_points_odom_;
}

bool TunnelPerceptionCache::hasWallCloud() const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return received_wall_cloud_;
}

LifterSnapshot TunnelPerceptionCache::getLifterSnapshot() const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return lifter_;
}

RobotPoseOdom TunnelPerceptionCache::lookupRobotPoseOdom() const
{
  RobotPoseOdom out;
  if (tf_buffer_) {
    try {
      if (tf_buffer_->canTransform(cfg_.odom_frame, cfg_.gimbal_frame, tf2::TimePointZero)) {
        const auto tf_g =
          tf_buffer_->lookupTransform(cfg_.odom_frame, cfg_.gimbal_frame, tf2::TimePointZero);
        out.pos.x = tf_g.transform.translation.x;
        out.pos.y = tf_g.transform.translation.y;
        out.gimbal_yaw_rad = tf2::getYaw(tf_g.transform.rotation);
        out.valid = true;
      }
    } catch (const tf2::TransformException &) {
      out.valid = false;
    }
  }

  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    if (!out.valid && has_odom_) {
      out.pos.x = latest_odom_.pose.pose.position.x;
      out.pos.y = latest_odom_.pose.pose.position.y;
      out.gimbal_yaw_rad = tf2::getYaw(latest_odom_.pose.pose.orientation);
      out.valid = true;
    }
    if (has_odom_) {
      out.vx_odom = vx_odom_;
      out.vy_odom = vy_odom_;
    }
  }
  if (!out.valid) {
    return out;
  }

  out.chassis_yaw_rad = out.gimbal_yaw_rad;
  bool used_direct_rel_yaw = false;
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    if (
      has_gimbal_rel_yaw_ && clock_ &&
      (clock_->now() - latest_gimbal_rel_yaw_stamp_).seconds() <= cfg_.gimbal_rel_yaw_timeout_sec)
    {
      // Real-robot direct mechanical encoder fast-path:
      // gimbal_rel_yaw = yaw_gimbal - yaw_chassis (CCW+) => yaw_chassis = yaw_gimbal - gimbal_rel_yaw
      out.chassis_yaw_rad =
        tunnel_align::normalizeAngleRad(out.gimbal_yaw_rad - gimbal_rel_yaw_rad_);
      used_direct_rel_yaw = true;
    }
  }
  if (!used_direct_rel_yaw && tf_buffer_) {
    try {
      if (tf_buffer_->canTransform(cfg_.odom_frame, cfg_.chassis_frame, tf2::TimePointZero)) {
        const auto tf_c =
          tf_buffer_->lookupTransform(cfg_.odom_frame, cfg_.chassis_frame, tf2::TimePointZero);
        out.chassis_yaw_rad = tf2::getYaw(tf_c.transform.rotation);
      }
    } catch (const tf2::TransformException &) {
      // Fallback to gimbal heading if chassis frame is unavailable.
    }
  }
  return out;
}

double TunnelPerceptionCache::updateAndGetImuOffset(double gimbal_odom_rad)
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (has_gimbal_imu_) {
    return imu_offset_filter_.update(
      tunnel_align::normalizeAngleRad(gimbal_odom_rad - gimbal_imu_yaw_rad_));
  }
  return imu_offset_filter_.initialized() ? imu_offset_filter_.value() : 0.0;
}

bool TunnelPerceptionCache::hasLidarOdom() const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return has_lidar_odom_;
}

double TunnelPerceptionCache::getRobotTiltRad() const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return robot_tilt_rad_;
}

double TunnelPerceptionCache::computeClimbSin(double heading_rad) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (!has_lidar_odom_) {
    return 0.0;
  }
  return -(robot_body_z_x_ * std::cos(heading_rad) + robot_body_z_y_ * std::sin(heading_rad));
}

bool TunnelPerceptionCache::usingStaticTunnelMaskLocked() const
{
  return has_tunnel_mask_ && has_mask_tf_;
}

bool TunnelPerceptionCache::usingStaticTunnelMask() const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return usingStaticTunnelMaskLocked();
}

bool TunnelPerceptionCache::hasFreshLiveLowClearanceLocked(double max_age_sec) const
{
  if (!has_low_clearance_map_ || !clock_) {
    return false;
  }
  return (clock_->now() - latest_lc_stamp_).seconds() <= max_age_sec;
}

bool TunnelPerceptionCache::hasFreshLiveLowClearance(double max_age_sec) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return hasFreshLiveLowClearanceLocked(max_age_sec);
}

bool TunnelPerceptionCache::hasActiveLowClearanceSource(double max_age_sec) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return usingStaticTunnelMaskLocked() || hasFreshLiveLowClearanceLocked(max_age_sec);
}

bool TunnelPerceptionCache::queryLiveLowClearanceOdomLocked(
  const Point2D & pt_odom, int * out_cell_idx) const
{
  if (!has_low_clearance_map_ || latest_low_clearance_map_.info.resolution <= 0.0f) {
    return false;
  }
  const auto & info = latest_low_clearance_map_.info;
  const int gx = static_cast<int>(std::floor(
    (pt_odom.x - info.origin.position.x) / static_cast<double>(info.resolution)));
  const int gy = static_cast<int>(std::floor(
    (pt_odom.y - info.origin.position.y) / static_cast<double>(info.resolution)));
  if (gx < 0 || gy < 0 ||
      gx >= static_cast<int>(info.width) || gy >= static_cast<int>(info.height))
  {
    return false;
  }
  const size_t idx =
    static_cast<size_t>(gy) * static_cast<size_t>(info.width) + static_cast<size_t>(gx);
  if (out_cell_idx) {
    *out_cell_idx = static_cast<int>(idx);
  }
  return idx < latest_low_clearance_map_.data.size() &&
         latest_low_clearance_map_.data[idx] >= 50;
}

bool TunnelPerceptionCache::queryLowClearanceOdomLocked(
  const Point2D & pt_odom, int * out_cell_idx) const
{
  if (usingStaticTunnelMaskLocked()) {
    const auto & info = latest_tunnel_mask_.info;
    if (info.resolution <= 0.0f) {
      return false;
    }
    const tf2::Vector3 pm = tf_mask_from_odom_ * tf2::Vector3(pt_odom.x, pt_odom.y, 0.0);
    const int gx = static_cast<int>(std::floor(
      (pm.x() - info.origin.position.x) / static_cast<double>(info.resolution)));
    const int gy = static_cast<int>(std::floor(
      (pm.y() - info.origin.position.y) / static_cast<double>(info.resolution)));
    if (gx < 0 || gy < 0 ||
        gx >= static_cast<int>(info.width) || gy >= static_cast<int>(info.height))
    {
      return false;
    }
    const size_t idx =
      static_cast<size_t>(gy) * static_cast<size_t>(info.width) + static_cast<size_t>(gx);
    if (out_cell_idx) {
      *out_cell_idx = static_cast<int>(idx);
    }
    return idx < latest_tunnel_mask_.data.size() && latest_tunnel_mask_.data[idx] >= 50;
  }

  return queryLiveLowClearanceOdomLocked(pt_odom, out_cell_idx);
}

bool TunnelPerceptionCache::queryLowClearanceOdom(
  const Point2D & pt_odom, int * out_cell_idx) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  return queryLowClearanceOdomLocked(pt_odom, out_cell_idx);
}

bool TunnelPerceptionCache::hasLowClearanceAlongAxis(
  const Point2D & origin_odom, double heading_rad,
  double min_dist_m, double max_dist_m, double half_width_m,
  int min_unique_cells) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  const bool use_mask = usingStaticTunnelMaskLocked();
  if (!use_mask && !hasFreshLiveLowClearanceLocked(3.0)) {
    return false;
  }
  const double res = use_mask
    ? static_cast<double>(latest_tunnel_mask_.info.resolution)
    : static_cast<double>(latest_low_clearance_map_.info.resolution);
  if (res <= 1e-6) {
    return false;
  }
  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  const double nx = -s;
  const double ny = c;
  const double step = std::max(0.04, std::min(0.08, res));
  std::vector<int> hit_cells;
  for (double d = min_dist_m; d <= max_dist_m + 1e-6; d += step) {
    for (double l = -half_width_m; l <= half_width_m + 1e-6; l += step) {
      const Point2D p{origin_odom.x + d * c + l * nx, origin_odom.y + d * s + l * ny};
      int idx = -1;
      if (queryLowClearanceOdomLocked(p, &idx) && idx >= 0) {
        if (std::find(hit_cells.begin(), hit_cells.end(), idx) == hit_cells.end()) {
          hit_cells.push_back(idx);
          if (static_cast<int>(hit_cells.size()) >= std::max(1, min_unique_cells)) {
            return true;
          }
        }
      }
    }
  }
  return false;
}

bool TunnelPerceptionCache::hasLowClearanceAroundRobot(
  const Point2D & robot_odom, double radius_m) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  const bool use_mask = usingStaticTunnelMaskLocked();
  if (!use_mask && !hasFreshLiveLowClearanceLocked(3.0)) {
    return false;
  }
  const double res = use_mask
    ? static_cast<double>(latest_tunnel_mask_.info.resolution)
    : static_cast<double>(latest_low_clearance_map_.info.resolution);
  const double step = std::max(0.04, (res > 1e-6) ? std::min(0.08, res) : 0.08);
  const double r2 = radius_m * radius_m;
  for (double dy = -radius_m; dy <= radius_m + 1e-6; dy += step) {
    for (double dx = -radius_m; dx <= radius_m + 1e-6; dx += step) {
      if (dx * dx + dy * dy > r2) {
        continue;
      }
      if (queryLowClearanceOdomLocked({robot_odom.x + dx, robot_odom.y + dy})) {
        return true;
      }
    }
  }
  return false;
}

bool TunnelPerceptionCache::hasLiveLowClearanceAlongAxis(
  const Point2D & origin_odom, double heading_rad,
  double min_dist_m, double max_dist_m, double half_width_m,
  int min_unique_cells, double max_age_sec) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (!hasFreshLiveLowClearanceLocked(max_age_sec)) {
    return false;
  }
  const double res = static_cast<double>(latest_low_clearance_map_.info.resolution);
  if (res <= 1e-6) {
    return false;
  }
  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  const double nx = -s;
  const double ny = c;
  const double step = std::max(0.04, std::min(0.08, res));
  std::vector<int> hit_cells;
  for (double d = min_dist_m; d <= max_dist_m + 1e-6; d += step) {
    for (double l = -half_width_m; l <= half_width_m + 1e-6; l += step) {
      const Point2D p{origin_odom.x + d * c + l * nx, origin_odom.y + d * s + l * ny};
      int idx = -1;
      if (queryLiveLowClearanceOdomLocked(p, &idx) && idx >= 0) {
        if (std::find(hit_cells.begin(), hit_cells.end(), idx) == hit_cells.end()) {
          hit_cells.push_back(idx);
          if (static_cast<int>(hit_cells.size()) >= std::max(1, min_unique_cells)) {
            return true;
          }
        }
      }
    }
  }
  return false;
}

bool TunnelPerceptionCache::hasLiveLowClearanceAroundRobot(
  const Point2D & robot_odom, double radius_m, double max_age_sec) const
{
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (!hasFreshLiveLowClearanceLocked(max_age_sec)) {
    return false;
  }
  const double res = static_cast<double>(latest_low_clearance_map_.info.resolution);
  const double step = std::max(0.04, (res > 1e-6) ? std::min(0.08, res) : 0.08);
  const double r2 = radius_m * radius_m;
  for (double dy = -radius_m; dy <= radius_m + 1e-6; dy += step) {
    for (double dx = -radius_m; dx <= radius_m + 1e-6; dx += step) {
      if (dx * dx + dy * dy > r2) {
        continue;
      }
      if (queryLiveLowClearanceOdomLocked({robot_odom.x + dx, robot_odom.y + dy})) {
        return true;
      }
    }
  }
  return false;
}

void TunnelPerceptionCache::inspectLiveClearanceTier(
  const Point2D & origin_odom, double heading_rad,
  double min_dist_m, double max_dist_m, double half_width_m,
  int & out_ultra_low, int & out_medium_low) const
{
  out_ultra_low = 0;
  out_medium_low = 0;
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (!hasFreshLiveLowClearanceLocked(3.0)) {
    return;
  }
  const auto & info = latest_low_clearance_map_.info;
  const double res = static_cast<double>(info.resolution);
  if (res <= 1e-6 || latest_low_clearance_map_.data.empty()) {
    return;
  }
  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  const double nx = -s;
  const double ny = c;
  const double step = std::max(0.05, std::min(0.10, res));
  std::vector<int> seen_idx;
  for (double d = min_dist_m; d <= max_dist_m + 1e-6; d += step) {
    for (double l = -half_width_m; l <= half_width_m + 1e-6; l += step) {
      const double px = origin_odom.x + d * c + l * nx;
      const double py = origin_odom.y + d * s + l * ny;
      const int gx = static_cast<int>(std::floor((px - info.origin.position.x) / res));
      const int gy = static_cast<int>(std::floor((py - info.origin.position.y) / res));
      if (gx < 0 || gy < 0 ||
          gx >= static_cast<int>(info.width) || gy >= static_cast<int>(info.height))
      {
        continue;
      }
      const int idx = gy * static_cast<int>(info.width) + gx;
      if (static_cast<size_t>(idx) >= latest_low_clearance_map_.data.size()) {
        continue;
      }
      if (std::find(seen_idx.begin(), seen_idx.end(), idx) != seen_idx.end()) {
        continue;
      }
      seen_idx.push_back(idx);
      const int8_t val = latest_low_clearance_map_.data[static_cast<size_t>(idx)];
      if (val >= 80) {
        out_ultra_low++;
      } else if (val >= 50) {
        out_medium_low++;
      }
    }
  }
}

bool TunnelPerceptionCache::extractMaskComponentNearOdom(
  const Point2D & seed_odom,
  std::vector<Point2D> & out_pts_odom,
  double & out_resolution_m) const
{
  out_pts_odom.clear();
  out_resolution_m = 0.0;
  std::lock_guard<std::mutex> lk(data_mtx_);
  if (!usingStaticTunnelMaskLocked() || latest_tunnel_mask_.info.resolution <= 0.0f ||
      latest_tunnel_mask_.data.empty())
  {
    return false;
  }

  const auto & info = latest_tunnel_mask_.info;
  const double res = static_cast<double>(info.resolution);
  const int w = static_cast<int>(info.width);
  const int h = static_cast<int>(info.height);
  const tf2::Vector3 pm = tf_mask_from_odom_ * tf2::Vector3(seed_odom.x, seed_odom.y, 0.0);
  const int gx0 = static_cast<int>(std::floor((pm.x() - info.origin.position.x) / res));
  const int gy0 = static_cast<int>(std::floor((pm.y() - info.origin.position.y) / res));
  const int search_r = std::max(1, static_cast<int>(std::ceil(0.30 / res)));

  int sx = -1;
  int sy = -1;
  int best_d2 = 1000000000;
  for (int dy = -search_r; dy <= search_r; ++dy) {
    for (int dx = -search_r; dx <= search_r; ++dx) {
      const int nx = gx0 + dx;
      const int ny = gy0 + dy;
      if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
        continue;
      }
      const size_t idx =
        static_cast<size_t>(ny) * static_cast<size_t>(w) + static_cast<size_t>(nx);
      if (idx < latest_tunnel_mask_.data.size() && latest_tunnel_mask_.data[idx] >= 50) {
        const int d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          sx = nx;
          sy = ny;
        }
      }
    }
  }
  if (sx < 0 || sy < 0) {
    return false;
  }

  const int max_r = std::max(4, static_cast<int>(std::ceil(1.10 / res)));
  const int bx0 = std::max(0, sx - max_r);
  const int by0 = std::max(0, sy - max_r);
  const int bx1 = std::min(w - 1, sx + max_r);
  const int by1 = std::min(h - 1, sy + max_r);
  const int bw = bx1 - bx0 + 1;
  const int bh = by1 - by0 + 1;
  std::vector<uint8_t> visited(static_cast<size_t>(bw * bh), 0U);
  std::vector<std::pair<int, int>> bfs;
  bfs.reserve(256);
  auto mark = [&](int x, int y) {
    visited[static_cast<size_t>((y - by0) * bw + (x - bx0))] = 1U;
    bfs.emplace_back(x, y);
  };
  mark(sx, sy);
  constexpr int kDx[4] = {1, -1, 0, 0};
  constexpr int kDy[4] = {0, 0, 1, -1};
  for (size_t head = 0; head < bfs.size() && bfs.size() < 600; ++head) {
    const int cx = bfs[head].first;
    const int cy = bfs[head].second;
    for (int k = 0; k < 4; ++k) {
      const int nx = cx + kDx[k];
      const int ny = cy + kDy[k];
      if (nx < bx0 || ny < by0 || nx > bx1 || ny > by1) {
        continue;
      }
      const size_t v_idx = static_cast<size_t>((ny - by0) * bw + (nx - bx0));
      if (visited[v_idx]) {
        continue;
      }
      const size_t m_idx =
        static_cast<size_t>(ny) * static_cast<size_t>(w) + static_cast<size_t>(nx);
      if (m_idx < latest_tunnel_mask_.data.size() && latest_tunnel_mask_.data[m_idx] >= 50) {
        mark(nx, ny);
      }
    }
  }
  if (bfs.size() < 12) {
    return false;
  }

  const tf2::Transform tf_odom_from_mask = tf_mask_from_odom_.inverse();
  out_pts_odom.reserve(bfs.size());
  for (const auto & cell : bfs) {
    const double px_m = info.origin.position.x + (static_cast<double>(cell.first) + 0.5) * res;
    const double py_m = info.origin.position.y + (static_cast<double>(cell.second) + 0.5) * res;
    const tf2::Vector3 po = tf_odom_from_mask * tf2::Vector3(px_m, py_m, 0.0);
    out_pts_odom.push_back({po.x(), po.y()});
  }
  out_resolution_m = res;
  return true;
}

bool TunnelPerceptionCache::transformPathToOdom(
  const nav_msgs::msg::Path & path,
  std::vector<Point2D> & out_pts) const
{
  out_pts.clear();
  if (path.poses.size() < 2) {
    return false;
  }

  const bool need_tf =
    (!path.header.frame_id.empty() && path.header.frame_id != cfg_.odom_frame);
  tf2::Transform tf_p2o = tf2::Transform::getIdentity();
  if (need_tf) {
    if (!tf_buffer_) {
      return false;
    }
    try {
      if (!tf_buffer_->canTransform(cfg_.odom_frame, path.header.frame_id, tf2::TimePointZero)) {
        return false;
      }
      const auto tf_msg =
        tf_buffer_->lookupTransform(cfg_.odom_frame, path.header.frame_id, tf2::TimePointZero);
      tf2::fromMsg(tf_msg.transform, tf_p2o);
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  out_pts.reserve(path.poses.size());
  if (need_tf) {
    const auto & b = tf_p2o.getBasis();
    const auto & o = tf_p2o.getOrigin();
    const double r00 = b[0][0], r01 = b[0][1], r02 = b[0][2], tx = o.x();
    const double r10 = b[1][0], r11 = b[1][1], r12 = b[1][2], ty = o.y();
    for (const auto & ps : path.poses) {
      const double px = ps.pose.position.x;
      const double py = ps.pose.position.y;
      const double pz = ps.pose.position.z;
      out_pts.push_back({
        r00 * px + r01 * py + r02 * pz + tx,
        r10 * px + r11 * py + r12 * pz + ty});
    }
  } else {
    for (const auto & ps : path.poses) {
      out_pts.push_back({ps.pose.position.x, ps.pose.position.y});
    }
  }
  return out_pts.size() >= 2;
}

}  // namespace pb_omni_pid_pursuit_controller
