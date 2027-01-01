// Copyright 2026 PFA Sentry Navigation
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

#include "pb_nav2_plugins/layers/tunnel_corridor_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"

namespace pb_nav2_costmap_2d
{

namespace
{

double quaternionToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

void touchBound(
  double x, double y, double * min_x, double * min_y, double * max_x, double * max_y)
{
  *min_x = std::min(x, *min_x);
  *min_y = std::min(y, *min_y);
  *max_x = std::max(x, *max_x);
  *max_y = std::max(y, *max_y);
}

}  // namespace

void TunnelCorridorLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node in TunnelCorridorLayer::onInitialize"};
  }

  layer_logger_ = node->get_logger();

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".enabled", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".tunnel_mask_topic", rclcpp::ParameterValue(std::string("tunnel_mask_map")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".low_clearance_topic", rclcpp::ParameterValue(std::string("low_clearance_map")));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".use_live_low_clearance", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".live_low_clearance_fallback_only", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".mask_dilate_cells", rclcpp::ParameterValue(4));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".tunnel_inscribed_radius", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".inflation_radius", rclcpp::ParameterValue(0.65));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".cost_scaling_factor", rclcpp::ParameterValue(4.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".mask_occupied_threshold", rclcpp::ParameterValue(50));

  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".tunnel_mask_topic", tunnel_mask_topic_);
  node->get_parameter(name_ + ".low_clearance_topic", low_clearance_topic_);
  node->get_parameter(name_ + ".use_live_low_clearance", use_live_low_clearance_);
  node->get_parameter(
    name_ + ".live_low_clearance_fallback_only", live_low_clearance_fallback_only_);
  node->get_parameter(name_ + ".mask_dilate_cells", mask_dilate_cells_);
  node->get_parameter(name_ + ".tunnel_inscribed_radius", tunnel_inscribed_radius_);
  node->get_parameter(name_ + ".inflation_radius", inflation_radius_);
  node->get_parameter(name_ + ".cost_scaling_factor", cost_scaling_factor_);
  node->get_parameter(name_ + ".mask_occupied_threshold", mask_occupied_threshold_);

  mask_dilate_cells_ = std::max(0, mask_dilate_cells_);
  tunnel_inscribed_radius_ = std::max(0.05, tunnel_inscribed_radius_);
  inflation_radius_ = std::max(tunnel_inscribed_radius_ + 0.01, inflation_radius_);
  cost_scaling_factor_ = std::max(0.1, cost_scaling_factor_);
  mask_occupied_threshold_ = std::clamp(mask_occupied_threshold_, 1, 100);

  if (!tunnel_mask_topic_.empty()) {
    static_mask_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      tunnel_mask_topic_, rclcpp::QoS(1).transient_local().reliable(),
      std::bind(&TunnelCorridorLayer::staticMaskCallback, this, std::placeholders::_1));
  }

  if (use_live_low_clearance_ && !low_clearance_topic_.empty()) {
    live_mask_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      low_clearance_topic_, rclcpp::QoS(1).reliable(),
      std::bind(&TunnelCorridorLayer::liveMaskCallback, this, std::placeholders::_1));
  }

  current_ = true;
  RCLCPP_INFO(
    layer_logger_,
    "TunnelCorridorLayer initialized (mask='%s', live='%s', fallback_only=%s, dilate=%d, "
    "r_in=%0.2fm, r_inf=%0.2fm, scale=%0.2f)",
    tunnel_mask_topic_.c_str(), use_live_low_clearance_ ? low_clearance_topic_.c_str() : "",
    live_low_clearance_fallback_only_ ? "true" : "false", mask_dilate_cells_,
    tunnel_inscribed_radius_, inflation_radius_, cost_scaling_factor_);
}

CorridorMaskGrid TunnelCorridorLayer::convertOccupancyGrid(
  const nav_msgs::msg::OccupancyGrid & msg) const
{
  const double origin_yaw = quaternionToYaw(msg.info.origin.orientation);
  return buildCorridorMaskGrid(
    msg.info.width, msg.info.height, static_cast<double>(msg.info.resolution),
    msg.info.origin.position.x, msg.info.origin.position.y, origin_yaw, msg.data,
    static_cast<int8_t>(mask_occupied_threshold_), mask_dilate_cells_);
}

void TunnelCorridorLayer::staticMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  CorridorMaskGrid grid = convertOccupancyGrid(*msg);
  const std::string frame = msg->header.frame_id.empty() ? std::string("map") : msg->header.frame_id;
  {
    std::lock_guard<std::mutex> lock(mask_mutex_);
    static_mask_ = std::move(grid);
    static_mask_frame_ = frame;
    has_static_mask_ = true;
    static_mask_dirty_ = true;
    if (live_low_clearance_fallback_only_) {
      has_prev_live_bounds_ = false;
    }
  }
}

void TunnelCorridorLayer::liveMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  CorridorMaskGrid grid = convertOccupancyGrid(*msg);
  const std::string frame = msg->header.frame_id.empty() ? std::string("map") : msg->header.frame_id;
  {
    std::lock_guard<std::mutex> lock(mask_mutex_);
    live_mask_ = std::move(grid);
    live_mask_frame_ = frame;
    has_live_mask_ = true;
    live_mask_dirty_ = true;
  }
}

bool TunnelCorridorLayer::lookupRigidTransform2D(
  const std::string & target_frame, const std::string & source_frame, RigidTransform2D & out) const
{
  if (target_frame == source_frame) {
    out = RigidTransform2D{};
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const geometry_msgs::msg::TransformStamped tf_msg =
      tf_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
    const double yaw = quaternionToYaw(tf_msg.transform.rotation);
    out.tx = tf_msg.transform.translation.x;
    out.ty = tf_msg.transform.translation.y;
    out.cos_yaw = std::cos(yaw);
    out.sin_yaw = std::sin(yaw);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

void TunnelCorridorLayer::touchMaskBounds(
  const CorridorMaskGrid & grid, const std::string & mask_frame, const std::string & global_frame,
  double * min_x, double * min_y, double * max_x, double * max_y) const
{
  if (!grid.valid) {
    return;
  }
  RigidTransform2D mask_to_global;
  if (!lookupRigidTransform2D(global_frame, mask_frame, mask_to_global)) {
    return;
  }
  const double pad = inflation_radius_ + grid.resolution;
  const double xs[2] = {grid.min_x - pad, grid.max_x + pad};
  const double ys[2] = {grid.min_y - pad, grid.max_y + pad};
  for (double mx : xs) {
    for (double my : ys) {
      const double gx =
        mask_to_global.tx + mx * mask_to_global.cos_yaw - my * mask_to_global.sin_yaw;
      const double gy =
        mask_to_global.ty + mx * mask_to_global.sin_yaw + my * mask_to_global.cos_yaw;
      touchBound(gx, gy, min_x, min_y, max_x, max_y);
    }
  }
}

void TunnelCorridorLayer::matchSize()
{
  std::lock_guard<std::mutex> lock(mask_mutex_);
  if (has_static_mask_ && static_mask_.valid) {
    static_mask_dirty_ = true;
  }
  if (has_live_mask_ && live_mask_.valid) {
    live_mask_dirty_ = true;
  }
}

void TunnelCorridorLayer::reset()
{
  std::lock_guard<std::mutex> lock(mask_mutex_);
  if (has_static_mask_ && static_mask_.valid) {
    static_mask_dirty_ = true;
  }
  if (has_live_mask_ && live_mask_.valid) {
    live_mask_dirty_ = true;
  }
  current_ = true;
}

void TunnelCorridorLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  if (!enabled_ || !layered_costmap_) {
    return;
  }
  const std::string global_frame = layered_costmap_->getGlobalFrameID();

  std::lock_guard<std::mutex> lock(mask_mutex_);
  const bool use_static = has_static_mask_ && static_mask_.valid;
  const bool use_live =
    use_live_low_clearance_ && has_live_mask_ && (!live_low_clearance_fallback_only_ || !use_static);

  if (use_static && static_mask_dirty_) {
    touchMaskBounds(static_mask_, static_mask_frame_, global_frame, min_x, min_y, max_x, max_y);
    static_mask_dirty_ = false;
  }

  if (use_live) {
    if (has_prev_live_bounds_) {
      touchBound(prev_live_min_x_, prev_live_min_y_, min_x, min_y, max_x, max_y);
      touchBound(prev_live_max_x_, prev_live_max_y_, min_x, min_y, max_x, max_y);
      has_prev_live_bounds_ = false;
    }
    if (live_mask_.valid) {
      RigidTransform2D mask_to_global;
      if (lookupRigidTransform2D(global_frame, live_mask_frame_, mask_to_global)) {
        const double pad = inflation_radius_ + live_mask_.resolution;
        const double xs[2] = {live_mask_.min_x - pad, live_mask_.max_x + pad};
        const double ys[2] = {live_mask_.min_y - pad, live_mask_.max_y + pad};
        double gx_min = std::numeric_limits<double>::infinity();
        double gy_min = std::numeric_limits<double>::infinity();
        double gx_max = -std::numeric_limits<double>::infinity();
        double gy_max = -std::numeric_limits<double>::infinity();
        for (double mx : xs) {
          for (double my : ys) {
            const double gx =
              mask_to_global.tx + mx * mask_to_global.cos_yaw - my * mask_to_global.sin_yaw;
            const double gy =
              mask_to_global.ty + mx * mask_to_global.sin_yaw + my * mask_to_global.cos_yaw;
            if (gx < gx_min) gx_min = gx;
            if (gx > gx_max) gx_max = gx;
            if (gy < gy_min) gy_min = gy;
            if (gy > gy_max) gy_max = gy;
            touchBound(gx, gy, min_x, min_y, max_x, max_y);
          }
        }
        prev_live_min_x_ = gx_min;
        prev_live_min_y_ = gy_min;
        prev_live_max_x_ = gx_max;
        prev_live_max_y_ = gy_max;
        has_prev_live_bounds_ = true;
      }
    }
    live_mask_dirty_ = false;
  }
}

void TunnelCorridorLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !layered_costmap_) {
    return;
  }

  const double res = master_grid.getResolution();
  if (res <= 1e-9) {
    return;
  }
  if (std::fabs(res - cached_resolution_) > 1e-9 || offsets_.empty()) {
    offsets_ = buildSortedDiskOffsets(inflation_radius_, res);
    cached_resolution_ = res;
  }

  const std::string global_frame = layered_costmap_->getGlobalFrameID();

  CorridorMaskGrid active_mask;
  std::string mask_frame;
  {
    std::lock_guard<std::mutex> lock(mask_mutex_);
    const bool use_static = has_static_mask_ && static_mask_.valid;
    const bool use_live =
      use_live_low_clearance_ && has_live_mask_ && live_mask_.valid &&
      (!live_low_clearance_fallback_only_ || !use_static);
    if (use_static) {
      active_mask = static_mask_;
      mask_frame = static_mask_frame_;
    } else if (use_live) {
      active_mask = live_mask_;
      mask_frame = live_mask_frame_;
    } else {
      return;
    }
  }

  RigidTransform2D master_to_mask;
  if (!lookupRigidTransform2D(mask_frame, global_frame, master_to_mask)) {
    return;
  }

  relaxMasterGridInTunnel(
    master_grid.getCharMap(), master_grid.getSizeInCellsX(), master_grid.getSizeInCellsY(), res,
    master_grid.getOriginX(), master_grid.getOriginY(), min_i, min_j, max_i, max_j, active_mask,
    master_to_mask, offsets_, tunnel_inscribed_radius_, inflation_radius_, cost_scaling_factor_);
}

}  // namespace pb_nav2_costmap_2d

PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::TunnelCorridorLayer, nav2_costmap_2d::Layer)
