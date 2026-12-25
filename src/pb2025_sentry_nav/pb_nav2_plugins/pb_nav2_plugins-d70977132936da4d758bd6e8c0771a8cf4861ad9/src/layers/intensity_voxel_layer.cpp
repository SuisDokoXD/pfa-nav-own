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

#include "pb_nav2_plugins/layers/intensity_voxel_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

#define VOXEL_BITS 16

using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

using nav2_costmap_2d::Observation;
using nav2_costmap_2d::ObservationBuffer;

namespace pb_nav2_costmap_2d
{

void IntensityVoxelLayer::onInitialize()
{
  auto node = node_.lock();
  clock_ = node->get_clock();
  ObstacleLayer::onInitialize();
  footprint_clearing_enabled_ =
    node->get_parameter(name_ + ".footprint_clearing_enabled").as_bool();
  enabled_ = node->get_parameter(name_ + ".enabled").as_bool();
  max_obstacle_height_ = node->get_parameter(name_ + ".max_obstacle_height").as_double();
  combination_method_ = node->get_parameter(name_ + ".combination_method").as_int();

  size_z_ = node->declare_parameter(name_ + ".z_voxels", 16);
  origin_z_ = node->declare_parameter(name_ + ".origin_z", 16.0);
  min_obstacle_intensity_ = node->declare_parameter(name_ + ".min_obstacle_intensity", 0.1);
  max_obstacle_intensity_ = node->declare_parameter(name_ + ".max_obstacle_intensity", 2.0);
  z_resolution_ = node->declare_parameter(name_ + ".z_resolution", 0.05);
  unknown_threshold_ =
    node->declare_parameter(name_ + ".unknown_threshold", 15) + (VOXEL_BITS - size_z_);
  mark_threshold_ = node->declare_parameter(name_ + ".mark_threshold", 0);
  publish_voxel_ = node->declare_parameter(name_ + ".publish_voxel_map", false);
  clear_negative_intensity_ =
    node->declare_parameter(name_ + ".clear_negative_intensity", false);
  enable_soft_cost_intensity_ =
    node->declare_parameter(name_ + ".enable_soft_cost_intensity", false);
  soft_cost_min_intensity_ =
    node->declare_parameter(name_ + ".soft_cost_min_intensity", 10.0);
  soft_cost_max_intensity_ =
    std::min(220.0, node->declare_parameter(name_ + ".soft_cost_max_intensity", 220.0));

  if (publish_voxel_) {
    voxel_pub_ = node->create_publisher<nav2_msgs::msg::VoxelGrid>("voxel_grid", 1);
  }

  cleared_cells_.reserve(256);
  soft_cost_cells_.reserve(256);
  matchSize();
}

IntensityVoxelLayer::~IntensityVoxelLayer() {}

void IntensityVoxelLayer::updateFootprint(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  if (!footprint_clearing_enabled_) {
    return;
  }

  nav2_costmap_2d::transformFootprint(
    robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

  for (auto & i : transformed_footprint_) {
    touch(i.x, i.y, min_x, min_y, max_x, max_y);
  }

  setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
}

void IntensityVoxelLayer::matchSize()
{
  ObstacleLayer::matchSize();
  voxel_grid_.resize(size_x_, size_y_, size_z_);
}

void IntensityVoxelLayer::reset()
{
  ObstacleLayer::reset();
  resetMaps();
  has_prev_active_bounds_ = false;
}

void IntensityVoxelLayer::resetMaps()
{
  ObstacleLayer::resetMaps();
  voxel_grid_.reset();
  cleared_cells_.clear();
  soft_cost_cells_.clear();
}

void IntensityVoxelLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  last_robot_x_ = robot_x;
  last_robot_y_ = robot_y;

  // update origin information for rolling costmap publication
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }

  // reset maps each iteration
  resetMaps();

  // Always touch previous active bounds (obstacles, cleared cells, soft costs) even if now
  // empty or disabled, so non-rolling global_costmap clears expired plugs and ghosts.
  if (has_prev_active_bounds_) {
    touch(prev_active_min_x_, prev_active_min_y_, min_x, min_y, max_x, max_y);
    touch(prev_active_max_x_, prev_active_max_y_, min_x, min_y, max_x, max_y);
    has_prev_active_bounds_ = false;
  }

  // if not enabled, stop here
  if (!enabled_) {
    return;
  }

  bool has_cur_active = false;
  double cur_active_min_x = std::numeric_limits<double>::infinity();
  double cur_active_min_y = std::numeric_limits<double>::infinity();
  double cur_active_max_x = -std::numeric_limits<double>::infinity();
  double cur_active_max_y = -std::numeric_limits<double>::infinity();
  auto recordActive = [&](double px, double py) {
    if (px < cur_active_min_x) cur_active_min_x = px;
    if (py < cur_active_min_y) cur_active_min_y = py;
    if (px > cur_active_max_x) cur_active_max_x = px;
    if (py > cur_active_max_y) cur_active_max_y = py;
    has_cur_active = true;
    touch(px, py, min_x, min_y, max_x, max_y);
  };

  // get the maximum sized window required to operate
  useExtraBounds(min_x, min_y, max_x, max_y);

  // get the marking observations
  bool current = true;
  std::vector<Observation> observations;
  current = getMarkingObservations(observations) && current;

  // update the global current status
  current_ = current;

  // place the new obstacles into a priority queue... each with a priority of zero to begin with
  for (const auto & obs : observations) {
    const double sq_obstacle_max_range = obs.obstacle_max_range_ * obs.obstacle_max_range_;
    const double sq_obstacle_min_range = obs.obstacle_min_range_ * obs.obstacle_min_range_;
    const double ox_orig = obs.origin_.x;
    const double oy_orig = obs.origin_.y;
    const double oz_orig = obs.origin_.z;
    const auto & cloud = *obs.cloud_;

    auto processPoint = [&](double px, double py, double pz, float inten) {
      // Reject ~75-90% FREE ground points by intensity FIRST before height/range/map math.
      const bool is_clear = clear_negative_intensity_ && (inten < -0.5f);
      const double inten_d = static_cast<double>(inten);
      const bool is_obs = (inten_d >= min_obstacle_intensity_ && inten_d <= max_obstacle_intensity_);
      const bool is_soft = enable_soft_cost_intensity_ &&
        (inten_d >= soft_cost_min_intensity_ && inten_d <= soft_cost_max_intensity_);
      if (!is_clear && !is_obs && !is_soft) {
        return;
      }

      if (pz < min_obstacle_height_ || pz > max_obstacle_height_) {
        return;
      }

      const double dx = px - ox_orig;
      const double dy = py - oy_orig;
      const double dz = pz - oz_orig;
      const double sq_dist = dx * dx + dy * dy + dz * dz;
      if (sq_dist <= sq_obstacle_min_range || sq_dist >= sq_obstacle_max_range) {
        return;
      }

      if (is_soft) {
        unsigned int smx, smy;
        if (worldToMap(px, py, smx, smy)) {
          const unsigned char cost =
            static_cast<unsigned char>(std::clamp(std::lround(inten_d), 1L, 220L));
          soft_cost_cells_.push_back(SoftCostCell{smx, smy, cost});
          recordActive(px, py);
        }
        return;
      }

      // Optional: explicit negative-intensity clearing proof (e.g., 3D-confirmed passable
      // LOW_CLEARANCE tunnel beam from voxel_clearance) carves out stale static-map wall pixels
      // unless overridden by a live HARD_OBSTACLE in the same cell.
      if (is_clear) {
        unsigned int cmx, cmy;
        if (worldToMap(px, py, cmx, cmy)) {
          cleared_cells_.emplace_back(cmx, cmy);
          recordActive(px, py);
        }
        return;
      }

      unsigned int mx, my, mz;
      if (pz < origin_z_) {
        if (!worldToMap3D(px, py, origin_z_, mx, my, mz)) {
          return;
        }
      } else if (!worldToMap3D(px, py, pz, mx, my, mz)) {
        return;
      }

      if (voxel_grid_.markVoxelInMap(mx, my, mz, mark_threshold_)) {
        unsigned int index = getIndex(mx, my);
        costmap_[index] = LETHAL_OBSTACLE;
        recordActive(px, py);
      }
    };

    uint32_t x_off = 0, y_off = 0, z_off = 0, i_off = 0;
    bool has_x = false, has_y = false, has_z = false, has_i = false;
    for (const auto & f : cloud.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {
        continue;
      }
      if (f.name == "x") {
        x_off = f.offset; has_x = true;
      } else if (f.name == "y") {
        y_off = f.offset; has_y = true;
      } else if (f.name == "z") {
        z_off = f.offset; has_z = true;
      } else if (f.name == "intensity") {
        i_off = f.offset; has_i = true;
      }
    }
    const size_t n_pts = static_cast<size_t>(cloud.width) * static_cast<size_t>(cloud.height);
    const size_t step = cloud.point_step;
    if (
      has_x && has_y && has_z && has_i && !cloud.is_bigendian &&
      step >= 16U && x_off + 4U <= step && y_off + 4U <= step &&
      z_off + 4U <= step && i_off + 4U <= step && cloud.data.size() >= n_pts * step)
    {
      const uint8_t * ptr = cloud.data.data();
      for (size_t k = 0; k < n_pts; ++k, ptr += step) {
        float inten;
        std::memcpy(&inten, ptr + i_off, sizeof(float));
        const bool is_clear = clear_negative_intensity_ && (inten < -0.5f);
        const double inten_d = static_cast<double>(inten);
        const bool is_soft = enable_soft_cost_intensity_ &&
          (inten_d >= soft_cost_min_intensity_ && inten_d <= soft_cost_max_intensity_);
        if (!is_clear && !is_soft &&
          (inten_d < min_obstacle_intensity_ || inten_d > max_obstacle_intensity_))
        {
          continue;
        }
        float fx, fy, fz;
        std::memcpy(&fz, ptr + z_off, sizeof(float));
        const double pz = static_cast<double>(fz);
        if (pz < min_obstacle_height_ || pz > max_obstacle_height_) {
          continue;
        }
        std::memcpy(&fx, ptr + x_off, sizeof(float));
        std::memcpy(&fy, ptr + y_off, sizeof(float));
        processPoint(static_cast<double>(fx), static_cast<double>(fy), pz, inten);
      }
    } else {
      sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");
      if (has_i) {
        sensor_msgs::PointCloud2ConstIterator<float> it_i(cloud, "intensity");
        for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i) {
          processPoint(
            static_cast<double>(*it_x), static_cast<double>(*it_y),
            static_cast<double>(*it_z), *it_i);
        }
      } else {
        for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
          processPoint(
            static_cast<double>(*it_x), static_cast<double>(*it_y),
            static_cast<double>(*it_z), 1.0F);
        }
      }
    }
  }

  if (publish_voxel_) {
    nav2_msgs::msg::VoxelGrid grid_msg;
    unsigned int size = voxel_grid_.sizeX() * voxel_grid_.sizeY();
    grid_msg.size_x = voxel_grid_.sizeX();
    grid_msg.size_y = voxel_grid_.sizeY();
    grid_msg.size_z = voxel_grid_.sizeZ();
    grid_msg.data.resize(size);
    if (size > 0U) {
      memcpy(&grid_msg.data[0], voxel_grid_.getData(), size * sizeof(unsigned int));
    }

    grid_msg.origin.x = origin_x_;
    grid_msg.origin.y = origin_y_;
    grid_msg.origin.z = origin_z_;

    grid_msg.resolutions.x = resolution_;
    grid_msg.resolutions.y = resolution_;
    grid_msg.resolutions.z = z_resolution_;
    grid_msg.header.frame_id = global_frame_;
    grid_msg.header.stamp = clock_->now();
    voxel_pub_->publish(grid_msg);
  }

  if (has_cur_active) {
    prev_active_min_x_ = cur_active_min_x;
    prev_active_min_y_ = cur_active_min_y;
    prev_active_max_x_ = cur_active_max_x;
    prev_active_max_y_ = cur_active_max_y;
    has_prev_active_bounds_ = true;
  }

  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

void IntensityVoxelLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  ObstacleLayer::updateCosts(master_grid, min_i, min_j, max_i, max_j);

  if (!enabled_) {
    return;
  }

  if (clear_negative_intensity_ && !cleared_cells_.empty()) {
    for (const auto & cell : cleared_cells_) {
      const unsigned int mx = cell.first;
      const unsigned int my = cell.second;
      if (
        static_cast<int>(mx) < min_i || static_cast<int>(mx) >= max_i ||
        static_cast<int>(my) < min_j || static_cast<int>(my) >= max_j)
      {
        continue;
      }
      const unsigned int index = getIndex(mx, my);
      if (costmap_[index] != LETHAL_OBSTACLE) {
        master_grid.setCost(mx, my, FREE_SPACE);
      }
    }
  }

  if (enable_soft_cost_intensity_ && !soft_cost_cells_.empty()) {
    constexpr double kSelfR2 = 0.36 * 0.36;
    for (const auto & sc : soft_cost_cells_) {
      if (
        static_cast<int>(sc.mx) < min_i || static_cast<int>(sc.mx) >= max_i ||
        static_cast<int>(sc.my) < min_j || static_cast<int>(sc.my) >= max_j)
      {
        continue;
      }
      double wx = 0.0;
      double wy = 0.0;
      mapToWorld(sc.mx, sc.my, wx, wy);
      const double dx = wx - last_robot_x_;
      const double dy = wy - last_robot_y_;
      if ((dx * dx + dy * dy) < kSelfR2) {
        continue;
      }
      const unsigned int index = getIndex(sc.mx, sc.my);
      if (costmap_[index] == LETHAL_OBSTACLE) {
        continue;
      }
      const unsigned char old_cost = master_grid.getCost(sc.mx, sc.my);
      if (old_cost == NO_INFORMATION || sc.cost > old_cost) {
        master_grid.setCost(sc.mx, sc.my, sc.cost);
      }
    }
  }
}

void IntensityVoxelLayer::updateOrigin(double new_origin_x, double new_origin_y)
{
  // project the new origin into the grid
  int cell_ox, cell_oy;
  cell_ox = static_cast<int>(std::floor((new_origin_x - origin_x_) / resolution_));
  cell_oy = static_cast<int>(std::floor((new_origin_y - origin_y_) / resolution_));

  // update the origin with the appropriate world coordinates
  origin_x_ = origin_x_ + cell_ox * resolution_;
  origin_y_ = origin_y_ + cell_oy * resolution_;
}

}  // namespace pb_nav2_costmap_2d

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::IntensityVoxelLayer, nav2_costmap_2d::Layer)
