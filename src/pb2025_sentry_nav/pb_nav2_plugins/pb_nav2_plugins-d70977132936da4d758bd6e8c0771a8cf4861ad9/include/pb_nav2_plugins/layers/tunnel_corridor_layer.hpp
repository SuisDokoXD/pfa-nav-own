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

#ifndef PB_NAV2_PLUGINS__LAYERS__TUNNEL_CORRIDOR_LAYER_HPP_
#define PB_NAV2_PLUGINS__LAYERS__TUNNEL_CORRIDOR_LAYER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pb_nav2_plugins/layers/tunnel_corridor_math.hpp"
#include "rclcpp/rclcpp.hpp"

namespace pb_nav2_costmap_2d
{

/**
 * @class TunnelCorridorLayer
 * @brief Relaxes global_costmap inflation strictly inside verified tunnel corridors so
 *        global_costmap can keep a physically accurate open-field robot_radius (e.g. 0.31 m)
 *        while keeping 0.795 m tunnels smoothly plannable down to tunnel_inscribed_radius.
 */
class TunnelCorridorLayer : public nav2_costmap_2d::Layer
{
public:
  TunnelCorridorLayer() = default;
  ~TunnelCorridorLayer() override = default;

  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;
  void matchSize() override;
  void reset() override;
  bool isClearable() override { return false; }

private:
  void staticMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void liveMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  CorridorMaskGrid convertOccupancyGrid(const nav_msgs::msg::OccupancyGrid & msg) const;
  bool lookupRigidTransform2D(
    const std::string & target_frame, const std::string & source_frame,
    RigidTransform2D & out) const;
  void touchMaskBounds(
    const CorridorMaskGrid & grid, const std::string & mask_frame,
    const std::string & global_frame, double * min_x, double * min_y, double * max_x,
    double * max_y) const;

  std::mutex mask_mutex_;
  CorridorMaskGrid static_mask_;
  std::string static_mask_frame_{"map"};
  bool has_static_mask_{false};
  bool static_mask_dirty_{false};

  CorridorMaskGrid live_mask_;
  std::string live_mask_frame_{"map"};
  bool has_live_mask_{false};
  bool live_mask_dirty_{false};
  bool has_prev_live_bounds_{false};
  double prev_live_min_x_{0.0};
  double prev_live_min_y_{0.0};
  double prev_live_max_x_{0.0};
  double prev_live_max_y_{0.0};

  double cached_resolution_{0.0};
  std::vector<OffsetEntry> offsets_;

  std::string tunnel_mask_topic_{"tunnel_mask_map"};
  std::string low_clearance_topic_{"low_clearance_map"};
  bool use_live_low_clearance_{true};
  bool live_low_clearance_fallback_only_{true};
  int mask_dilate_cells_{4};
  double tunnel_inscribed_radius_{0.20};
  double inflation_radius_{0.65};
  double cost_scaling_factor_{4.0};
  int mask_occupied_threshold_{50};

  rclcpp::Logger layer_logger_{rclcpp::get_logger("tunnel_corridor_layer")};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr static_mask_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr live_mask_sub_;
};

}  // namespace pb_nav2_costmap_2d

#endif  // PB_NAV2_PLUGINS__LAYERS__TUNNEL_CORRIDOR_LAYER_HPP_
