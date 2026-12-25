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

#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__TUNNEL_PERCEPTION_CACHE_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__TUNNEL_PERCEPTION_CACHE_HPP_

#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>

#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "tunnel_align/tunnel_geometry.hpp"

namespace pb_omni_pid_pursuit_controller
{

struct TunnelPerceptionConfig
{
  std::string wall_cloud_topic = "clearance_wall_cloud";
  bool wall_cloud_pre_filtered = true;
  std::string low_clearance_map_topic = "low_clearance_map";
  std::string tunnel_mask_topic = "tunnel_mask_map";
  std::string lifter_state_topic = "lifter_state";
  std::string gimbal_state_topic = "gimbal_state";
  std::string gimbal_rel_yaw_topic = "gimbal_rel_yaw";
  double gimbal_rel_yaw_sign = 1.0;
  double gimbal_rel_yaw_timeout_sec = 0.25;
  std::string odom_topic = "odometry";
  std::string lidar_odom_topic = "lidar_odometry";

  std::string odom_frame = "odom";
  std::string gimbal_frame = "gimbal_yaw";
  std::string chassis_frame = "base_footprint";

  bool enable_lifter_control = true;
  double wall_z_min_rel = 0.08;
  double wall_z_max_rel = 0.23;
  double wall_cloud_decay_sec = 3.0;
  double front_obstacle_decay_sec = 0.5;
  double wall_voxel_size = 0.02;
  double wall_self_filter_radius = 0.32;
  double wall_max_range = 5.5;
  double lidar_z_offset_high = 0.3003;
  double lidar_z_offset_low = 0.2181;
  double imu_offset_filter_alpha = 0.2;
};

struct LifterSnapshot
{
  bool valid = false;
  int pos = 0;                // 0=TOP, 1=BOTTOM, 2=MIDDLE
  bool stationary = true;     // is_transformable != 0
  bool yaw_aligned = false;   // tunnel_yaw_aligned != 0
  int state_centi = 100;
};

struct RobotPoseOdom
{
  bool valid = false;
  tunnel_align::Point2D pos{0.0, 0.0};
  double gimbal_yaw_rad = 0.0;
  double chassis_yaw_rad = 0.0;
  double vx_odom = 0.0;
  double vy_odom = 0.0;
};

/// Thread-safe perception cache for controller-integrated tunnel crossing.
/// Maintains its own mutex (independent of ControllerServer & Costmap2D mutexes) to avoid
/// lock inversion inside composed executors.
class TunnelPerceptionCache
{
public:
  TunnelPerceptionCache() = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const std::shared_ptr<tf2_ros::Buffer> & tf_buffer,
    const TunnelPerceptionConfig & config);

  void reset();

  /// Refresh odom->mask_frame transform cache (call once per control tick).
  void refreshMaskTransform();

  /// Copy latest rolling and live wall clouds in odom frame.
  void getWallPoints(
    std::vector<tunnel_align::Point2D> & out_wall_pts,
    std::vector<tunnel_align::Point2D> & out_live_pts) const;

  bool hasWallCloud() const;

  LifterSnapshot getLifterSnapshot() const;

  /// Lookup robot position, gimbal yaw, chassis yaw, and odom linear velocity in odom frame.
  RobotPoseOdom lookupRobotPoseOdom() const;

  /// Update and return filtered map/odom-minus-IMU yaw offset (for IMU_WORLD mode).
  double updateAndGetImuOffset(double gimbal_odom_rad);

  bool hasLidarOdom() const;
  double getRobotTiltRad() const;
  /// Signed uphill slope sin(theta) along `heading_rad` (>0 uphill, <0 downhill).
  double computeClimbSin(double heading_rad) const;

  bool usingStaticTunnelMask() const;
  bool hasActiveLowClearanceSource(double max_age_sec = 3.0) const;
  bool hasFreshLiveLowClearance(double max_age_sec = 3.0) const;

  bool queryLowClearanceOdom(
    const tunnel_align::Point2D & pt_odom, int * out_cell_idx = nullptr) const;

  bool hasLowClearanceAlongAxis(
    const tunnel_align::Point2D & origin_odom, double heading_rad,
    double min_dist_m, double max_dist_m, double half_width_m,
    int min_unique_cells = 2) const;

  bool hasLowClearanceAroundRobot(
    const tunnel_align::Point2D & robot_odom, double radius_m) const;

  /// Live 3D `/low_clearance_map`-only queries (bypass static tunnel mask even when loaded).
  bool hasLiveLowClearanceAlongAxis(
    const tunnel_align::Point2D & origin_odom, double heading_rad,
    double min_dist_m, double max_dist_m, double half_width_m,
    int min_unique_cells = 1, double max_age_sec = 3.0) const;

  bool hasLiveLowClearanceAroundRobot(
    const tunnel_align::Point2D & robot_odom, double radius_m,
    double max_age_sec = 3.0) const;

  /// Inspect live 3D voxel_clearance low_clearance_map tiers even when static mask is loaded:
  /// 50..79 = medium-low (>= 0.275 m), >= 80 = ultra-low (< 0.275 m).
  void inspectLiveClearanceTier(
    const tunnel_align::Point2D & origin_odom, double heading_rad,
    double min_dist_m, double max_dist_m, double half_width_m,
    int & out_ultra_low, int & out_medium_low) const;

  /// Extract connected static tunnel-mask component points in odom frame near `seed_odom`
  /// for PCA axis snapping and lateral centering.
  bool extractMaskComponentNearOdom(
    const tunnel_align::Point2D & seed_odom,
    std::vector<tunnel_align::Point2D> & out_pts_odom,
    double & out_resolution_m) const;

  /// Transform a Nav2 path into odom frame 2D points.
  bool transformPathToOdom(
    const nav_msgs::msg::Path & path,
    std::vector<tunnel_align::Point2D> & out_pts) const;

private:
  struct TimedPointFrame
  {
    rclcpp::Time stamp;
    std::vector<tunnel_align::Point2D> points;
  };

  void wallCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void lidarOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void lifterStateCallback(const std_msgs::msg::Int32MultiArray::SharedPtr msg);
  void gimbalStateCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void gimbalRelYawCallback(const std_msgs::msg::Float32::SharedPtr msg);
  void lowClearanceCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void tunnelMaskCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  bool usingStaticTunnelMaskLocked() const;
  bool hasFreshLiveLowClearanceLocked(double max_age_sec) const;
  bool queryLiveLowClearanceOdomLocked(
    const tunnel_align::Point2D & pt_odom, int * out_cell_idx = nullptr) const;
  bool queryLowClearanceOdomLocked(
    const tunnel_align::Point2D & pt_odom, int * out_cell_idx = nullptr) const;

  TunnelPerceptionConfig cfg_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("TunnelPerceptionCache")};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr wall_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr lifter_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gimbal_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gimbal_rel_yaw_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr low_clearance_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr tunnel_mask_sub_;

  mutable std::mutex data_mtx_;

  bool has_odom_ = false;
  nav_msgs::msg::Odometry latest_odom_;
  double vx_odom_ = 0.0;
  double vy_odom_ = 0.0;

  bool has_lidar_odom_ = false;
  double base_z_odom_ = 0.0;
  double robot_tilt_rad_ = 0.0;
  double robot_body_z_x_ = 0.0;
  double robot_body_z_y_ = 0.0;

  LifterSnapshot lifter_;

  bool has_gimbal_imu_ = false;
  double gimbal_imu_yaw_rad_ = 0.0;
  bool has_gimbal_rel_yaw_ = false;
  double gimbal_rel_yaw_rad_ = 0.0;
  rclcpp::Time latest_gimbal_rel_yaw_stamp_{0, 0, RCL_ROS_TIME};
  tunnel_align::CircularOffsetFilter imu_offset_filter_{0.2};

  bool has_low_clearance_map_ = false;
  nav_msgs::msg::OccupancyGrid latest_low_clearance_map_;
  rclcpp::Time latest_lc_stamp_{0, 0, RCL_ROS_TIME};

  bool has_tunnel_mask_ = false;
  nav_msgs::msg::OccupancyGrid latest_tunnel_mask_;
  bool has_mask_tf_ = false;
  tf2::Transform tf_mask_from_odom_{tf2::Transform::getIdentity()};

  bool received_wall_cloud_ = false;
  std::deque<TimedPointFrame> wall_cloud_buffer_;
  std::vector<tunnel_align::Point2D> wall_points_odom_;
  std::vector<tunnel_align::Point2D> live_wall_points_odom_;
};

}  // namespace pb_omni_pid_pursuit_controller

#endif  // PB_OMNI_PID_PURSUIT_CONTROLLER__TUNNEL_PERCEPTION_CACHE_HPP_
