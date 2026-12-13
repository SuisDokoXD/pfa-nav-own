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

#ifndef LOOP_CLOSURE_3D__LOOP_CLOSURE_NODE_HPP_
#define LOOP_CLOSURE_3D__LOOP_CLOSURE_NODE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "loop_closure_3d/pose_graph_optimizer.hpp"
#include "loop_closure_3d/stage3_tf_and_map.hpp"
#include "loop_closure_3d/wheel_odom_integrator.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav_msgs/msg/map_meta_data.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace loop_closure_3d
{

struct KeyFrame
{
  std::uint64_t id = 0;
  double stamp_sec = 0.0;
  Eigen::Isometry3d odom_pose = Eigen::Isometry3d::Identity();  // ground-normalized in odom frame
  bool is_tilted = false;
  int lifter_pos = 0;  // 0=TOP, 1=BOTTOM, 2=MIDDLE
  double lidar_z_offset = 0.0;
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud_match;   // local frame, coarse for GICP
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud_export;  // local frame, dense for PCD export
  std::shared_ptr<const LocalScan2D> scan_2d;             // local 2D frame, cached terrain_map_ext
};

struct StampedPose
{
  double stamp_sec = 0.0;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
};

struct StampedDynamicXY
{
  double stamp_sec = 0.0;
  std::vector<std::pair<float, float>> points_xy;
};

class LoopClosureNode : public rclcpp::Node
{
public:
  explicit LoopClosureNode(const rclcpp::NodeOptions & options);
  ~LoopClosureNode() override;

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void dynamicCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void terrainMapCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void lifterStateCallback(const std_msgs::msg::Int32MultiArray::ConstSharedPtr msg);
  void lifterJointRadCallback(const std_msgs::msg::Float32::ConstSharedPtr msg);
  void chassisTwistCallback(const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg);
  void gimbalRelYawCallback(const std_msgs::msg::Float32::ConstSharedPtr msg);
  void tunnelStatusCallback(const std_msgs::msg::String::ConstSharedPtr msg);
  void saveOptimizedPcdCallback(
    const std_srvs::srv::Trigger::Request::SharedPtr req,
    std_srvs::srv::Trigger::Response::SharedPtr res);

  bool lookupClosestOdomLocked(double stamp_sec, Eigen::Isometry3d & out_pose) const;
  bool shouldAddKeyFrameLocked(const Eigen::Isometry3d & current_pose) const;
  void updateTargetTfLocked();

  void triggerLoopDetectionAsync(std::uint64_t target_kf_id);
  void runLoopDetectionWorker(std::uint64_t target_kf_id);

  void requestMapRebuild(bool from_loop_closure);
  void mapRefreshTimerCallback();
  void mapWorkerLoop();
  void clearGlobalCostmapAsync();

  bool saveOptimizedMapFiles(std::string & message);
  void publishTransform();
  void publishDiag();
  void publishVisualizationLocked();

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr terrain_map_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr lifter_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr lifter_hip_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gimbal_rel_yaw_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tunnel_status_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::MapMetaData>::SharedPtr map_meta_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_pcd_srv_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr clear_global_costmap_client_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::TimerBase::SharedPtr diag_timer_;

  // Topic & frame parameters
  std::string cloud_topic_;
  std::string dynamic_cloud_topic_;
  std::string odom_topic_;
  std::string terrain_map_topic_;
  std::string map_topic_;
  std::string map_metadata_topic_;
  std::string lifter_state_topic_;
  std::string lifter_joint_rad_topic_;
  std::string chassis_twist_topic_;
  std::string gimbal_rel_yaw_topic_;
  std::string tunnel_align_status_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;

  // Keyframe & loop search parameters
  double keyframe_distance_threshold_;
  double loop_search_radius_;
  double max_candidate_z_diff_m_;
  double match_leaf_size_;
  double match_max_range_m_;
  double match_max_z_m_;
  double export_leaf_size_;
  double gicp_max_dist_sq_;
  int gicp_max_iterations_;
  int gicp_num_neighbors_;
  int num_threads_;
  int min_keyframes_for_loop_;
  int skip_recent_keyframes_;
  int submap_half_window_;
  int max_candidates_;
  int min_candidate_spacing_;
  int max_accumulated_points_;
  int min_source_points_;
  int min_target_points_;
  bool skip_loop_when_tilted_;

  // Lifter ground-reference normalization
  bool freeze_during_lift_;
  double lift_settle_sec_;
  double lidar_z_offset_high_;
  double lidar_z_offset_low_;
  double lidar_z_offset_middle_;
  double hip_q_min_rad_ = -1.2602;
  double hip_q_max_rad_ = 0.0;
  double hip_angle_timeout_sec_ = 0.5;
  double wheel_lever_arm_x_m_ = 0.0768;
  double wheel_lever_arm_y_m_ = -0.1900;

  // Stage 3: Live 2D TF publishing & asynchronous 2D /map re-rasterization
  bool publish_map_to_odom_tf_;
  bool publish_2d_map_;
  bool freeze_tf_in_tunnel_;
  double tf_future_offset_sec_;
  double map_publish_period_sec_;
  double dynamic_mask_radius_m_ = 0.25;
  double dynamic_mask_window_sec_ = 0.60;
  bool clear_global_costmap_on_reproject_;
  SlewTfParams slew_tf_params_;
  Map2DRasterParams map_raster_params_;

  // PCD export parameters
  std::string output_pcd_path_;
  std::string open_loop_pcd_path_;
  std::string trajectory_dump_path_;
  bool save_on_shutdown_;
  bool export_in_lidar_init_frame_;

  // Backend optimizer
  OptimizerParams opt_params_;
  std::unique_ptr<PoseGraphOptimizer> optimizer_;
  WheelOdomIntegrator wheel_integrator_;
  bool has_prev_kf_stamp_ = false;
  double prev_kf_stamp_sec_ = 0.0;
  double prev_kf_yaw_rad_ = 0.0;
  bool has_hip_rad_ = false;
  double last_hip_rad_sec_ = -1e9;
  double hip_lidar_z_offset_ = 0.3048;

  // Thread-safe state (all protected by data_mtx_)
  mutable std::mutex data_mtx_;
  std::deque<KeyFrame> keyframes_;
  std::deque<StampedPose> odom_history_;
  std::uint64_t next_keyframe_id_ = 0;
  double latest_odom_stamp_sec_ = 0.0;
  rclcpp::Time latest_odom_time_{0, 0, RCL_ROS_TIME};
  Pose2D latest_odom_pose_2d_ = Pose2D::identity();
  bool has_odom_ = false;
  Eigen::Isometry3d last_keyframe_pose_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d map_to_odom_ = Eigen::Isometry3d::Identity();
  SlewLimitedTf2D tf_smoother_;
  Eigen::Isometry3d init_lidar_to_base_ = Eigen::Isometry3d::Identity();
  bool has_init_lidar_tf_ = false;

  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;

  // Stage 3 2D map state (protected by data_mtx_)
  std::shared_ptr<const LocalScan2D> latest_terrain_scan_;
  Pose2D latest_terrain_odom_pose_2d_ = Pose2D::identity();
  double latest_terrain_stamp_sec_ = 0.0;
  double last_terrain_extract_sec_ = -1.0;
  double last_map_publish_sec_ = -1.0;
  Pose2D last_map_publish_odom_2d_ = Pose2D::identity();
  bool has_terrain_scan_ = false;
  bool live_terrain_dirty_ = false;
  bool map_kfs_dirty_ = false;
  bool has_published_initial_map_ = false;
  bool deferred_loop_map_reproject_ = false;
  std::vector<std::pair<std::uint64_t, Pose2D>> last_rasterized_poses_;
  std::deque<StampedDynamicXY> recent_dynamic_clouds_;
  std::size_t masked_dynamic_terrain_pts_ = 0;

  // Lifter & tunnel state
  bool lifter_transformable_ = true;
  int lifter_pos_ = 0;  // 0=TOP, 1=BOTTOM, 2=MIDDLE
  double current_lidar_z_offset_ = 0.3048;
  double lift_settled_since_sec_ = -1.0;
  bool crossed_lift_pending_ = false;
  bool in_tunnel_state_ = false;

  // Diagnostics & bookkeeping
  std::vector<std::pair<std::uint64_t, std::uint64_t>> loop_pairs_;
  std::size_t loops_accepted_ = 0;
  std::size_t loops_rejected_ = 0;
  std::size_t loops_pending_ = 0;
  std::size_t dropped_lift_scans_ = 0;
  std::size_t map_publish_count_ = 0;
  std::size_t map_reproject_count_ = 0;
  double last_raster_ms_ = 0.0;
  std::size_t tf_slew_steps_ = 0;
  std::size_t tf_frozen_ticks_ = 0;
  double tf_max_step_trans_m_ = 0.0;
  double tf_max_step_yaw_deg_ = 0.0;
  bool saved_since_last_kf_ = false;

  // Background loop detection thread
  std::atomic<bool> loop_detection_running_{false};
  std::atomic<bool> shutting_down_{false};
  std::mutex thread_mtx_;
  std::thread loop_detection_thread_;

  // Background 2D map re-rasterization thread
  std::mutex map_cv_mtx_;
  std::condition_variable map_cv_;
  bool map_rebuild_pending_ = false;
  bool map_rebuild_from_loop_ = false;
  std::thread map_worker_thread_;
};

}  // namespace loop_closure_3d

#endif  // LOOP_CLOSURE_3D__LOOP_CLOSURE_NODE_HPP_
