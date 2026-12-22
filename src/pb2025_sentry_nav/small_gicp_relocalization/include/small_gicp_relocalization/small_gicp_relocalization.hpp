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

#ifndef SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
#define SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_

#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "Eigen/Geometry"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl/io/pcd_io.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "small_gicp_relocalization/coarse_relocalizer.hpp"
#include "small_gicp_relocalization/localization_smoother.hpp"
#include "small_gicp_relocalization/prior_map_dynamic_filter.hpp"
#include "small_gicp_relocalization/registration_throttle.hpp"
#include "small_gicp_relocalization/scan_window_buffer.hpp"
#include "small_gicp_relocalization/wheel_odom_integrator.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

namespace small_gicp_relocalization
{

class SmallGicpRelocalizationNode : public rclcpp::Node
{
public:
  explicit SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options);

private:
  void registeredPcdCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void lifterStateCallback(const std_msgs::msg::Int32MultiArray::SharedPtr msg);
  void chassisTwistCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void gimbalRelYawCallback(const std_msgs::msg::Float32::SharedPtr msg);
  Eigen::Affine3d poseVectorToAffine(const std::vector<double> & pose) const;
  void loadGlobalMap(const std::string & file_name);
  void performRegistration();
  void publishTransform();
  void publishDiagnostics();
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr lifter_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr chassis_twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr gimbal_rel_yaw_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dynamic_cloud_pub_;

  int num_threads_;
  int num_neighbors_;
  int max_iterations_;
  float global_leaf_size_;
  float registered_leaf_size_;
  double global_map_min_z_ = -100.0;
  double global_map_max_z_ = 100.0;
  double source_min_rel_z_ = -100.0;
  double source_max_rel_z_ = 100.0;
  double target_min_z_ = -100.0;
  double target_max_z_ = 100.0;
  bool has_target_z_bounds_ = false;
  double target_z_crop_margin_m_ = 0.45;
  float max_dist_sq_;
  float warmup_max_dist_sq_;
  bool freeze_during_lift_;
  double lift_settle_sec_;
  bool publish_2d_tf_;
  bool use_isam2_smoother_;
  double register_rate_hz_ = 2.0;
  double scan_window_sec_ = 0.50;
  int max_accumulated_points_;
  RegistrationThrottleParams throttle_params_;
  ScanWindowBuffer scan_window_;
  std::vector<double> init_pose_;
  std::vector<double> old_lidar_pose_;

  std::string map_frame_;
  std::string odom_frame_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string lifter_state_topic_;
  std::string chassis_twist_topic_;
  std::string gimbal_rel_yaw_topic_;
  std::string prior_pcd_file_;
  std::string base_frame_;
  std::string robot_base_frame_;
  std::string lidar_frame_;

  // Thread safety across scan/odom/lifter/initialpose callbacks and timers
  mutable std::mutex data_mtx_;
  mutable std::mutex result_mtx_;

  std::string current_scan_frame_id_;
  rclcpp::Time last_scan_time_;
  bool has_scan_time_;
  bool has_odom_;
  Eigen::Isometry3d latest_odom_body_;
  double latest_odom_stamp_sec_;

  bool lifter_transformable_;
  int lifter_pos_;
  double lift_settled_since_sec_;
  bool crossed_lift_pending_;

  bool registration_enabled_;
  bool smoother_reset_pending_;
  Eigen::Isometry3d result_t_;
  Eigen::Isometry3d previous_result_t_;

  // 20 Hz SE(3) exponential display smoothing for map->odom TF (eliminates 4 Hz step micro-kicks
  // while snapping immediately on startup, /initialpose, or coarse relocalization jumps).
  double tf_smooth_tau_sec_ = 0.15;
  double tf_smooth_snap_trans_m_ = 0.35;
  double tf_smooth_snap_yaw_rad_ = 0.26;
  bool tf_smooth_reset_pending_ = true;
  bool has_smoothed_tf_ = false;
  Eigen::Isometry3d smoothed_tf_ = Eigen::Isometry3d::Identity();
  std::chrono::steady_clock::time_point last_tf_pub_steady_{};
  bool has_last_tf_pub_stamp_ = false;
  rclcpp::Time last_tf_pub_stamp_{0, 0, RCL_ROS_TIME};

  bool has_last_reg_state_ = false;
  bool last_reg_converged_ = false;
  double last_reg_wall_sec_ = 0.0;
  Eigen::Isometry3d last_reg_odom_body_ = Eigen::Isometry3d::Identity();
  std::size_t reg_skipped_throttle_ = 0;
  bool has_turret_lever_arm_tf_ = false;
  Eigen::Vector3d turret_lever_arm_ = Eigen::Vector3d::Zero();

  SmootherParams smoother_params_;
  std::unique_ptr<LocalizationSmoother> smoother_;
  WheelOdomIntegrator wheel_integrator_;
  bool has_prev_smoother_odom_ = false;
  double prev_smoother_odom_stamp_sec_ = 0.0;
  double prev_smoother_odom_yaw_rad_ = 0.0;
  std::size_t wheel_factors_used_ = 0;
  std::size_t wheel_lio_mismatches_ = 0;
  PriorMapDynamicFilterParams dyn_filter_params_;
  PriorMapDynamicFilter dyn_filter_;
  bool enable_coarse_relocalization_ = true;
  int coarse_reloc_trigger_frames_ = 5;
  double coarse_reloc_cooldown_sec_ = 3.0;
  double coarse_trigger_inlier_ratio_ = 0.78;
  double coarse_trigger_mean_error_ = 0.36;
  CoarseRelocalizerParams coarse_reloc_params_;
  CoarseRelocalizer coarse_relocalizer_;
  std::size_t reg_consec_poor_fit_ = 0;
  double last_coarse_reloc_wall_sec_ = -1e9;
  std::size_t coarse_reloc_attempts_ = 0;
  std::size_t coarse_reloc_successes_ = 0;
  bool has_coarse_anchor_ = false;
  Eigen::Isometry3d coarse_anchor_map_body_ = Eigen::Isometry3d::Identity();

  pcl::PointCloud<pcl::PointXYZ>::Ptr accumulated_cloud_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr target_;
  pcl::PointCloud<pcl::PointCovariance>::Ptr source_;

  std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>> target_tree_;
  std::shared_ptr<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>
    register_;

  // Periodic diagnostics
  std::size_t reg_total_ = 0;
  std::size_t reg_accepted_ = 0;
  std::size_t reg_odom_only_ = 0;
  std::size_t reg_degen_steps_ = 0;
  std::size_t reg_rej_inlier_ = 0;
  std::size_t reg_rej_error_ = 0;
  std::size_t reg_rej_innov_ = 0;
  std::size_t reg_consec_not_converged_ = 0;
  std::size_t dropped_lift_scans_ = 0;
  double reg_ms_sum_ = 0.0;
  double smooth_ms_sum_ = 0.0;
  double last_inlier_ratio_ = 0.0;
  double last_mean_error_ = 0.0;
  double last_lambda_min_t_ = 0.0;
  double last_lambda_max_t_ = 0.0;
  std::size_t dyn_filter_runs_ = 0;
  std::size_t dyn_fallback_count_ = 0;
  std::size_t dyn_pts_sum_ = 0;
  double dyn_ratio_sum_ = 0.0;
  double dyn_ms_sum_ = 0.0;

  rclcpp::TimerBase::SharedPtr transform_timer_;
  rclcpp::TimerBase::SharedPtr register_timer_;
  rclcpp::TimerBase::SharedPtr diag_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SMALL_GICP_RELOCALIZATION_HPP_
