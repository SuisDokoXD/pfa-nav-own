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

#include "small_gicp_relocalization/small_gicp_relocalization.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include "pcl_conversions/pcl_conversions.h"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp/util/normal_estimation_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace small_gicp_relocalization
{
namespace
{

void appendFinitePoints(
  const sensor_msgs::msg::PointCloud2 & msg, pcl::PointCloud<pcl::PointXYZ> & dst)
{
  const std::size_t n = static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  if (n == 0) {
    return;
  }
  dst.points.reserve(dst.points.size() + n);

  uint32_t ox = 0;
  uint32_t oy = 0;
  uint32_t oz = 0;
  bool has_x = false;
  bool has_y = false;
  bool has_z = false;
  for (const auto & f : msg.fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {
      continue;
    }
    if (f.name == "x") {
      ox = f.offset;
      has_x = true;
    } else if (f.name == "y") {
      oy = f.offset;
      has_y = true;
    } else if (f.name == "z") {
      oz = f.offset;
      has_z = true;
    }
  }

  const std::size_t step = static_cast<std::size_t>(msg.point_step);
  if (
    has_x && has_y && has_z && !msg.is_bigendian && step >= 12U && ox + 4U <= step &&
    oy + 4U <= step && oz + 4U <= step && msg.data.size() >= n * step)
  {
    const uint8_t * ptr = msg.data.data();
    for (std::size_t i = 0; i < n; ++i, ptr += step) {
      float x = 0.0f;
      float y = 0.0f;
      float z = 0.0f;
      std::memcpy(&x, ptr + ox, sizeof(float));
      std::memcpy(&y, ptr + oy, sizeof(float));
      std::memcpy(&z, ptr + oz, sizeof(float));
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        dst.points.emplace_back(x, y, z);
      }
    }
  } else {
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        dst.points.emplace_back(x, y, z);
      }
    }
  }
  dst.width = static_cast<std::uint32_t>(dst.points.size());
  dst.height = 1;
  dst.is_dense = true;
}

void transformPointCovarianceInPlace(
  pcl::PointCloud<pcl::PointCovariance> & cloud, const Eigen::Affine3d & transform)
{
  const Eigen::Matrix3f R = transform.linear().cast<float>();
  const Eigen::Vector3f t = transform.translation().cast<float>();
  for (auto & pt : cloud.points) {
    const Eigen::Vector3f p = R * Eigen::Vector3f(pt.x, pt.y, pt.z) + t;
    pt.getVector4fMap() = Eigen::Vector4f(p.x(), p.y(), p.z(), 1.0f);
  }
}

}  // namespace

SmallGicpRelocalizationNode::SmallGicpRelocalizationNode(const rclcpp::NodeOptions & options)
: Node("small_gicp_relocalization", options),
  has_scan_time_(false),
  has_odom_(false),
  latest_odom_body_(Eigen::Isometry3d::Identity()),
  latest_odom_stamp_sec_(0.0),
  lifter_transformable_(true),
  lifter_pos_(0),
  lift_settled_since_sec_(-1.0),
  crossed_lift_pending_(false),
  registration_enabled_(true),
  smoother_reset_pending_(true),
  result_t_(Eigen::Isometry3d::Identity()),
  previous_result_t_(Eigen::Isometry3d::Identity())
{
  this->declare_parameter("num_threads", 4);
  this->declare_parameter("num_neighbors", 20);
  this->declare_parameter("max_iterations", 20);
  this->declare_parameter("global_leaf_size", 0.25);
  this->declare_parameter("registered_leaf_size", 0.25);
  this->declare_parameter("global_map_min_z", global_map_min_z_);
  this->declare_parameter("global_map_max_z", global_map_max_z_);
  this->declare_parameter("source_min_rel_z", source_min_rel_z_);
  this->declare_parameter("source_max_rel_z", source_max_rel_z_);
  this->declare_parameter("target_z_crop_margin_m", target_z_crop_margin_m_);
  this->declare_parameter("max_dist_sq", 1.0);
  this->declare_parameter("warmup_max_dist_sq", 2.5);
  this->declare_parameter("freeze_during_lift", true);
  this->declare_parameter("lift_settle_sec", 0.15);
  this->declare_parameter("publish_2d_tf", true);
  this->declare_parameter("tf_smooth_tau_sec", tf_smooth_tau_sec_);
  this->declare_parameter("register_rate_hz", 2.0);
  this->declare_parameter("scan_window_sec", 0.50);
  this->declare_parameter("max_accumulated_points", 24000);
  this->declare_parameter(
    "stationary_register_period_sec", throttle_params_.stationary_period_sec);
  this->declare_parameter("stationary_dist_m", throttle_params_.stationary_dist_m);
  this->declare_parameter("stationary_rot_deg", throttle_params_.stationary_rot_deg);
  this->declare_parameter("backoff_period_sec", throttle_params_.backoff_period_sec);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("scan_topic", "registered_scan");
  this->declare_parameter("odom_topic", "lidar_odometry");
  this->declare_parameter("lifter_state_topic", "lifter_state");
  this->declare_parameter("chassis_twist_topic", "chassis_odom_twist");
  this->declare_parameter("gimbal_rel_yaw_topic", "gimbal_rel_yaw");
  this->declare_parameter("base_frame", "");
  this->declare_parameter("robot_base_frame", "");
  this->declare_parameter("lidar_frame", "");
  this->declare_parameter("prior_pcd_file", "");
  this->declare_parameter("init_pose", std::vector<double>{0., 0., 0., 0., 0., 0.});
  this->declare_parameter("old_lidar_pose", std::vector<double>{});

  // Optional GTSAM IncrementalFixedLagSmoother (default false preserves legacy configs 100%)
  this->declare_parameter("use_isam2_smoother", false);
  this->declare_parameter("smoother_lag_sec", smoother_params_.lag_sec);
  this->declare_parameter("smoother_odom_rot_sigma", smoother_params_.odom_rot_sigma);
  this->declare_parameter("smoother_odom_xy_sigma", smoother_params_.odom_xy_sigma);
  this->declare_parameter("smoother_odom_z_sigma", smoother_params_.odom_z_sigma);
  this->declare_parameter("smoother_odom_dist_noise_ratio", smoother_params_.odom_dist_noise_ratio);
  this->declare_parameter("smoother_tilt_threshold_deg", smoother_params_.tilt_threshold_deg);
  this->declare_parameter("smoother_tilted_rp_sigma", smoother_params_.tilted_rp_sigma);
  this->declare_parameter("smoother_tilted_z_sigma", smoother_params_.tilted_z_sigma);
  this->declare_parameter("smoother_lift_z_sigma", smoother_params_.lift_z_sigma);
  this->declare_parameter("smoother_min_inlier_ratio", smoother_params_.min_inlier_ratio);
  this->declare_parameter("smoother_max_mean_error", smoother_params_.max_mean_error);
  this->declare_parameter(
    "smoother_max_trans_innovation_m", smoother_params_.max_trans_innovation_m);
  this->declare_parameter("smoother_max_z_innovation_m", smoother_params_.max_z_innovation_m);
  this->declare_parameter("smoother_z_innov_max_xy_m", smoother_params_.z_innov_max_xy_m);
  this->declare_parameter(
    "smoother_z_innov_max_mean_error", smoother_params_.z_innov_max_mean_error);
  this->declare_parameter(
    "smoother_max_yaw_innovation_deg", smoother_params_.max_yaw_innovation_deg);
  this->declare_parameter("smoother_warmup_frames", smoother_params_.warmup_frames);
  this->declare_parameter(
    "smoother_init_max_trans_innovation_m", smoother_params_.init_max_trans_innovation_m);
  this->declare_parameter(
    "smoother_init_max_yaw_innovation_deg", smoother_params_.init_max_yaw_innovation_deg);
  this->declare_parameter("smoother_info_scale", smoother_params_.info_scale);
  this->declare_parameter(
    "smoother_degenerate_trans_eig_thresh", smoother_params_.degenerate_trans_eig_thresh);
  this->declare_parameter(
    "smoother_degenerate_trans_eig_ratio", smoother_params_.degenerate_trans_eig_ratio);
  this->declare_parameter("smoother_degenerate_trans_info", smoother_params_.degenerate_trans_info);
  this->declare_parameter("smoother_max_trans_info", smoother_params_.max_trans_info);
  this->declare_parameter("smoother_max_rot_info", smoother_params_.max_rot_info);
  this->declare_parameter("smoother_huber_k", smoother_params_.huber_k);
  this->declare_parameter("smoother_wheel_odom_enable", smoother_params_.wheel_odom_enable);
  this->declare_parameter("smoother_wheel_xy_sigma", smoother_params_.wheel_xy_sigma);
  this->declare_parameter(
    "smoother_wheel_slip_noise_ratio", smoother_params_.wheel_slip_noise_ratio);
  this->declare_parameter(
    "smoother_wheel_lio_mismatch_thresh_m", smoother_params_.wheel_lio_mismatch_thresh_m);
  this->declare_parameter(
    "smoother_wheel_lio_mismatch_inflate", smoother_params_.wheel_lio_mismatch_inflate);

  // Optional prior-map residual dynamic object filter (default false preserves legacy/reality 100%)
  this->declare_parameter("dynamic_filter_enable", dyn_filter_params_.enable);
  this->declare_parameter("dynamic_dist_thresh_m", dyn_filter_params_.dist_thresh_m);
  this->declare_parameter("dynamic_min_rel_z_m", dyn_filter_params_.min_rel_z_m);
  this->declare_parameter("dynamic_max_rel_z_m", dyn_filter_params_.max_rel_z_m);
  this->declare_parameter("dynamic_cluster_cell_m", dyn_filter_params_.cluster_cell_m);
  this->declare_parameter("dynamic_min_cluster_points", dyn_filter_params_.min_cluster_points);
  this->declare_parameter(
    "dynamic_max_cluster_diameter_m", dyn_filter_params_.max_cluster_diameter_m);
  this->declare_parameter("dynamic_cluster_xy_margin_m", dyn_filter_params_.cluster_xy_margin_m);
  this->declare_parameter("dynamic_ground_protect_z_m", dyn_filter_params_.ground_protect_z_m);
  this->declare_parameter("dynamic_max_dynamic_ratio", dyn_filter_params_.max_dynamic_ratio);
  this->declare_parameter("dynamic_min_static_points", dyn_filter_params_.min_static_points);

  // Kidnap recovery multi-yaw coarse relocalizer (0% normal CPU; fires only after persistent failure)
  this->declare_parameter("enable_coarse_relocalization", enable_coarse_relocalization_);
  this->declare_parameter("coarse_reloc_trigger_frames", coarse_reloc_trigger_frames_);
  this->declare_parameter("coarse_reloc_cooldown_sec", coarse_reloc_cooldown_sec_);
  this->declare_parameter("coarse_reloc_xy_radius_m", coarse_reloc_params_.xy_radius_m);
  this->declare_parameter("coarse_reloc_xy_step_m", coarse_reloc_params_.xy_step_m);
  this->declare_parameter("coarse_reloc_num_yaw_bins", coarse_reloc_params_.num_yaw_bins);
  this->declare_parameter(
    "coarse_reloc_min_gicp_inlier_ratio", coarse_reloc_params_.min_gicp_inlier_ratio);
  this->declare_parameter(
    "coarse_reloc_max_gicp_mean_error", coarse_reloc_params_.max_gicp_mean_error);
  this->declare_parameter(
    "coarse_reloc_min_euclid_inlier_ratio", coarse_reloc_params_.min_euclid_inlier_ratio);
  this->declare_parameter(
    "coarse_reloc_max_euclid_mean_dist_m", coarse_reloc_params_.max_euclid_mean_dist_m);
  this->declare_parameter(
    "coarse_reloc_max_refined_xy_m", coarse_reloc_params_.max_refined_xy_from_seed_m);

  this->get_parameter("num_threads", num_threads_);
  this->get_parameter("num_neighbors", num_neighbors_);
  this->get_parameter("max_iterations", max_iterations_);
  this->get_parameter("global_leaf_size", global_leaf_size_);
  this->get_parameter("registered_leaf_size", registered_leaf_size_);
  this->get_parameter("global_map_min_z", global_map_min_z_);
  this->get_parameter("global_map_max_z", global_map_max_z_);
  this->get_parameter("source_min_rel_z", source_min_rel_z_);
  this->get_parameter("source_max_rel_z", source_max_rel_z_);
  this->get_parameter("target_z_crop_margin_m", target_z_crop_margin_m_);
  this->get_parameter("max_dist_sq", max_dist_sq_);
  this->get_parameter("warmup_max_dist_sq", warmup_max_dist_sq_);
  this->get_parameter("freeze_during_lift", freeze_during_lift_);
  this->get_parameter("lift_settle_sec", lift_settle_sec_);
  this->get_parameter("publish_2d_tf", publish_2d_tf_);
  this->get_parameter("tf_smooth_tau_sec", tf_smooth_tau_sec_);
  tf_smooth_tau_sec_ = std::clamp(tf_smooth_tau_sec_, 0.0, 2.0);
  this->get_parameter("register_rate_hz", register_rate_hz_);
  register_rate_hz_ = std::clamp(register_rate_hz_, 0.5, 20.0);
  this->get_parameter("scan_window_sec", scan_window_sec_);
  this->get_parameter("max_accumulated_points", max_accumulated_points_);
  scan_window_.configure(
    scan_window_sec_, static_cast<std::size_t>(std::max(2000, max_accumulated_points_)));
  this->get_parameter("stationary_register_period_sec", throttle_params_.stationary_period_sec);
  this->get_parameter("stationary_dist_m", throttle_params_.stationary_dist_m);
  this->get_parameter("stationary_rot_deg", throttle_params_.stationary_rot_deg);
  this->get_parameter("backoff_period_sec", throttle_params_.backoff_period_sec);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("scan_topic", scan_topic_);
  this->get_parameter("odom_topic", odom_topic_);
  this->get_parameter("lifter_state_topic", lifter_state_topic_);
  this->get_parameter("chassis_twist_topic", chassis_twist_topic_);
  this->get_parameter("gimbal_rel_yaw_topic", gimbal_rel_yaw_topic_);
  this->get_parameter("base_frame", base_frame_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("lidar_frame", lidar_frame_);
  this->get_parameter("prior_pcd_file", prior_pcd_file_);
  this->get_parameter("init_pose", init_pose_);
  this->get_parameter("old_lidar_pose", old_lidar_pose_);
  this->get_parameter("use_isam2_smoother", use_isam2_smoother_);

  this->get_parameter("smoother_lag_sec", smoother_params_.lag_sec);
  this->get_parameter("smoother_odom_rot_sigma", smoother_params_.odom_rot_sigma);
  this->get_parameter("smoother_odom_xy_sigma", smoother_params_.odom_xy_sigma);
  this->get_parameter("smoother_odom_z_sigma", smoother_params_.odom_z_sigma);
  this->get_parameter("smoother_odom_dist_noise_ratio", smoother_params_.odom_dist_noise_ratio);
  this->get_parameter("smoother_tilt_threshold_deg", smoother_params_.tilt_threshold_deg);
  this->get_parameter("smoother_tilted_rp_sigma", smoother_params_.tilted_rp_sigma);
  this->get_parameter("smoother_tilted_z_sigma", smoother_params_.tilted_z_sigma);
  this->get_parameter("smoother_lift_z_sigma", smoother_params_.lift_z_sigma);
  this->get_parameter("smoother_min_inlier_ratio", smoother_params_.min_inlier_ratio);
  this->get_parameter("smoother_max_mean_error", smoother_params_.max_mean_error);
  this->get_parameter("smoother_max_trans_innovation_m", smoother_params_.max_trans_innovation_m);
  this->get_parameter("smoother_max_z_innovation_m", smoother_params_.max_z_innovation_m);
  this->get_parameter("smoother_z_innov_max_xy_m", smoother_params_.z_innov_max_xy_m);
  this->get_parameter(
    "smoother_z_innov_max_mean_error", smoother_params_.z_innov_max_mean_error);
  this->get_parameter("smoother_max_yaw_innovation_deg", smoother_params_.max_yaw_innovation_deg);
  this->get_parameter("smoother_warmup_frames", smoother_params_.warmup_frames);
  this->get_parameter(
    "smoother_init_max_trans_innovation_m", smoother_params_.init_max_trans_innovation_m);
  this->get_parameter(
    "smoother_init_max_yaw_innovation_deg", smoother_params_.init_max_yaw_innovation_deg);
  this->get_parameter("smoother_info_scale", smoother_params_.info_scale);
  this->get_parameter(
    "smoother_degenerate_trans_eig_thresh", smoother_params_.degenerate_trans_eig_thresh);
  this->get_parameter(
    "smoother_degenerate_trans_eig_ratio", smoother_params_.degenerate_trans_eig_ratio);
  this->get_parameter("smoother_degenerate_trans_info", smoother_params_.degenerate_trans_info);
  this->get_parameter("smoother_max_trans_info", smoother_params_.max_trans_info);
  this->get_parameter("smoother_max_rot_info", smoother_params_.max_rot_info);
  this->get_parameter("smoother_huber_k", smoother_params_.huber_k);
  this->get_parameter("smoother_wheel_odom_enable", smoother_params_.wheel_odom_enable);
  this->get_parameter("smoother_wheel_xy_sigma", smoother_params_.wheel_xy_sigma);
  this->get_parameter("smoother_wheel_slip_noise_ratio", smoother_params_.wheel_slip_noise_ratio);
  this->get_parameter(
    "smoother_wheel_lio_mismatch_thresh_m", smoother_params_.wheel_lio_mismatch_thresh_m);
  this->get_parameter(
    "smoother_wheel_lio_mismatch_inflate", smoother_params_.wheel_lio_mismatch_inflate);

  this->get_parameter("dynamic_filter_enable", dyn_filter_params_.enable);
  this->get_parameter("dynamic_dist_thresh_m", dyn_filter_params_.dist_thresh_m);
  this->get_parameter("dynamic_min_rel_z_m", dyn_filter_params_.min_rel_z_m);
  this->get_parameter("dynamic_max_rel_z_m", dyn_filter_params_.max_rel_z_m);
  this->get_parameter("dynamic_cluster_cell_m", dyn_filter_params_.cluster_cell_m);
  this->get_parameter("dynamic_min_cluster_points", dyn_filter_params_.min_cluster_points);
  this->get_parameter("dynamic_max_cluster_diameter_m", dyn_filter_params_.max_cluster_diameter_m);
  this->get_parameter("dynamic_cluster_xy_margin_m", dyn_filter_params_.cluster_xy_margin_m);
  this->get_parameter("dynamic_ground_protect_z_m", dyn_filter_params_.ground_protect_z_m);
  this->get_parameter("dynamic_max_dynamic_ratio", dyn_filter_params_.max_dynamic_ratio);
  this->get_parameter("dynamic_min_static_points", dyn_filter_params_.min_static_points);

  this->get_parameter("enable_coarse_relocalization", enable_coarse_relocalization_);
  this->get_parameter("coarse_reloc_trigger_frames", coarse_reloc_trigger_frames_);
  this->get_parameter("coarse_reloc_cooldown_sec", coarse_reloc_cooldown_sec_);
  this->get_parameter("coarse_reloc_xy_radius_m", coarse_reloc_params_.xy_radius_m);
  this->get_parameter("coarse_reloc_xy_step_m", coarse_reloc_params_.xy_step_m);
  this->get_parameter("coarse_reloc_num_yaw_bins", coarse_reloc_params_.num_yaw_bins);
  this->get_parameter(
    "coarse_reloc_min_gicp_inlier_ratio", coarse_reloc_params_.min_gicp_inlier_ratio);
  this->get_parameter(
    "coarse_reloc_max_gicp_mean_error", coarse_reloc_params_.max_gicp_mean_error);
  this->get_parameter(
    "coarse_reloc_min_euclid_inlier_ratio", coarse_reloc_params_.min_euclid_inlier_ratio);
  this->get_parameter(
    "coarse_reloc_max_euclid_mean_dist_m", coarse_reloc_params_.max_euclid_mean_dist_m);
  this->get_parameter(
    "coarse_reloc_max_refined_xy_m", coarse_reloc_params_.max_refined_xy_from_seed_m);

  num_threads_ = std::max(1, num_threads_);
  dyn_filter_params_.num_threads = num_threads_;
  dyn_filter_.setParams(dyn_filter_params_);
  coarse_reloc_params_.num_threads = num_threads_;
  coarse_relocalizer_.setParams(coarse_reloc_params_);

  // [x, y, z, roll, pitch, yaw] - init_pose parameters
  if (!init_pose_.empty() && init_pose_.size() >= 6) {
    result_t_.translation() << init_pose_[0], init_pose_[1], init_pose_[2];
    result_t_.linear() = (Eigen::AngleAxisd(init_pose_[5], Eigen::Vector3d::UnitZ()) *
                          Eigen::AngleAxisd(init_pose_[4], Eigen::Vector3d::UnitY()) *
                          Eigen::AngleAxisd(init_pose_[3], Eigen::Vector3d::UnitX()))
                           .toRotationMatrix();
  }
  previous_result_t_ = result_t_;

  if (old_lidar_pose_.size() >= 2) {
    turret_lever_arm_.x() = old_lidar_pose_[0];
    turret_lever_arm_.y() = old_lidar_pose_[1];
  }
  if (use_isam2_smoother_) {
    smoother_ = std::make_unique<LocalizationSmoother>(smoother_params_);
    WheelOdomIntegratorParams wparams;
    wparams.lever_arm_x_m = turret_lever_arm_.x();
    wparams.lever_arm_y_m = turret_lever_arm_.y();
    wheel_integrator_.setParams(wparams);
  }

  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  register_ = std::make_shared<
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  loadGlobalMap(prior_pcd_file_);

  dynamic_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "small_gicp_dynamic_cloud", 5);

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    scan_topic_, 10,
    std::bind(&SmallGicpRelocalizationNode::registeredPcdCallback, this, std::placeholders::_1));

  // Always subscribe to odom_topic_ so RegistrationThrottle and publish_2d_tf_ lever-arm
  // compensation work in both iSAM2 and stateless modes.
  if (!odom_topic_.empty()) {
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 20,
      std::bind(&SmallGicpRelocalizationNode::odometryCallback, this, std::placeholders::_1));
  }
  if (use_isam2_smoother_) {
    if (
      smoother_params_.wheel_odom_enable && !chassis_twist_topic_.empty() &&
      !gimbal_rel_yaw_topic_.empty())
    {
      chassis_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        chassis_twist_topic_, 50,
        std::bind(
          &SmallGicpRelocalizationNode::chassisTwistCallback, this, std::placeholders::_1));
      gimbal_rel_yaw_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        gimbal_rel_yaw_topic_, 50,
        std::bind(
          &SmallGicpRelocalizationNode::gimbalRelYawCallback, this, std::placeholders::_1));
    }
  }

  if (freeze_during_lift_) {
    lifter_sub_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
      lifter_state_topic_, 10,
      std::bind(&SmallGicpRelocalizationNode::lifterStateCallback, this, std::placeholders::_1));
  }

  initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&SmallGicpRelocalizationNode::initialPoseCallback, this, std::placeholders::_1));

  const int reg_period_ms =
    std::max(50, static_cast<int>(std::llround(1000.0 / register_rate_hz_)));
  register_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(reg_period_ms),
    std::bind(&SmallGicpRelocalizationNode::performRegistration, this));

  transform_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz
    std::bind(&SmallGicpRelocalizationNode::publishTransform, this));

  diag_timer_ = this->create_wall_timer(
    std::chrono::seconds(10), std::bind(&SmallGicpRelocalizationNode::publishDiagnostics, this));

  RCLCPP_INFO(
    this->get_logger(),
    "small_gicp_relocalization ready: scan='%s' rate=%.1fHz win=%.2fs smoother=%s lag=%.1fs "
    "reg_leaf=%.2fm max_dist_sq=%.2f freeze_lift=%s dyn_filter=%s(dist=%.2fm) threads=%d",
    scan_topic_.c_str(), register_rate_hz_, scan_window_sec_,
    use_isam2_smoother_ ? "ON" : "OFF", smoother_params_.lag_sec, registered_leaf_size_,
    max_dist_sq_, freeze_during_lift_ ? "ON" : "OFF", dyn_filter_params_.enable ? "ON" : "OFF",
    dyn_filter_params_.dist_thresh_m, num_threads_);
}

Eigen::Affine3d SmallGicpRelocalizationNode::poseVectorToAffine(
  const std::vector<double> & pose) const
{
  Eigen::Affine3d transform = Eigen::Affine3d::Identity();
  transform.translation() << pose[0], pose[1], pose[2];
  transform.linear() = (Eigen::AngleAxisd(pose[5], Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(pose[4], Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(pose[3], Eigen::Vector3d::UnitX()))
                         .toRotationMatrix();
  return transform;
}

void SmallGicpRelocalizationNode::loadGlobalMap(const std::string & file_name)
{
  const auto t0 = std::chrono::steady_clock::now();
  auto raw_map = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  if (file_name.empty() || pcl::io::loadPCDFile<pcl::PointXYZ>(file_name, *raw_map) == -1) {
    registration_enabled_ = false;
    RCLCPP_ERROR(this->get_logger(), "Couldn't read PCD file: %s", file_name.c_str());
    return;
  }
  const std::size_t raw_size = raw_map->points.size();
  const auto t1 = std::chrono::steady_clock::now();

  if (raw_map->empty()) {
    registration_enabled_ = false;
    RCLCPP_WARN(
      this->get_logger(),
      "Prior PCD file is unavailable or empty. Automatic GICP relocalization is disabled.");
    return;
  }

  Eigen::Affine3d pcd_to_base_frame = Eigen::Affine3d::Identity();
  if (!old_lidar_pose_.empty()) {
    if (old_lidar_pose_.size() < 6) {
      registration_enabled_ = false;
      RCLCPP_ERROR(this->get_logger(), "old_lidar_pose must be [x, y, z, roll, pitch, yaw]");
      return;
    }
    pcd_to_base_frame = poseVectorToAffine(old_lidar_pose_);
    RCLCPP_INFO_STREAM(
      this->get_logger(), "Using configured old_lidar_pose: translation = "
                            << pcd_to_base_frame.translation().transpose() << ", rpy = "
                            << pcd_to_base_frame.rotation().eulerAngles(0, 1, 2).transpose());
  } else {
    while (rclcpp::ok()) {
      try {
        if (!robot_base_frame_.empty() && robot_base_frame_ != base_frame_) {
          // Strip revolute yaw rotation between spinning chassis (base_frame_) and turret
          // (robot_base_frame_) so prior PCD alignment matches loam_interface's zero-yaw anchor.
          auto tf_b_g = tf_buffer_->lookupTransform(
            base_frame_, robot_base_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
          auto tf_g_l = tf_buffer_->lookupTransform(
            robot_base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
          const Eigen::Vector3d t_b_g(
            tf_b_g.transform.translation.x, tf_b_g.transform.translation.y,
            tf_b_g.transform.translation.z);
          pcd_to_base_frame =
            Eigen::Translation3d(t_b_g) * tf2::transformToEigen(tf_g_l.transform);
          RCLCPP_INFO_STREAM(
            this->get_logger(), "Using spin-immune TF "
                                  << base_frame_ << " <- " << robot_base_frame_ << " <- "
                                  << lidar_frame_ << ": translation = "
                                  << pcd_to_base_frame.translation().transpose() << ", rpy = "
                                  << pcd_to_base_frame.rotation().eulerAngles(0, 1, 2).transpose());
        } else {
          auto tf_stamped = tf_buffer_->lookupTransform(
            base_frame_, lidar_frame_, this->now(), rclcpp::Duration::from_seconds(1.0));
          pcd_to_base_frame = tf2::transformToEigen(tf_stamped.transform);
          RCLCPP_INFO_STREAM(
            this->get_logger(), "Using current TF "
                                  << base_frame_ << " <- " << lidar_frame_ << ": translation = "
                                  << pcd_to_base_frame.translation().transpose() << ", rpy = "
                                  << pcd_to_base_frame.rotation().eulerAngles(0, 1, 2).transpose());
        }
        break;
      } catch (tf2::TransformException & ex) {
        RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s Retrying...", ex.what());
        rclcpp::sleep_for(std::chrono::seconds(1));
      }
    }
  }

  // Downsample BEFORE transforming (~30x fewer points transformed) and release raw_map immediately
  const auto t2 = std::chrono::steady_clock::now();
  target_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *raw_map, global_leaf_size_, num_threads_);
  raw_map.reset();
  const auto t3 = std::chrono::steady_clock::now();

  if (!target_ || target_->empty()) {
    registration_enabled_ = false;
    RCLCPP_WARN(this->get_logger(), "Downsampled prior map is empty; disabling GICP.");
    return;
  }

  transformPointCovarianceInPlace(*target_, pcd_to_base_frame);

  // Optional map-frame Z crop (strips >3.8 m stadium roof/skybox bloat before covariance & KdTree)
  if (
    global_map_min_z_ < global_map_max_z_ &&
    (global_map_min_z_ > -99.0 || global_map_max_z_ < 99.0))
  {
    const std::size_t before_z = target_->points.size();
    std::size_t write_idx = 0;
    for (std::size_t i = 0; i < before_z; ++i) {
      const float z = target_->points[i].z;
      if (z >= static_cast<float>(global_map_min_z_) && z <= static_cast<float>(global_map_max_z_))
      {
        if (write_idx != i) {
          target_->points[write_idx] = target_->points[i];
        }
        ++write_idx;
      }
    }
    if (write_idx >= 100U) {
      target_->points.resize(write_idx);
      target_->width = static_cast<std::uint32_t>(write_idx);
      target_->height = 1;
      RCLCPP_INFO(
        this->get_logger(), "Cropped prior map Z in [%.2f, %.2f]m: %zu -> %zu pts",
        global_map_min_z_, global_map_max_z_, before_z, write_idx);
    }
  }
  if (!target_->points.empty()) {
    double min_z = target_->points[0].z;
    double max_z = target_->points[0].z;
    for (const auto & pt : target_->points) {
      if (pt.z < min_z) {
        min_z = pt.z;
      }
      if (pt.z > max_z) {
        max_z = pt.z;
      }
    }
    target_min_z_ = min_z;
    target_max_z_ = max_z;
    has_target_z_bounds_ = (target_max_z_ > target_min_z_);
    RCLCPP_INFO(
      this->get_logger(),
      "Computed prior map Z bounds: [%.2f, %.2f]m (target_z_crop_margin_m=%.2f)",
      target_min_z_, target_max_z_, target_z_crop_margin_m_);
  }
  const auto t4 = std::chrono::steady_clock::now();

  small_gicp::estimate_covariances_omp(*target_, num_neighbors_, num_threads_);
  const auto t5 = std::chrono::steady_clock::now();

  target_tree_ = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
    target_, small_gicp::KdTreeBuilderOMP(num_threads_));
  const auto t6 = std::chrono::steady_clock::now();

  auto ms = [](auto a, auto b) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(b - a).count();
  };
  RCLCPP_INFO(
    this->get_logger(),
    "Loaded global map: %zu -> %zu pts (load=%ldms downsample=%ldms transform=%ldms "
    "cov=%ldms kdtree=%ldms total=%ldms)",
    raw_size, target_->size(), ms(t0, t1), ms(t2, t3), ms(t3, t4), ms(t4, t5), ms(t5, t6),
    ms(t0, t6));
}

void SmallGicpRelocalizationNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  Eigen::Quaterniond q(
    msg->pose.pose.orientation.w, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z);
  if (q.squaredNorm() > 1e-12) {
    q.normalize();
  } else {
    q = Eigen::Quaterniond::Identity();
  }
  pose.linear() = q.toRotationMatrix();

  std::lock_guard<std::mutex> lock(data_mtx_);
  latest_odom_body_ = pose;
  latest_odom_stamp_sec_ = rclcpp::Time(msg->header.stamp).seconds();
  has_odom_ = true;
  const double odom_yaw = std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
  wheel_integrator_.pushOdomYaw(latest_odom_stamp_sec_, odom_yaw);
}

void SmallGicpRelocalizationNode::gimbalRelYawCallback(
  const std_msgs::msg::Float32::SharedPtr msg)
{
  const double stamp_sec = this->now().seconds();
  std::lock_guard<std::mutex> lock(data_mtx_);
  wheel_integrator_.pushGimbalRelYaw(stamp_sec, static_cast<double>(msg->data));
}

void SmallGicpRelocalizationNode::chassisTwistCallback(
  const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  if (stamp_sec <= 0.0) {
    stamp_sec = this->now().seconds();
  }
  std::lock_guard<std::mutex> lock(data_mtx_);
  wheel_integrator_.pushChassisTwist(
    stamp_sec, msg->twist.linear.x, msg->twist.linear.y, msg->twist.angular.z);
}

void SmallGicpRelocalizationNode::lifterStateCallback(
  const std_msgs::msg::Int32MultiArray::SharedPtr msg)
{
  if (msg->data.size() < 2) {
    return;
  }
  const int pos = msg->data[0];  // 0=TOP, 1=BOTTOM, 2=MIDDLE
  const bool transformable = (msg->data[1] != 0);
  const double now_sec = this->now().seconds();

  std::lock_guard<std::mutex> lock(data_mtx_);
  const bool was_transformable = lifter_transformable_;
  const int prev_pos = lifter_pos_;
  lifter_transformable_ = transformable;
  lifter_pos_ = pos;

  if (!transformable) {
    // Drop pre-lift + mid-stroke points to prevent -91.2 mm vertical smear during GICP
    accumulated_cloud_->clear();
    scan_window_.clear();
    lift_settled_since_sec_ = -1.0;
    crossed_lift_pending_ = true;
    return;
  }

  if (!was_transformable && transformable) {
    accumulated_cloud_->clear();
    scan_window_.clear();
    lift_settled_since_sec_ = now_sec;
    crossed_lift_pending_ = true;
  } else if (pos != prev_pos) {
    crossed_lift_pending_ = true;
  }
}

void SmallGicpRelocalizationNode::registeredPcdCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  const double now_sec = this->now().seconds();
  std::lock_guard<std::mutex> lock(data_mtx_);
  // Always keep last_scan_time_ fresh so map->odom TF never goes stale during lifter freeze
  last_scan_time_ = msg->header.stamp;
  current_scan_frame_id_ = msg->header.frame_id;
  has_scan_time_ = true;

  if (freeze_during_lift_) {
    if (!lifter_transformable_) {
      ++dropped_lift_scans_;
      return;
    }
    if (lift_settled_since_sec_ >= 0.0 && (now_sec - lift_settled_since_sec_) < lift_settle_sec_) {
      ++dropped_lift_scans_;
      return;
    }
  }

  if (scan_window_sec_ > 0.0) {
    auto frame = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    appendFinitePoints(*msg, *frame);
    const double scan_stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
    scan_window_.pushScan(scan_stamp_sec > 0.0 ? scan_stamp_sec : now_sec, std::move(frame));
    return;
  }

  appendFinitePoints(*msg, *accumulated_cloud_);
  if (static_cast<int>(accumulated_cloud_->size()) > max_accumulated_points_) {
    accumulated_cloud_ = small_gicp::voxelgrid_sampling_omp<
      pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
      *accumulated_cloud_, registered_leaf_size_, num_threads_);
  }
}

void SmallGicpRelocalizationNode::performRegistration()
{
  if (!registration_enabled_ || !target_ || !target_tree_) {
    return;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr batch;
  bool has_odom = false;
  Eigen::Isometry3d odom_body = Eigen::Isometry3d::Identity();
  double odom_stamp_sec = 0.0;
  bool crossed_lift = false;
  bool paused_for_lift = false;
  const double now_sec = this->now().seconds();

  bool reset_pending = false;
  {
    std::lock_guard<std::mutex> rlock(result_mtx_);
    reset_pending = smoother_reset_pending_;
  }
  const auto now_wall = std::chrono::steady_clock::now();
  const double now_wall_sec =
    std::chrono::duration<double>(now_wall.time_since_epoch()).count();

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (reset_pending) {
      has_last_reg_state_ = false;
      reg_consec_not_converged_ = 0;
    }
    if (freeze_during_lift_) {
      const bool settling = (lift_settled_since_sec_ >= 0.0) &&
                            ((now_sec - lift_settled_since_sec_) < lift_settle_sec_);
      if (!lifter_transformable_ || settling) {
        paused_for_lift = true;
      }
    }
    has_odom = has_odom_;
    odom_body = latest_odom_body_;
    odom_stamp_sec = has_odom ? latest_odom_stamp_sec_ : last_scan_time_.seconds();

    if (!paused_for_lift && has_odom && !reset_pending) {
      const bool in_warmup = (use_isam2_smoother_ && smoother_) ? smoother_->inWarmup() : (reg_total_ < 3);
      double moved_dist = 0.0;
      double rotated_deg = 0.0;
      if (!has_turret_lever_arm_tf_ && !robot_base_frame_.empty() && !lidar_frame_.empty()) {
        try {
          if (tf_buffer_->canTransform(robot_base_frame_, lidar_frame_, tf2::TimePointZero)) {
            const auto tf_g_l =
              tf_buffer_->lookupTransform(robot_base_frame_, lidar_frame_, tf2::TimePointZero);
            turret_lever_arm_ = Eigen::Vector3d(
              tf_g_l.transform.translation.x, tf_g_l.transform.translation.y,
              tf_g_l.transform.translation.z);
            has_turret_lever_arm_tf_ = true;
            if (use_isam2_smoother_) {
              WheelOdomIntegratorParams wparams;
              wparams.lever_arm_x_m = turret_lever_arm_.x();
              wparams.lever_arm_y_m = turret_lever_arm_.y();
              wheel_integrator_.setParams(wparams);
            }
          }
        } catch (const tf2::TransformException &) {
          // Retry on next cycle
        }
      }
      if (has_last_reg_state_) {
        // Compute displacement at turret spin center (undoing off-center LiDAR lever arm) so
        // pure in-place gimbal patrol spin does not defeat stationary_register_period_sec.
        const Eigen::Vector3d lever_arm(turret_lever_arm_.x(), turret_lever_arm_.y(), 0.0);
        const Eigen::Vector3d p_prev_center = last_reg_odom_body_ * (-lever_arm);
        const Eigen::Vector3d p_cur_center = odom_body * (-lever_arm);
        moved_dist = (p_cur_center - p_prev_center).norm();
        const Eigen::Isometry3d delta = last_reg_odom_body_.inverse() * odom_body;
        if (lever_arm.head<2>().norm() > 0.02) {
          // On off-center turret-mounted LiDAR, ignore pure in-place Z yaw spin for stationary
          // throttling while still waking immediately on any pitch/roll tilt change.
          const double cos_tilt = std::clamp(delta.linear()(2, 2), -1.0, 1.0);
          rotated_deg = std::acos(cos_tilt) * (180.0 / M_PI);
        } else {
          const Eigen::AngleAxisd aa(delta.linear());
          rotated_deg = std::abs(aa.angle()) * (180.0 / M_PI);
        }
      }
      const double elapsed = now_wall_sec - last_reg_wall_sec_;
      if (shouldSkipRegistrationCycle(
            in_warmup, has_last_reg_state_, last_reg_converged_, elapsed, moved_dist, rotated_deg,
            reg_consec_not_converged_, throttle_params_))
      {
        ++reg_skipped_throttle_;
        if (scan_window_sec_ <= 0.0) {
          // Legacy single-buffer mode: keep freshest scan tail so subscriber never spins OpenMP.
          const size_t keep_pts = static_cast<size_t>(std::max(1000, max_accumulated_points_ / 3));
          if (accumulated_cloud_->size() > keep_pts) {
            const size_t drop = accumulated_cloud_->size() - keep_pts;
            accumulated_cloud_->points.erase(
              accumulated_cloud_->points.begin(),
              accumulated_cloud_->points.begin() + static_cast<std::ptrdiff_t>(drop));
            accumulated_cloud_->width = static_cast<uint32_t>(accumulated_cloud_->points.size());
            accumulated_cloud_->height = 1;
          }
        }
        return;
      }
    }

    if (!paused_for_lift) {
      if (scan_window_sec_ > 0.0) {
        if (scan_window_.hasNewSinceSnapshot()) {
          batch = scan_window_.buildSnapshot();
          crossed_lift = crossed_lift_pending_;
          crossed_lift_pending_ = false;
        } else {
          // No new scan frame arrived yet (e.g., 4 Hz timer between 10 Hz scans): wait cleanly.
          return;
        }
      } else if (!accumulated_cloud_->empty()) {
        batch = accumulated_cloud_;
        accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        crossed_lift = crossed_lift_pending_;
        crossed_lift_pending_ = false;
      }
    }
  }

  if (paused_for_lift) {
    return;
  }

  if (!batch || batch->empty()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000, "No accumulated points to process.");
    return;
  }

  const auto t_reg0 = std::chrono::steady_clock::now();

  // Optional gravity-aligned relative-Z crop on live scan batch to match global_map_min/max_z
  // AND actual prior-map Z bounds so stadium ceilings/open-sky rays never dilute inlier_ratio.
  const bool use_rel_z_crop =
    has_odom && source_min_rel_z_ < source_max_rel_z_ &&
    (source_min_rel_z_ > -99.0 || source_max_rel_z_ < 99.0);
  const bool use_target_z_crop = has_target_z_bounds_ && target_z_crop_margin_m_ > 0.0;
  if (use_rel_z_crop || use_target_z_crop) {
    float z_lo = -1e6f;
    float z_hi = 1e6f;
    if (use_rel_z_crop) {
      z_lo = static_cast<float>(odom_body.translation().z() + source_min_rel_z_);
      z_hi = static_cast<float>(odom_body.translation().z() + source_max_rel_z_);
    }
    if (use_target_z_crop) {
      double map_to_odom_z = 0.0;
      {
        std::lock_guard<std::mutex> rlock(result_mtx_);
        map_to_odom_z = previous_result_t_.translation().z();
      }
      z_lo = std::max(z_lo, static_cast<float>(target_min_z_ - map_to_odom_z - target_z_crop_margin_m_));
      z_hi = std::min(z_hi, static_cast<float>(target_max_z_ - map_to_odom_z + target_z_crop_margin_m_));
    }
    if (z_lo < z_hi) {
      auto filtered_batch = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      filtered_batch->points.reserve(batch->points.size());
      for (const auto & pt : batch->points) {
        if (pt.z >= z_lo && pt.z <= z_hi) {
          filtered_batch->points.push_back(pt);
        }
      }
      if (filtered_batch->points.size() >= 50U) {
        filtered_batch->width = static_cast<std::uint32_t>(filtered_batch->points.size());
        filtered_batch->height = 1;
        filtered_batch->is_dense = true;
        batch = std::move(filtered_batch);
      }
    }
  }

  // Smoother mode: express source cloud in body-centered frame so GICP's 6x6 Hessian H
  // has zero lever-arm coupling to the distant odom origin and cleanly decouples tunnel axes.
  if (use_isam2_smoother_ && smoother_ && has_odom) {
    Eigen::Isometry3d seed_map_to_odom = Eigen::Isometry3d::Identity();
    bool do_reset = false;
    {
      std::lock_guard<std::mutex> rlock(result_mtx_);
      seed_map_to_odom = previous_result_t_;
      do_reset = smoother_reset_pending_;
      smoother_reset_pending_ = false;
    }

    const double curr_odom_yaw = std::atan2(odom_body.linear()(1, 0), odom_body.linear()(0, 0));
    if (do_reset || !smoother_->isInitialized()) {
      smoother_->reset(seed_map_to_odom, odom_body, odom_stamp_sec);
      coarse_anchor_map_body_ = seed_map_to_odom * odom_body;
      has_coarse_anchor_ = true;
      std::lock_guard<std::mutex> lock(data_mtx_);
      has_prev_smoother_odom_ = true;
      prev_smoother_odom_stamp_sec_ = odom_stamp_sec;
      prev_smoother_odom_yaw_rad_ = curr_odom_yaw;
    }

    const Eigen::Isometry3d pred_map_body = smoother_->predictMapBody(odom_body);

    // Downsample directly into PointCovariance once, then shift to body-centered frame
    source_ = small_gicp::voxelgrid_sampling_omp<
      pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
      *batch, registered_leaf_size_, num_threads_);
    if (!source_ || source_->empty()) {
      return;
    }
    transformPointCovarianceInPlace(*source_, Eigen::Affine3d(odom_body.inverse()));

    // Layer 1: strip dynamic/parked non-map vehicle clusters BEFORE covariance estimation & GICP.
    // Automatically bypassed during warmup or consecutive non-convergence so recovery never strips walls.
    if (dyn_filter_params_.enable) {
      const bool bypass_dyn =
        smoother_->inWarmup() || reg_consec_not_converged_ >= 2 || reg_consec_poor_fit_ >= 2;
      const bool pub_dyn =
        dynamic_cloud_pub_ && (dynamic_cloud_pub_->get_subscription_count() > 0);
      const auto t_dyn0 = std::chrono::steady_clock::now();
      const auto dyn_res =
        dyn_filter_.filter(source_, *target_tree_, pred_map_body, bypass_dyn, pub_dyn);
      const double dyn_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_dyn0)
          .count();
      if (dyn_res.applied) {
        source_ = dyn_res.static_cloud;
        {
          std::lock_guard<std::mutex> lock(data_mtx_);
          ++dyn_filter_runs_;
          dyn_ms_sum_ += dyn_ms;
          dyn_pts_sum_ += dyn_res.dynamic_points;
          if (dyn_res.input_points > 0) {
            dyn_ratio_sum_ += static_cast<double>(dyn_res.dynamic_points) /
                              static_cast<double>(dyn_res.input_points);
          }
          if (dyn_res.fallback_triggered) {
            ++dyn_fallback_count_;
          }
        }
        if (pub_dyn && dyn_res.dynamic_cloud_map) {
          sensor_msgs::msg::PointCloud2 dyn_msg;
          pcl::toROSMsg(*dyn_res.dynamic_cloud_map, dyn_msg);
          dyn_msg.header.frame_id = map_frame_;
          {
            std::lock_guard<std::mutex> lock(data_mtx_);
            dyn_msg.header.stamp = has_scan_time_ ? last_scan_time_ : this->now();
          }
          dynamic_cloud_pub_->publish(dyn_msg);
        }
      }
    }

    small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

    // Note: unused source_tree_ removed (GICPFactor::linearize queries target_tree_ only).
    const bool in_warmup = smoother_->inWarmup();
    const bool wide_recovery =
      in_warmup || reg_consec_not_converged_ >= 3 || reg_consec_poor_fit_ >= 3;
    register_->reduction.num_threads = num_threads_;
    register_->rejector.max_dist_sq =
      wide_recovery ? std::max(max_dist_sq_, warmup_max_dist_sq_) : max_dist_sq_;
    // Allow extra iterations during initial warmup so large initial pose offsets snap on frame 1,
    // while capping post-warmup iterations to prevent runaway recovery spikes.
    register_->optimizer.max_iterations =
      in_warmup ? std::max(max_iterations_, max_iterations_ + 15) : max_iterations_;

    const auto result = register_->align(*target_, *source_, *target_tree_, pred_map_body);
    const auto t_reg1 = std::chrono::steady_clock::now();
    reg_consec_not_converged_ = result.converged ? 0 : (reg_consec_not_converged_ + 1);
    has_last_reg_state_ = true;
    last_reg_converged_ = result.converged;
    last_reg_wall_sec_ =
      std::chrono::duration<double>(t_reg1.time_since_epoch()).count();
    last_reg_odom_body_ = odom_body;

    GicpMeasurement meas;
    meas.valid = true;
    meas.converged = result.converged;
    meas.T_map_body = result.T_target_source;
    meas.H = result.H;
    meas.inlier_ratio =
      (!source_->empty())
        ? (static_cast<double>(result.num_inliers) / static_cast<double>(source_->size()))
        : 0.0;
    meas.mean_error = (result.num_inliers > 0)
                        ? (result.error / static_cast<double>(result.num_inliers))
                        : std::numeric_limits<double>::infinity();

    const bool is_tilted =
      LocalizationSmoother::isPoseTilted(odom_body, smoother_params_.tilt_threshold_deg);

    WheelOdomMeasurement wheel_meas;
    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      if (has_prev_smoother_odom_ && smoother_params_.wheel_odom_enable) {
        wheel_meas = wheel_integrator_.consumeWindow(
          prev_smoother_odom_stamp_sec_, odom_stamp_sec,
          prev_smoother_odom_yaw_rad_, curr_odom_yaw);
      }
      has_prev_smoother_odom_ = true;
      prev_smoother_odom_stamp_sec_ = odom_stamp_sec;
      prev_smoother_odom_yaw_rad_ = curr_odom_yaw;
    }

    const auto t_sm0 = std::chrono::steady_clock::now();
    const auto step =
      smoother_->update(odom_stamp_sec, odom_body, meas, is_tilted, crossed_lift, wheel_meas);
    const auto t_sm1 = std::chrono::steady_clock::now();

    const bool poor_fit =
      !step.priorAccepted() ||
      (meas.inlier_ratio < coarse_trigger_inlier_ratio_) ||
      (meas.mean_error > coarse_trigger_mean_error_);
    reg_consec_poor_fit_ = poor_fit ? (reg_consec_poor_fit_ + 1) : 0;
    if (!poor_fit) {
      coarse_anchor_map_body_ = step.T_map_body_opt;
      has_coarse_anchor_ = true;
    }
    // Keep registration at full rate while fit is degraded so kidnap recovery triggers within ~1.25s.
    last_reg_converged_ = step.priorAccepted() && !poor_fit;

    Eigen::Isometry3d final_map_to_odom = step.T_map_odom_opt;
    bool coarse_recovered = false;
    const double now_wall_sec =
      std::chrono::duration<double>(t_sm1.time_since_epoch()).count();
    if (
      enable_coarse_relocalization_ &&
      reg_consec_poor_fit_ >= static_cast<std::size_t>(std::max(2, coarse_reloc_trigger_frames_)) &&
      (now_wall_sec - last_coarse_reloc_wall_sec_) >= std::max(0.5, coarse_reloc_cooldown_sec_))
    {
      last_coarse_reloc_wall_sec_ = now_wall_sec;
      ++coarse_reloc_attempts_;
      auto cres =
        coarse_relocalizer_.relocalize(*target_, *target_tree_, *source_, pred_map_body);
      // If a bogus intermediate GICP jump dragged pred_map_body away from the pre-fault /
      // initialpose anchor, retry coarse search around coarse_anchor_map_body_ immediately.
      if (
        !cres.accepted() && has_coarse_anchor_ &&
        (coarse_anchor_map_body_.translation() - pred_map_body.translation()).head<2>().norm() > 0.6)
      {
        const auto cres_anchor = coarse_relocalizer_.relocalize(
          *target_, *target_tree_, *source_, coarse_anchor_map_body_);
        if (cres_anchor.accepted()) {
          cres = cres_anchor;
        }
      }
      if (cres.accepted()) {
        ++coarse_reloc_successes_;
        final_map_to_odom = cres.T_map_body * odom_body.inverse();
        smoother_->reset(final_map_to_odom, odom_body, odom_stamp_sec);
        reg_consec_not_converged_ = 0;
        reg_consec_poor_fit_ = 0;
        last_reg_converged_ = true;
        coarse_recovered = true;
        RCLCPP_WARN(
          this->get_logger(),
          "[SGR_COARSE] Kidnap recovered in %.1fms (hyps=%zu ref=%zu): "
          "gicp(inl=%.2f,err=%.3f) euc(inl=%.2f,d=%.3fm) -> map_body=(%.2f,%.2f,%.2f)",
          cres.elapsed_ms, cres.hypotheses_evaluated, cres.refined_evaluated,
          cres.gicp_inlier_ratio, cres.gicp_mean_error,
          cres.euclid_inlier_ratio, cres.euclid_mean_dist_m,
          cres.T_map_body.translation().x(), cres.T_map_body.translation().y(),
          cres.T_map_body.translation().z());
      } else {
        RCLCPP_WARN(
          this->get_logger(),
          "[SGR_COARSE] Relocalization %s in %.1fms (hyps=%zu ref=%zu): "
          "gicp(inl=%.2f,err=%.3f) euc(inl=%.2f,d=%.3fm)",
          coarseRelocStatusToString(cres.status), cres.elapsed_ms,
          cres.hypotheses_evaluated, cres.refined_evaluated,
          cres.gicp_inlier_ratio, cres.gicp_mean_error,
          cres.euclid_inlier_ratio, cres.euclid_mean_dist_m);
      }
    }

    {
      std::lock_guard<std::mutex> rlock(result_mtx_);
      // Preserve any /initialpose reset that arrived while align() was running
      if (!smoother_reset_pending_) {
        result_t_ = previous_result_t_ = final_map_to_odom;
        if (coarse_recovered) {
          tf_smooth_reset_pending_ = true;
        }
      }
    }
    if (coarse_recovered) {
      publishTransform();
    }

    const double reg_ms = std::chrono::duration<double, std::milli>(t_reg1 - t_reg0).count();
    const double smooth_ms = std::chrono::duration<double, std::milli>(t_sm1 - t_sm0).count();

    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      ++reg_total_;
      reg_ms_sum_ += reg_ms;
      smooth_ms_sum_ += smooth_ms;
      last_inlier_ratio_ = meas.inlier_ratio;
      last_mean_error_ = meas.mean_error;
      last_lambda_min_t_ = step.lambda_min_t;
      last_lambda_max_t_ = step.lambda_max_t;
      if (step.wheel_factor_attached) {
        ++wheel_factors_used_;
      }
      if (step.wheel_lio_mismatch) {
        ++wheel_lio_mismatches_;
      }
      if (step.priorAccepted()) {
        ++reg_accepted_;
        if (step.degenerate_trans_axes > 0) {
          ++reg_degen_steps_;
        }
      } else {
        ++reg_odom_only_;
        if (step.prior_status == PriorStatus::REJECTED_LOW_INLIER_RATIO) {
          ++reg_rej_inlier_;
        } else if (step.prior_status == PriorStatus::REJECTED_HIGH_MEAN_ERROR) {
          ++reg_rej_error_;
        } else if (
          step.prior_status == PriorStatus::REJECTED_INNOVATION_TRANS ||
          step.prior_status == PriorStatus::REJECTED_INNOVATION_YAW) {
          ++reg_rej_innov_;
        }
      }
    }

    if (step.prior_status == PriorStatus::ACCEPTED_WARMUP_SNAP) {
      RCLCPP_INFO(
        this->get_logger(),
        "[SGR] Warmup snap: innov=%.3fm(xy=%.2f,z=%.2f)/%.1fdeg inl=%.2f err=%.3f",
        step.innovation_trans_m, step.innovation_xy_m, step.innovation_z_m,
        step.innovation_yaw_deg, meas.inlier_ratio, meas.mean_error);
    } else if (!step.priorAccepted()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "[SGR] Prior %s (odom-only step): inl=%.2f err=%.3f innov=%.3fm(xy=%.2f,z=%.2f)/%.1fdeg",
        priorStatusToString(step.prior_status), meas.inlier_ratio, meas.mean_error,
        step.innovation_trans_m, step.innovation_xy_m, step.innovation_z_m,
        step.innovation_yaw_deg);
    }
    return;
  }

  // Legacy stateless mode (use_isam2_smoother == false, or waiting for initial lidar_odometry)
  Eigen::Isometry3d guess = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> rlock(result_mtx_);
    guess = previous_result_t_;
  }

  source_ = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointCovariance>>(
    *batch, registered_leaf_size_, num_threads_);
  if (!source_ || source_->empty()) {
    return;
  }

  if (dyn_filter_params_.enable) {
    const bool bypass_dyn = (reg_total_ < 2) || (reg_consec_not_converged_ >= 2);
    const bool pub_dyn =
      dynamic_cloud_pub_ && (dynamic_cloud_pub_->get_subscription_count() > 0);
    const Eigen::Vector3d sensor_orig =
      has_odom ? Eigen::Vector3d(odom_body.translation()) : Eigen::Vector3d::Zero();
    const auto t_dyn0 = std::chrono::steady_clock::now();
    const auto dyn_res =
      dyn_filter_.filter(source_, *target_tree_, guess, bypass_dyn, pub_dyn, sensor_orig);
    const double dyn_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_dyn0).count();
    if (dyn_res.applied) {
      source_ = dyn_res.static_cloud;
      {
        std::lock_guard<std::mutex> lock(data_mtx_);
        ++dyn_filter_runs_;
        dyn_ms_sum_ += dyn_ms;
        dyn_pts_sum_ += dyn_res.dynamic_points;
        if (dyn_res.input_points > 0) {
          dyn_ratio_sum_ += static_cast<double>(dyn_res.dynamic_points) /
                            static_cast<double>(dyn_res.input_points);
        }
        if (dyn_res.fallback_triggered) {
          ++dyn_fallback_count_;
        }
      }
      if (pub_dyn && dyn_res.dynamic_cloud_map) {
        sensor_msgs::msg::PointCloud2 dyn_msg;
        pcl::toROSMsg(*dyn_res.dynamic_cloud_map, dyn_msg);
        dyn_msg.header.frame_id = map_frame_;
        {
          std::lock_guard<std::mutex> lock(data_mtx_);
          dyn_msg.header.stamp = has_scan_time_ ? last_scan_time_ : this->now();
        }
        dynamic_cloud_pub_->publish(dyn_msg);
      }
    }
  }

  small_gicp::estimate_covariances_omp(*source_, num_neighbors_, num_threads_);

  // Unused source_tree_ removed in both modes.
  register_->reduction.num_threads = num_threads_;
  register_->rejector.max_dist_sq = max_dist_sq_;
  register_->optimizer.max_iterations = max_iterations_;

  const auto result = register_->align(*target_, *source_, *target_tree_, guess);
  const auto t_reg1 = std::chrono::steady_clock::now();
  const double reg_ms = std::chrono::duration<double, std::milli>(t_reg1 - t_reg0).count();
  reg_consec_not_converged_ = result.converged ? 0 : (reg_consec_not_converged_ + 1);
  has_last_reg_state_ = true;
  last_reg_converged_ = result.converged;
  last_reg_wall_sec_ = std::chrono::duration<double>(t_reg1.time_since_epoch()).count();
  if (has_odom) {
    last_reg_odom_body_ = odom_body;
  }

  if (result.converged) {
    std::lock_guard<std::mutex> rlock(result_mtx_);
    result_t_ = previous_result_t_ = result.T_target_source;
  } else {
    RCLCPP_WARN(this->get_logger(), "GICP did not converge.");
  }

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    ++reg_total_;
    reg_ms_sum_ += reg_ms;
    if (result.converged) {
      ++reg_accepted_;
    } else {
      ++reg_odom_only_;
    }
  }
}

void SmallGicpRelocalizationNode::publishTransform()
{
  Eigen::Isometry3d target_t = Eigen::Isometry3d::Identity();
  bool reset_smooth = false;
  {
    std::lock_guard<std::mutex> rlock(result_mtx_);
    target_t = result_t_;
    reset_smooth = tf_smooth_reset_pending_;
    tf_smooth_reset_pending_ = false;
  }
  if (target_t.matrix().isZero()) {
    return;
  }

  // Smooth small 4 Hz GICP/iSAM2 corrections across 20 Hz TF broadcasts so map->odom glides
  // continuously; snap immediately on startup, /initialpose, or large coarse-reloc corrections.
  const auto steady_now = std::chrono::steady_clock::now();
  Eigen::Isometry3d current_t = target_t;
  if (tf_smooth_tau_sec_ > 1e-4) {
    if (!has_smoothed_tf_ || reset_smooth) {
      smoothed_tf_ = target_t;
      has_smoothed_tf_ = true;
    } else {
      const double dt = std::clamp(
        std::chrono::duration<double>(steady_now - last_tf_pub_steady_).count(), 0.001, 0.25);
      const Eigen::Vector3d d_trans = target_t.translation() - smoothed_tf_.translation();
      const Eigen::Quaterniond q_cur(smoothed_tf_.linear());
      Eigen::Quaterniond q_tgt(target_t.linear());
      if (q_cur.dot(q_tgt) < 0.0) {
        q_tgt.coeffs() = -q_tgt.coeffs();
      }
      const double d_rot = 2.0 * std::acos(std::clamp(std::abs(q_cur.dot(q_tgt)), 0.0, 1.0));
      if (d_trans.norm() > tf_smooth_snap_trans_m_ || d_rot > tf_smooth_snap_yaw_rad_) {
        smoothed_tf_ = target_t;
      } else {
        const double alpha = 1.0 - std::exp(-dt / tf_smooth_tau_sec_);
        smoothed_tf_.translation() += alpha * d_trans;
        smoothed_tf_.linear() = q_cur.slerp(alpha, q_tgt).normalized().toRotationMatrix();
      }
    }
    last_tf_pub_steady_ = steady_now;
    current_t = smoothed_tf_;
  }

  const rclcpp::Time now_time = this->now();
  rclcpp::Time stamp;
  bool has_odom = false;
  Eigen::Isometry3d odom_body = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!has_scan_time_) {
      stamp = now_time;
    } else {
      stamp = last_scan_time_;
      const int64_t lead_ns = now_time.nanoseconds() - stamp.nanoseconds();
      // When node clock and scan timestamps are synchronized (sim /clock or real-robot clock),
      // advance stamp to now() on the 20 Hz TF heartbeat so map->odom stays ahead of 50 Hz
      // fast-odom lookups even while 10 Hz Point-LIO scans lag by ~100 ms.
      if (now_time.nanoseconds() > 0 && lead_ns > 0 && lead_ns < 2'000'000'000LL) {
        stamp = now_time;
      }
    }
    has_odom = has_odom_;
    odom_body = latest_odom_body_;
  }
  if (stamp.nanoseconds() == 0) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_stamped;
  // Post-date slightly (+0.15 s) so 20 Hz map->odom heartbeat never causes future-extrapolation
  // exceptions in controller_server / RViz even across 20-30 ms GICP callbacks.
  rclcpp::Time pub_stamp = stamp + rclcpp::Duration::from_seconds(0.15);
  if (has_last_tf_pub_stamp_) {
    const int64_t delta_ns = pub_stamp.nanoseconds() - last_tf_pub_stamp_.nanoseconds();
    // Guard against minor backward jumps (e.g., >2s scan pause) while still allowing sim clock reset
    if (delta_ns < 0 && delta_ns > -10'000'000'000LL) {
      pub_stamp = last_tf_pub_stamp_;
    }
  }
  last_tf_pub_stamp_ = pub_stamp;
  has_last_tf_pub_stamp_ = true;
  transform_stamped.header.stamp = pub_stamp;
  transform_stamped.header.frame_id = map_frame_;
  transform_stamped.child_frame_id = odom_frame_;

  if (publish_2d_tf_) {
    // Internal registration & iSAM2 smoothing stay full 6-DoF 3D, while broadcast map->odom TF is
    // flattened to (x, y, yaw) to stay consistent with sensor_scan_generation's force_2d_mode
    // (odom->gimbal_yaw z=0). Compensate small roll/pitch lever-arm at current robot odom XY so
    // map->gimbal_yaw 2D position matches the exact 3D GICP XY with z=0.
    const double yaw = std::atan2(current_t.linear()(1, 0), current_t.linear()(0, 0));
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    double tx = current_t.translation().x();
    double ty = current_t.translation().y();
    if (has_odom) {
      const Eigen::Vector3d p_odom = odom_body.translation();
      const Eigen::Vector3d p_map = current_t * p_odom;
      tx = p_map.x() - (c * p_odom.x() - s * p_odom.y());
      ty = p_map.y() - (s * p_odom.x() + c * p_odom.y());
    }
    transform_stamped.transform.translation.x = tx;
    transform_stamped.transform.translation.y = ty;
    transform_stamped.transform.translation.z = 0.0;
    transform_stamped.transform.rotation.x = 0.0;
    transform_stamped.transform.rotation.y = 0.0;
    transform_stamped.transform.rotation.z = std::sin(0.5 * yaw);
    transform_stamped.transform.rotation.w = std::cos(0.5 * yaw);
  } else {
    const Eigen::Vector3d translation = current_t.translation();
    const Eigen::Quaterniond rotation(current_t.rotation());

    transform_stamped.transform.translation.x = translation.x();
    transform_stamped.transform.translation.y = translation.y();
    transform_stamped.transform.translation.z = translation.z();
    transform_stamped.transform.rotation.x = rotation.x();
    transform_stamped.transform.rotation.y = rotation.y();
    transform_stamped.transform.rotation.z = rotation.z();
    transform_stamped.transform.rotation.w = rotation.w();
  }

  tf_broadcaster_->sendTransform(transform_stamped);
}

void SmallGicpRelocalizationNode::publishDiagnostics()
{
  std::lock_guard<std::mutex> lock(data_mtx_);
  if (reg_total_ == 0) {
    return;
  }
  const double avg_reg = reg_ms_sum_ / static_cast<double>(reg_total_);
  const double avg_sm = smooth_ms_sum_ / static_cast<double>(reg_total_);
  const double avg_dyn_pts =
    (dyn_filter_runs_ > 0)
      ? (static_cast<double>(dyn_pts_sum_) / static_cast<double>(dyn_filter_runs_))
      : 0.0;
  const double avg_dyn_pct =
    (dyn_filter_runs_ > 0) ? (100.0 * dyn_ratio_sum_ / static_cast<double>(dyn_filter_runs_)) : 0.0;
  const double avg_dyn_ms =
    (dyn_filter_runs_ > 0) ? (dyn_ms_sum_ / static_cast<double>(dyn_filter_runs_)) : 0.0;
  RCLCPP_INFO(
    this->get_logger(),
    "[SGR_DIAG] mode=%s regs=%zu acc=%zu odom_only=%zu degen=%zu "
    "rej(inl=%zu,err=%zu,innov=%zu) drop_lift=%zu coarse=%zu/%zu wheel=%zu(lio_mis=%zu) avg_reg=%.2fms avg_smooth=%.2fms "
    "dyn(en=%d,runs=%zu,avg_pts=%.1f,avg_pct=%.1f%%,fb=%zu,avg=%.2fms) "
    "last(inl=%.2f,err=%.3f,lmin=%.0f,lmax=%.0f)",
    use_isam2_smoother_ ? "isam2" : "stateless", reg_total_, reg_accepted_, reg_odom_only_,
    reg_degen_steps_, reg_rej_inlier_, reg_rej_error_, reg_rej_innov_, dropped_lift_scans_,
    coarse_reloc_successes_, coarse_reloc_attempts_, wheel_factors_used_, wheel_lio_mismatches_,
    avg_reg,
    avg_sm, dyn_filter_params_.enable ? 1 : 0, dyn_filter_runs_, avg_dyn_pts, avg_dyn_pct,
    dyn_fallback_count_, avg_dyn_ms, last_inlier_ratio_, last_mean_error_, last_lambda_min_t_,
    last_lambda_max_t_);
}

void SmallGicpRelocalizationNode::initialPoseCallback(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  const auto & p = msg->pose.pose.position;
  const auto & qm = msg->pose.pose.orientation;
  if (
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(qm.x) || !std::isfinite(qm.y) || !std::isfinite(qm.z) || !std::isfinite(qm.w))
  {
    RCLCPP_WARN(this->get_logger(), "Ignoring non-finite /initialpose.");
    return;
  }

  Eigen::Quaterniond q_in(qm.w, qm.x, qm.y, qm.z);
  if (q_in.squaredNorm() < 1e-12) {
    RCLCPP_WARN(this->get_logger(), "Ignoring /initialpose with zero quaternion.");
    return;
  }
  q_in.normalize();

  RCLCPP_INFO(
    this->get_logger(), "Received initial pose (frame='%s'): [x: %f, y: %f, z: %f]",
    msg->header.frame_id.c_str(), p.x, p.y, p.z);

  Eigen::Isometry3d map_to_robot_base = Eigen::Isometry3d::Identity();
  map_to_robot_base.translation() << p.x, p.y, p.z;
  map_to_robot_base.linear() = q_in.toRotationMatrix();

  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    try {
      const auto tf_map_from_src =
        tf_buffer_->lookupTransform(map_frame_, msg->header.frame_id, tf2::TimePointZero);
      map_to_robot_base = tf2::transformToEigen(tf_map_from_src.transform) * map_to_robot_base;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(
        this->get_logger(), "Could not transform /initialpose from '%s' to '%s': %s",
        msg->header.frame_id.c_str(), map_frame_.c_str(), ex.what());
      return;
    }
  }

  std::string scan_frame;
  bool has_odom = false;
  Eigen::Isometry3d odom_body = Eigen::Isometry3d::Identity();
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    scan_frame = current_scan_frame_id_.empty() ? odom_frame_ : current_scan_frame_id_;
    has_odom = has_odom_;
    odom_body = latest_odom_body_;
  }
  const std::string target_base =
    !robot_base_frame_.empty() ? robot_base_frame_ :
    (!base_frame_.empty() ? base_frame_ : "base_footprint");

  try {
    auto transform = tf_buffer_->lookupTransform(target_base, scan_frame, tf2::TimePointZero);
    Eigen::Isometry3d robot_base_to_odom = tf2::transformToEigen(transform.transform);
    Eigen::Isometry3d map_to_odom = map_to_robot_base * robot_base_to_odom;

    // Correct Z using 3D Point-LIO odom_body instead of 2D-flattened TF (which injects a -5.7 cm
    // / -21.4 cm base->gimbal_yaw Z bias and ignores accumulated Point-LIO Z drift).
    if (has_odom && !base_frame_.empty() && !lidar_frame_.empty()) {
      try {
        const auto tf_b_l =
          tf_buffer_->lookupTransform(base_frame_, lidar_frame_, tf2::TimePointZero);
        const double z_base_to_lidar = tf_b_l.transform.translation.z;
        map_to_odom.translation().z() =
          (map_to_robot_base.translation().z() + z_base_to_lidar) - odom_body.translation().z();
      } catch (const tf2::TransformException &) {
        if (old_lidar_pose_.size() >= 3) {
          map_to_odom.translation().z() =
            (map_to_robot_base.translation().z() + old_lidar_pose_[2]) - odom_body.translation().z();
        }
      }
    }

    {
      std::lock_guard<std::mutex> rlock(result_mtx_);
      previous_result_t_ = result_t_ = map_to_odom;
      smoother_reset_pending_ = true;
      tf_smooth_reset_pending_ = true;
    }
    {
      std::lock_guard<std::mutex> dlock(data_mtx_);
      reg_consec_not_converged_ = 0;
      reg_consec_poor_fit_ = 0;
      last_coarse_reloc_wall_sec_ = -1e9;
      scan_window_.clear();
      wheel_integrator_.reset();
      has_prev_smoother_odom_ = false;
    }
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      this->get_logger(), "Could not transform initial pose from %s to %s: %s",
      target_base.c_str(), scan_frame.c_str(), ex.what());
  }
}

}  // namespace small_gicp_relocalization

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(small_gicp_relocalization::SmallGicpRelocalizationNode)
