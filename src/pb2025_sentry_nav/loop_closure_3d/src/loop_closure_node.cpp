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

#include "loop_closure_3d/loop_closure_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

#include <pcl/io/pcd_io.h>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp/pcl/pcl_registration.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"
#include "small_gicp/util/downsampling_omp.hpp"
#include "small_gicp/util/normal_estimation_omp.hpp"
#include "tf2_eigen/tf2_eigen.hpp"

namespace loop_closure_3d
{
namespace
{

constexpr std::size_t kMaxOdomHistory = 120;
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

std::vector<RawPoint2DI> extractRawPoints2DI(const sensor_msgs::msg::PointCloud2 & msg)
{
  std::vector<RawPoint2DI> pts;
  const std::size_t n = static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  if (n == 0) {
    return pts;
  }

  bool has_intensity = false;
  for (const auto & field : msg.fields) {
    if (field.name == "intensity") {
      has_intensity = true;
      break;
    }
  }

  pts.reserve(n);
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
  if (has_intensity) {
    sensor_msgs::PointCloud2ConstIterator<float> iter_i(msg, "intensity");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_i) {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y) && std::isfinite(*iter_i)) {
        pts.push_back(RawPoint2DI{*iter_x, *iter_y, *iter_i});
      }
    }
  } else {
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y)) {
        pts.push_back(RawPoint2DI{*iter_x, *iter_y, 1.0f});
      }
    }
  }
  return pts;
}

std::shared_ptr<const LocalScan2D> reframeLocalScan2D(
  const std::shared_ptr<const LocalScan2D> & src,
  const Pose2D & src_odom_pose,
  const Pose2D & dst_odom_pose)
{
  if (!src || src->empty()) {
    return src;
  }
  const Pose2D rel = dst_odom_pose.inverse().compose(src_odom_pose);
  if (std::hypot(rel.x, rel.y) < 0.01 && std::abs(rel.yaw) < 0.005) {
    return src;
  }
  auto dst = std::make_shared<LocalScan2D>();
  dst->cells.reserve(src->cells.size());
  for (const auto & cell : src->cells) {
    double nx = 0.0;
    double ny = 0.0;
    rel.transformPoint(
      static_cast<double>(cell.x_mm) * 1e-3,
      static_cast<double>(cell.y_mm) * 1e-3,
      nx, ny);
    if (std::abs(nx) > 32.0 || std::abs(ny) > 32.0) {
      continue;
    }
    dst->cells.push_back(LocalObs2D{
      static_cast<std::int16_t>(std::llround(nx * 1000.0)),
      static_cast<std::int16_t>(std::llround(ny * 1000.0)),
      cell.kind,
      cell.weight});
  }
  return dst;
}

void appendFinitePoints(
  const sensor_msgs::msg::PointCloud2 & msg,
  pcl::PointCloud<pcl::PointXYZ> & dst)
{
  const std::size_t n = static_cast<std::size_t>(msg.width) * static_cast<std::size_t>(msg.height);
  if (n == 0) {
    return;
  }
  dst.points.reserve(dst.points.size() + n);

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    const float x = *iter_x;
    const float y = *iter_y;
    const float z = *iter_z;
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      pcl::PointXYZ pt;
      pt.x = x;
      pt.y = y;
      pt.z = z;
      dst.points.push_back(pt);
    }
  }
  dst.width = static_cast<std::uint32_t>(dst.points.size());
  dst.height = 1;
  dst.is_dense = true;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr transformCloudCopy(
  const pcl::PointCloud<pcl::PointXYZ> & src,
  const Eigen::Isometry3d & T)
{
  auto out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  out->points.reserve(src.points.size());
  const Eigen::Isometry3f Tf = T.cast<float>();
  const Eigen::Matrix3f R = Tf.linear();
  const Eigen::Vector3f t = Tf.translation();
  for (const auto & pt : src.points) {
    const Eigen::Vector3f q = R * Eigen::Vector3f(pt.x, pt.y, pt.z) + t;
    pcl::PointXYZ p;
    p.x = q.x();
    p.y = q.y();
    p.z = q.z();
    out->points.push_back(p);
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1;
  out->is_dense = true;
  return out;
}

pcl::PointCloud<pcl::PointCovariance>::Ptr toPointCovarianceCloud(
  const pcl::PointCloud<pcl::PointXYZ> & src)
{
  auto out = std::make_shared<pcl::PointCloud<pcl::PointCovariance>>();
  out->points.resize(src.points.size());
  for (std::size_t i = 0; i < src.points.size(); ++i) {
    out->points[i].getVector4fMap() =
      Eigen::Vector4f(src.points[i].x, src.points[i].y, src.points[i].z, 1.0f);
    out->points[i].cov.setZero();
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1;
  out->is_dense = true;
  return out;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr cropLocalMatchCloud(
  const pcl::PointCloud<pcl::PointXYZ> & src,
  double max_range_m,
  double max_z_m)
{
  auto out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  out->points.reserve(src.points.size());
  const float max_r2 = static_cast<float>(max_range_m * max_range_m);
  const float max_z = static_cast<float>(max_z_m);
  const bool use_range = max_range_m > 0.0;
  const bool use_z = max_z_m > 0.0;
  for (const auto & pt : src.points) {
    if (use_range && (pt.x * pt.x + pt.y * pt.y) > max_r2) {
      continue;
    }
    if (use_z && pt.z > max_z) {
      continue;
    }
    out->points.push_back(pt);
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1;
  out->is_dense = true;
  return out;
}

bool writePcdAtomic(const std::string & path, const pcl::PointCloud<pcl::PointXYZ> & cloud)
{
  namespace fs = std::filesystem;
  const fs::path dst(path);
  if (dst.has_parent_path()) {
    std::error_code ec;
    fs::create_directories(dst.parent_path(), ec);
    if (ec) {
      return false;
    }
  }
  const fs::path tmp = fs::path(path + ".tmp");
  if (pcl::io::savePCDFileBinary(tmp.string(), cloud) != 0) {
    std::error_code ec;
    fs::remove(tmp, ec);
    return false;
  }
  std::error_code ec;
  fs::rename(tmp, dst, ec);
  if (ec) {
    fs::remove(tmp, ec);
    return false;
  }
  return true;
}

}  // namespace

LoopClosureNode::LoopClosureNode(const rclcpp::NodeOptions & options)
: Node("loop_closure_3d", options)
{
  // Topics & frames (aligned with loam_interface odom frame by default)
  cloud_topic_ = this->declare_parameter<std::string>("cloud_topic", "registered_scan");
  dynamic_cloud_topic_ = this->declare_parameter<std::string>("dynamic_cloud_topic", "");
  odom_topic_ = this->declare_parameter<std::string>("odom_topic", "lidar_odometry");
  terrain_map_topic_ = this->declare_parameter<std::string>("terrain_map_topic", "terrain_map_ext");
  map_topic_ = this->declare_parameter<std::string>("map_topic", "map");
  map_metadata_topic_ = this->declare_parameter<std::string>("map_metadata_topic", "map_metadata");
  lifter_state_topic_ = this->declare_parameter<std::string>("lifter_state_topic", "lifter_state");
  lifter_joint_rad_topic_ =
    this->declare_parameter<std::string>("lifter_joint_rad_topic", "lifter_joint_rad");
  chassis_twist_topic_ =
    this->declare_parameter<std::string>("chassis_twist_topic", "chassis_odom_twist");
  gimbal_rel_yaw_topic_ =
    this->declare_parameter<std::string>("gimbal_rel_yaw_topic", "gimbal_rel_yaw");
  tunnel_align_status_topic_ =
    this->declare_parameter<std::string>("tunnel_align_status_topic", "tunnel_align_status");
  map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
  robot_base_frame_ = this->declare_parameter<std::string>("robot_base_frame", "gimbal_yaw");
  lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "livox_horizontal_link");

  // Keyframe & loop search parameters (map-agnostic defaults calibrated for 180-deg symmetric arenas)
  keyframe_distance_threshold_ =
    this->declare_parameter<double>("keyframe_distance_threshold", 0.8);
  loop_search_radius_ = this->declare_parameter<double>("loop_search_radius", 3.5);
  max_candidate_z_diff_m_ = this->declare_parameter<double>("max_candidate_z_diff_m", 0.8);
  match_leaf_size_ = this->declare_parameter<double>("match_leaf_size", 0.25);
  match_max_range_m_ = this->declare_parameter<double>("match_max_range_m", 12.0);
  match_max_z_m_ = this->declare_parameter<double>("match_max_z_m", 3.5);
  export_leaf_size_ = this->declare_parameter<double>("export_leaf_size", 0.05);
  gicp_max_dist_sq_ = this->declare_parameter<double>("gicp_max_dist_sq", 1.0);
  gicp_max_iterations_ = this->declare_parameter<int>("gicp_max_iterations", 40);
  gicp_num_neighbors_ = this->declare_parameter<int>("gicp_num_neighbors", 20);
  num_threads_ = std::max(1, static_cast<int>(this->declare_parameter<int>("num_threads", 2)));
  min_keyframes_for_loop_ = this->declare_parameter<int>("min_keyframes_for_loop", 15);
  skip_recent_keyframes_ = this->declare_parameter<int>("skip_recent_keyframes", 12);
  submap_half_window_ = this->declare_parameter<int>("submap_half_window", 5);
  max_candidates_ = this->declare_parameter<int>("max_candidates", 3);
  min_candidate_spacing_ = this->declare_parameter<int>("min_candidate_spacing", 3);
  max_accumulated_points_ = this->declare_parameter<int>("max_accumulated_points", 60000);
  min_source_points_ = this->declare_parameter<int>("min_source_points", 80);
  min_target_points_ = this->declare_parameter<int>("min_target_points", 150);
  skip_loop_when_tilted_ = this->declare_parameter<bool>("skip_loop_when_tilted", true);

  // Lifter ground-reference normalization
  freeze_during_lift_ = this->declare_parameter<bool>("freeze_during_lift", true);
  lift_settle_sec_ = this->declare_parameter<double>("lift_settle_sec", 0.15);
  lidar_z_offset_high_ = this->declare_parameter<double>("lidar_z_offset_high", 0.3003);
  lidar_z_offset_low_ = this->declare_parameter<double>("lidar_z_offset_low", 0.2181);
  lidar_z_offset_middle_ = this->declare_parameter<double>("lidar_z_offset_middle", 0.2422);
  hip_q_min_rad_ = this->declare_parameter<double>("hip_q_min_rad", -1.2602);
  hip_q_max_rad_ = this->declare_parameter<double>("hip_q_max_rad", 0.0);
  hip_angle_timeout_sec_ = this->declare_parameter<double>("hip_angle_timeout_sec", 0.5);
  wheel_lever_arm_x_m_ = this->declare_parameter<double>("wheel_lever_arm_x_m", 0.0768);
  wheel_lever_arm_y_m_ = this->declare_parameter<double>("wheel_lever_arm_y_m", -0.1900);
  {
    WheelOdomIntegratorParams wparams;
    wparams.lever_arm_x_m = wheel_lever_arm_x_m_;
    wparams.lever_arm_y_m = wheel_lever_arm_y_m_;
    wheel_integrator_.setParams(wparams);
  }
  current_lidar_z_offset_ = lidar_z_offset_high_;
  hip_lidar_z_offset_ = lidar_z_offset_high_;

  // Stage 3: Live 2D TF publishing & asynchronous 2D /map re-rasterization (disabled in Phase 1)
  publish_map_to_odom_tf_ = this->declare_parameter<bool>("publish_map_to_odom_tf", false);
  publish_2d_map_ = this->declare_parameter<bool>("publish_2d_map", false);
  freeze_tf_in_tunnel_ = this->declare_parameter<bool>("freeze_tf_in_tunnel", true);
  tf_future_offset_sec_ = this->declare_parameter<double>("tf_future_offset_sec", 0.1);
  slew_tf_params_.max_trans_step_m =
    this->declare_parameter<double>("tf_max_trans_step_m", slew_tf_params_.max_trans_step_m);
  const double tf_max_yaw_step_deg =
    this->declare_parameter<double>("tf_max_yaw_step_deg", 2.0);
  slew_tf_params_.max_yaw_step_rad = std::max(0.05, tf_max_yaw_step_deg) * kDegToRad;
  tf_smoother_.setParams(slew_tf_params_);

  map_raster_params_.resolution =
    this->declare_parameter<double>("map_resolution", map_raster_params_.resolution);
  map_raster_params_.max_range_m =
    this->declare_parameter<double>("map_max_range_m", map_raster_params_.max_range_m);
  map_raster_params_.near_range_m =
    this->declare_parameter<double>("map_near_range_m", map_raster_params_.near_range_m);
  map_raster_params_.reproject_trans_thresh_m = this->declare_parameter<double>(
    "map_reproject_trans_thresh_m", map_raster_params_.reproject_trans_thresh_m);
  map_raster_params_.reproject_yaw_thresh_deg = this->declare_parameter<double>(
    "map_reproject_yaw_thresh_deg", map_raster_params_.reproject_yaw_thresh_deg);
  // Center the robot-clear disc on the chassis/gimbal axis rather than the off-center LiDAR.
  map_raster_params_.robot_clear_offset_x_m = -wheel_lever_arm_x_m_;
  map_raster_params_.robot_clear_offset_y_m = -wheel_lever_arm_y_m_;
  map_publish_period_sec_ =
    std::max(0.1, this->declare_parameter<double>("map_publish_period_sec", 0.5));
  dynamic_mask_radius_m_ =
    std::max(0.0, this->declare_parameter<double>("dynamic_mask_radius_m", 0.25));
  dynamic_mask_window_sec_ =
    std::max(0.05, this->declare_parameter<double>("dynamic_mask_window_sec", 0.60));
  clear_global_costmap_on_reproject_ =
    this->declare_parameter<bool>("clear_global_costmap_on_reproject", true);

  // Export configuration
  output_pcd_path_ = this->declare_parameter<std::string>("output_pcd_path", "");
  open_loop_pcd_path_ = this->declare_parameter<std::string>("open_loop_pcd_path", "");
  trajectory_dump_path_ = this->declare_parameter<std::string>("trajectory_dump_path", "");
  save_on_shutdown_ = this->declare_parameter<bool>("save_on_shutdown", true);
  export_in_lidar_init_frame_ =
    this->declare_parameter<bool>("export_in_lidar_init_frame", false);

  // iSAM2 backend parameters
  opt_params_.relinearize_threshold =
    this->declare_parameter<double>("relinearize_threshold", opt_params_.relinearize_threshold);
  opt_params_.relinearize_skip =
    this->declare_parameter<int>("relinearize_skip", opt_params_.relinearize_skip);
  opt_params_.extra_loop_updates =
    this->declare_parameter<int>("extra_loop_updates", opt_params_.extra_loop_updates);
  opt_params_.odom_rot_sigma =
    this->declare_parameter<double>("odom_rot_sigma", opt_params_.odom_rot_sigma);
  opt_params_.odom_xy_sigma =
    this->declare_parameter<double>("odom_xy_sigma", opt_params_.odom_xy_sigma);
  opt_params_.odom_z_sigma =
    this->declare_parameter<double>("odom_z_sigma", opt_params_.odom_z_sigma);
  opt_params_.tilt_threshold_deg =
    this->declare_parameter<double>("tilt_threshold_deg", opt_params_.tilt_threshold_deg);
  opt_params_.tilted_rp_sigma =
    this->declare_parameter<double>("tilted_rp_sigma", opt_params_.tilted_rp_sigma);
  opt_params_.tilted_z_sigma =
    this->declare_parameter<double>("tilted_z_sigma", opt_params_.tilted_z_sigma);
  opt_params_.lift_z_sigma =
    this->declare_parameter<double>("lift_z_sigma", opt_params_.lift_z_sigma);
  opt_params_.max_loop_trans_diff_m =
    this->declare_parameter<double>("max_loop_trans_diff_m", opt_params_.max_loop_trans_diff_m);
  opt_params_.max_loop_yaw_diff_deg =
    this->declare_parameter<double>("max_loop_yaw_diff_deg", opt_params_.max_loop_yaw_diff_deg);
  opt_params_.min_inlier_ratio =
    this->declare_parameter<double>("min_inlier_ratio", opt_params_.min_inlier_ratio);
  opt_params_.max_mean_error =
    this->declare_parameter<double>("max_mean_error", opt_params_.max_mean_error);
  opt_params_.min_trans_eigenvalue =
    this->declare_parameter<double>("min_trans_eigenvalue", opt_params_.min_trans_eigenvalue);
  opt_params_.min_trans_eig_ratio =
    this->declare_parameter<double>("min_trans_eig_ratio", opt_params_.min_trans_eig_ratio);
  opt_params_.info_scale =
    this->declare_parameter<double>("info_scale", opt_params_.info_scale);
  opt_params_.min_rot_info =
    this->declare_parameter<double>("min_rot_info", opt_params_.min_rot_info);
  opt_params_.max_rot_info =
    this->declare_parameter<double>("max_rot_info", opt_params_.max_rot_info);
  opt_params_.min_trans_info =
    this->declare_parameter<double>("min_trans_info", opt_params_.min_trans_info);
  opt_params_.max_trans_info =
    this->declare_parameter<double>("max_trans_info", opt_params_.max_trans_info);
  opt_params_.cauchy_scale =
    this->declare_parameter<double>("cauchy_scale", opt_params_.cauchy_scale);
  opt_params_.large_loop_shift_threshold_m = this->declare_parameter<double>(
    "large_loop_shift_threshold_m", opt_params_.large_loop_shift_threshold_m);
  opt_params_.required_consecutive_large_loops = this->declare_parameter<int>(
    "required_consecutive_large_loops", 2);
  opt_params_.consecutive_kf_window =
    this->declare_parameter<int>("consecutive_kf_window", opt_params_.consecutive_kf_window);
  opt_params_.consecutive_consistency_trans_m = this->declare_parameter<double>(
    "consecutive_consistency_trans_m", opt_params_.consecutive_consistency_trans_m);
  opt_params_.consecutive_consistency_yaw_deg = this->declare_parameter<double>(
    "consecutive_consistency_yaw_deg", opt_params_.consecutive_consistency_yaw_deg);
  opt_params_.wheel_odom_enable =
    this->declare_parameter<bool>("wheel_odom_enable", opt_params_.wheel_odom_enable);
  opt_params_.wheel_xy_sigma =
    this->declare_parameter<double>("wheel_xy_sigma", opt_params_.wheel_xy_sigma);
  opt_params_.wheel_slip_noise_ratio =
    this->declare_parameter<double>("wheel_slip_noise_ratio", opt_params_.wheel_slip_noise_ratio);
  opt_params_.wheel_lio_mismatch_thresh_m = this->declare_parameter<double>(
    "wheel_lio_mismatch_thresh_m", opt_params_.wheel_lio_mismatch_thresh_m);
  opt_params_.wheel_lio_mismatch_inflate = this->declare_parameter<double>(
    "wheel_lio_mismatch_inflate", opt_params_.wheel_lio_mismatch_inflate);

  optimizer_ = std::make_unique<PoseGraphOptimizer>(opt_params_);
  accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  if (publish_map_to_odom_tf_) {
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  }

  cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    cloud_topic_, 10,
    std::bind(&LoopClosureNode::cloudCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, 20,
    std::bind(&LoopClosureNode::odometryCallback, this, std::placeholders::_1));
  lifter_sub_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
    lifter_state_topic_, 10,
    std::bind(&LoopClosureNode::lifterStateCallback, this, std::placeholders::_1));
  if (!lifter_joint_rad_topic_.empty()) {
    lifter_hip_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      lifter_joint_rad_topic_, 20,
      std::bind(&LoopClosureNode::lifterJointRadCallback, this, std::placeholders::_1));
  }
  if (
    opt_params_.wheel_odom_enable && !chassis_twist_topic_.empty() &&
    !gimbal_rel_yaw_topic_.empty())
  {
    chassis_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      chassis_twist_topic_, 50,
      std::bind(&LoopClosureNode::chassisTwistCallback, this, std::placeholders::_1));
    gimbal_rel_yaw_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      gimbal_rel_yaw_topic_, 50,
      std::bind(&LoopClosureNode::gimbalRelYawCallback, this, std::placeholders::_1));
  }
  tunnel_status_sub_ = this->create_subscription<std_msgs::msg::String>(
    tunnel_align_status_topic_, 10,
    std::bind(&LoopClosureNode::tunnelStatusCallback, this, std::placeholders::_1));

  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "loop_closure_markers", 5);

  if (publish_2d_map_) {
    const auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic_, latched_qos);
    map_meta_pub_ = this->create_publisher<nav_msgs::msg::MapMetaData>(
      map_metadata_topic_, latched_qos);
    terrain_map_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      terrain_map_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LoopClosureNode::terrainMapCallback, this, std::placeholders::_1));
    if (!dynamic_cloud_topic_.empty()) {
      dynamic_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        dynamic_cloud_topic_, 10,
        std::bind(&LoopClosureNode::dynamicCloudCallback, this, std::placeholders::_1));
    }
    if (clear_global_costmap_on_reproject_) {
      clear_global_costmap_client_ = this->create_client<nav2_msgs::srv::ClearEntireCostmap>(
        "global_costmap/clear_entirely_global_costmap");
    }
    map_worker_thread_ = std::thread(&LoopClosureNode::mapWorkerLoop, this);
    const auto period_ms = std::chrono::milliseconds(
      static_cast<int>(std::llround(map_publish_period_sec_ * 1000.0)));
    map_timer_ = this->create_wall_timer(
      period_ms, std::bind(&LoopClosureNode::mapRefreshTimerCallback, this));
  }

  save_pcd_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/save_optimized_pcd",
    std::bind(
      &LoopClosureNode::saveOptimizedPcdCallback, this,
      std::placeholders::_1, std::placeholders::_2));

  if (publish_map_to_odom_tf_) {
    tf_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&LoopClosureNode::publishTransform, this));
  }

  diag_timer_ = this->create_wall_timer(
    std::chrono::seconds(5),
    std::bind(&LoopClosureNode::publishDiag, this));

  RCLCPP_INFO(
    this->get_logger(),
    "loop_closure_3d (GTSAM iSAM2) initialized: cloud='%s' odom='%s' kf_dist=%.2fm "
    "radius=%.2fm skip=%d match_leaf=%.2fm export_leaf=%.2fm publish_tf=%s publish_2d_map=%s "
    "slew=(%.2fm,%.1fdeg) reproj_thresh=(%.2fm,%.1fdeg) out='%s'",
    cloud_topic_.c_str(), odom_topic_.c_str(), keyframe_distance_threshold_,
    loop_search_radius_, skip_recent_keyframes_, match_leaf_size_, export_leaf_size_,
    publish_map_to_odom_tf_ ? "true" : "false",
    publish_2d_map_ ? "true" : "false",
    slew_tf_params_.max_trans_step_m, slew_tf_params_.max_yaw_step_rad * kRadToDeg,
    map_raster_params_.reproject_trans_thresh_m, map_raster_params_.reproject_yaw_thresh_deg,
    output_pcd_path_.empty() ? "<disabled>" : output_pcd_path_.c_str());
}

LoopClosureNode::~LoopClosureNode()
{
  shutting_down_.store(true);
  {
    std::lock_guard<std::mutex> tlock(thread_mtx_);
    if (loop_detection_thread_.joinable()) {
      loop_detection_thread_.join();
    }
  }
  {
    std::lock_guard<std::mutex> mlock(map_cv_mtx_);
    map_cv_.notify_all();
  }
  if (map_worker_thread_.joinable()) {
    map_worker_thread_.join();
  }

  bool need_save = false;
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    need_save = save_on_shutdown_ && !output_pcd_path_.empty() &&
      !saved_since_last_kf_ && !keyframes_.empty();
  }
  if (need_save) {
    std::string msg;
    const bool ok = saveOptimizedMapFiles(msg);
    if (ok) {
      RCLCPP_INFO(this->get_logger(), "[SHUTDOWN SAVE] %s", msg.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "[SHUTDOWN SAVE FAILED] %s", msg.c_str());
    }
  }
}

void LoopClosureNode::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() << msg->pose.pose.position.x,
    msg->pose.pose.position.y,
    msg->pose.pose.position.z;
  Eigen::Quaterniond q(
    msg->pose.pose.orientation.w,
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z);
  if (q.squaredNorm() > 1e-12) {
    q.normalize();
  } else {
    q = Eigen::Quaterniond::Identity();
  }
  pose.linear() = q.toRotationMatrix();

  const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  const rclcpp::Time stamp_time(msg->header.stamp, this->get_clock()->get_clock_type());

  std::lock_guard<std::mutex> lock(data_mtx_);
  if (!has_init_lidar_tf_) {
    try {
      Eigen::Isometry3d base_to_lidar = Eigen::Isometry3d::Identity();
      if (!robot_base_frame_.empty() && robot_base_frame_ != base_frame_) {
        // Spin-immune zero-yaw composition (matches loam_interface::composeSpinImmuneBaseToLidar):
        // strip revolute gimbal_yaw_joint rotation between base_frame and robot_base_frame so
        // non-zero startup turret yaw is never baked into exported scans_isam2.pcd.
        const auto tf_b_g =
          tf_buffer_->lookupTransform(base_frame_, robot_base_frame_, tf2::TimePointZero);
        const auto tf_g_l =
          tf_buffer_->lookupTransform(robot_base_frame_, lidar_frame_, tf2::TimePointZero);
        const Eigen::Isometry3d t_b_g = tf2::transformToEigen(tf_b_g.transform);
        const Eigen::Isometry3d t_g_l = tf2::transformToEigen(tf_g_l.transform);
        Eigen::Isometry3d t_b_g_no_rot = Eigen::Isometry3d::Identity();
        t_b_g_no_rot.translation() = t_b_g.translation();
        base_to_lidar = t_b_g_no_rot * t_g_l;
        // Also lock wheel integrator lever arm to exact static turret->LiDAR offset from URDF/SDF
        WheelOdomIntegratorParams wparams;
        wparams.lever_arm_x_m = t_g_l.translation().x();
        wparams.lever_arm_y_m = t_g_l.translation().y();
        wheel_integrator_.setParams(wparams);
      } else {
        const auto tf =
          tf_buffer_->lookupTransform(base_frame_, lidar_frame_, tf2::TimePointZero);
        base_to_lidar = tf2::transformToEigen(tf.transform);
      }
      init_lidar_to_base_ = base_to_lidar.inverse();
      has_init_lidar_tf_ = true;
    } catch (const tf2::TransformException &) {
      // Retry on next odometry message
    }
  }

  odom_history_.push_back(StampedPose{stamp_sec, pose});
  while (odom_history_.size() > kMaxOdomHistory) {
    odom_history_.pop_front();
  }
  latest_odom_stamp_sec_ = stamp_sec;
  latest_odom_time_ = stamp_time;
  latest_odom_pose_2d_ = Pose2D::fromIsometry3d(pose);
  has_odom_ = true;
  wheel_integrator_.pushOdomYaw(stamp_sec, latest_odom_pose_2d_.yaw);
}

void LoopClosureNode::dynamicCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!publish_2d_map_ || shutting_down_.load()) {
    return;
  }
  const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  const std::size_t n =
    static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
  StampedDynamicXY snap;
  snap.stamp_sec = stamp_sec;
  if (n > 0) {
    snap.points_xy.reserve(n);
    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
      if (std::isfinite(*iter_x) && std::isfinite(*iter_y)) {
        snap.points_xy.emplace_back(*iter_x, *iter_y);
      }
    }
  }
  std::lock_guard<std::mutex> lock(data_mtx_);
  if (!snap.points_xy.empty()) {
    recent_dynamic_clouds_.push_back(std::move(snap));
  }
  while (!recent_dynamic_clouds_.empty() &&
         (stamp_sec - recent_dynamic_clouds_.front().stamp_sec) > (dynamic_mask_window_sec_ * 2.0))
  {
    recent_dynamic_clouds_.pop_front();
  }
  while (recent_dynamic_clouds_.size() > 60U) {
    recent_dynamic_clouds_.pop_front();
  }
}

void LoopClosureNode::terrainMapCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!publish_2d_map_ || shutting_down_.load()) {
    return;
  }

  const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  const double now_sec = this->now().seconds();

  Pose2D odom_pose_2d = Pose2D::identity();
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!has_odom_) {
      return;
    }
    if (freeze_during_lift_) {
      if (!lifter_transformable_) {
        return;
      }
      if (lift_settled_since_sec_ >= 0.0 && (now_sec - lift_settled_since_sec_) < lift_settle_sec_) {
        return;
      }
    }
    const bool needs_kf_backfill =
      !keyframes_.empty() && (!keyframes_.back().scan_2d || keyframes_.back().scan_2d->empty());
    const double min_extract_dt = std::min(0.35, 0.7 * map_publish_period_sec_);
    if (has_published_initial_map_ && !needs_kf_backfill &&
        last_terrain_extract_sec_ >= 0.0 && (now_sec - last_terrain_extract_sec_) < min_extract_dt)
    {
      return;
    }
    Eigen::Isometry3d lidar_pose = Eigen::Isometry3d::Identity();
    if (!lookupClosestOdomLocked(stamp_sec, lidar_pose)) {
      return;
    }
    odom_pose_2d = Pose2D::fromIsometry3d(lidar_pose);
    last_terrain_extract_sec_ = now_sec;
  }

  auto raw_pts = extractRawPoints2DI(*msg);
  if (raw_pts.empty()) {
    return;
  }

  // Mask out OCCUPIED terrain cells falling on recent dynamic robot footprints so Stage 3 /map
  // does not bake moving robots as permanent black streaks (Nav2 costmap stays untouched).
  if (!dynamic_cloud_topic_.empty() && dynamic_mask_radius_m_ > 1e-4) {
    std::vector<std::pair<float, float>> dyn_xy;
    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      for (const auto & snap : recent_dynamic_clouds_) {
        if (std::abs(stamp_sec - snap.stamp_sec) <= dynamic_mask_window_sec_) {
          dyn_xy.insert(dyn_xy.end(), snap.points_xy.begin(), snap.points_xy.end());
        }
      }
    }
    if (!dyn_xy.empty()) {
      const std::size_t masked =
        Map2DRasterizer::filterDynamicCells2D(raw_pts, dyn_xy, dynamic_mask_radius_m_);
      if (masked > 0) {
        std::lock_guard<std::mutex> lock(data_mtx_);
        masked_dynamic_terrain_pts_ += masked;
      }
    }
  }

  auto local_scan = Map2DRasterizer::extractLocalScan2D(raw_pts, odom_pose_2d, map_raster_params_);
  if (!local_scan || local_scan->empty()) {
    return;
  }

  bool trigger_initial_map = false;
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    latest_terrain_scan_ = local_scan;
    latest_terrain_odom_pose_2d_ = odom_pose_2d;
    latest_terrain_stamp_sec_ = stamp_sec;
    has_terrain_scan_ = true;
    live_terrain_dirty_ = true;

    // Backfill the newest keyframe (e.g. KF 0 created before voxel_clearance warmup finished)
    // if it does not yet have a 2D scan and the robot is still within 0.50 m of it.
    if (!keyframes_.empty() && (!keyframes_.back().scan_2d || keyframes_.back().scan_2d->empty())) {
      const Pose2D kf_pose_2d = Pose2D::fromIsometry3d(keyframes_.back().odom_pose);
      if (std::hypot(odom_pose_2d.x - kf_pose_2d.x, odom_pose_2d.y - kf_pose_2d.y) <= 0.50) {
        keyframes_.back().scan_2d = reframeLocalScan2D(local_scan, odom_pose_2d, kf_pose_2d);
        map_kfs_dirty_ = true;
      }
    }
    if (!has_published_initial_map_) {
      trigger_initial_map = true;
    }
  }

  if (trigger_initial_map) {
    requestMapRebuild(false);
  }
}

void LoopClosureNode::lifterStateCallback(const std_msgs::msg::Int32MultiArray::ConstSharedPtr msg)
{
  if (msg->data.size() < 2) {
    return;
  }
  const int pos = msg->data[0];           // 0=TOP, 1=BOTTOM, 2=MIDDLE
  const bool transformable = (msg->data[1] != 0);
  const double now_sec = this->now().seconds();

  std::lock_guard<std::mutex> lock(data_mtx_);
  const bool was_transformable = lifter_transformable_;
  const int prev_pos = lifter_pos_;
  lifter_transformable_ = transformable;
  lifter_pos_ = pos;

  if (freeze_during_lift_ && !transformable) {
    accumulated_cloud_->clear();
    lift_settled_since_sec_ = -1.0;
    crossed_lift_pending_ = true;
    return;
  }

  if (!was_transformable && transformable) {
    lift_settled_since_sec_ = now_sec;
    accumulated_cloud_->clear();
    crossed_lift_pending_ = true;
  } else if (pos != prev_pos) {
    crossed_lift_pending_ = true;
  }

  if (pos == 1) {
    current_lidar_z_offset_ = lidar_z_offset_low_;
  } else if (pos == 2) {
    current_lidar_z_offset_ = lidar_z_offset_middle_;
  } else if (pos == 0) {
    current_lidar_z_offset_ = lidar_z_offset_high_;
  }
}

void LoopClosureNode::lifterJointRadCallback(const std_msgs::msg::Float32::ConstSharedPtr msg)
{
  const double hip_rad = static_cast<double>(msg->data);
  const double span = hip_q_min_rad_ - hip_q_max_rad_;
  if (!std::isfinite(hip_rad) || std::abs(span) < 1e-6) {
    return;
  }
  // Exact 4-bar parallelogram sinusoidal height mapping: height scales with sin(q), not linear q.
  const double frac = std::clamp((hip_rad - hip_q_max_rad_) / span, 0.0, 1.0);
  const double q_abs = frac * std::abs(span);
  const double sin_max = std::max(1e-6, std::sin(std::abs(span)));
  const double lift = std::clamp(std::sin(q_abs) / sin_max, 0.0, 1.0);
  const double now_sec = this->now().seconds();
  std::lock_guard<std::mutex> lock(data_mtx_);
  hip_lidar_z_offset_ = lidar_z_offset_low_ + lift * (lidar_z_offset_high_ - lidar_z_offset_low_);
  last_hip_rad_sec_ = now_sec;
  has_hip_rad_ = true;
}

void LoopClosureNode::gimbalRelYawCallback(const std_msgs::msg::Float32::ConstSharedPtr msg)
{
  const double now_sec = this->now().seconds();
  std::lock_guard<std::mutex> lock(data_mtx_);
  wheel_integrator_.pushGimbalRelYaw(now_sec, static_cast<double>(msg->data));
}

void LoopClosureNode::chassisTwistCallback(
  const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
{
  double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  if (stamp_sec <= 0.0) {
    stamp_sec = this->now().seconds();
  }
  std::lock_guard<std::mutex> lock(data_mtx_);
  wheel_integrator_.pushChassisTwist(
    stamp_sec, msg->twist.linear.x, msg->twist.linear.y, msg->twist.angular.z);
}

void LoopClosureNode::tunnelStatusCallback(const std_msgs::msg::String::ConstSharedPtr msg)
{
  const std::string & s = msg->data;
  const bool idle = s.empty() || s.rfind("IDLE", 0) == 0;
  bool entered_tunnel = false;
  bool exited_tunnel = false;
  bool run_deferred_reproject = false;
  Pose2D frozen_pub = Pose2D::identity();
  Pose2D pending_tgt = Pose2D::identity();

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    const bool was_in_tunnel = in_tunnel_state_;
    in_tunnel_state_ = !idle;
    entered_tunnel = !was_in_tunnel && in_tunnel_state_;
    exited_tunnel = was_in_tunnel && !in_tunnel_state_;
    frozen_pub = tf_smoother_.published();
    pending_tgt = tf_smoother_.target();
    if (exited_tunnel && deferred_loop_map_reproject_) {
      deferred_loop_map_reproject_ = false;
      run_deferred_reproject = true;
    }
  }

  if (publish_map_to_odom_tf_ && freeze_tf_in_tunnel_) {
    if (entered_tunnel) {
      RCLCPP_INFO(
        this->get_logger(),
        "[LC3D_TF] Tunnel entered (status='%s') -> freezing map->odom TF at (%.3f, %.3f, %.2fdeg)",
        s.c_str(), frozen_pub.x, frozen_pub.y, frozen_pub.yaw * kRadToDeg);
    } else if (exited_tunnel) {
      RCLCPP_INFO(
        this->get_logger(),
        "[LC3D_TF] Tunnel exited (status='%s') -> unfreezing map->odom TF "
        "pub=(%.3f, %.3f, %.2fdeg) tgt=(%.3f, %.3f, %.2fdeg)",
        s.c_str(), frozen_pub.x, frozen_pub.y, frozen_pub.yaw * kRadToDeg,
        pending_tgt.x, pending_tgt.y, pending_tgt.yaw * kRadToDeg);
    }
  }

  if (run_deferred_reproject && publish_2d_map_) {
    requestMapRebuild(true);
  }
}

void LoopClosureNode::updateTargetTfLocked()
{
  map_to_odom_ = optimizer_->latestMapToOdom();
  Eigen::Isometry3d T_map_last = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_odom_last = Eigen::Isometry3d::Identity();
  if (optimizer_->latestKeyFramePoses(T_map_last, T_odom_last)) {
    tf_smoother_.setTarget(computeMapToOdom2D(T_map_last, T_odom_last));
  }
}

bool LoopClosureNode::lookupClosestOdomLocked(
  double stamp_sec,
  Eigen::Isometry3d & out_pose) const
{
  if (odom_history_.empty()) {
    return false;
  }
  double best_dt = std::numeric_limits<double>::max();
  const StampedPose * best = &odom_history_.back();
  for (auto it = odom_history_.rbegin(); it != odom_history_.rend(); ++it) {
    const double dt = std::abs(it->stamp_sec - stamp_sec);
    if (dt < best_dt) {
      best_dt = dt;
      best = &(*it);
    } else if (it->stamp_sec < stamp_sec) {
      break;
    }
  }
  out_pose = best->pose;
  return true;
}

bool LoopClosureNode::shouldAddKeyFrameLocked(const Eigen::Isometry3d & current_pose) const
{
  if (keyframes_.empty()) {
    return true;
  }
  const double dist = (current_pose.translation() - last_keyframe_pose_.translation()).norm();
  return dist >= keyframe_distance_threshold_;
}

void LoopClosureNode::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
  const double now_sec = this->now().seconds();

  pcl::PointCloud<pcl::PointXYZ>::Ptr raw_to_process;
  Eigen::Isometry3d kf_pose = Eigen::Isometry3d::Identity();
  bool is_tilted = false;
  bool crossed_lift = false;
  int lifter_pos_snap = 0;
  double loff_snap = lidar_z_offset_high_;
  bool create_kf = false;

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (!has_odom_) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Waiting for odometry on '%s'...", odom_topic_.c_str());
      return;
    }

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

    appendFinitePoints(*msg, *accumulated_cloud_);

    // Prevent unbounded memory growth while robot sits spinning at spawn or staging.
    if (static_cast<int>(accumulated_cloud_->size()) > max_accumulated_points_ &&
        export_leaf_size_ > 0.0)
    {
      accumulated_cloud_ = small_gicp::voxelgrid_sampling_omp<
        pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
        *accumulated_cloud_, export_leaf_size_, num_threads_);
    }

    Eigen::Isometry3d lidar_pose = Eigen::Isometry3d::Identity();
    if (!lookupClosestOdomLocked(stamp_sec, lidar_pose)) {
      return;
    }

    const double active_z_off =
      (has_hip_rad_ && (now_sec - last_hip_rad_sec_) >= -0.1 &&
       (now_sec - last_hip_rad_sec_) <= hip_angle_timeout_sec_)
        ? hip_lidar_z_offset_
        : current_lidar_z_offset_;
    kf_pose = PoseGraphOptimizer::normalizeGroundPose(lidar_pose, active_z_off);
    if (!accumulated_cloud_->empty() && shouldAddKeyFrameLocked(kf_pose)) {
      create_kf = true;
      raw_to_process = accumulated_cloud_;
      accumulated_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      is_tilted = PoseGraphOptimizer::isPoseTilted(kf_pose, opt_params_.tilt_threshold_deg);
      crossed_lift = crossed_lift_pending_;
      crossed_lift_pending_ = false;
      lifter_pos_snap = lifter_pos_;
      loff_snap = active_z_off;
    }
  }

  if (!create_kf || !raw_to_process || raw_to_process->empty()) {
    return;
  }

  // Transform odom-frame cloud into this keyframe's local ground-normalized frame.
  // Because p_local = T_kf^-1 * p_odom, reprojecting with T_kf recovers p_odom identically.
  auto local_cloud = transformCloudCopy(*raw_to_process, kf_pose.inverse());
  auto match_cropped = cropLocalMatchCloud(*local_cloud, match_max_range_m_, match_max_z_m_);
  auto cloud_match = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
    *match_cropped, match_leaf_size_, num_threads_);
  auto cloud_export = (export_leaf_size_ > 0.0)
    ? small_gicp::voxelgrid_sampling_omp<
        pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
        *local_cloud, export_leaf_size_, num_threads_)
    : local_cloud;

  std::uint64_t new_id = 0;
  std::size_t total_kfs = 0;
  bool should_trigger_loop = false;

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    const double kf_yaw = std::atan2(kf_pose.linear()(1, 0), kf_pose.linear()(0, 0));
    WheelOdomEdge wheel_edge;
    if (has_prev_kf_stamp_ && opt_params_.wheel_odom_enable) {
      wheel_edge = wheel_integrator_.consumeWindow(
        prev_kf_stamp_sec_, stamp_sec, prev_kf_yaw_rad_, kf_yaw);
    }
    new_id = next_keyframe_id_++;
    if (!optimizer_->addOdometryKeyFrame(new_id, kf_pose, is_tilted, crossed_lift, wheel_edge)) {
      RCLCPP_WARN(this->get_logger(), "Failed to add odometry keyframe %lu to iSAM2", new_id);
      return;
    }
    has_prev_kf_stamp_ = true;
    prev_kf_stamp_sec_ = stamp_sec;
    prev_kf_yaw_rad_ = kf_yaw;

    KeyFrame kf;
    kf.id = new_id;
    kf.stamp_sec = stamp_sec;
    kf.odom_pose = kf_pose;
    kf.is_tilted = is_tilted;
    kf.lifter_pos = lifter_pos_snap;
    kf.lidar_z_offset = loff_snap;
    kf.cloud_match = cloud_match;
    kf.cloud_export = cloud_export;
    if (publish_2d_map_ && has_terrain_scan_ &&
        std::abs(stamp_sec - latest_terrain_stamp_sec_) <= 1.5)
    {
      kf.scan_2d = reframeLocalScan2D(
        latest_terrain_scan_, latest_terrain_odom_pose_2d_, Pose2D::fromIsometry3d(kf_pose));
      map_kfs_dirty_ = true;
    }
    keyframes_.push_back(std::move(kf));

    last_keyframe_pose_ = kf_pose;
    saved_since_last_kf_ = false;
    total_kfs = keyframes_.size();

    updateTargetTfLocked();

    should_trigger_loop =
      static_cast<int>(total_kfs) >= min_keyframes_for_loop_ &&
      static_cast<int>(total_kfs) > skip_recent_keyframes_ &&
      !(skip_loop_when_tilted_ && is_tilted);

    publishVisualizationLocked();
  }

  RCLCPP_DEBUG(
    this->get_logger(),
    "Added KF %lu at (%.2f, %.2f, %.2f) tilt=%d lift=%d pos=%d pts_match=%zu pts_exp=%zu",
    new_id, kf_pose.translation().x(), kf_pose.translation().y(), kf_pose.translation().z(),
    static_cast<int>(is_tilted), static_cast<int>(crossed_lift), lifter_pos_snap,
    cloud_match->size(), cloud_export->size());

  if (should_trigger_loop) {
    triggerLoopDetectionAsync(new_id);
  }
}

void LoopClosureNode::triggerLoopDetectionAsync(std::uint64_t target_kf_id)
{
  if (shutting_down_.load() || loop_detection_running_.exchange(true)) {
    return;
  }

  std::lock_guard<std::mutex> tlock(thread_mtx_);
  if (loop_detection_thread_.joinable()) {
    loop_detection_thread_.join();
  }
  loop_detection_thread_ = std::thread([this, target_kf_id]() {
    try {
      runLoopDetectionWorker(target_kf_id);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "[LOOP] Worker exception: %s", e.what());
    } catch (...) {
      RCLCPP_ERROR(this->get_logger(), "[LOOP] Unknown worker exception");
    }
    loop_detection_running_.store(false);
  });
}

void LoopClosureNode::runLoopDetectionWorker(std::uint64_t target_kf_id)
{
  struct CandidateSnapshot
  {
    std::uint64_t id = 0;
    double dist_m = 0.0;
    Eigen::Isometry3d opt_pose = Eigen::Isometry3d::Identity();
    std::vector<std::pair<Eigen::Isometry3d, pcl::PointCloud<pcl::PointXYZ>::ConstPtr>> submap;
  };

  Eigen::Isometry3d cur_opt_pose = Eigen::Isometry3d::Identity();
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr cur_cloud;
  std::vector<CandidateSnapshot> candidates;

  // Phase A: capture immutable snapshots under lock (zero dangling references)
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (keyframes_.size() <= static_cast<std::size_t>(skip_recent_keyframes_) ||
        !optimizer_->hasKeyFrame(target_kf_id))
    {
      return;
    }

    // Locate target_kf_id (normally at back)
    std::size_t cur_idx = keyframes_.size();
    for (std::size_t i = keyframes_.size(); i > 0; --i) {
      if (keyframes_[i - 1].id == target_kf_id) {
        cur_idx = i - 1;
        break;
      }
    }
    if (cur_idx >= keyframes_.size() || cur_idx < static_cast<std::size_t>(skip_recent_keyframes_)) {
      return;
    }

    const KeyFrame & cur_kf = keyframes_[cur_idx];
    if (!cur_kf.cloud_match || static_cast<int>(cur_kf.cloud_match->size()) < min_source_points_) {
      return;
    }
    cur_opt_pose = optimizer_->optimizedPose(cur_kf.id);
    cur_cloud = cur_kf.cloud_match;

    const std::size_t search_end = cur_idx - static_cast<std::size_t>(skip_recent_keyframes_) + 1;
    std::vector<std::pair<double, std::size_t>> raw_cands;
    for (std::size_t i = 0; i < search_end; ++i) {
      const KeyFrame & kf = keyframes_[i];
      if (skip_loop_when_tilted_ && kf.is_tilted) {
        continue;
      }
      const Eigen::Isometry3d p_i = optimizer_->optimizedPose(kf.id);
      const Eigen::Vector3d diff = p_i.translation() - cur_opt_pose.translation();
      const double dist_xy = std::hypot(diff.x(), diff.y());
      if (dist_xy <= loop_search_radius_ && std::abs(diff.z()) <= max_candidate_z_diff_m_) {
        raw_cands.emplace_back(diff.norm(), i);
      }
    }
    if (raw_cands.empty()) {
      return;
    }

    std::sort(raw_cands.begin(), raw_cands.end());
    std::vector<std::size_t> selected_indices;
    for (const auto & item : raw_cands) {
      const std::size_t idx = item.second;
      bool too_close_idx = false;
      for (std::size_t prev : selected_indices) {
        const std::size_t gap = (idx > prev) ? (idx - prev) : (prev - idx);
        if (static_cast<int>(gap) < min_candidate_spacing_) {
          too_close_idx = true;
          break;
        }
      }
      if (too_close_idx) {
        continue;
      }
      selected_indices.push_back(idx);

      CandidateSnapshot snap;
      snap.id = keyframes_[idx].id;
      snap.dist_m = item.first;
      snap.opt_pose = optimizer_->optimizedPose(snap.id);
      const Eigen::Isometry3d T_cand_inv = snap.opt_pose.inverse();

      const std::size_t win_lo =
        (idx > static_cast<std::size_t>(submap_half_window_))
          ? (idx - static_cast<std::size_t>(submap_half_window_))
          : 0;
      const std::size_t win_hi =
        std::min(search_end - 1, idx + static_cast<std::size_t>(submap_half_window_));
      for (std::size_t m = win_lo; m <= win_hi; ++m) {
        if (!keyframes_[m].cloud_match || keyframes_[m].cloud_match->empty()) {
          continue;
        }
        const Eigen::Isometry3d T_cand_m = T_cand_inv * optimizer_->optimizedPose(keyframes_[m].id);
        snap.submap.emplace_back(T_cand_m, keyframes_[m].cloud_match);
      }
      candidates.push_back(std::move(snap));
      if (static_cast<int>(candidates.size()) >= max_candidates_) {
        break;
      }
    }
  }

  if (candidates.empty() || shutting_down_.load()) {
    return;
  }

  // Phase B: lock-free Submap-to-Scan GICP registration in local keyframe coordinates
  const auto t_start = std::chrono::steady_clock::now();

  auto source = toPointCovarianceCloud(*cur_cloud);
  if (!source || static_cast<int>(source->size()) < min_source_points_) {
    return;
  }
  small_gicp::estimate_covariances_omp(*source, gicp_num_neighbors_, num_threads_);

  for (const auto & cand : candidates) {
    if (shutting_down_.load()) {
      return;
    }

    auto submap_xyz = PoseGraphOptimizer::reprojectPointCloud(
      cand.submap, match_leaf_size_, num_threads_);
    if (!submap_xyz || static_cast<int>(submap_xyz->size()) < min_target_points_) {
      continue;
    }

    auto target = toPointCovarianceCloud(*submap_xyz);
    small_gicp::estimate_covariances_omp(*target, gicp_num_neighbors_, num_threads_);

    auto target_tree = std::make_shared<small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>>>(
      target, small_gicp::KdTreeBuilderOMP(num_threads_));

    // Exact relative pose between local frames: T_{cand <- cur}
    const Eigen::Isometry3d initial_guess = cand.opt_pose.inverse() * cur_opt_pose;

    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> reg;
    reg.reduction.num_threads = num_threads_;
    reg.rejector.max_dist_sq = gicp_max_dist_sq_;
    reg.optimizer.max_iterations = gicp_max_iterations_;

    const auto result = reg.align(*target, *source, *target_tree, initial_guess);

    const double inlier_ratio =
      (!source->empty())
        ? (static_cast<double>(result.num_inliers) / static_cast<double>(source->size()))
        : 0.0;
    const double mean_error =
      (result.num_inliers > 0)
        ? (result.error / static_cast<double>(result.num_inliers))
        : std::numeric_limits<double>::infinity();

    // Phase C: apply 3-layer gate and iSAM2 update under lock
    LoopDecision decision;
    PoseShiftSummary map_shift;
    bool trigger_map_reproject = false;
    bool defer_map_reproject = false;
    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      std::vector<std::pair<std::uint64_t, Pose2D>> before_poses;
      if (publish_2d_map_) {
        if (!last_rasterized_poses_.empty()) {
          before_poses = last_rasterized_poses_;
        } else {
          before_poses.reserve(keyframes_.size());
          for (const auto & kf : keyframes_) {
            if (optimizer_->hasKeyFrame(kf.id)) {
              before_poses.emplace_back(kf.id, Pose2D::fromIsometry3d(optimizer_->optimizedPose(kf.id)));
            }
          }
        }
      }

      decision = optimizer_->tryAddLoopFactor(
        cand.id, target_kf_id, result.T_target_source, result.H,
        inlier_ratio, mean_error, result.converged);

      if (decision.accepted()) {
        ++loops_accepted_;
        loop_pairs_.emplace_back(cand.id, target_kf_id);
        saved_since_last_kf_ = false;
        updateTargetTfLocked();

        if (publish_2d_map_ && !before_poses.empty()) {
          std::vector<std::pair<std::uint64_t, Pose2D>> after_poses;
          after_poses.reserve(keyframes_.size());
          for (const auto & kf : keyframes_) {
            if (optimizer_->hasKeyFrame(kf.id)) {
              after_poses.emplace_back(kf.id, Pose2D::fromIsometry3d(optimizer_->optimizedPose(kf.id)));
            }
          }
          map_shift = Map2DRasterizer::computeMaxPoseShift(
            before_poses, after_poses,
            map_raster_params_.reproject_trans_thresh_m,
            map_raster_params_.reproject_yaw_thresh_deg);
          if (map_shift.exceeds_threshold) {
            if (freeze_tf_in_tunnel_ && in_tunnel_state_) {
              deferred_loop_map_reproject_ = true;
              defer_map_reproject = true;
            } else {
              trigger_map_reproject = true;
            }
          }
        }
        publishVisualizationLocked();
      } else if (decision.reason == LoopRejectReason::PENDING_CONFIRMATION) {
        ++loops_pending_;
      } else {
        ++loops_rejected_;
      }
    }

    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t_start).count();

    if (decision.accepted()) {
      RCLCPP_INFO(
        this->get_logger(),
        "[LOOP] ACCEPTED %lu -> %lu | dist=%.2fm inl=%zu/%zu(%.2f) err=%.3f "
        "dt=%.3fm dyaw=%.2fdeg lmin=%.0f lmax=%.0f corr=%.3fm (%ld ms)",
        cand.id, target_kf_id, cand.dist_m, result.num_inliers, source->size(),
        inlier_ratio, mean_error, decision.prior_trans_diff_m, decision.prior_yaw_diff_deg,
        decision.lambda_min_t, decision.lambda_max_t, decision.correction_trans_m, elapsed_ms);
      if (trigger_map_reproject) {
        RCLCPP_INFO(
          this->get_logger(),
          "[LC3D_MAP] Loop shift max_dt=%.3fm max_dyaw=%.2fdeg -> triggering async 2D /map re-rasterization",
          map_shift.max_trans_m, map_shift.max_yaw_deg);
        requestMapRebuild(true);
      } else if (defer_map_reproject) {
        RCLCPP_INFO(
          this->get_logger(),
          "[LC3D_MAP] Loop shift max_dt=%.3fm max_dyaw=%.2fdeg deferred until tunnel exit (IDLE)",
          map_shift.max_trans_m, map_shift.max_yaw_deg);
      }
      // Accept at most one loop edge per keyframe to keep the graph sparse & well-conditioned
      return;
    }

    RCLCPP_INFO(
      this->get_logger(),
      "[LOOP] %s %lu -> %lu | dist=%.2fm conv=%d inl=%zu/%zu(%.2f) err=%.3f "
      "dt=%.3fm dyaw=%.2fdeg lmin=%.0f ratio=%.4f (%ld ms)",
      loopRejectReasonToString(decision.reason), cand.id, target_kf_id, cand.dist_m,
      static_cast<int>(result.converged), result.num_inliers, source->size(),
      inlier_ratio, mean_error, decision.prior_trans_diff_m, decision.prior_yaw_diff_deg,
      decision.lambda_min_t, decision.lambda_ratio_t, elapsed_ms);
  }
}

void LoopClosureNode::saveOptimizedPcdCallback(
  const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  std::string message;
  res->success = saveOptimizedMapFiles(message);
  res->message = message;
  if (res->success) {
    RCLCPP_INFO(this->get_logger(), "[SAVE] %s", message.c_str());
  } else {
    RCLCPP_WARN(this->get_logger(), "[SAVE FAILED] %s", message.c_str());
  }
}

bool LoopClosureNode::saveOptimizedMapFiles(std::string & message)
{
  if (output_pcd_path_.empty()) {
    message = "output_pcd_path parameter is empty";
    return false;
  }

  const auto t0 = std::chrono::steady_clock::now();

  std::vector<std::pair<Eigen::Isometry3d, pcl::PointCloud<pcl::PointXYZ>::ConstPtr>> opt_frames;
  std::vector<std::pair<Eigen::Isometry3d, pcl::PointCloud<pcl::PointXYZ>::ConstPtr>> odom_frames;
  struct TrajRow
  {
    std::uint64_t id;
    double stamp_sec;
    Eigen::Vector3d odom_t;
    Eigen::Vector3d opt_t;
    bool is_tilted;
    int lifter_pos;
  };
  std::vector<TrajRow> traj_rows;
  Eigen::Isometry3d export_tf = Eigen::Isometry3d::Identity();
  std::size_t loops_acc = 0;
  std::size_t loops_rej = 0;

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (keyframes_.empty()) {
      message = "No keyframes recorded yet";
      return false;
    }
    if (export_in_lidar_init_frame_ && has_init_lidar_tf_) {
      export_tf = init_lidar_to_base_;
    }
    loops_acc = loops_accepted_;
    loops_rej = loops_rejected_;

    opt_frames.reserve(keyframes_.size());
    if (!open_loop_pcd_path_.empty()) {
      odom_frames.reserve(keyframes_.size());
    }
    traj_rows.reserve(keyframes_.size());

    for (const auto & kf : keyframes_) {
      const Eigen::Isometry3d p_opt = optimizer_->optimizedPose(kf.id);
      opt_frames.emplace_back(p_opt, kf.cloud_export);
      if (!open_loop_pcd_path_.empty()) {
        odom_frames.emplace_back(kf.odom_pose, kf.cloud_export);
      }
      traj_rows.push_back(
        TrajRow{kf.id, kf.stamp_sec, kf.odom_pose.translation(), p_opt.translation(),
          kf.is_tilted, kf.lifter_pos});
    }
  }

  auto opt_cloud = PoseGraphOptimizer::reprojectPointCloud(
    opt_frames, export_leaf_size_, num_threads_, export_tf);
  if (!opt_cloud || opt_cloud->empty()) {
    message = "Reprojected optimized cloud is empty";
    return false;
  }
  if (!writePcdAtomic(output_pcd_path_, *opt_cloud)) {
    message = "Failed to write optimized PCD to " + output_pcd_path_;
    return false;
  }

  std::size_t open_pts = 0;
  if (!open_loop_pcd_path_.empty()) {
    auto odom_cloud = PoseGraphOptimizer::reprojectPointCloud(
      odom_frames, export_leaf_size_, num_threads_, export_tf);
    if (odom_cloud && !odom_cloud->empty() && writePcdAtomic(open_loop_pcd_path_, *odom_cloud)) {
      open_pts = odom_cloud->size();
    }
  }

  double max_corr = 0.0;
  double sum_corr_sq = 0.0;
  for (const auto & r : traj_rows) {
    const double c = (r.opt_t - r.odom_t).norm();
    max_corr = std::max(max_corr, c);
    sum_corr_sq += c * c;
  }
  const double rms_corr =
    !traj_rows.empty() ? std::sqrt(sum_corr_sq / static_cast<double>(traj_rows.size())) : 0.0;

  if (!trajectory_dump_path_.empty()) {
    namespace fs = std::filesystem;
    const fs::path dst(trajectory_dump_path_);
    if (dst.has_parent_path()) {
      std::error_code ec;
      fs::create_directories(dst.parent_path(), ec);
    }
    std::ofstream ofs(trajectory_dump_path_);
    if (ofs) {
      ofs << "id,stamp_sec,odom_x,odom_y,odom_z,opt_x,opt_y,opt_z,corr_m,is_tilted,lifter_pos\n";
      ofs << std::fixed << std::setprecision(6);
      for (const auto & r : traj_rows) {
        ofs << r.id << ',' << r.stamp_sec << ','
            << r.odom_t.x() << ',' << r.odom_t.y() << ',' << r.odom_t.z() << ','
            << r.opt_t.x() << ',' << r.opt_t.y() << ',' << r.opt_t.z() << ','
            << (r.opt_t - r.odom_t).norm() << ','
            << static_cast<int>(r.is_tilted) << ',' << r.lifter_pos << '\n';
      }
    }
  }

  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    saved_since_last_kf_ = true;
  }

  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - t0).count();

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3)
      << "Saved " << opt_cloud->size() << " pts (" << traj_rows.size() << " KFs, "
      << loops_acc << " loops accepted, " << loops_rej << " rejected, "
      << "corr rms=" << rms_corr << "m max=" << max_corr << "m) -> " << output_pcd_path_;
  if (open_pts > 0) {
    oss << " | open_loop=" << open_pts << " pts -> " << open_loop_pcd_path_;
  }
  oss << " (" << elapsed_ms << " ms)";
  message = oss.str();
  return true;
}

void LoopClosureNode::requestMapRebuild(bool from_loop_closure)
{
  if (!publish_2d_map_ || shutting_down_.load()) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(map_cv_mtx_);
    map_rebuild_pending_ = true;
    if (from_loop_closure) {
      map_rebuild_from_loop_ = true;
    }
  }
  map_cv_.notify_one();
}

void LoopClosureNode::mapRefreshTimerCallback()
{
  if (!publish_2d_map_ || shutting_down_.load()) {
    return;
  }
  const double now_sec = this->now().seconds();
  bool should_refresh = false;
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    if (freeze_tf_in_tunnel_ && in_tunnel_state_ && deferred_loop_map_reproject_) {
      // Keep pre-loop /map aligned with frozen map->odom TF until tunnel exits.
      return;
    }
    const double moved_since_pub = std::hypot(
      latest_odom_pose_2d_.x - last_map_publish_odom_2d_.x,
      latest_odom_pose_2d_.y - last_map_publish_odom_2d_.y);
    const bool stationary_heartbeat =
      live_terrain_dirty_ &&
      (last_map_publish_sec_ < 0.0 || (now_sec - last_map_publish_sec_) >= 2.0);
    should_refresh =
      !has_published_initial_map_ ||
      map_kfs_dirty_ ||
      (live_terrain_dirty_ && moved_since_pub >= 0.05) ||
      stationary_heartbeat;
  }
  if (should_refresh) {
    requestMapRebuild(false);
  }
}

void LoopClosureNode::clearGlobalCostmapAsync()
{
  if (!clear_global_costmap_on_reproject_ || !clear_global_costmap_client_) {
    return;
  }
  if (!clear_global_costmap_client_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<nav2_msgs::srv::ClearEntireCostmap::Request>();
  clear_global_costmap_client_->async_send_request(req);
}

void LoopClosureNode::mapWorkerLoop()
{
  while (!shutting_down_.load()) {
    bool is_loop_reproj = false;
    {
      std::unique_lock<std::mutex> lock(map_cv_mtx_);
      map_cv_.wait(lock, [this]() {
        return shutting_down_.load() || map_rebuild_pending_;
      });
      if (shutting_down_.load()) {
        break;
      }
      is_loop_reproj = map_rebuild_from_loop_;
      map_rebuild_pending_ = false;
      map_rebuild_from_loop_ = false;
    }

    // Snapshot immutable keyframe poses + 2D local scans + optional live scan under data_mtx_.
    std::vector<Frame2D> kf_frames;
    std::vector<std::pair<std::uint64_t, Pose2D>> pose_snapshot;
    Frame2D live_frame;
    bool use_live = false;
    bool frozen_now = false;

    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      frozen_now = freeze_tf_in_tunnel_ && in_tunnel_state_;
      if (frozen_now && deferred_loop_map_reproject_) {
        continue;
      }

      kf_frames.reserve(keyframes_.size());
      pose_snapshot.reserve(keyframes_.size());
      for (const auto & kf : keyframes_) {
        if (!optimizer_->hasKeyFrame(kf.id)) {
          continue;
        }
        const Pose2D p2d = Pose2D::fromIsometry3d(optimizer_->optimizedPose(kf.id));
        pose_snapshot.emplace_back(kf.id, p2d);
        if (kf.scan_2d && !kf.scan_2d->empty()) {
          kf_frames.push_back(Frame2D{p2d, kf.scan_2d});
        }
      }

      if (has_terrain_scan_ && latest_terrain_scan_ && !latest_terrain_scan_->empty() &&
          (!has_odom_ || std::abs(latest_odom_stamp_sec_ - latest_terrain_stamp_sec_) <= 2.0))
      {
        const Pose2D m2o = frozen_now ? tf_smoother_.published() : tf_smoother_.target();
        live_frame.map_pose = m2o.compose(latest_terrain_odom_pose_2d_);
        live_frame.scan = latest_terrain_scan_;
        use_live = true;
      }

      map_kfs_dirty_ = false;
      live_terrain_dirty_ = false;
    }

    if (kf_frames.empty() && !use_live) {
      continue;
    }

    const auto t0 = std::chrono::steady_clock::now();
    const OccupancyGrid2D grid = Map2DRasterizer::rasterize(
      kf_frames, use_live ? &live_frame : nullptr, map_raster_params_);
    const double raster_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();

    if (grid.empty() || shutting_down_.load()) {
      continue;
    }

    const rclcpp::Time stamp = this->now();
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map_frame_;
    msg.info.map_load_time = stamp;
    msg.info.resolution = static_cast<float>(grid.resolution);
    msg.info.width = grid.width;
    msg.info.height = grid.height;
    msg.info.origin.position.x = grid.origin_x;
    msg.info.origin.position.y = grid.origin_y;
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.w = 1.0;
    msg.data = grid.data;

    if (map_pub_) {
      map_pub_->publish(msg);
    }
    if (map_meta_pub_) {
      map_meta_pub_->publish(msg.info);
    }

    std::size_t pub_cnt = 0;
    std::size_t reproj_cnt = 0;
    {
      std::lock_guard<std::mutex> lock(data_mtx_);
      has_published_initial_map_ = true;
      last_map_publish_sec_ = this->now().seconds();
      last_map_publish_odom_2d_ = latest_odom_pose_2d_;
      last_rasterized_poses_ = std::move(pose_snapshot);
      last_raster_ms_ = raster_ms;
      ++map_publish_count_;
      pub_cnt = map_publish_count_;
      if (is_loop_reproj) {
        ++map_reproject_count_;
      }
      reproj_cnt = map_reproject_count_;
    }

    if (is_loop_reproj) {
      if (!frozen_now) {
        clearGlobalCostmapAsync();
      }
      RCLCPP_INFO(
        this->get_logger(),
        "[LC3D_MAP] Re-rasterized 2D /map #%zu (pub=%zu): %ux%u kfs=%zu occ=%zu free=%zu "
        "despeck=%zu (%.1f ms)",
        reproj_cnt, pub_cnt, grid.width, grid.height, kf_frames.size(),
        grid.occupied_count, grid.free_count, grid.despeckled_count, raster_ms);
    } else if (pub_cnt == 1) {
      RCLCPP_INFO(
        this->get_logger(),
        "[LC3D_MAP] Initial 2D /map published: %ux%u origin=(%.2f,%.2f) occ=%zu free=%zu (%.1f ms)",
        grid.width, grid.height, grid.origin_x, grid.origin_y,
        grid.occupied_count, grid.free_count, raster_ms);
    }
  }
}

void LoopClosureNode::publishTransform()
{
  if (!publish_map_to_odom_tf_ || !tf_broadcaster_) {
    return;
  }

  SlewStepResult step;
  rclcpp::Time base_stamp = this->now();
  bool have_odom = false;
  rclcpp::Time odom_time(0, 0, this->get_clock()->get_clock_type());
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    const bool frozen = freeze_tf_in_tunnel_ && in_tunnel_state_;
    step = tf_smoother_.step(frozen, latest_odom_pose_2d_);
    if (frozen) {
      ++tf_frozen_ticks_;
    } else if (step.moved) {
      ++tf_slew_steps_;
      tf_max_step_trans_m_ = std::max(tf_max_step_trans_m_, step.robot_trans_step_m);
      tf_max_step_yaw_deg_ = std::max(
        tf_max_step_yaw_deg_, step.robot_yaw_step_rad * kRadToDeg);
    }
    have_odom = has_odom_;
    odom_time = latest_odom_time_;
  }

  if (have_odom && odom_time.nanoseconds() > 0 && odom_time > base_stamp) {
    base_stamp = odom_time;
  }
  if (base_stamp.nanoseconds() == 0) {
    return;
  }

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = base_stamp + rclcpp::Duration::from_seconds(tf_future_offset_sec_);
  tf_msg.header.frame_id = map_frame_;
  tf_msg.child_frame_id = odom_frame_;

  // Strictly planar 2D (x, y, yaw) transform for Nav2; full 6-DoF stays inside iSAM2 & 3D PCD.
  const double half_yaw = 0.5 * step.published_m2o.yaw;
  tf_msg.transform.translation.x = step.published_m2o.x;
  tf_msg.transform.translation.y = step.published_m2o.y;
  tf_msg.transform.translation.z = 0.0;
  tf_msg.transform.rotation.x = 0.0;
  tf_msg.transform.rotation.y = 0.0;
  tf_msg.transform.rotation.z = std::sin(half_yaw);
  tf_msg.transform.rotation.w = std::cos(half_yaw);
  tf_broadcaster_->sendTransform(tf_msg);

  if (step.moved && (step.robot_trans_step_m >= 0.005 || step.robot_yaw_step_rad >= 0.002)) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "[LC3D_TF] Slew step dxy=%.3fm dyaw=%.2fdeg | rem=(%.3fm,%.2fdeg) | pub=(%.3f,%.3f,%.2fdeg)",
      step.robot_trans_step_m, step.robot_yaw_step_rad * kRadToDeg,
      step.remaining_trans_m, step.remaining_yaw_rad * kRadToDeg,
      step.published_m2o.x, step.published_m2o.y, step.published_m2o.yaw * kRadToDeg);
  }
}

void LoopClosureNode::publishDiag()
{
  std::size_t n_kf = 0;
  std::size_t n_acc = 0;
  std::size_t n_rej = 0;
  std::size_t n_pend = 0;
  std::size_t n_drop = 0;
  std::size_t map_pub = 0;
  std::size_t map_reproj = 0;
  std::size_t tf_steps = 0;
  std::size_t tf_frozen = 0;
  double raster_ms = 0.0;
  double tf_max_t = 0.0;
  double tf_max_y = 0.0;
  int pos = 0;
  bool xfm = true;
  bool in_tun = false;
  Eigen::Vector3d corr = Eigen::Vector3d::Zero();
  Pose2D pub_2d = Pose2D::identity();
  Pose2D tgt_2d = Pose2D::identity();
  {
    std::lock_guard<std::mutex> lock(data_mtx_);
    n_kf = keyframes_.size();
    n_acc = loops_accepted_;
    n_rej = loops_rejected_;
    n_pend = loops_pending_;
    n_drop = dropped_lift_scans_;
    map_pub = map_publish_count_;
    map_reproj = map_reproject_count_;
    raster_ms = last_raster_ms_;
    tf_steps = tf_slew_steps_;
    tf_frozen = tf_frozen_ticks_;
    tf_max_t = tf_max_step_trans_m_;
    tf_max_y = tf_max_step_yaw_deg_;
    pos = lifter_pos_;
    xfm = lifter_transformable_;
    in_tun = in_tunnel_state_;
    corr = optimizer_->latestMapToOdom().translation();
    pub_2d = tf_smoother_.published();
    tgt_2d = tf_smoother_.target();
  }

  if (publish_map_to_odom_tf_ || publish_2d_map_) {
    RCLCPP_INFO(
      this->get_logger(),
      "[DIAG] kfs=%zu loops_acc=%zu loops_pend=%zu loops_rej=%zu drop_lift=%zu "
      "pos=%d xfm=%d tun=%d m2o_t=(%.3f,%.3f,%.3f) pub2d=(%.3f,%.3f,%.2fdeg) "
      "tgt2d=(%.3f,%.3f,%.2fdeg) tf_slew=%zu(max=%.3fm,%.2fdeg) tf_frz=%zu "
      "map_pub=%zu reproj=%zu raster=%.1fms",
      n_kf, n_acc, n_pend, n_rej, n_drop, pos, static_cast<int>(xfm),
      static_cast<int>(in_tun), corr.x(), corr.y(), corr.z(),
      pub_2d.x, pub_2d.y, pub_2d.yaw * kRadToDeg,
      tgt_2d.x, tgt_2d.y, tgt_2d.yaw * kRadToDeg,
      tf_steps, tf_max_t, tf_max_y, tf_frozen, map_pub, map_reproj, raster_ms);
  } else {
    RCLCPP_INFO(
      this->get_logger(),
      "[DIAG] kfs=%zu loops_acc=%zu loops_pend=%zu loops_rej=%zu drop_lift=%zu "
      "pos=%d xfm=%d tun=%d m2o_t=(%.3f,%.3f,%.3f)",
      n_kf, n_acc, n_pend, n_rej, n_drop, pos, static_cast<int>(xfm),
      static_cast<int>(in_tun), corr.x(), corr.y(), corr.z());
  }
}

void LoopClosureNode::publishVisualizationLocked()
{
  if (!marker_pub_ || marker_pub_->get_subscription_count() == 0 || keyframes_.empty()) {
    return;
  }

  visualization_msgs::msg::MarkerArray arr;
  const rclcpp::Time stamp = this->now();

  visualization_msgs::msg::Marker kf_marker;
  kf_marker.header.frame_id = map_frame_;
  kf_marker.header.stamp = stamp;
  kf_marker.ns = "keyframes";
  kf_marker.id = 0;
  kf_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  kf_marker.action = visualization_msgs::msg::Marker::ADD;
  kf_marker.scale.x = 0.22;
  kf_marker.scale.y = 0.22;
  kf_marker.scale.z = 0.22;
  kf_marker.color.g = 1.0f;
  kf_marker.color.a = 0.9f;
  kf_marker.points.reserve(keyframes_.size());
  for (const auto & kf : keyframes_) {
    const Eigen::Vector3d p = optimizer_->optimizedPose(kf.id).translation();
    geometry_msgs::msg::Point pt;
    pt.x = p.x();
    pt.y = p.y();
    pt.z = p.z();
    kf_marker.points.push_back(pt);
  }
  arr.markers.push_back(std::move(kf_marker));

  if (!loop_pairs_.empty()) {
    visualization_msgs::msg::Marker edge_marker;
    edge_marker.header.frame_id = map_frame_;
    edge_marker.header.stamp = stamp;
    edge_marker.ns = "loop_edges";
    edge_marker.id = 1;
    edge_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_marker.action = visualization_msgs::msg::Marker::ADD;
    edge_marker.scale.x = 0.08;
    edge_marker.color.r = 1.0f;
    edge_marker.color.a = 1.0f;
    edge_marker.points.reserve(loop_pairs_.size() * 2);
    for (const auto & pair : loop_pairs_) {
      if (!optimizer_->hasKeyFrame(pair.first) || !optimizer_->hasKeyFrame(pair.second)) {
        continue;
      }
      const Eigen::Vector3d p1 = optimizer_->optimizedPose(pair.first).translation();
      const Eigen::Vector3d p2 = optimizer_->optimizedPose(pair.second).translation();
      geometry_msgs::msg::Point g1, g2;
      g1.x = p1.x();
      g1.y = p1.y();
      g1.z = p1.z();
      g2.x = p2.x();
      g2.y = p2.y();
      g2.z = p2.z();
      edge_marker.points.push_back(g1);
      edge_marker.points.push_back(g2);
    }
    arr.markers.push_back(std::move(edge_marker));
  }

  marker_pub_->publish(arr);
}

}  // namespace loop_closure_3d

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(loop_closure_3d::LoopClosureNode)
