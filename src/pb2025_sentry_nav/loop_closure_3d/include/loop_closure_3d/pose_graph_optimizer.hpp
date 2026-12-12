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

#ifndef LOOP_CLOSURE_3D__POSE_GRAPH_OPTIMIZER_HPP_
#define LOOP_CLOSURE_3D__POSE_GRAPH_OPTIMIZER_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace gtsam
{
class ISAM2;
class Values;
}  // namespace gtsam

namespace loop_closure_3d
{

struct OptimizerParams
{
  // iSAM2 solver tuning
  double relinearize_threshold = 0.05;
  int relinearize_skip = 1;
  int extra_loop_updates = 2;

  // Initial keyframe anchor prior noise
  double prior_rot_sigma = 1e-4;
  double prior_trans_sigma = 1e-4;

  // Flat-ground odometry BetweenFactor noise
  double odom_rot_sigma = 0.01;
  double odom_xy_sigma = 0.015;
  double odom_z_sigma = 0.015;

  // Tilt-adaptive odometry noise (absorbs ramp Z/pitch errors on flat loop closure)
  double tilt_threshold_deg = 6.0;
  double tilted_rp_sigma = 0.04;
  double tilted_z_sigma = 0.08;

  // Extra vertical noise on a single odometry edge crossing a lifter stroke
  double lift_z_sigma = 0.06;

  // 3-layer map-agnostic loop closure gate (immune to 180-deg symmetric arenas)
  double max_loop_trans_diff_m = 1.2;
  double max_loop_yaw_diff_deg = 20.0;
  double min_inlier_ratio = 0.45;
  double max_mean_error = 0.60;
  double min_trans_eigenvalue = 25.0;
  double min_trans_eig_ratio = 0.01;

  // GICP 6x6 Fisher information scaling and SPD spectral clamp
  // small_gicp uses (1e-3, 1, 1) plane regularization, so raw H normal weights are ~500/pt.
  double info_scale = 0.005;
  double min_rot_info = 10.0;
  double max_rot_info = 10000.0;
  double min_trans_info = 10.0;
  double max_trans_info = 2500.0;

  // Cauchy robust kernel scale for loop factors
  double cauchy_scale = 1.0;

  // Optional consecutive confirmation for large loop shifts (> large_loop_shift_threshold_m)
  double large_loop_shift_threshold_m = 0.35;
  int required_consecutive_large_loops = 1;
  int consecutive_kf_window = 4;
  double consecutive_consistency_trans_m = 0.30;
  double consecutive_consistency_yaw_deg = 8.0;

  // Optional real-robot wheel odometry BetweenFactor + Point-LIO cross-check
  // (dormant automatically when wheel topics are absent)
  bool wheel_odom_enable = true;
  double wheel_xy_sigma = 0.03;
  double wheel_slip_noise_ratio = 0.10;
  double wheel_unconstrained_sigma = 10.0;
  double wheel_huber_k = 1.345;
  double wheel_lio_mismatch_thresh_m = 0.30;
  double wheel_lio_mismatch_inflate = 5.0;
};

struct WheelOdomEdge
{
  bool valid = false;
  double dx_m = 0.0;        // body-frame (prev KF) horizontal X displacement (m)
  double dy_m = 0.0;        // body-frame (prev KF) horizontal Y displacement (m)
  double distance_m = 0.0;  // integrated wheel path length (m)
};

enum class LoopRejectReason
{
  ACCEPTED = 0,
  PENDING_CONFIRMATION,
  INVALID_KEYFRAME_ID,
  NOT_CONVERGED,
  LOW_INLIER_RATIO,
  HIGH_MEAN_ERROR,
  PRIOR_TRANS_GATE,
  PRIOR_YAW_GATE,
  DEGENERATE_CORRIDOR,
  NON_FINITE_MATRIX,
  OPTIMIZER_EXCEPTION
};

const char * loopRejectReasonToString(LoopRejectReason reason);

struct LoopDecision
{
  LoopRejectReason reason = LoopRejectReason::NOT_CONVERGED;
  double prior_trans_diff_m = 0.0;
  double prior_yaw_diff_deg = 0.0;
  double lambda_min_t = 0.0;
  double lambda_max_t = 0.0;
  double lambda_ratio_t = 0.0;
  double correction_trans_m = 0.0;

  bool accepted() const { return reason == LoopRejectReason::ACCEPTED; }
};

/// Pure C++ GTSAM iSAM2 3D pose graph backend (no ROS dependency, map-agnostic).
class PoseGraphOptimizer
{
public:
  explicit PoseGraphOptimizer(const OptimizerParams & params = OptimizerParams());
  ~PoseGraphOptimizer();

  PoseGraphOptimizer(const PoseGraphOptimizer &) = delete;
  PoseGraphOptimizer & operator=(const PoseGraphOptimizer &) = delete;

  /// Reset graph and solver state.
  void reset();

  /// Insert a new odometry keyframe in ground-normalized odom frame.
  /// IDs must be strictly unique and inserted in sequential traversal order.
  bool addOdometryKeyFrame(
    std::uint64_t id,
    const Eigen::Isometry3d & odom_pose,
    bool is_tilted = false,
    bool crossed_lift = false,
    const WheelOdomEdge & wheel = WheelOdomEdge{});

  /// Validate and insert a loop closure factor T_from_to (source=to_id aligned to target=from_id).
  /// H_gicp is the 6x6 right-perturbation Hessian in [so(3), R^3] ordering from small_gicp.
  LoopDecision tryAddLoopFactor(
    std::uint64_t from_id,
    std::uint64_t to_id,
    const Eigen::Isometry3d & T_from_to_meas,
    const Eigen::Matrix<double, 6, 6> & H_gicp,
    double inlier_ratio,
    double mean_error,
    bool converged = true);

  bool hasKeyFrame(std::uint64_t id) const;
  std::size_t numKeyFrames() const;
  std::size_t numLoopFactors() const;
  std::size_t numWheelFactors() const { return num_wheel_factors_; }
  std::size_t numWheelLioMismatches() const { return num_wheel_lio_mismatches_; }

  Eigen::Isometry3d optimizedPose(std::uint64_t id) const;
  Eigen::Isometry3d odometryPose(std::uint64_t id) const;

  /// Compute current map -> odom correction anchored at the latest keyframe.
  Eigen::Isometry3d latestMapToOdom() const;

  /// Compute full map -> base pose for an arbitrary odom pose using the latest map -> odom.
  Eigen::Isometry3d latestMapToOdom(const Eigen::Isometry3d & current_odom_pose) const;

  /// Retrieve the latest keyframe's (optimized_map_pose, odom_pose) pair for lever-arm-free 2D TF.
  bool latestKeyFramePoses(
    Eigen::Isometry3d & out_map_pose,
    Eigen::Isometry3d & out_odom_pose) const;

  const OptimizerParams & params() const { return params_; }

  // Map-agnostic geometric utility helpers
  static bool isPoseTilted(const Eigen::Isometry3d & pose, double tilt_threshold_deg);

  /// Normalize a LiDAR pose in odom frame onto a continuous ground reference plane by
  /// subtracting lidar_z_offset along world Z. When paired with p_local = T_norm^-1 * p_odom,
  /// reprojection T_norm * p_local recovers p_odom identically for any pitch/roll angle.
  static Eigen::Isometry3d normalizeGroundPose(
    const Eigen::Isometry3d & odom_to_lidar,
    double lidar_z_offset);

  /// Signed shortest yaw difference in [-pi, pi] computed from R_a^T * R_b.
  static double yawDifferenceRad(const Eigen::Matrix3d & R_a, const Eigen::Matrix3d & R_b);

  /// Scale and spectrally clamp a 6x6 symmetric information matrix while guaranteeing SPD
  /// and preserving full 6-DoF eigenvectors (anisotropy + rot/trans coupling).
  static Eigen::Matrix<double, 6, 6> buildClampedInformation(
    const Eigen::Matrix<double, 6, 6> & H_raw,
    double info_scale,
    double min_rot_info,
    double max_rot_info,
    double min_trans_info,
    double max_trans_info);

  /// Reproject local-frame keyframe clouds using supplied world poses and downsample.
  static pcl::PointCloud<pcl::PointXYZ>::Ptr reprojectPointCloud(
    const std::vector<std::pair<Eigen::Isometry3d, pcl::PointCloud<pcl::PointXYZ>::ConstPtr>> &
      frames,
    double voxel_leaf,
    int num_threads = 2,
    const Eigen::Isometry3d & output_frame_transform = Eigen::Isometry3d::Identity());

private:
  struct PendingLoop
  {
    std::uint64_t from_id = 0;
    std::uint64_t to_id = 0;
    Eigen::Isometry3d map_to_odom_implied = Eigen::Isometry3d::Identity();
    int count = 0;
  };

  OptimizerParams params_;
  std::unique_ptr<gtsam::ISAM2> isam2_;
  std::unique_ptr<gtsam::Values> current_estimate_;

  std::unordered_map<std::uint64_t, Eigen::Isometry3d> odom_poses_;
  bool has_last_kf_ = false;
  std::uint64_t last_kf_id_ = 0;
  Eigen::Isometry3d last_odom_pose_ = Eigen::Isometry3d::Identity();
  std::size_t num_loop_factors_ = 0;
  std::size_t num_wheel_factors_ = 0;
  std::size_t num_wheel_lio_mismatches_ = 0;

  bool has_pending_large_loop_ = false;
  PendingLoop pending_large_loop_;
};

}  // namespace loop_closure_3d

#endif  // LOOP_CLOSURE_3D__POSE_GRAPH_OPTIMIZER_HPP_
