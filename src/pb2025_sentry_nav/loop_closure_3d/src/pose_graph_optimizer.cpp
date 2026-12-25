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

#include "loop_closure_3d/pose_graph_optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp/util/downsampling_omp.hpp"

namespace loop_closure_3d
{
namespace
{

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

inline gtsam::Key kfKey(std::uint64_t id)
{
  return gtsam::Symbol('x', id);
}

inline gtsam::Pose3 toGtsamPose(const Eigen::Isometry3d & T)
{
  return gtsam::Pose3(gtsam::Rot3(T.rotation()), gtsam::Point3(T.translation()));
}

inline Eigen::Isometry3d fromGtsamPose(const gtsam::Pose3 & p)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = p.rotation().matrix();
  T.translation() = p.translation();
  return T;
}

}  // namespace

const char * loopRejectReasonToString(LoopRejectReason reason)
{
  switch (reason) {
    case LoopRejectReason::ACCEPTED:
      return "ACCEPTED";
    case LoopRejectReason::PENDING_CONFIRMATION:
      return "PENDING_CONFIRMATION";
    case LoopRejectReason::INVALID_KEYFRAME_ID:
      return "INVALID_KEYFRAME_ID";
    case LoopRejectReason::NOT_CONVERGED:
      return "NOT_CONVERGED";
    case LoopRejectReason::LOW_INLIER_RATIO:
      return "LOW_INLIER_RATIO";
    case LoopRejectReason::HIGH_MEAN_ERROR:
      return "HIGH_MEAN_ERROR";
    case LoopRejectReason::PRIOR_TRANS_GATE:
      return "PRIOR_TRANS_GATE";
    case LoopRejectReason::PRIOR_YAW_GATE:
      return "PRIOR_YAW_GATE";
    case LoopRejectReason::DEGENERATE_CORRIDOR:
      return "DEGENERATE_CORRIDOR";
    case LoopRejectReason::NON_FINITE_MATRIX:
      return "NON_FINITE_MATRIX";
    case LoopRejectReason::OPTIMIZER_EXCEPTION:
      return "OPTIMIZER_EXCEPTION";
  }
  return "UNKNOWN";
}

PoseGraphOptimizer::PoseGraphOptimizer(const OptimizerParams & params)
: params_(params)
{
  reset();
}

PoseGraphOptimizer::~PoseGraphOptimizer() = default;

void PoseGraphOptimizer::reset()
{
  gtsam::ISAM2Params isam_params;
  isam_params.relinearizeThreshold = params_.relinearize_threshold;
  isam_params.relinearizeSkip = std::max(1, params_.relinearize_skip);
  isam_params.factorization = gtsam::ISAM2Params::CHOLESKY;

  isam2_ = std::make_unique<gtsam::ISAM2>(isam_params);
  current_estimate_ = std::make_unique<gtsam::Values>();
  odom_poses_.clear();
  has_last_kf_ = false;
  last_kf_id_ = 0;
  last_odom_pose_ = Eigen::Isometry3d::Identity();
  num_loop_factors_ = 0;
  num_wheel_factors_ = 0;
  num_wheel_lio_mismatches_ = 0;
  has_pending_large_loop_ = false;
  pending_large_loop_ = PendingLoop{};
}

bool PoseGraphOptimizer::addOdometryKeyFrame(
  std::uint64_t id,
  const Eigen::Isometry3d & odom_pose,
  bool is_tilted,
  bool crossed_lift,
  const WheelOdomEdge & wheel)
{
  if (!odom_pose.matrix().allFinite() || odom_poses_.count(id) > 0) {
    return false;
  }

  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Values new_values;
  bool attached_wheel = false;
  bool wheel_lio_mismatch = false;

  if (!has_last_kf_) {
    gtsam::Vector6 sigmas;
    sigmas << params_.prior_rot_sigma, params_.prior_rot_sigma, params_.prior_rot_sigma,
      params_.prior_trans_sigma, params_.prior_trans_sigma, params_.prior_trans_sigma;
    auto prior_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    const gtsam::Pose3 p0 = toGtsamPose(odom_pose);
    new_factors.add(gtsam::PriorFactor<gtsam::Pose3>(kfKey(id), p0, prior_noise));
    new_values.insert(kfKey(id), p0);
  } else {
    const Eigen::Isometry3d rel_odom = last_odom_pose_.inverse() * odom_pose;
    const gtsam::Pose3 prev_opt = current_estimate_->at<gtsam::Pose3>(kfKey(last_kf_id_));
    const gtsam::Pose3 rel_gtsam = toGtsamPose(rel_odom);
    gtsam::Pose3 init_pose = prev_opt.compose(rel_gtsam);

    const double rp_sigma = is_tilted ? params_.tilted_rp_sigma : params_.odom_rot_sigma;
    double xy_sigma = params_.odom_xy_sigma;
    double z_sigma = is_tilted ? params_.tilted_z_sigma : params_.odom_z_sigma;
    if (crossed_lift) {
      z_sigma = std::hypot(z_sigma, params_.lift_z_sigma);
    }

    const bool wheel_valid =
      params_.wheel_odom_enable && wheel.valid && std::isfinite(wheel.dx_m) &&
      std::isfinite(wheel.dy_m) && std::isfinite(wheel.distance_m);
    Eigen::Isometry3d rel_wheel = rel_odom;
    if (wheel_valid) {
      rel_wheel.translation().x() = wheel.dx_m;
      rel_wheel.translation().y() = wheel.dy_m;
      const double lio_xy = std::hypot(rel_odom.translation().x(), rel_odom.translation().y());
      const double wheel_xy = std::hypot(wheel.dx_m, wheel.dy_m);
      const double diff_xy =
        std::hypot(rel_odom.translation().x() - wheel.dx_m, rel_odom.translation().y() - wheel.dy_m);
      // Asymmetric LIO teleport guard: inflate & Huber-cap Point-LIO XY only when LIO jumps
      // significantly farther than grounded wheels (protects against wheel spin-out against walls).
      if (
        !is_tilted && diff_xy > params_.wheel_lio_mismatch_thresh_m &&
        lio_xy > wheel_xy + params_.wheel_lio_mismatch_thresh_m)
      {
        wheel_lio_mismatch = true;
        xy_sigma = std::max(xy_sigma * std::max(1.0, params_.wheel_lio_mismatch_inflate), diff_xy);
        init_pose = prev_opt.compose(toGtsamPose(rel_wheel));
      }
    }

    gtsam::Vector6 sigmas;
    sigmas << rp_sigma, rp_sigma, params_.odom_rot_sigma, xy_sigma, xy_sigma, z_sigma;
    gtsam::SharedNoiseModel odom_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    if (wheel_lio_mismatch) {
      odom_noise = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(params_.wheel_huber_k), odom_noise);
    }
    new_factors.add(
      gtsam::BetweenFactor<gtsam::Pose3>(kfKey(last_kf_id_), kfKey(id), rel_gtsam, odom_noise));
    new_values.insert(kfKey(id), init_pose);

    if (wheel_valid) {
      double w_xy = std::hypot(
        params_.wheel_xy_sigma,
        params_.wheel_slip_noise_ratio * std::max(0.0, wheel.distance_m));
      if (is_tilted) {
        w_xy *= 2.0;
      }
      const double u = std::max(1.0, params_.wheel_unconstrained_sigma);
      gtsam::Vector6 w_sigmas;
      w_sigmas << u, u, u, w_xy, w_xy, u;
      auto w_diag = gtsam::noiseModel::Diagonal::Sigmas(w_sigmas);
      auto w_robust = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(params_.wheel_huber_k), w_diag);
      new_factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
        kfKey(last_kf_id_), kfKey(id), toGtsamPose(rel_wheel), w_robust));
      attached_wheel = true;
    }
  }

  try {
    isam2_->update(new_factors, new_values);
    *current_estimate_ = isam2_->calculateEstimate();
  } catch (const std::exception &) {
    return false;
  }

  odom_poses_.emplace(id, odom_pose);
  has_last_kf_ = true;
  last_kf_id_ = id;
  last_odom_pose_ = odom_pose;
  if (attached_wheel) {
    ++num_wheel_factors_;
  }
  if (wheel_lio_mismatch) {
    ++num_wheel_lio_mismatches_;
  }
  return true;
}

LoopDecision PoseGraphOptimizer::tryAddLoopFactor(
  std::uint64_t from_id,
  std::uint64_t to_id,
  const Eigen::Isometry3d & T_from_to_meas,
  const Eigen::Matrix<double, 6, 6> & H_gicp,
  double inlier_ratio,
  double mean_error,
  bool converged)
{
  LoopDecision decision;

  if (from_id == to_id || odom_poses_.count(from_id) == 0 || odom_poses_.count(to_id) == 0) {
    decision.reason = LoopRejectReason::INVALID_KEYFRAME_ID;
    return decision;
  }

  if (!converged) {
    decision.reason = LoopRejectReason::NOT_CONVERGED;
    return decision;
  }

  if (!T_from_to_meas.matrix().allFinite() || !H_gicp.allFinite() ||
      !std::isfinite(inlier_ratio) || !std::isfinite(mean_error))
  {
    decision.reason = LoopRejectReason::NON_FINITE_MATRIX;
    return decision;
  }

  // Layer 2a: correspondence coverage and residual quality
  if (inlier_ratio < params_.min_inlier_ratio) {
    decision.reason = LoopRejectReason::LOW_INLIER_RATIO;
    return decision;
  }
  if (mean_error > params_.max_mean_error || mean_error < 0.0) {
    decision.reason = LoopRejectReason::HIGH_MEAN_ERROR;
    return decision;
  }

  // Layer 1: relative prior innovation gate (blocks 180-deg symmetric arena aliasing)
  const Eigen::Isometry3d T_from_opt = optimizedPose(from_id);
  const Eigen::Isometry3d T_to_opt = optimizedPose(to_id);
  const Eigen::Isometry3d T_pred = T_from_opt.inverse() * T_to_opt;
  const Eigen::Isometry3d T_err = T_pred.inverse() * T_from_to_meas;

  decision.prior_trans_diff_m = T_err.translation().norm();
  decision.prior_yaw_diff_deg =
    std::abs(yawDifferenceRad(T_pred.rotation(), T_from_to_meas.rotation())) * kRadToDeg;

  if (decision.prior_trans_diff_m > params_.max_loop_trans_diff_m) {
    decision.reason = LoopRejectReason::PRIOR_TRANS_GATE;
    return decision;
  }
  if (decision.prior_yaw_diff_deg > params_.max_loop_yaw_diff_deg) {
    decision.reason = LoopRejectReason::PRIOR_YAW_GATE;
    return decision;
  }

  // Layer 2b: Hessian translation-block degeneracy gate (blocks parallel-wall narrow tunnels)
  const Eigen::Matrix3d H_tt =
    0.5 * (H_gicp.bottomRightCorner<3, 3>() + H_gicp.bottomRightCorner<3, 3>().transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_t(H_tt);
  if (eig_t.info() != Eigen::Success) {
    decision.reason = LoopRejectReason::NON_FINITE_MATRIX;
    return decision;
  }
  decision.lambda_min_t = eig_t.eigenvalues().minCoeff();
  decision.lambda_max_t = eig_t.eigenvalues().maxCoeff();
  decision.lambda_ratio_t =
    (decision.lambda_max_t > 1e-9) ? (decision.lambda_min_t / decision.lambda_max_t) : 0.0;

  if (decision.lambda_min_t < params_.min_trans_eigenvalue ||
      decision.lambda_ratio_t < params_.min_trans_eig_ratio)
  {
    decision.reason = LoopRejectReason::DEGENERATE_CORRIDOR;
    return decision;
  }

  // Optional consecutive confirmation for large shifts
  if (params_.required_consecutive_large_loops > 1 &&
      decision.prior_trans_diff_m > params_.large_loop_shift_threshold_m)
  {
    const Eigen::Isometry3d implied_to_in_map = T_from_opt * T_from_to_meas;
    const Eigen::Isometry3d implied_m2o = implied_to_in_map * odom_poses_.at(to_id).inverse();

    bool consistent = false;
    if (has_pending_large_loop_) {
      const std::uint64_t kf_gap =
        (to_id >= pending_large_loop_.to_id) ? (to_id - pending_large_loop_.to_id) : 999999;
      if (kf_gap > 0 && kf_gap <= static_cast<std::uint64_t>(params_.consecutive_kf_window)) {
        const Eigen::Vector3d p_odom_to = odom_poses_.at(to_id).translation();
        const double dt =
          ((implied_m2o * p_odom_to) - (pending_large_loop_.map_to_odom_implied * p_odom_to))
            .norm();
        const double dyaw =
          std::abs(yawDifferenceRad(
            pending_large_loop_.map_to_odom_implied.rotation(), implied_m2o.rotation())) *
          kRadToDeg;
        if (dt <= params_.consecutive_consistency_trans_m &&
            dyaw <= params_.consecutive_consistency_yaw_deg)
        {
          consistent = true;
        }
      }
    }

    if (consistent) {
      pending_large_loop_.count += 1;
      pending_large_loop_.from_id = from_id;
      pending_large_loop_.to_id = to_id;
      pending_large_loop_.map_to_odom_implied = implied_m2o;
    } else {
      has_pending_large_loop_ = true;
      pending_large_loop_.from_id = from_id;
      pending_large_loop_.to_id = to_id;
      pending_large_loop_.map_to_odom_implied = implied_m2o;
      pending_large_loop_.count = 1;
    }

    if (pending_large_loop_.count < params_.required_consecutive_large_loops) {
      decision.reason = LoopRejectReason::PENDING_CONFIRMATION;
      return decision;
    }
    has_pending_large_loop_ = false;
  }

  // Layer 3: SPD scaled information matrix + Cauchy robust kernel
  // small_gicp right-perturbation tangent order [so(3), R^3] matches gtsam::Pose3 identically.
  const Eigen::Matrix<double, 6, 6> H_spd = buildClampedInformation(
    H_gicp,
    params_.info_scale,
    params_.min_rot_info,
    params_.max_rot_info,
    params_.min_trans_info,
    params_.max_trans_info);

  try {
    auto gaussian = gtsam::noiseModel::Gaussian::Information(H_spd);
    auto robust_noise = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Cauchy::Create(params_.cauchy_scale), gaussian);

    gtsam::NonlinearFactorGraph loop_graph;
    loop_graph.add(
      gtsam::BetweenFactor<gtsam::Pose3>(
        kfKey(from_id), kfKey(to_id), toGtsamPose(T_from_to_meas), robust_noise));

    isam2_->update(loop_graph);
    for (int iter = 0; iter < params_.extra_loop_updates; ++iter) {
      isam2_->update();
    }
    *current_estimate_ = isam2_->calculateEstimate();
  } catch (const std::exception &) {
    decision.reason = LoopRejectReason::OPTIMIZER_EXCEPTION;
    return decision;
  }

  const Eigen::Isometry3d T_to_after = optimizedPose(to_id);
  decision.correction_trans_m = (T_to_after.translation() - T_to_opt.translation()).norm();
  decision.reason = LoopRejectReason::ACCEPTED;
  ++num_loop_factors_;
  return decision;
}

bool PoseGraphOptimizer::hasKeyFrame(std::uint64_t id) const
{
  return odom_poses_.count(id) > 0;
}

std::size_t PoseGraphOptimizer::numKeyFrames() const
{
  return odom_poses_.size();
}

std::size_t PoseGraphOptimizer::numLoopFactors() const
{
  return num_loop_factors_;
}

Eigen::Isometry3d PoseGraphOptimizer::optimizedPose(std::uint64_t id) const
{
  if (odom_poses_.count(id) == 0) {
    throw std::out_of_range("PoseGraphOptimizer::optimizedPose: unknown keyframe id");
  }
  return fromGtsamPose(current_estimate_->at<gtsam::Pose3>(kfKey(id)));
}

Eigen::Isometry3d PoseGraphOptimizer::odometryPose(std::uint64_t id) const
{
  return odom_poses_.at(id);
}

Eigen::Isometry3d PoseGraphOptimizer::latestMapToOdom() const
{
  if (!has_last_kf_) {
    return Eigen::Isometry3d::Identity();
  }
  const Eigen::Isometry3d T_map_last = optimizedPose(last_kf_id_);
  return T_map_last * last_odom_pose_.inverse();
}

Eigen::Isometry3d PoseGraphOptimizer::latestMapToOdom(
  const Eigen::Isometry3d & current_odom_pose) const
{
  (void)current_odom_pose;
  return latestMapToOdom();
}

bool PoseGraphOptimizer::latestKeyFramePoses(
  Eigen::Isometry3d & out_map_pose,
  Eigen::Isometry3d & out_odom_pose) const
{
  if (!has_last_kf_) {
    return false;
  }
  out_map_pose = optimizedPose(last_kf_id_);
  out_odom_pose = last_odom_pose_;
  return true;
}

bool PoseGraphOptimizer::isPoseTilted(const Eigen::Isometry3d & pose, double tilt_threshold_deg)
{
  // Dot product between body Z axis and world Z axis gives cos(tilt_angle).
  const double cos_tilt = std::clamp(pose.rotation()(2, 2), -1.0, 1.0);
  return cos_tilt < std::cos(tilt_threshold_deg * kDegToRad);
}

Eigen::Isometry3d PoseGraphOptimizer::normalizeGroundPose(
  const Eigen::Isometry3d & odom_to_lidar,
  double lidar_z_offset)
{
  Eigen::Isometry3d normalized = odom_to_lidar;
  normalized.translation().z() -= lidar_z_offset;
  return normalized;
}

double PoseGraphOptimizer::yawDifferenceRad(
  const Eigen::Matrix3d & R_a,
  const Eigen::Matrix3d & R_b)
{
  const Eigen::Matrix3d R_rel = R_a.transpose() * R_b;
  return std::atan2(R_rel(1, 0), R_rel(0, 0));
}

Eigen::Matrix<double, 6, 6> PoseGraphOptimizer::buildClampedInformation(
  const Eigen::Matrix<double, 6, 6> & H_raw,
  double info_scale,
  double min_rot_info,
  double max_rot_info,
  double min_trans_info,
  double max_trans_info)
{
  const Eigen::Matrix<double, 6, 6> H_sym = 0.5 * info_scale * (H_raw + H_raw.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(H_sym);
  if (eig.info() != Eigen::Success) {
    Eigen::Matrix<double, 6, 6> fallback = Eigen::Matrix<double, 6, 6>::Zero();
    fallback.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * min_rot_info;
    fallback.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * min_trans_info;
    return fallback;
  }

  const Eigen::Matrix<double, 6, 6> & V = eig.eigenvectors();
  Eigen::Matrix<double, 6, 1> evals = eig.eigenvalues();
  for (int i = 0; i < 6; ++i) {
    const double w_rot = V.col(i).head<3>().squaredNorm();
    const double w_trans = V.col(i).tail<3>().squaredNorm();
    const double lo = w_rot * min_rot_info + w_trans * min_trans_info;
    const double hi = w_rot * max_rot_info + w_trans * max_trans_info;
    const double val = std::isfinite(evals(i)) ? evals(i) : lo;
    evals(i) = std::clamp(val, lo, std::max(lo, hi));
  }

  Eigen::Matrix<double, 6, 6> H_spd = V * evals.asDiagonal() * V.transpose();
  return 0.5 * (H_spd + H_spd.transpose());
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PoseGraphOptimizer::reprojectPointCloud(
  const std::vector<std::pair<Eigen::Isometry3d, pcl::PointCloud<pcl::PointXYZ>::ConstPtr>> &
    frames,
  double voxel_leaf,
  int num_threads,
  const Eigen::Isometry3d & output_frame_transform)
{
  auto merged = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  std::size_t total_pts = 0;
  for (const auto & item : frames) {
    if (item.second) {
      total_pts += item.second->size();
    }
  }
  merged->points.reserve(total_pts);

  for (const auto & item : frames) {
    if (!item.second || item.second->empty()) {
      continue;
    }
    const Eigen::Isometry3f Tf = (output_frame_transform * item.first).cast<float>();
    const Eigen::Matrix3f R = Tf.linear();
    const Eigen::Vector3f t = Tf.translation();
    for (const auto & pt : item.second->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const Eigen::Vector3f p_out = R * Eigen::Vector3f(pt.x, pt.y, pt.z) + t;
      pcl::PointXYZ q;
      q.x = p_out.x();
      q.y = p_out.y();
      q.z = p_out.z();
      merged->points.push_back(q);
    }
  }
  merged->width = static_cast<std::uint32_t>(merged->points.size());
  merged->height = 1;
  merged->is_dense = true;

  if (voxel_leaf <= 0.0 || merged->empty()) {
    return merged;
  }

  auto down = small_gicp::voxelgrid_sampling_omp<
    pcl::PointCloud<pcl::PointXYZ>, pcl::PointCloud<pcl::PointXYZ>>(
    *merged, voxel_leaf, std::max(1, num_threads));
  down->width = static_cast<std::uint32_t>(down->points.size());
  down->height = 1;
  down->is_dense = true;
  return down;
}

}  // namespace loop_closure_3d
