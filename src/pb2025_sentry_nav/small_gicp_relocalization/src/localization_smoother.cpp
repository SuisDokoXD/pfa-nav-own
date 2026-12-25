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

#include "small_gicp_relocalization/localization_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

#include "gtsam/geometry/Pose3.h"
#include "gtsam/geometry/Rot3.h"
#include "gtsam/inference/Symbol.h"
#include "gtsam/linear/NoiseModel.h"
#include "gtsam/nonlinear/NonlinearFactorGraph.h"
#include "gtsam/nonlinear/Values.h"
#include "gtsam/slam/BetweenFactor.h"
#include "gtsam/slam/PriorFactor.h"
#include "gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h"
#ifdef PFA_HAVE_TBB_GLOBAL_CONTROL
#include <oneapi/tbb/global_control.h>
#endif

namespace small_gicp_relocalization
{
namespace
{

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kMinStampStepSec = 1e-3;

inline gtsam::Key poseKey(std::uint64_t id) { return gtsam::Symbol('x', id); }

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

const char * priorStatusToString(PriorStatus status)
{
  switch (status) {
    case PriorStatus::ACCEPTED:
      return "ACCEPTED";
    case PriorStatus::ACCEPTED_WARMUP_SNAP:
      return "ACCEPTED_WARMUP_SNAP";
    case PriorStatus::SKIPPED_NO_MEASUREMENT:
      return "SKIPPED_NO_MEASUREMENT";
    case PriorStatus::REJECTED_NOT_CONVERGED:
      return "REJECTED_NOT_CONVERGED";
    case PriorStatus::REJECTED_NON_FINITE:
      return "REJECTED_NON_FINITE";
    case PriorStatus::REJECTED_LOW_INLIER_RATIO:
      return "REJECTED_LOW_INLIER_RATIO";
    case PriorStatus::REJECTED_HIGH_MEAN_ERROR:
      return "REJECTED_HIGH_MEAN_ERROR";
    case PriorStatus::REJECTED_INNOVATION_TRANS:
      return "REJECTED_INNOVATION_TRANS";
    case PriorStatus::REJECTED_INNOVATION_YAW:
      return "REJECTED_INNOVATION_YAW";
    case PriorStatus::REJECTED_FULLY_DEGENERATE:
      return "REJECTED_FULLY_DEGENERATE";
  }
  return "UNKNOWN";
}

LocalizationSmoother::LocalizationSmoother(const SmootherParams & params) : params_(params)
{
#ifdef PFA_HAVE_TBB_GLOBAL_CONTROL
  // GTSAM's 5 s fixed-lag iSAM2 graph has ~10 Pose3 nodes (< 0.3 ms/step).
  // Cap TBB's global arena to 1 thread so it does not spawn nproc (~16-18) idle worker
  // threads inside nav2_container that compete with OpenMP/Point-LIO/vision.
  static const oneapi::tbb::global_control kTbbSingleThreadLimit(
    oneapi::tbb::global_control::max_allowed_parallelism, 1);
  (void)kTbbSingleThreadLimit;
#endif
}

LocalizationSmoother::~LocalizationSmoother() = default;

void LocalizationSmoother::clear()
{
  smoother_.reset();
  initialized_ = false;
  next_key_id_ = 0;
  last_key_id_ = 0;
  step_count_ = 0;
  accepted_priors_since_reset_ = 0;
  last_stamp_sec_ = 0.0;
  last_odom_body_ = Eigen::Isometry3d::Identity();
  last_map_body_opt_ = Eigen::Isometry3d::Identity();
  latest_map_to_odom_ = Eigen::Isometry3d::Identity();
}

void LocalizationSmoother::reset(
  const Eigen::Isometry3d & T_map_odom, const Eigen::Isometry3d & T_odom_body, double stamp_sec)
{
  initInternal(T_map_odom * T_odom_body, T_odom_body, stamp_sec, true);
}

void LocalizationSmoother::initInternal(
  const Eigen::Isometry3d & T_map_body, const Eigen::Isometry3d & T_odom_body, double stamp_sec,
  bool reset_warmup)
{
  gtsam::ISAM2Params isam_params;
  isam_params.relinearizeThreshold = params_.relinearize_threshold;
  isam_params.relinearizeSkip = std::max(1, params_.relinearize_skip);
  isam_params.findUnusedFactorSlots = true;

  smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(
    std::max(0.5, params_.lag_sec), isam_params);

  next_key_id_ = 0;
  last_key_id_ = next_key_id_++;
  if (reset_warmup) {
    accepted_priors_since_reset_ = 0;
  }
  last_stamp_sec_ = std::isfinite(stamp_sec) ? stamp_sec : 0.0;

  gtsam::Vector6 sigmas;
  sigmas << params_.init_prior_rot_sigma, params_.init_prior_rot_sigma,
    params_.init_prior_rot_sigma, params_.init_prior_trans_sigma, params_.init_prior_trans_sigma,
    params_.init_prior_trans_sigma;
  auto prior_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);

  const gtsam::Pose3 p0 = toGtsamPose(T_map_body);
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values init_vals;
  gtsam::FixedLagSmoother::KeyTimestampMap stamps;
  graph.add(gtsam::PriorFactor<gtsam::Pose3>(poseKey(last_key_id_), p0, prior_noise));
  init_vals.insert(poseKey(last_key_id_), p0);
  stamps[poseKey(last_key_id_)] = last_stamp_sec_;

  smoother_->update(graph, init_vals, stamps);

  last_odom_body_ = T_odom_body;
  last_map_body_opt_ = T_map_body;
  latest_map_to_odom_ = T_map_body * T_odom_body.inverse();
  relock_confirm_count_ = 0;
  relock_ref_map_to_odom_ = latest_map_to_odom_;
  initialized_ = true;
}

Eigen::Isometry3d LocalizationSmoother::predictMapBody(const Eigen::Isometry3d & T_odom_body) const
{
  if (!initialized_) {
    return latest_map_to_odom_ * T_odom_body;
  }
  const Eigen::Isometry3d rel_odom = last_odom_body_.inverse() * T_odom_body;
  return last_map_body_opt_ * rel_odom;
}

SmootherStepResult LocalizationSmoother::update(
  double stamp_sec, const Eigen::Isometry3d & T_odom_body, const GicpMeasurement & measurement,
  bool is_tilted, bool crossed_lift, const WheelOdomMeasurement & wheel)
{
  SmootherStepResult out;
  if (!initialized_) {
    initInternal(latest_map_to_odom_ * T_odom_body, T_odom_body, stamp_sec, true);
  }

  // Fixed-lag smoother requires strictly non-decreasing timestamps for safe marginalization
  double safe_stamp = std::isfinite(stamp_sec) ? stamp_sec : (last_stamp_sec_ + kMinStampStepSec);
  if (safe_stamp <= last_stamp_sec_) {
    safe_stamp = last_stamp_sec_ + kMinStampStepSec;
  }

  const Eigen::Isometry3d rel_odom = last_odom_body_.inverse() * T_odom_body;
  const Eigen::Isometry3d T_pred = last_map_body_opt_ * rel_odom;

  // Validate optional GICP prior measurement
  bool attach_prior = false;
  bool pure_z_override = false;
  Eigen::Matrix<double, 6, 6> H_shaped = Eigen::Matrix<double, 6, 6>::Zero();
  const bool warmup = inWarmup();

  if (!measurement.valid) {
    out.prior_status = PriorStatus::SKIPPED_NO_MEASUREMENT;
  } else if (!measurement.converged) {
    out.prior_status = PriorStatus::REJECTED_NOT_CONVERGED;
  } else if (
    !measurement.T_map_body.matrix().allFinite() || !measurement.H.allFinite() ||
    !std::isfinite(measurement.inlier_ratio) || !std::isfinite(measurement.mean_error)) {
    out.prior_status = PriorStatus::REJECTED_NON_FINITE;
  } else if (measurement.inlier_ratio < params_.min_inlier_ratio) {
    out.prior_status = PriorStatus::REJECTED_LOW_INLIER_RATIO;
  } else if (measurement.mean_error > params_.max_mean_error || measurement.mean_error < 0.0) {
    out.prior_status = PriorStatus::REJECTED_HIGH_MEAN_ERROR;
  } else {
    const Eigen::Isometry3d T_err = T_pred.inverse() * measurement.T_map_body;
    out.innovation_xy_m = std::hypot(T_err.translation().x(), T_err.translation().y());
    out.innovation_z_m = std::abs(T_err.translation().z());
    out.innovation_trans_m = T_err.translation().norm();
    out.innovation_yaw_deg =
      std::abs(yawDifferenceRad(T_pred.rotation(), measurement.T_map_body.rotation())) * kRadToDeg;

    const double max_dt =
      warmup ? params_.init_max_trans_innovation_m : params_.max_trans_innovation_m;
    const double max_dyaw =
      warmup ? params_.init_max_yaw_innovation_deg : params_.max_yaw_innovation_deg;

    const bool pure_z_high_conf =
      !warmup && (params_.max_z_innovation_m > max_dt) &&
      (out.innovation_xy_m <= params_.z_innov_max_xy_m) &&
      (out.innovation_z_m <= params_.max_z_innovation_m) &&
      (out.innovation_yaw_deg <= std::min(max_dyaw, params_.z_innov_max_yaw_deg)) &&
      (measurement.inlier_ratio >= params_.z_innov_min_inlier_ratio) &&
      (measurement.mean_error <= params_.z_innov_max_mean_error);

    if (out.innovation_trans_m > max_dt && !pure_z_high_conf) {
      out.prior_status = PriorStatus::REJECTED_INNOVATION_TRANS;
      // Recover cleanly if >= 3 consecutive high-quality GICP priors agree on a consistent new
      // map->odom shift (e.g. abrupt Point-LIO Z jump after a ramp impact), while continuing to
      // reject single-frame outliers and symmetric 180-deg yaw flips. For pure-Z shifts (tight XY
      // and yaw agreement), allow single-axis tunnel degeneracy (degenerate_trans_axes <= 1).
      const bool pure_z_relock =
        (out.innovation_xy_m <= params_.z_innov_max_xy_m) &&
        (out.innovation_yaw_deg <= params_.z_innov_max_yaw_deg);
      const double relock_max_err = pure_z_relock ? params_.z_innov_max_mean_error : 0.25;
      if (
        !warmup && out.innovation_yaw_deg <= max_dyaw && measurement.inlier_ratio >= 0.70 &&
        measurement.mean_error <= relock_max_err) {
        shapeInformationMatrix(
          measurement.H, params_, &out.lambda_min_t, &out.lambda_max_t, &out.degenerate_trans_axes);
        const int max_relock_degen = pure_z_relock ? 1 : 0;
        if (out.degenerate_trans_axes <= max_relock_degen) {
          const Eigen::Isometry3d cand_m2o = measurement.T_map_body * T_odom_body.inverse();
          if (relock_confirm_count_ == 0) {
            relock_ref_map_to_odom_ = cand_m2o;
            relock_confirm_count_ = 1;
          } else {
            const Eigen::Vector3d p_cand = cand_m2o * T_odom_body.translation();
            const Eigen::Vector3d p_ref = relock_ref_map_to_odom_ * T_odom_body.translation();
            const double diff_t = (p_cand - p_ref).norm();
            const double diff_yaw =
              std::abs(yawDifferenceRad(cand_m2o.rotation(), relock_ref_map_to_odom_.rotation())) *
              kRadToDeg;
            if (diff_t <= 0.25 && diff_yaw <= 5.0) {
              relock_ref_map_to_odom_ = cand_m2o;
              ++relock_confirm_count_;
            } else {
              relock_ref_map_to_odom_ = cand_m2o;
              relock_confirm_count_ = 1;
            }
          }
          if (relock_confirm_count_ >= 3) {
            initInternal(measurement.T_map_body, T_odom_body, safe_stamp, false);
            ++accepted_priors_since_reset_;
            ++step_count_;
            out.prior_status = PriorStatus::ACCEPTED_WARMUP_SNAP;
            out.T_map_body_opt = last_map_body_opt_;
            out.T_map_odom_opt = latest_map_to_odom_;
            return out;
          }
        } else {
          relock_confirm_count_ = 0;
        }
      } else {
        relock_confirm_count_ = 0;
      }
    } else if (out.innovation_yaw_deg > max_dyaw) {
      relock_confirm_count_ = 0;
      out.prior_status = PriorStatus::REJECTED_INNOVATION_YAW;
    } else {
      relock_confirm_count_ = 0;
      H_shaped = shapeInformationMatrix(
        measurement.H, params_, &out.lambda_min_t, &out.lambda_max_t, &out.degenerate_trans_axes);
      if (out.degenerate_trans_axes >= 3) {
        out.prior_status = PriorStatus::REJECTED_FULLY_DEGENERATE;
      } else {
        attach_prior = true;
        pure_z_override = (out.innovation_trans_m > max_dt) && pure_z_high_conf;
        out.prior_status = PriorStatus::ACCEPTED;
      }
    }
  }

  // Fast startup convergence: snap-reanchor on first accepted large correction after reset
  if (
    attach_prior && warmup && accepted_priors_since_reset_ == 0 &&
    out.innovation_trans_m > params_.warmup_snap_trans_m && out.degenerate_trans_axes == 0) {
    initInternal(measurement.T_map_body, T_odom_body, safe_stamp, false);
    accepted_priors_since_reset_ = 1;
    ++step_count_;
    out.prior_status = PriorStatus::ACCEPTED_WARMUP_SNAP;
    out.T_map_body_opt = last_map_body_opt_;
    out.T_map_odom_opt = latest_map_to_odom_;
    return out;
  }

  // Distance-, tilt-, lift-, and wheel-cross-check-adaptive odometry BetweenFactor noise
  const double step_dist = rel_odom.translation().norm();
  double sigma_xy =
    std::hypot(params_.odom_xy_sigma, params_.odom_dist_noise_ratio * step_dist);
  double sigma_z = is_tilted
                     ? params_.tilted_z_sigma
                     : std::hypot(params_.odom_z_sigma, params_.odom_dist_noise_ratio * step_dist);
  if (crossed_lift) {
    sigma_z = std::hypot(sigma_z, params_.lift_z_sigma);
  }
  if (pure_z_override) {
    // Allow iSAM2 to absorb an accepted pure-Z odometry jump cleanly without distorting XY/yaw
    sigma_z = std::max(sigma_z, std::max(0.25, 0.5 * out.innovation_z_m));
  }

  const bool wheel_valid =
    params_.wheel_odom_enable && wheel.valid && std::isfinite(wheel.dx_m) &&
    std::isfinite(wheel.dy_m) && std::isfinite(wheel.distance_m);
  if (wheel_valid) {
    const double lio_xy = std::hypot(rel_odom.translation().x(), rel_odom.translation().y());
    const double wheel_xy = std::hypot(wheel.dx_m, wheel.dy_m);
    out.wheel_lio_diff_m =
      std::hypot(rel_odom.translation().x() - wheel.dx_m, rel_odom.translation().y() - wheel.dy_m);
    // Asymmetric LIO-blowup guard: inflate Point-LIO XY noise only when LIO reports a much
    // larger horizontal jump than grounded wheels (prevents wheel spin-out against a wall from
    // weakening accurate LIO).
    if (
      !is_tilted && out.wheel_lio_diff_m > params_.wheel_lio_mismatch_thresh_m &&
      lio_xy > wheel_xy + params_.wheel_lio_mismatch_thresh_m)
    {
      out.wheel_lio_mismatch = true;
      sigma_xy = std::max(sigma_xy * std::max(1.0, params_.wheel_lio_mismatch_inflate), out.wheel_lio_diff_m);
    }
  }

  const double sigma_rp = is_tilted ? params_.tilted_rp_sigma : params_.odom_rot_sigma;

  gtsam::Vector6 odom_sigmas;
  odom_sigmas << sigma_rp, sigma_rp, params_.odom_rot_sigma, sigma_xy, sigma_xy, sigma_z;
  gtsam::SharedNoiseModel odom_noise = gtsam::noiseModel::Diagonal::Sigmas(odom_sigmas);
  if (out.wheel_lio_mismatch) {
    odom_noise = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(params_.huber_k), odom_noise);
  }

  Eigen::Isometry3d rel_wheel = rel_odom;
  Eigen::Isometry3d T_init = T_pred;
  if (wheel_valid) {
    rel_wheel.translation().x() = wheel.dx_m;
    rel_wheel.translation().y() = wheel.dy_m;
    if (out.wheel_lio_mismatch) {
      // Linearize iSAM2 around the wheel-predicted XY instead of the glitched LIO pose so the
      // Huber wheel factor stays inside its quadratic region rather than the saturated tail.
      T_init = last_map_body_opt_ * rel_wheel;
    }
  }

  const std::uint64_t new_id = next_key_id_++;
  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Values new_values;
  gtsam::FixedLagSmoother::KeyTimestampMap new_stamps;

  new_factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
    poseKey(last_key_id_), poseKey(new_id), toGtsamPose(rel_odom), odom_noise));
  new_values.insert(poseKey(new_id), toGtsamPose(T_init));
  new_stamps[poseKey(new_id)] = safe_stamp;

  if (wheel_valid) {
    // Huber-robust 2D horizontal wheel displacement factor (anchors degenerate corridor axis
    // while Huber + slip-adaptive sigma prevent wheel spin-out from distorting valid LiDAR).
    double w_xy =
      std::hypot(params_.wheel_xy_sigma, params_.wheel_slip_noise_ratio * std::max(0.0, wheel.distance_m));
    if (is_tilted) {
      w_xy *= 2.0;  // steeper slopes experience higher omni-wheel slip
    }
    const double u = std::max(1.0, params_.wheel_unconstrained_sigma);
    gtsam::Vector6 wheel_sigmas;
    wheel_sigmas << u, u, u, w_xy, w_xy, u;
    auto wheel_diag = gtsam::noiseModel::Diagonal::Sigmas(wheel_sigmas);
    auto wheel_robust = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(params_.wheel_huber_k), wheel_diag);
    new_factors.add(gtsam::BetweenFactor<gtsam::Pose3>(
      poseKey(last_key_id_), poseKey(new_id), toGtsamPose(rel_wheel), wheel_robust));
    out.wheel_factor_attached = true;
  }

  if (attach_prior) {
    auto gaussian = gtsam::noiseModel::Gaussian::Information(H_shaped);
    auto robust = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(params_.huber_k), gaussian);
    new_factors.add(gtsam::PriorFactor<gtsam::Pose3>(
      poseKey(new_id), toGtsamPose(measurement.T_map_body), robust));
  }

  try {
    smoother_->update(new_factors, new_values, new_stamps);
    const gtsam::Pose3 est = smoother_->calculateEstimate<gtsam::Pose3>(poseKey(new_id));
    last_map_body_opt_ = fromGtsamPose(est);
    last_key_id_ = new_id;
    last_stamp_sec_ = safe_stamp;
    last_odom_body_ = T_odom_body;
    latest_map_to_odom_ = last_map_body_opt_ * T_odom_body.inverse();
    if (attach_prior) {
      ++accepted_priors_since_reset_;
    }
  } catch (const std::exception &) {
    // Recover seamlessly anchored at predicted pose so relocalization never crashes mid-match
    initInternal(T_pred, T_odom_body, safe_stamp, false);
    out.solver_recovered = true;
  }

  ++step_count_;
  out.T_map_body_opt = last_map_body_opt_;
  out.T_map_odom_opt = latest_map_to_odom_;
  return out;
}

bool LocalizationSmoother::isPoseTilted(const Eigen::Isometry3d & pose, double tilt_threshold_deg)
{
  const double cos_tilt = std::clamp(pose.rotation()(2, 2), -1.0, 1.0);
  return cos_tilt < std::cos(tilt_threshold_deg * kDegToRad);
}

double LocalizationSmoother::yawDifferenceRad(
  const Eigen::Matrix3d & R_a, const Eigen::Matrix3d & R_b)
{
  const Eigen::Matrix3d R_rel = R_a.transpose() * R_b;
  return std::atan2(R_rel(1, 0), R_rel(0, 0));
}

Eigen::Matrix<double, 6, 6> LocalizationSmoother::shapeInformationMatrix(
  const Eigen::Matrix<double, 6, 6> & H_raw, const SmootherParams & params,
  double * out_lambda_min_t, double * out_lambda_max_t, int * out_degenerate_trans_axes)
{
  const Eigen::Matrix<double, 6, 6> H_sym = 0.5 * (H_raw + H_raw.transpose());

  const Eigen::Matrix3d H_tt = H_sym.bottomRightCorner<3, 3>();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_t(H_tt);
  double lambda_min_t = 0.0;
  double lambda_max_t = 0.0;
  if (eig_t.info() == Eigen::Success) {
    lambda_min_t = eig_t.eigenvalues().minCoeff();
    lambda_max_t = eig_t.eigenvalues().maxCoeff();
  }
  double lambda_max_xy = 0.0;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig_xy(H_tt.topLeftCorner<2, 2>());
  if (eig_xy.info() == Eigen::Success) {
    lambda_max_xy = eig_xy.eigenvalues().maxCoeff();
  }
  if (out_lambda_min_t != nullptr) {
    *out_lambda_min_t = lambda_min_t;
  }
  if (out_lambda_max_t != nullptr) {
    *out_lambda_max_t = lambda_max_t;
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(H_sym);
  if (eig.info() != Eigen::Success) {
    if (out_degenerate_trans_axes != nullptr) {
      *out_degenerate_trans_axes = 3;
    }
    Eigen::Matrix<double, 6, 6> fallback = Eigen::Matrix<double, 6, 6>::Zero();
    fallback.topLeftCorner<3, 3>() = Eigen::Matrix3d::Identity() * params.degenerate_rot_info;
    fallback.bottomRightCorner<3, 3>() = Eigen::Matrix3d::Identity() * params.degenerate_trans_info;
    return fallback;
  }

  const Eigen::Matrix<double, 6, 6> & V = eig.eigenvectors();
  Eigen::Matrix<double, 6, 1> evals = eig.eigenvalues();
  int degen_t = 0;

  for (int i = 0; i < 6; ++i) {
    const double w_rot = V.col(i).head<3>().squaredNorm();
    const double w_trans = V.col(i).tail<3>().squaredNorm();
    const double raw = std::isfinite(evals(i)) ? evals(i) : 0.0;

    if (w_trans >= 0.5) {
      const bool abs_degen = raw < params.degenerate_trans_eig_thresh;
      // Compare predominantly horizontal eigenvectors against the 2D XY max eigenvalue (not the
      // 3D Z-dominated floor+ceiling eigenvalue), so strong indoor XY walls stay well-weighted
      // while dense featureless tunnels still trigger degeneracy.
      const Eigen::Vector3d vt = V.col(i).tail<3>();
      const double w_xy = vt.head<2>().squaredNorm() / std::max(1e-12, w_trans);
      const bool rel_degen =
        (w_xy >= 0.5) && (lambda_max_xy > 1e-9) &&
        (raw < params.degenerate_trans_eig_ratio * lambda_max_xy);
      if (abs_degen || rel_degen) {
        evals(i) = params.degenerate_trans_info;
        ++degen_t;
        continue;
      }
    } else if (raw < params.degenerate_rot_eig_thresh) {
      evals(i) = params.degenerate_rot_info;
      continue;
    }

    const double lo = w_rot * params.min_rot_info + w_trans * params.min_trans_info;
    const double hi = w_rot * params.max_rot_info + w_trans * params.max_trans_info;
    evals(i) = std::clamp(params.info_scale * raw, lo, std::max(lo, hi));
  }

  if (out_degenerate_trans_axes != nullptr) {
    *out_degenerate_trans_axes = degen_t;
  }

  Eigen::Matrix<double, 6, 6> H_spd = V * evals.asDiagonal() * V.transpose();
  return 0.5 * (H_spd + H_spd.transpose());
}

}  // namespace small_gicp_relocalization
