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

#ifndef SMALL_GICP_RELOCALIZATION__LOCALIZATION_SMOOTHER_HPP_
#define SMALL_GICP_RELOCALIZATION__LOCALIZATION_SMOOTHER_HPP_

#include <cstdint>
#include <memory>

#include "Eigen/Dense"
#include "Eigen/Geometry"

namespace gtsam
{
class IncrementalFixedLagSmoother;
}  // namespace gtsam

namespace small_gicp_relocalization
{

struct SmootherParams
{
  // Sliding window duration (seconds). At 2 Hz, 5.0 s holds ~10 Pose3 nodes (< 0.3 ms/update).
  double lag_sec = 5.0;
  double relinearize_threshold = 0.05;
  int relinearize_skip = 1;

  // Loose initial anchor prior so the first valid GICP prior converges promptly
  double init_prior_rot_sigma = 0.20;
  double init_prior_trans_sigma = 0.50;

  // Odometry BetweenFactor noise (between consecutive 2 Hz registration steps)
  double odom_rot_sigma = 0.008;
  double odom_xy_sigma = 0.015;
  double odom_z_sigma = 0.015;
  double odom_dist_noise_ratio = 0.015;  // proportional to step distance (1.5%)

  // Tilt-adaptive and cross-lift odometry noise
  double tilt_threshold_deg = 6.0;
  double tilted_rp_sigma = 0.03;
  double tilted_z_sigma = 0.06;
  double lift_z_sigma = 0.06;

  // GICP measurement quality & innovation gating
  double min_inlier_ratio = 0.35;
  double max_mean_error = 0.80;
  double max_trans_innovation_m = 0.80;
  double max_yaw_innovation_deg = 15.0;
  // Optional decoupled pure-Z innovation allowance (<= 0 preserves legacy 3D norm gate).
  // Accepts high-confidence vertical corrections (e.g. abrupt Point-LIO Z jump) while keeping
  // strict horizontal XY and yaw outlier rejection.
  double max_z_innovation_m = 0.0;
  double z_innov_max_xy_m = 0.40;
  double z_innov_max_yaw_deg = 5.0;
  double z_innov_min_inlier_ratio = 0.75;
  double z_innov_max_mean_error = 0.35;

  // Startup / post-/initialpose warmup gate
  int warmup_frames = 3;
  double init_max_trans_innovation_m = 3.0;
  double init_max_yaw_innovation_deg = 45.0;
  double warmup_snap_trans_m = 0.25;

  // Anisotropic 6x6 Hessian spectral shaping (small_gicp uses (1e-3, 1, 1) plane regularization)
  double info_scale = 0.005;
  double degenerate_trans_eig_thresh = 20.0;
  double degenerate_trans_eig_ratio = 0.01;
  double degenerate_rot_eig_thresh = 20.0;
  double degenerate_trans_info = 0.25;  // sigma = 2.0 m along degenerate tunnel axis
  double degenerate_rot_info = 1.0;     // sigma = 1.0 rad along degenerate rotation axis
  double min_rot_info = 10.0;
  double max_rot_info = 4000.0;
  double min_trans_info = 10.0;
  double max_trans_info = 2500.0;

  // Huber robust kernel scale on GICP prior factor
  double huber_k = 1.345;

  // Optional real-robot wheel odometry BetweenFactor + Point-LIO cross-check
  // (automatically dormant when wheel measurement is not supplied)
  bool wheel_odom_enable = true;
  double wheel_xy_sigma = 0.03;               // base horizontal wheel displacement sigma (m)
  double wheel_slip_noise_ratio = 0.10;       // distance-proportional slip sigma (10%)
  double wheel_unconstrained_sigma = 10.0;    // unconstrained rot / Z sigma
  double wheel_huber_k = 1.345;               // Huber robust kernel protects against wheel slip
  double wheel_lio_mismatch_thresh_m = 0.30;  // inflate LIO XY sigma when LIO jumps beyond wheel
  double wheel_lio_mismatch_inflate = 5.0;    // LIO XY sigma multiplier on suspected LIO blowup
};

struct WheelOdomMeasurement
{
  bool valid = false;
  double dx_m = 0.0;        // body-frame (t_{k-1}) horizontal X displacement (m)
  double dy_m = 0.0;        // body-frame (t_{k-1}) horizontal Y displacement (m)
  double distance_m = 0.0;  // integrated wheel path length (m) for slip noise scaling
};

struct GicpMeasurement
{
  bool valid = false;
  bool converged = false;
  Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
  double inlier_ratio = 0.0;
  double mean_error = 0.0;
};

enum class PriorStatus {
  ACCEPTED = 0,
  ACCEPTED_WARMUP_SNAP,
  SKIPPED_NO_MEASUREMENT,
  REJECTED_NOT_CONVERGED,
  REJECTED_NON_FINITE,
  REJECTED_LOW_INLIER_RATIO,
  REJECTED_HIGH_MEAN_ERROR,
  REJECTED_INNOVATION_TRANS,
  REJECTED_INNOVATION_YAW,
  REJECTED_FULLY_DEGENERATE
};

const char * priorStatusToString(PriorStatus status);

struct SmootherStepResult
{
  PriorStatus prior_status = PriorStatus::SKIPPED_NO_MEASUREMENT;
  Eigen::Isometry3d T_map_body_opt = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_map_odom_opt = Eigen::Isometry3d::Identity();
  double innovation_trans_m = 0.0;
  double innovation_xy_m = 0.0;
  double innovation_z_m = 0.0;
  double innovation_yaw_deg = 0.0;
  double lambda_min_t = 0.0;
  double lambda_max_t = 0.0;
  int degenerate_trans_axes = 0;
  bool solver_recovered = false;
  bool wheel_factor_attached = false;
  bool wheel_lio_mismatch = false;
  double wheel_lio_diff_m = 0.0;

  bool priorAccepted() const
  {
    return prior_status == PriorStatus::ACCEPTED ||
           prior_status == PriorStatus::ACCEPTED_WARMUP_SNAP;
  }
};

/// Pure C++ GTSAM IncrementalFixedLagSmoother fusing odometry BetweenFactors with
/// anisotropic, Huber-robust small_gicp PriorFactors in body-centered [so(3), R^3] frame.
class LocalizationSmoother
{
public:
  explicit LocalizationSmoother(const SmootherParams & params = SmootherParams());
  ~LocalizationSmoother();

  LocalizationSmoother(const LocalizationSmoother &) = delete;
  LocalizationSmoother & operator=(const LocalizationSmoother &) = delete;

  /// Reset the sliding window anchored at T_map_odom * T_odom_body.
  void reset(
    const Eigen::Isometry3d & T_map_odom, const Eigen::Isometry3d & T_odom_body, double stamp_sec);

  /// Clear initialized state (next update initializes with provided T_map_odom seed).
  void clear();

  bool isInitialized() const { return initialized_; }
  bool inWarmup() const { return accepted_priors_since_reset_ < params_.warmup_frames; }
  std::uint64_t stepCount() const { return step_count_; }

  /// Predict T_map_body for an incoming odom pose using the latest smoothed estimate.
  Eigen::Isometry3d predictMapBody(const Eigen::Isometry3d & T_odom_body) const;

  /// Latest smoothed T_map_odom correction.
  Eigen::Isometry3d latestMapToOdom() const { return latest_map_to_odom_; }

  /// Advance the fixed-lag smoother by one registration step.
  SmootherStepResult update(
    double stamp_sec, const Eigen::Isometry3d & T_odom_body, const GicpMeasurement & measurement,
    bool is_tilted = false, bool crossed_lift = false,
    const WheelOdomMeasurement & wheel = WheelOdomMeasurement{});

  const SmootherParams & params() const { return params_; }

  static bool isPoseTilted(const Eigen::Isometry3d & pose, double tilt_threshold_deg);
  static double yawDifferenceRad(const Eigen::Matrix3d & R_a, const Eigen::Matrix3d & R_b);

  /// Spectrally shape a raw small_gicp 6x6 Hessian into a guaranteed-SPD information matrix,
  /// down-weighting degenerate translational/rotational directions along exact eigenvectors.
  static Eigen::Matrix<double, 6, 6> shapeInformationMatrix(
    const Eigen::Matrix<double, 6, 6> & H_raw, const SmootherParams & params,
    double * out_lambda_min_t = nullptr, double * out_lambda_max_t = nullptr,
    int * out_degenerate_trans_axes = nullptr);

private:
  void initInternal(
    const Eigen::Isometry3d & T_map_body, const Eigen::Isometry3d & T_odom_body, double stamp_sec,
    bool reset_warmup);

  SmootherParams params_;
  std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;

  bool initialized_ = false;
  std::uint64_t next_key_id_ = 0;
  std::uint64_t last_key_id_ = 0;
  std::uint64_t step_count_ = 0;
  int accepted_priors_since_reset_ = 0;
  double last_stamp_sec_ = 0.0;

  Eigen::Isometry3d last_odom_body_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d last_map_body_opt_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d latest_map_to_odom_ = Eigen::Isometry3d::Identity();

  // Consecutive high-quality prior consistency tracker for recovering from abrupt odom Z/slip jumps
  int relock_confirm_count_ = 0;
  Eigen::Isometry3d relock_ref_map_to_odom_ = Eigen::Isometry3d::Identity();
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__LOCALIZATION_SMOOTHER_HPP_
