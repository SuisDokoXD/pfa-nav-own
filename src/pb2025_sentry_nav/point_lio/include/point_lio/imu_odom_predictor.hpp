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

#ifndef POINT_LIO__IMU_ODOM_PREDICTOR_HPP_
#define POINT_LIO__IMU_ODOM_PREDICTOR_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>

namespace point_lio_fast
{

struct ImuSample
{
  double stamp_sec = 0.0;
  Eigen::Vector3d gyro_rad_s = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc_mps2 = Eigen::Vector3d::Zero();
};

struct PredictedOdomState
{
  double stamp_sec = 0.0;
  Eigen::Vector3d pos = Eigen::Vector3d::Zero();
  Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
  Eigen::Vector3d vel_world = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel_body = Eigen::Vector3d::Zero();
  Eigen::Vector3d omega_body = Eigen::Vector3d::Zero();
};

struct ImuOdomPredictorParams
{
  double rate_hz = 50.0;
  double max_extrap_sec = 0.30;
  double max_step_dt_sec = 0.05;
  double max_world_accel_mps2 = 15.0;
  double max_world_speed_mps = 6.0;
  double max_gyro_rad_s = 20.0;
  // Smoothly decay 10 Hz LIO anchor-reset discrepancy on the output pose without adding lag to
  // live 200 Hz IMU kinematics (0.0 disables blending and snaps immediately).
  double anchor_blend_tau_sec = 0.10;
  double max_blend_pos_m = 0.50;
  double max_blend_rot_rad = 0.35;
};

/// Lightweight 50-100 Hz IMU forward-propagation predictor anchored at each converged 10 Hz
/// Point-LIO IKF state. Eliminates 100-130 ms scan-period latency from TF and velocity control
/// while keeping the 10 Hz converged LIO odometry untouched for voxel_clearance / small_gicp.
class ImuOdomPredictor
{
public:
  explicit ImuOdomPredictor(const ImuOdomPredictorParams & params = ImuOdomPredictorParams())
  {
    setParams(params);
  }

  void setParams(const ImuOdomPredictorParams & params)
  {
    params_ = params;
    params_.rate_hz = std::clamp(params_.rate_hz, 10.0, 200.0);
    params_.max_extrap_sec = std::clamp(params_.max_extrap_sec, 0.02, 0.50);
    params_.max_step_dt_sec = std::clamp(params_.max_step_dt_sec, 0.005, 0.20);
    params_.anchor_blend_tau_sec = std::clamp(params_.anchor_blend_tau_sec, 0.0, 1.0);
    params_.max_blend_pos_m = std::clamp(params_.max_blend_pos_m, 0.0, 5.0);
    params_.max_blend_rot_rad = std::clamp(params_.max_blend_rot_rad, 0.0, 3.14);
    min_pub_period_sec_ = 1.0 / params_.rate_hz;
  }

  void reset()
  {
    has_anchor_ = false;
    has_prev_imu_ = false;
    has_published_ = false;
    err_pos_.setZero();
    err_rot_.setIdentity();
    recent_imu_.clear();
  }

  bool hasAnchor() const { return has_anchor_; }

  const PredictedOdomState & state() const { return cur_; }

  /// Record a raw IMU sample (gyro in rad/s, acc already scaled to m/s^2) and integrate forward
  /// if an IKF anchor is available. Returns true if state advanced.
  bool pushAndIntegrateImu(
    double stamp_sec, const Eigen::Vector3d & gyro_rad_s, const Eigen::Vector3d & acc_mps2)
  {
    if (!std::isfinite(stamp_sec) || !gyro_rad_s.allFinite() || !acc_mps2.allFinite()) {
      return false;
    }
    if (!recent_imu_.empty() && stamp_sec < recent_imu_.back().stamp_sec - 0.5) {
      reset();
    }
    if (!recent_imu_.empty() && stamp_sec <= recent_imu_.back().stamp_sec) {
      return false;
    }

    ImuSample s{stamp_sec, gyro_rad_s, acc_mps2};
    recent_imu_.push_back(s);
    while (recent_imu_.size() > 240U) {
      recent_imu_.pop_front();
    }

    if (!has_anchor_) {
      return false;
    }
    const double prev_stamp = raw_.stamp_sec;
    const bool advanced = integrateRawStep(s);
    if (advanced) {
      decayBlendOffset(raw_.stamp_sec - prev_stamp);
      updateOutputFromRaw();
    }
    return advanced;
  }

  /// Update anchor from the latest converged 10 Hz Point-LIO state and replay any newer buffered
  /// IMU samples that arrived during the IKF solve.
  void resetAnchorAndReplay(
    double anchor_stamp_sec,
    const Eigen::Vector3d & pos,
    const Eigen::Matrix3d & rot_mat,
    const Eigen::Vector3d & vel_world,
    const Eigen::Vector3d & bg,
    const Eigen::Vector3d & ba,
    const Eigen::Vector3d & gravity)
  {
    if (
      !std::isfinite(anchor_stamp_sec) || !pos.allFinite() || !rot_mat.allFinite() ||
      !vel_world.allFinite() || !bg.allFinite() || !ba.allFinite() || !gravity.allFinite())
    {
      return;
    }

    const bool had_prev = has_anchor_ && (anchor_stamp_sec >= anchor_stamp_sec_ - 0.5);
    const Eigen::Vector3d prev_out_pos = cur_.pos;
    const Eigen::Quaterniond prev_out_rot = cur_.rot;
    const Eigen::Vector3d prev_vel_world = raw_.vel_world;
    const double prev_out_stamp = cur_.stamp_sec;

    if (has_anchor_ && anchor_stamp_sec < anchor_stamp_sec_ - 0.5) {
      recent_imu_.clear();
      has_published_ = false;
      err_pos_.setZero();
      err_rot_.setIdentity();
    }

    anchor_stamp_sec_ = anchor_stamp_sec;
    bg_ = bg;
    ba_ = ba;
    gravity_ = gravity;

    raw_.stamp_sec = anchor_stamp_sec;
    raw_.pos = pos;
    raw_.rot = Eigen::Quaterniond(rot_mat).normalized();
    raw_.vel_world = vel_world;
    raw_.vel_body = raw_.rot.inverse() * vel_world;
    raw_.omega_body = Eigen::Vector3d::Zero();

    has_anchor_ = true;
    has_prev_imu_ = false;

    // Drop samples older than anchor - 0.05s, keep immediate pre-anchor sample for midpoint interp
    while (recent_imu_.size() > 1U && recent_imu_.front().stamp_sec < anchor_stamp_sec - 0.05) {
      recent_imu_.pop_front();
    }
    bool hit_extrap_cap = false;
    for (const auto & s : recent_imu_) {
      if (s.stamp_sec <= anchor_stamp_sec) {
        prev_omega_ = clampVec(s.gyro_rad_s - bg_, params_.max_gyro_rad_s);
        prev_acc_ = s.acc_mps2;
        has_prev_imu_ = true;
        raw_.omega_body = prev_omega_;
        continue;
      }
      if ((s.stamp_sec - anchor_stamp_sec_) > params_.max_extrap_sec) {
        hit_extrap_cap = true;
        break;
      }
      integrateRawStep(s);
    }

    // Absorb 10 Hz LIO anchor discrepancy into a fast-decaying residual offset so the published
    // 50 Hz pose is C0-continuous (eliminating 10 Hz sawtooth trembling) while raw_ stays exact.
    // Never latch a blend offset when replay hit max_extrap_sec or lagged >= 50 ms behind
    // prev_out_stamp: otherwise err_pos_ freezes cur_.pos until delta_pos > max_blend_pos_m snaps.
    const double dt_adv = raw_.stamp_sec - prev_out_stamp;
    if (had_prev && params_.anchor_blend_tau_sec > 1e-4 && !hit_extrap_cap &&
        dt_adv > -0.05 && dt_adv < 0.05)
    {
      Eigen::Vector3d expected_prev_pos = prev_out_pos;
      if (dt_adv > 0.0 && dt_adv < 0.05) {
        expected_prev_pos += prev_vel_world * dt_adv;
      }
      const Eigen::Vector3d delta_pos = expected_prev_pos - raw_.pos;
      Eigen::Quaterniond delta_rot = (raw_.rot.inverse() * prev_out_rot).normalized();
      if (delta_rot.w() < 0.0) {
        delta_rot.coeffs() = -delta_rot.coeffs();
      }
      const double rot_angle = 2.0 * std::acos(std::clamp(delta_rot.w(), -1.0, 1.0));
      if (
        delta_pos.norm() <= params_.max_blend_pos_m && rot_angle <= params_.max_blend_rot_rad)
      {
        err_pos_ = delta_pos;
        err_rot_ = delta_rot;
      } else {
        err_pos_.setZero();
        err_rot_.setIdentity();
      }
    } else {
      err_pos_.setZero();
      err_rot_.setIdentity();
    }
    updateOutputFromRaw();
  }

  bool shouldPublish(bool force = false) const
  {
    if (!has_anchor_) {
      return false;
    }
    if (!has_published_) {
      return true;
    }
    if (cur_.stamp_sec < last_pub_stamp_sec_ - 0.5) {
      return true;
    }
    if (force) {
      // Never emit duplicate or backward timestamps when a dedicated IMU thread is already ahead
      return cur_.stamp_sec > (last_pub_stamp_sec_ + 1e-4);
    }
    return (cur_.stamp_sec - last_pub_stamp_sec_) >= (min_pub_period_sec_ - 1e-4);
  }

  void markPublished()
  {
    has_published_ = true;
    last_pub_stamp_sec_ = cur_.stamp_sec;
  }

private:
  static Eigen::Vector3d clampVec(const Eigen::Vector3d & v, double max_abs)
  {
    return v.cwiseMax(-max_abs).cwiseMin(max_abs);
  }

  static Eigen::Vector3d clampNorm(const Eigen::Vector3d & v, double max_norm)
  {
    const double n = v.norm();
    if (n > max_norm && n > 1e-12) {
      return v * (max_norm / n);
    }
    return v;
  }

  void decayBlendOffset(double dt)
  {
    if (params_.anchor_blend_tau_sec <= 1e-4 || dt <= 0.0) {
      err_pos_.setZero();
      err_rot_.setIdentity();
      return;
    }
    const double decay = std::exp(-std::min(dt, 0.20) / params_.anchor_blend_tau_sec);
    err_pos_ *= decay;
    err_rot_ = err_rot_.slerp(1.0 - decay, Eigen::Quaterniond::Identity()).normalized();
  }

  void updateOutputFromRaw()
  {
    cur_.stamp_sec = raw_.stamp_sec;
    cur_.pos = raw_.pos + err_pos_;
    cur_.rot = (raw_.rot * err_rot_).normalized();
    cur_.vel_world = raw_.vel_world;
    cur_.vel_body = raw_.vel_body;
    cur_.omega_body = raw_.omega_body;
  }

  bool integrateRawStep(const ImuSample & s)
  {
    if (s.stamp_sec <= raw_.stamp_sec) {
      return false;
    }
    const double total_extrap = s.stamp_sec - anchor_stamp_sec_;
    if (total_extrap > params_.max_extrap_sec) {
      // Hold last valid pose/vel safely if LiDAR stalls beyond max_extrap_sec
      return false;
    }

    const double dt = s.stamp_sec - raw_.stamp_sec;
    if (dt <= 0.0 || dt > params_.max_step_dt_sec) {
      prev_omega_ = clampVec(s.gyro_rad_s - bg_, params_.max_gyro_rad_s);
      prev_acc_ = s.acc_mps2;
      has_prev_imu_ = true;
      raw_.stamp_sec = s.stamp_sec;
      raw_.omega_body = prev_omega_;
      return false;
    }

    const Eigen::Vector3d omega = clampVec(s.gyro_rad_s - bg_, params_.max_gyro_rad_s);
    const Eigen::Vector3d omega_mid = has_prev_imu_ ? (0.5 * (prev_omega_ + omega)) : omega;
    const Eigen::Vector3d dtheta = omega_mid * dt;
    const double angle = dtheta.norm();
    Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
    if (angle > 1e-12) {
      dq = Eigen::Quaterniond(Eigen::AngleAxisd(angle, dtheta / angle));
    }
    const Eigen::Quaterniond q_next = (raw_.rot * dq).normalized();

    const Eigen::Vector3d a_w0 =
      raw_.rot * ((has_prev_imu_ ? prev_acc_ : s.acc_mps2) - ba_) + gravity_;
    const Eigen::Vector3d a_w1 = q_next * (s.acc_mps2 - ba_) + gravity_;
    const Eigen::Vector3d a_world =
      clampNorm(has_prev_imu_ ? (0.5 * (a_w0 + a_w1)) : a_w1, params_.max_world_accel_mps2);

    const Eigen::Vector3d pos_next = raw_.pos + raw_.vel_world * dt + 0.5 * a_world * (dt * dt);
    const Eigen::Vector3d vel_next =
      clampNorm(raw_.vel_world + a_world * dt, params_.max_world_speed_mps);

    raw_.stamp_sec = s.stamp_sec;
    raw_.pos = pos_next;
    raw_.rot = q_next;
    raw_.vel_world = vel_next;
    raw_.vel_body = q_next.inverse() * vel_next;
    raw_.omega_body = omega;

    prev_omega_ = omega;
    prev_acc_ = s.acc_mps2;
    has_prev_imu_ = true;
    return true;
  }

  ImuOdomPredictorParams params_;
  double min_pub_period_sec_ = 0.02;

  bool has_anchor_ = false;
  double anchor_stamp_sec_ = 0.0;
  Eigen::Vector3d bg_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d ba_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_{0.0, 0.0, -9.81};

  PredictedOdomState raw_;
  PredictedOdomState cur_;
  Eigen::Vector3d err_pos_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond err_rot_ = Eigen::Quaterniond::Identity();
  bool has_prev_imu_ = false;
  Eigen::Vector3d prev_omega_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d prev_acc_ = Eigen::Vector3d::Zero();

  bool has_published_ = false;
  double last_pub_stamp_sec_ = 0.0;
  std::deque<ImuSample> recent_imu_;
};

}  // namespace point_lio_fast

#endif  // POINT_LIO__IMU_ODOM_PREDICTOR_HPP_
