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

#ifndef VOXEL_CLEARANCE__POSE_SYNC_UTILS_HPP_
#define VOXEL_CLEARANCE__POSE_SYNC_UTILS_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>

#include "tf2/LinearMath/Transform.h"

namespace voxel_clearance
{

struct TimedPose
{
  double stamp_sec = 0.0;
  tf2::Transform tf{tf2::Transform::getIdentity()};
  double base_z = 0.0;
};

enum class ExtraCloudSyncDecision
{
  kProcessNow,
  kWaitForOdom,
  kDropStale
};

/// Compute exact world Z of chassis ground contact (base_footprint) from 3D LiDAR odometry pose
/// and LiDAR->base transform, eliminating horizontal lever-arm error on tilted ramps while
/// remaining identical to (lidar_z - current_lidar_z_offset) on flat ground.
inline double computeGroundBaseZ(
  const tf2::Transform & lidar_odom_tf,
  const tf2::Transform & t_l2b,
  bool has_l2b,
  double current_lidar_z_offset)
{
  const double flat_fallback = lidar_odom_tf.getOrigin().z() - current_lidar_z_offset;
  if (!has_l2b) {
    return flat_fallback;
  }
  const double tf_lidar_z_in_base = t_l2b.inverse().getOrigin().z();
  const double delta_z = tf_lidar_z_in_base - current_lidar_z_offset;
  const tf2::Vector3 ground_in_odom =
    lidar_odom_tf * (t_l2b * tf2::Vector3(0.0, 0.0, delta_z));
  if (std::isfinite(ground_in_odom.z())) {
    return ground_in_odom.z();
  }
  return flat_fallback;
}

/// Append or overwrite latest pose history entry, deduplicating identical-timestamp bursts
/// (e.g., high-rate unconverged Point-LIO odometry) so the ring retains full scan history and
/// keeps the final converged pose for each timestamp.
inline void pushOdomPoseHistory(
  std::deque<TimedPose> & history,
  const TimedPose & entry,
  size_t max_size = 80,
  double dedup_eps_sec = 1e-4)
{
  if (entry.stamp_sec <= 0.0) {
    return;
  }
  if (!history.empty() && entry.stamp_sec < history.back().stamp_sec - 1.0) {
    history.clear();
  }
  if (!history.empty() && std::abs(entry.stamp_sec - history.back().stamp_sec) <= dedup_eps_sec) {
    history.back() = entry;
    return;
  }
  if (!history.empty() && entry.stamp_sec < history.back().stamp_sec) {
    return;
  }
  history.push_back(entry);
  while (history.size() > max_size) {
    history.pop_front();
  }
}

/// SLERP/LERP lookup of a 3D LiDAR odometry pose and base_z at target_stamp_sec.
inline bool lookupInterpolatedPose(
  const std::deque<TimedPose> & history,
  double target_stamp_sec,
  tf2::Transform & out_tf,
  double & out_base_z)
{
  if (history.empty()) {
    return false;
  }
  if (target_stamp_sec <= history.front().stamp_sec || history.size() == 1) {
    out_tf = history.front().tf;
    out_base_z = history.front().base_z;
    return true;
  }
  if (target_stamp_sec >= history.back().stamp_sec) {
    out_tf = history.back().tf;
    out_base_z = history.back().base_z;
    return true;
  }
  for (size_t i = 1; i < history.size(); ++i) {
    if (history[i].stamp_sec >= target_stamp_sec) {
      const auto & a = history[i - 1];
      const auto & b = history[i];
      const double dt = b.stamp_sec - a.stamp_sec;
      const double u =
        (dt > 1e-6) ? std::clamp((target_stamp_sec - a.stamp_sec) / dt, 0.0, 1.0) : 1.0;
      const tf2::Vector3 t = a.tf.getOrigin().lerp(b.tf.getOrigin(), u);
      tf2::Quaternion qa = a.tf.getRotation();
      tf2::Quaternion qb = b.tf.getRotation();
      if (qa.dot(qb) < 0.0) {
        qb.setValue(-qb.x(), -qb.y(), -qb.z(), -qb.w());
      }
      out_tf = tf2::Transform(qa.slerp(qb, u).normalized(), t);
      out_base_z = a.base_z + u * (b.base_z - a.base_z);
      return true;
    }
  }
  out_tf = history.back().tf;
  out_base_z = history.back().base_z;
  return true;
}

/// Validated SLERP/LERP lookup of a 3D LiDAR odometry pose for projecting uncompensated extra
/// LiDAR clouds: accepts exact matches (within exact_tol_sec) unconditionally, and rejects
/// interpolated lookups across dropped-odometry gaps (> max_bracket_dt_sec), violent nonlinear
/// roll/pitch tilt transients (> max_interp_angle_rad) where linear SLERP would tilt the floor,
/// or extreme horizontal yaw discontinuities (> max_interp_yaw_rad). Pure horizontal turret yaw
/// rotation (e.g. 3.14 rad/s = 18 deg / 100 ms) is preserved without dropping clouds.
inline bool lookupValidatedPose(
  const std::deque<TimedPose> & history,
  double target_stamp_sec,
  tf2::Transform & out_tf,
  double & out_base_z,
  double max_bracket_dt_sec = 0.125,
  double max_interp_angle_rad = 0.05236,
  double exact_tol_sec = 0.005,
  double max_interp_yaw_rad = 0.65)
{
  if (history.empty()) {
    return false;
  }
  if (target_stamp_sec < history.front().stamp_sec - exact_tol_sec ||
      target_stamp_sec > history.back().stamp_sec + exact_tol_sec)
  {
    return false;
  }
  // Exact match check: if a converged odometry pose exists right at target_stamp_sec, use it
  // unconditionally (0 interpolation error even during steep ramp bounces).
  for (const auto & entry : history) {
    if (std::abs(entry.stamp_sec - target_stamp_sec) <= exact_tol_sec) {
      out_tf = entry.tf;
      out_base_z = entry.base_z;
      return true;
    }
  }
  // Strictly interpolated between two consecutive entries a and b
  for (size_t i = 1; i < history.size(); ++i) {
    if (history[i].stamp_sec >= target_stamp_sec) {
      const auto & a = history[i - 1];
      const auto & b = history[i];
      const double dt = b.stamp_sec - a.stamp_sec;
      if (dt <= 1e-6 || dt > max_bracket_dt_sec) {
        return false;
      }
      // Separate roll/pitch tilt change (gravity Z-axis deflection) from horizontal turret yaw spin
      const tf2::Matrix3x3 & ra = a.tf.getBasis();
      const tf2::Matrix3x3 & rb = b.tf.getBasis();
      const double za_dot_zb = std::clamp(
        ra[0][2] * rb[0][2] + ra[1][2] * rb[1][2] + ra[2][2] * rb[2][2], -1.0, 1.0);
      const double tilt_delta = std::acos(za_dot_zb);
      if (tilt_delta > max_interp_angle_rad) {
        return false;
      }
      tf2::Quaternion qa = a.tf.getRotation().normalized();
      tf2::Quaternion qb = b.tf.getRotation().normalized();
      double dot = qa.dot(qb);
      if (dot < 0.0) {
        qb.setValue(-qb.x(), -qb.y(), -qb.z(), -qb.w());
        dot = -dot;
      }
      const double total_angle = 2.0 * std::acos(std::clamp(dot, -1.0, 1.0));
      if (total_angle > max_interp_yaw_rad) {
        return false;
      }
      const double u = std::clamp((target_stamp_sec - a.stamp_sec) / dt, 0.0, 1.0);
      const tf2::Vector3 t = a.tf.getOrigin().lerp(b.tf.getOrigin(), u);
      out_tf = tf2::Transform(qa.slerp(qb, u).normalized(), t);
      out_base_z = a.base_z + u * (b.base_z - a.base_z);
      return true;
    }
  }
  return false;
}

/// Decide whether an extra LiDAR cloud at cloud_stamp_sec can be projected accurately now,
/// should wait for Point-LIO's converged odometry/scan, or is stale and should be dropped.
inline ExtraCloudSyncDecision evaluateExtraCloudSync(
  double cloud_stamp_sec,
  double latest_odom_stamp_sec,
  double last_scan_stamp_sec,
  bool sync_enabled,
  double max_wait_sec,
  double tol_sec = 0.002)
{
  if (!sync_enabled || cloud_stamp_sec <= 0.0) {
    return ExtraCloudSyncDecision::kProcessNow;
  }
  if (latest_odom_stamp_sec <= 0.0) {
    return ExtraCloudSyncDecision::kWaitForOdom;
  }
  if (max_wait_sec > 0.0 && (latest_odom_stamp_sec - cloud_stamp_sec) > max_wait_sec) {
    return ExtraCloudSyncDecision::kDropStale;
  }
  // Ready once both lidar_odometry and registered_scan have reached this frame timestamp
  // (guarantees Point-LIO finished all IKF iterations for this scan even when
  // publish_odometry_without_downsample is True).
  if (latest_odom_stamp_sec + tol_sec >= cloud_stamp_sec &&
    last_scan_stamp_sec + tol_sec >= cloud_stamp_sec)
  {
    return ExtraCloudSyncDecision::kProcessNow;
  }
  // Fallback if registered_scan was dropped or lagged: once odometry strictly advances past
  // this cloud timestamp, the pose at cloud_stamp_sec is finalized in odom_pose_history_.
  if (latest_odom_stamp_sec > cloud_stamp_sec + tol_sec) {
    return ExtraCloudSyncDecision::kProcessNow;
  }
  return ExtraCloudSyncDecision::kWaitForOdom;
}

}  // namespace voxel_clearance

#endif  // VOXEL_CLEARANCE__POSE_SYNC_UTILS_HPP_
