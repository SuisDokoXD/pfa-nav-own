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

#include <gtest/gtest.h>

#include <cmath>
#include <deque>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "voxel_clearance/pose_sync_utils.hpp"

using voxel_clearance::ExtraCloudSyncDecision;
using voxel_clearance::TimedPose;
using voxel_clearance::computeGroundBaseZ;
using voxel_clearance::evaluateExtraCloudSync;
using voxel_clearance::lookupInterpolatedPose;
using voxel_clearance::lookupValidatedPose;
using voxel_clearance::pushOdomPoseHistory;

namespace
{

tf2::Transform makeTransform(
  double x, double y, double z, double roll, double pitch, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  return tf2::Transform(q, tf2::Vector3(x, y, z));
}

}  // namespace

TEST(PoseSyncUtilsTest, ComputeGroundBaseZFlatMatchesLegacy)
{
  const double lidar_z_offset = 0.3048;
  // Rigidly mounted front-right Mid-360 on new_sentry_robot
  const tf2::Transform t_b2l = makeTransform(0.1343, -0.1379, lidar_z_offset, 0.0, 0.0, 0.4);
  const tf2::Transform t_l2b = t_b2l.inverse();

  const double true_base_z = 0.125;
  const tf2::Transform t_o2b = makeTransform(2.0, -1.5, true_base_z, 0.0, 0.0, 1.2);
  const tf2::Transform t_o2l = t_o2b * t_b2l;

  const double base_z_dynamic = computeGroundBaseZ(t_o2l, t_l2b, true, lidar_z_offset);
  const double base_z_fallback = computeGroundBaseZ(t_o2l, t_l2b, false, lidar_z_offset);
  EXPECT_NEAR(base_z_dynamic, true_base_z, 1e-9);
  EXPECT_NEAR(base_z_fallback, true_base_z, 1e-9);

  // Static TF with lower lifter override (use_dynamic_lidar_tf = false)
  const double lowered_offset = 0.2136;
  const tf2::Transform t_b2l_actual = makeTransform(0.1343, -0.1379, lowered_offset, 0.0, 0.0, 0.4);
  const tf2::Transform t_o2l_lowered = t_o2b * t_b2l_actual;
  const double base_z_lowered = computeGroundBaseZ(t_o2l_lowered, t_l2b, true, lowered_offset);
  EXPECT_NEAR(base_z_lowered, true_base_z, 1e-9);
}

TEST(PoseSyncUtilsTest, ComputeGroundBaseZOnRampEliminatesLeverArmError)
{
  constexpr double kDegToRad = M_PI / 180.0;
  const double lidar_z_offset = 0.3048;
  const double true_base_z = 0.42;

  // Test across multiple gimbal yaw angles on a steep 11.8 deg ramp + 5 deg roll
  const double ramp_pitch = 11.8 * kDegToRad;
  const double ramp_roll = 5.0 * kDegToRad;
  for (double gimbal_yaw_deg : {0.0, 90.0, 180.0, 270.0}) {
    const tf2::Transform t_b2l =
      makeTransform(0.1343, -0.1379, lidar_z_offset, 0.0, 0.0, gimbal_yaw_deg * kDegToRad);
    const tf2::Transform t_l2b = t_b2l.inverse();
    const tf2::Transform t_o2b = makeTransform(4.0, 1.0, true_base_z, ramp_roll, ramp_pitch, 0.3);
    const tf2::Transform t_o2l = t_o2b * t_b2l;

    // Legacy flat formula suffers > 3 cm error on this ramp!
    const double legacy_z = t_o2l.getOrigin().z() - lidar_z_offset;
    EXPECT_GT(std::abs(legacy_z - true_base_z), 0.015);

    // Exact 3D lever-arm formula recovers true_base_z to machine precision.
    const double exact_z = computeGroundBaseZ(t_o2l, t_l2b, true, lidar_z_offset);
    EXPECT_NEAR(exact_z, true_base_z, 1e-9);

    // Also exact when lifter lowers without updating static TF
    const double lowered_offset = 0.2136;
    const tf2::Transform t_b2l_low =
      makeTransform(0.1343, -0.1379, lowered_offset, 0.0, 0.0, gimbal_yaw_deg * kDegToRad);
    const tf2::Transform t_o2l_low = t_o2b * t_b2l_low;
    const double exact_z_low = computeGroundBaseZ(t_o2l_low, t_l2b, true, lowered_offset);
    EXPECT_NEAR(exact_z_low, true_base_z, 1e-9);
  }
}

TEST(PoseSyncUtilsTest, PoseHistoryDeduplicatesIdenticalStamp)
{
  std::deque<TimedPose> history;
  // Simulate 80 unconverged Point-LIO bursts at t = 10.0 followed by final converged pose #80
  for (int i = 0; i < 80; ++i) {
    const double z_val = 0.50 + 0.001 * i;
    pushOdomPoseHistory(history, {10.0, makeTransform(1.0, 0.0, z_val, 0.0, 0.0, 0.0), z_val});
  }
  ASSERT_EQ(history.size(), 1u);
  EXPECT_NEAR(history.back().base_z, 0.579, 1e-9);

  // Add second scan at t = 10.1 and verify SLERP/LERP interpolation
  pushOdomPoseHistory(history, {10.1, makeTransform(2.0, 0.0, 0.679, 0.0, 0.0, 0.2), 0.679});
  ASSERT_EQ(history.size(), 2u);

  tf2::Transform interp_tf;
  double interp_base_z = 0.0;
  ASSERT_TRUE(lookupInterpolatedPose(history, 10.05, interp_tf, interp_base_z));
  EXPECT_NEAR(interp_tf.getOrigin().x(), 1.5, 1e-9);
  EXPECT_NEAR(interp_base_z, 0.629, 1e-9);
}

TEST(PoseSyncUtilsTest, PendingExtraCloudSyncCoversAllOrderings)
{
  // Ordering A: velodyne_points(10.1) arrives while odom & scan are still at 10.0 -> wait!
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.0, 10.0, true, 0.35),
    ExtraCloudSyncDecision::kWaitForOdom);

  // Ordering C (real/unconverged burst): odom(10.1) arrives (burst #1..#79), scan still 10.0 -> wait!
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.1, 10.0, true, 0.35),
    ExtraCloudSyncDecision::kWaitForOdom);

  // Ordering B (DDS reorder): scan(10.1) arrives 0.5ms before odom(10.1) -> still wait!
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.0, 10.1, true, 0.35),
    ExtraCloudSyncDecision::kWaitForOdom);

  // Both odom(10.1) and scan(10.1) have arrived -> process now with converged pose!
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.1, 10.1, true, 0.35),
    ExtraCloudSyncDecision::kProcessNow);

  // Ordering D (dropped registered_scan): odom advances to 10.2 while scan stayed at 10.0 -> process!
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.2, 10.0, true, 0.35),
    ExtraCloudSyncDecision::kProcessNow);

  // Ordering E (stale cloud > 0.35s behind odom) -> drop!
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.5, 10.5, true, 0.35),
    ExtraCloudSyncDecision::kDropStale);

  // Sync disabled -> always process immediately
  EXPECT_EQ(
    evaluateExtraCloudSync(10.1, 10.0, 10.0, false, 0.35),
    ExtraCloudSyncDecision::kProcessNow);
}

TEST(PoseSyncUtilsTest, LookupValidatedPoseAcceptsExactAndSmoothRejectsGapAndBounce)
{
  constexpr double kDeg = M_PI / 180.0;
  std::deque<TimedPose> history;
  // Normal 100 ms interval with small 1 deg rotation
  pushOdomPoseHistory(history, {10.0, makeTransform(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0});
  pushOdomPoseHistory(history, {10.1, makeTransform(0.1, 0.0, 0.0, 1.0 * kDeg, 0.0, 0.0), 0.0});
  // Dropped frame 200 ms gap (10.1 -> 10.3)
  pushOdomPoseHistory(history, {10.3, makeTransform(0.3, 0.0, 0.0, 2.0 * kDeg, 0.0, 0.0), 0.0});
  // Violent 100 ms ramp-crest bounce (+12 deg roll jump)
  pushOdomPoseHistory(history, {10.4, makeTransform(0.4, 0.0, 0.1, 14.0 * kDeg, 0.0, 0.0), 0.1});

  tf2::Transform tf;
  double bz = 0.0;

  // 1) Smooth 100 ms interpolation (1 deg rotation) -> accepted
  EXPECT_TRUE(lookupValidatedPose(history, 10.05, tf, bz));
  EXPECT_NEAR(tf.getOrigin().x(), 0.05, 1e-6);

  // 2) Exact timestamp match right on a violent 12 deg ramp bounce -> accepted unconditionally
  EXPECT_TRUE(lookupValidatedPose(history, 10.40, tf, bz));
  EXPECT_NEAR(bz, 0.1, 1e-6);

  // 3) Interpolating across a dropped 200 ms frame gap -> rejected!
  EXPECT_FALSE(lookupValidatedPose(history, 10.20, tf, bz));

  // 4) Interpolating across a 12 deg violent tilt bounce -> rejected!
  EXPECT_FALSE(lookupValidatedPose(history, 10.35, tf, bz));

  // 5) Extrapolating past history bounds -> rejected!
  EXPECT_FALSE(lookupValidatedPose(history, 10.50, tf, bz));
  EXPECT_FALSE(lookupValidatedPose(history, 9.90, tf, bz));

  // 6) Pure horizontal turret yaw spin (18 deg in 100 ms = 3.14 rad/s, 0 deg tilt) -> accepted!
  std::deque<TimedPose> spin_history;
  pushOdomPoseHistory(spin_history, {20.0, makeTransform(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), 0.0});
  pushOdomPoseHistory(
    spin_history, {20.1, makeTransform(0.1, 0.0, 0.0, 0.0, 0.0, 18.0 * kDeg), 0.0});
  EXPECT_TRUE(lookupValidatedPose(spin_history, 20.05, tf, bz));
  double r = 0.0, p = 0.0, y = 0.0;
  tf2::Matrix3x3(tf.getRotation()).getRPY(r, p, y);
  EXPECT_NEAR(y, 9.0 * kDeg, 1e-4);
}
