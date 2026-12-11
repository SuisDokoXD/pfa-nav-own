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

#ifndef LOAM_INTERFACE__SPIN_IMMUNE_ANCHOR_HPP_
#define LOAM_INTERFACE__SPIN_IMMUNE_ANCHOR_HPP_

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"

namespace loam_interface
{

/// Compose base_frame -> lidar_frame while stripping the revolute yaw rotation between
/// base_frame (spinning chassis) and robot_base_frame (e.g., gimbal_yaw turret).
/// This guarantees that odom (and therefore 2D SLAM /map) is anchored at the exact same
/// zero-yaw base-to-lidar offset as Point-LIO's camera_init PCD, regardless of the
/// chassis/gimbal_yaw_joint angle at startup.
inline tf2::Transform composeSpinImmuneBaseToLidar(
  const tf2::Transform & tf_base_to_robot_base,
  const tf2::Transform & tf_robot_base_to_lidar)
{
  tf2::Transform tf_base_to_robot_zero_rot;
  tf_base_to_robot_zero_rot.setOrigin(tf_base_to_robot_base.getOrigin());
  tf_base_to_robot_zero_rot.setRotation(tf2::Quaternion::getIdentity());
  return tf_base_to_robot_zero_rot * tf_robot_base_to_lidar;
}

}  // namespace loam_interface

#endif  // LOAM_INTERFACE__SPIN_IMMUNE_ANCHOR_HPP_
