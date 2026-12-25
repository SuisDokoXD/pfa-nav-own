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

#ifndef LOAM_INTERFACE__FAST_CLOUD_TRANSFORM_HPP_
#define LOAM_INTERFACE__FAST_CLOUD_TRANSFORM_HPP_

#include <cstdint>
#include <cstring>
#include <string>

#include "pcl_ros/transforms.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"

namespace loam_interface
{

/// Fast rigid-body SE(3) transform on PointCloud2 preserving all non-XYZ fields (intensity, etc.).
/// Avoids pcl_ros per-point Eigen/PointField overhead while remaining bit-exact to float32 precision.
inline void fastTransformPointCloud2(
  const std::string & target_frame, const tf2::Transform & tf,
  const sensor_msgs::msg::PointCloud2 & in, sensor_msgs::msg::PointCloud2 & out)
{
  uint32_t ox = 0;
  uint32_t oy = 0;
  uint32_t oz = 0;
  bool has_x = false;
  bool has_y = false;
  bool has_z = false;

  for (const auto & f : in.fields) {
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

  const size_t step = static_cast<size_t>(in.point_step);
  const size_t n_pts = static_cast<size_t>(in.width) * static_cast<size_t>(in.height);
  if (
    !has_x || !has_y || !has_z || in.is_bigendian || step < 12U ||
    in.row_step != in.width * step || ox > step - 4U ||
    oy > step - 4U || oz > step - 4U || in.data.size() < n_pts * step)
  {
    pcl_ros::transformPointCloud(target_frame, tf, in, out);
    return;
  }

  out.header = in.header;
  out.header.frame_id = target_frame;
  out.height = in.height;
  out.width = in.width;
  out.fields = in.fields;
  out.is_bigendian = in.is_bigendian;
  out.point_step = in.point_step;
  out.row_step = in.row_step;
  out.is_dense = in.is_dense;
  out.data.resize(in.data.size());
  if (n_pts == 0) {
    return;
  }

  // Copy all extra fields (intensity, etc.) in one bulk SIMD memcpy, then transform XYZ in-place.
  std::memcpy(out.data.data(), in.data.data(), in.data.size());

  const auto & b = tf.getBasis();
  const auto & o = tf.getOrigin();
  const float r00 = static_cast<float>(b[0][0]);
  const float r01 = static_cast<float>(b[0][1]);
  const float r02 = static_cast<float>(b[0][2]);
  const float tx = static_cast<float>(o.x());
  const float r10 = static_cast<float>(b[1][0]);
  const float r11 = static_cast<float>(b[1][1]);
  const float r12 = static_cast<float>(b[1][2]);
  const float ty = static_cast<float>(o.y());
  const float r20 = static_cast<float>(b[2][0]);
  const float r21 = static_cast<float>(b[2][1]);
  const float r22 = static_cast<float>(b[2][2]);
  const float tz = static_cast<float>(o.z());

  uint8_t * dst = out.data.data();
  if (ox == 0U && oy == 4U && oz == 8U) {
    for (size_t i = 0; i < n_pts; ++i, dst += step) {
      float p[3];
      std::memcpy(p, dst, 12U);
      const float nx = r00 * p[0] + r01 * p[1] + r02 * p[2] + tx;
      const float ny = r10 * p[0] + r11 * p[1] + r12 * p[2] + ty;
      const float nz = r20 * p[0] + r21 * p[1] + r22 * p[2] + tz;
      const float out_p[3] = {nx, ny, nz};
      std::memcpy(dst, out_p, 12U);
    }
  } else {
    for (size_t i = 0; i < n_pts; ++i, dst += step) {
      float x = 0.0F;
      float y = 0.0F;
      float z = 0.0F;
      std::memcpy(&x, dst + ox, 4U);
      std::memcpy(&y, dst + oy, 4U);
      std::memcpy(&z, dst + oz, 4U);
      const float nx = r00 * x + r01 * y + r02 * z + tx;
      const float ny = r10 * x + r11 * y + r12 * z + ty;
      const float nz = r20 * x + r21 * y + r22 * z + tz;
      std::memcpy(dst + ox, &nx, 4U);
      std::memcpy(dst + oy, &ny, 4U);
      std::memcpy(dst + oz, &nz, 4U);
    }
  }
}

}  // namespace loam_interface

#endif  // LOAM_INTERFACE__FAST_CLOUD_TRANSFORM_HPP_
