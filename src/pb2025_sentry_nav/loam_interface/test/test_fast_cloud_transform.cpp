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
#include <cstdint>
#include <cstring>

#include "loam_interface/fast_cloud_transform.hpp"
#include "pcl_ros/transforms.hpp"
#include "tf2/LinearMath/Quaternion.h"

namespace loam_interface
{
namespace
{

sensor_msgs::msg::PointCloud2 makePackedXYZI(size_t n_pts)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = "camera_init";
  msg.height = 1;
  msg.width = static_cast<uint32_t>(n_pts);
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.point_step = 16;
  msg.row_step = static_cast<uint32_t>(n_pts * 16U);

  msg.fields.resize(4);
  const char * names[4] = {"x", "y", "z", "intensity"};
  for (uint32_t i = 0; i < 4; ++i) {
    msg.fields[i].name = names[i];
    msg.fields[i].offset = i * 4U;
    msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg.fields[i].count = 1;
  }

  msg.data.resize(n_pts * 16U);
  for (size_t i = 0; i < n_pts; ++i) {
    const float vals[4] = {
      static_cast<float>(i) * 0.25F - 5.0F,
      std::sin(static_cast<float>(i) * 0.1F) * 3.0F,
      std::cos(static_cast<float>(i) * 0.2F) * 1.5F,
      static_cast<float>(i % 7) * 0.5F,
    };
    std::memcpy(msg.data.data() + i * 16U, vals, 16U);
  }
  return msg;
}

TEST(FastCloudTransformTest, MatchesPclRosAndPreservesIntensity)
{
  const auto in = makePackedXYZI(256);

  tf2::Quaternion q;
  q.setRPY(0.18, -0.31, 1.27);
  const tf2::Transform tf(q, tf2::Vector3(1.42, -2.18, 0.37));

  sensor_msgs::msg::PointCloud2 fast_out;
  sensor_msgs::msg::PointCloud2 ref_out;
  fastTransformPointCloud2("odom", tf, in, fast_out);
  pcl_ros::transformPointCloud("odom", tf, in, ref_out);

  ASSERT_EQ(fast_out.header.frame_id, "odom");
  ASSERT_EQ(fast_out.width, in.width);
  ASSERT_EQ(fast_out.point_step, 16U);
  ASSERT_EQ(fast_out.data.size(), ref_out.data.size());

  for (size_t i = 0; i < in.width; ++i) {
    float fp[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    float rp[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    float ip[4] = {0.0F, 0.0F, 0.0F, 0.0F};
    std::memcpy(fp, fast_out.data.data() + i * 16U, 16U);
    std::memcpy(rp, ref_out.data.data() + i * 16U, 16U);
    std::memcpy(ip, in.data.data() + i * 16U, 16U);

    EXPECT_NEAR(fp[0], rp[0], 1e-5F);
    EXPECT_NEAR(fp[1], rp[1], 1e-5F);
    EXPECT_NEAR(fp[2], rp[2], 1e-5F);
    EXPECT_FLOAT_EQ(fp[3], ip[3]);
  }
}

TEST(FastCloudTransformTest, HandlesEmptyCloudCleanly)
{
  const auto in = makePackedXYZI(0);
  const tf2::Transform tf = tf2::Transform::getIdentity();
  sensor_msgs::msg::PointCloud2 out;
  fastTransformPointCloud2("odom", tf, in, out);
  EXPECT_EQ(out.header.frame_id, "odom");
  EXPECT_EQ(out.width, 0U);
  EXPECT_TRUE(out.data.empty());
}

}  // namespace
}  // namespace loam_interface
