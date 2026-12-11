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

#include "small_gicp_relocalization/scan_window_buffer.hpp"

using small_gicp_relocalization::ScanWindowBuffer;

namespace
{
pcl::PointCloud<pcl::PointXYZ>::Ptr makeCloud(std::size_t n, float x_val)
{
  auto c = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
  c->points.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    c->points.emplace_back(x_val, static_cast<float>(i), 0.0f);
  }
  c->width = static_cast<std::uint32_t>(n);
  c->height = 1;
  c->is_dense = true;
  return c;
}
}  // namespace

TEST(ScanWindowBufferTest, RetainsFullHalfSecondAcrossMultipleSnapshots)
{
  ScanWindowBuffer buf(0.50, 20000U);
  for (int i = 0; i < 5; ++i) {
    buf.pushScan(1.0 + i * 0.1, makeCloud(100U, static_cast<float>(i)));
  }
  EXPECT_EQ(buf.frameCount(), 5U);
  EXPECT_EQ(buf.totalPoints(), 500U);
  EXPECT_TRUE(buf.hasNewSinceSnapshot());

  auto snap1 = buf.buildSnapshot();
  EXPECT_EQ(snap1->size(), 500U);
  // Snapshot must NOT clear frames, and must clear dirty flag until a new scan arrives
  EXPECT_EQ(buf.frameCount(), 5U);
  EXPECT_FALSE(buf.hasNewSinceSnapshot());

  // Push two more frames (t=1.5, t=1.6) -> t=1.0 evicted, t=1.1..1.6 retained (6 frames within 0.50s)
  buf.pushScan(1.5, makeCloud(100U, 5.0f));
  buf.pushScan(1.6, makeCloud(100U, 6.0f));
  EXPECT_TRUE(buf.hasNewSinceSnapshot());
  EXPECT_EQ(buf.frameCount(), 6U);
  auto snap2 = buf.buildSnapshot();
  EXPECT_EQ(snap2->size(), 600U);
  EXPECT_FLOAT_EQ(snap2->points.front().x, 1.0f);
  EXPECT_FLOAT_EQ(snap2->points.back().x, 6.0f);
}

TEST(ScanWindowBufferTest, EnforcesMaxPointsAndClearsOnLiftOrClockJump)
{
  ScanWindowBuffer buf(1.0, 2500U);
  buf.pushScan(10.0, makeCloud(1000U, 1.0f));
  buf.pushScan(10.1, makeCloud(1000U, 2.0f));
  buf.pushScan(10.2, makeCloud(1000U, 3.0f));  // exceeds 2500 -> evicts frame 10.0
  EXPECT_EQ(buf.frameCount(), 2U);
  EXPECT_EQ(buf.totalPoints(), 2000U);

  // Clock jump backward resets history cleanly
  buf.pushScan(2.0, makeCloud(500U, 9.0f));
  EXPECT_EQ(buf.frameCount(), 1U);
  EXPECT_EQ(buf.totalPoints(), 500U);

  // Lift clear empties completely
  buf.clear();
  EXPECT_TRUE(buf.empty());
  EXPECT_FALSE(buf.hasNewSinceSnapshot());
}
