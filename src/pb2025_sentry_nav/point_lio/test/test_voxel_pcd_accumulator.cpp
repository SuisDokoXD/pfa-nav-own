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

#include <cstdint>
#include <limits>
#include <vector>

#include "point_lio/voxel_pcd_accumulator.hpp"

namespace point_lio_map
{
namespace
{

struct SimplePoint
{
  float x;
  float y;
  float z;
};

struct SimpleCloud
{
  std::vector<SimplePoint> points;
  std::uint32_t width = 0;
  std::uint32_t height = 1;
  bool is_dense = true;
};

TEST(VoxelPcdAccumulatorTest, DeduplicatesAndCropsZRange)
{
  VoxelPcdAccumulator acc;
  VoxelPcdAccumulatorParams p;
  p.voxel_leaf_size = 0.05;
  p.min_z = -1.5;
  p.max_z = 3.5;
  acc.configure(p);

  SimpleCloud frame1;
  frame1.points = {
    {1.01f, 2.01f, 0.50f},  // kept (voxel 20,40,10)
    {1.04f, 2.04f, 0.52f},  // same voxel -> skipped
    {1.06f, 2.01f, 0.50f},  // new voxel -> kept
    {1.00f, 2.00f, 8.50f},  // ceiling > 3.5 -> z-filtered
    {1.00f, 2.00f, -2.0f},  // below -1.5 -> z-filtered
    {std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.5f},  // non-finite -> skipped
  };

  SimpleCloud dst;
  const std::size_t added1 = acc.append(frame1, dst);
  EXPECT_EQ(added1, 2U);
  EXPECT_EQ(dst.points.size(), 2U);
  EXPECT_EQ(dst.width, 2U);
  EXPECT_EQ(acc.totalZFiltered(), 2U);
  EXPECT_EQ(acc.totalDedupSkipped(), 1U);

  // Appending identical second frame adds zero duplicates (revisiting mapped area)
  const std::size_t added2 = acc.append(frame1, dst);
  EXPECT_EQ(added2, 0U);
  EXPECT_EQ(dst.points.size(), 2U);
}

TEST(VoxelPcdAccumulatorTest, NegativeCoordinatesPackDistinctly)
{
  VoxelPcdAccumulator acc;
  VoxelPcdAccumulatorParams p;
  p.voxel_leaf_size = 0.05;
  p.min_z = -2.0;
  p.max_z = 4.0;
  acc.configure(p);

  SimpleCloud src;
  src.points = {
    {-0.01f, -0.01f, -0.01f},
    {+0.01f, +0.01f, +0.01f},
    {-12.34f, -8.56f, -0.25f},
    {+12.34f, +8.56f, +0.25f},
  };
  SimpleCloud dst;
  EXPECT_EQ(acc.append(src, dst), 4U);
  EXPECT_EQ(dst.points.size(), 4U);
}

TEST(VoxelPcdAccumulatorTest, DisabledDedupPreservesAllFiniteInRangePoints)
{
  VoxelPcdAccumulator acc;
  VoxelPcdAccumulatorParams p;
  p.voxel_leaf_size = 0.0;  // disabled
  p.min_z = 0.0;
  p.max_z = 0.0;  // disabled (min >= max)
  acc.configure(p);

  SimpleCloud src;
  src.points = {
    {1.0f, 1.0f, 10.0f},
    {1.0f, 1.0f, 10.0f},
  };
  SimpleCloud dst;
  EXPECT_EQ(acc.append(src, dst), 2U);
  EXPECT_EQ(dst.points.size(), 2U);
}

}  // namespace
}  // namespace point_lio_map
