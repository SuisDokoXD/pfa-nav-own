#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "comm/multi_lidar_fusion.hpp"
#include "comm/pub_handler.h"

namespace
{

using livox_ros::ComputeSafeOffsetTimeNs;
using livox_ros::IsNoisyMid360Tag;
using livox_ros::IsZeroCartesianPoint;
using livox_ros::IsZeroSphericalDepth;
using livox_ros::kMid360NoiseTagMask;
using livox_ros::LidarExtParameter;
using livox_ros::LidarProtoType;
using livox_ros::LidarPubHandler;
using livox_ros::MergeSynchronizedPackets;
using livox_ros::PointXyzlt;
using livox_ros::PubHandler;
using livox_ros::RawPacket;
using livox_ros::ShouldMergePacketWithWindow;
using livox_ros::StoragePacket;

struct ScopedNoiseTagMask
{
  uint8_t prev;
  explicit ScopedNoiseTagMask(uint8_t mask) : prev(PubHandler::GetNoiseTagMask())
  {
    PubHandler::SetNoiseTagMask(mask);
  }
  ~ScopedNoiseTagMask() { PubHandler::SetNoiseTagMask(prev); }
};

LidarExtParameter makeTiltedExtrinsic()
{
  LidarExtParameter ext;
  ext.lidar_type = LidarProtoType::kLivoxLidarType;
  ext.handle = 113U;
  ext.param.roll = -0.75f;
  ext.param.pitch = 30.33f;
  ext.param.yaw = 88.96f;
  ext.param.x = -238;
  ext.param.y = 354;
  ext.param.z = 10;
  return ext;
}

PointXyzlt makePoint(float x, float y, float z, uint64_t offset_time, uint8_t line)
{
  PointXyzlt pt;
  pt.x = x;
  pt.y = y;
  pt.z = z;
  pt.intensity = 100.0f;
  pt.tag = 0U;
  pt.line = line;
  pt.offset_time = offset_time;
  return pt;
}

}  // namespace

TEST(MultiLidarFusionTest, ZeroPointPredicatesMatchInvalidReturnsOnly)
{
  EXPECT_TRUE(IsZeroCartesianPoint<int32_t>(0, 0, 0));
  EXPECT_FALSE(IsZeroCartesianPoint<int32_t>(1, 0, 0));
  EXPECT_FALSE(IsZeroCartesianPoint<int32_t>(0, -1, 0));
  EXPECT_FALSE(IsZeroCartesianPoint<int32_t>(0, 0, 5));

  EXPECT_TRUE(IsZeroCartesianPoint<int16_t>(0, 0, 0));
  EXPECT_FALSE(IsZeroCartesianPoint<int16_t>(0, 1, 0));

  EXPECT_TRUE(IsZeroSphericalDepth(0U));
  EXPECT_FALSE(IsZeroSphericalDepth(1U));
  EXPECT_FALSE(IsZeroSphericalDepth(1500U));
}

TEST(MultiLidarFusionTest, CartesianHighSkipsZeroReturnsWithNonZeroExtrinsic)
{
  LidarPubHandler handler;
  handler.SetLidarsExtParam(makeTiltedExtrinsic());

  std::vector<LivoxLidarCartesianHighRawPoint> raw_points(4);
  std::memset(raw_points.data(), 0, raw_points.size() * sizeof(LivoxLidarCartesianHighRawPoint));
  // Indices 0 and 2 are invalid (0,0,0) empty returns from Mid-360;
  // indices 1 and 3 are real returns.
  raw_points[1].x = 1000;
  raw_points[1].y = 0;
  raw_points[1].z = 0;
  raw_points[1].reflectivity = 80U;
  raw_points[1].tag = 0U;

  raw_points[3].x = 0;
  raw_points[3].y = 2000;
  raw_points[3].z = 500;
  raw_points[3].reflectivity = 120U;
  raw_points[3].tag = 64U;  // Bit 6 (0x40): valid dark-surface tunnel wall/ceiling return

  RawPacket pkt;
  pkt.lidar_type = LidarProtoType::kLivoxLidarType;
  pkt.handle = 113U;
  pkt.extrinsic_enable = false;
  pkt.point_num = static_cast<uint32_t>(raw_points.size());
  pkt.data_type = kLivoxLidarCartesianCoordinateHighData;
  pkt.line_num = 4U;
  pkt.time_stamp = 1000000000ULL;
  pkt.point_interval = 5000ULL;
  pkt.raw_data.resize(raw_points.size() * sizeof(LivoxLidarCartesianHighRawPoint));
  std::memcpy(pkt.raw_data.data(), raw_points.data(), pkt.raw_data.size());

  handler.PointCloudProcess(pkt);

  std::vector<PointXyzlt> cloud;
  handler.GetLidarPointClouds(cloud);

  // Only the 2 real returns survive; no phantom points at (-0.238, +0.354, +0.010).
  ASSERT_EQ(cloud.size(), 2U);
  for (const auto & pt : cloud) {
    const float dx = pt.x - (-0.238f);
    const float dy = pt.y - 0.354f;
    const float dz = pt.z - 0.010f;
    const float dist_from_sensor_origin = std::sqrt(dx * dx + dy * dy + dz * dz);
    EXPECT_GT(dist_from_sensor_origin, 0.5f);
  }
  EXPECT_EQ(cloud[0].offset_time, 1000005000ULL);
  EXPECT_EQ(cloud[0].line, 1U);
  EXPECT_EQ(cloud[1].offset_time, 1000015000ULL);
  EXPECT_EQ(cloud[1].line, 3U);
}

TEST(MultiLidarFusionTest, CartesianLowAndSphericalSkipZeroReturns)
{
  // Low-res Cartesian
  {
    LidarPubHandler handler;
    handler.SetLidarsExtParam(makeTiltedExtrinsic());

    std::vector<LivoxLidarCartesianLowRawPoint> raw_points(3);
    std::memset(raw_points.data(), 0, raw_points.size() * sizeof(LivoxLidarCartesianLowRawPoint));
    raw_points[1].x = 150;
    raw_points[1].y = -50;
    raw_points[1].z = 20;
    raw_points[1].reflectivity = 64U;

    RawPacket pkt;
    pkt.lidar_type = LidarProtoType::kLivoxLidarType;
    pkt.handle = 113U;
    pkt.extrinsic_enable = true;
    pkt.point_num = static_cast<uint32_t>(raw_points.size());
    pkt.data_type = kLivoxLidarCartesianCoordinateLowData;
    pkt.line_num = 4U;
    pkt.time_stamp = 2000000000ULL;
    pkt.point_interval = 1000ULL;
    pkt.raw_data.resize(raw_points.size() * sizeof(LivoxLidarCartesianLowRawPoint));
    std::memcpy(pkt.raw_data.data(), raw_points.data(), pkt.raw_data.size());

    handler.PointCloudProcess(pkt);
    std::vector<PointXyzlt> cloud;
    handler.GetLidarPointClouds(cloud);
    ASSERT_EQ(cloud.size(), 1U);
    EXPECT_NEAR(cloud[0].x, 1.50f, 1e-4f);
    EXPECT_NEAR(cloud[0].y, -0.50f, 1e-4f);
    EXPECT_NEAR(cloud[0].z, 0.20f, 1e-4f);
  }

  // Spherical
  {
    LidarPubHandler handler;
    handler.SetLidarsExtParam(makeTiltedExtrinsic());

    std::vector<LivoxLidarSpherPoint> raw_points(3);
    std::memset(raw_points.data(), 0, raw_points.size() * sizeof(LivoxLidarSpherPoint));
    raw_points[0].depth = 0U;
    raw_points[1].depth = 2000U;   // 2.0 m
    raw_points[1].theta = 9000U;   // 90 deg -> horizontal plane
    raw_points[1].phi = 0U;        // 0 deg -> +X
    raw_points[1].reflectivity = 90U;
    raw_points[2].depth = 0U;

    RawPacket pkt;
    pkt.lidar_type = LidarProtoType::kLivoxLidarType;
    pkt.handle = 113U;
    pkt.extrinsic_enable = true;
    pkt.point_num = static_cast<uint32_t>(raw_points.size());
    pkt.data_type = kLivoxLidarSphericalCoordinateData;
    pkt.line_num = 4U;
    pkt.time_stamp = 3000000000ULL;
    pkt.point_interval = 1000ULL;
    pkt.raw_data.resize(raw_points.size() * sizeof(LivoxLidarSpherPoint));
    std::memcpy(pkt.raw_data.data(), raw_points.data(), pkt.raw_data.size());

    handler.PointCloudProcess(pkt);
    std::vector<PointXyzlt> cloud;
    handler.GetLidarPointClouds(cloud);
    ASSERT_EQ(cloud.size(), 1U);
    EXPECT_NEAR(cloud[0].x, 2.0f, 1e-4f);
    EXPECT_NEAR(cloud[0].y, 0.0f, 1e-4f);
    EXPECT_NEAR(cloud[0].z, 0.0f, 1e-4f);
  }
}

TEST(MultiLidarFusionTest, MergeWindowHandlesBoundaryAndOverflowSafely)
{
  const uint64_t window_ns = 50000000ULL;  // 50 ms (half of 10 Hz period)
  EXPECT_TRUE(ShouldMergePacketWithWindow(1000000000ULL, 1000000000ULL, window_ns));
  EXPECT_TRUE(ShouldMergePacketWithWindow(1050000000ULL, 1000000000ULL, window_ns));
  EXPECT_FALSE(ShouldMergePacketWithWindow(1050000001ULL, 1000000000ULL, window_ns));
  EXPECT_FALSE(ShouldMergePacketWithWindow(999999999ULL, 1000000000ULL, window_ns));

  // Near UINT64_MAX must not wrap around.
  const uint64_t near_max = std::numeric_limits<uint64_t>::max() - 10ULL;
  EXPECT_TRUE(ShouldMergePacketWithWindow(near_max + 5ULL, near_max, window_ns));
  EXPECT_FALSE(ShouldMergePacketWithWindow(100ULL, near_max, window_ns));
}

TEST(MultiLidarFusionTest, MergeSynchronizedPacketsSortsChronologicallyAndKeepsMonotonicCycles)
{
  // Cycle 1: two radars with overlapping 100 ms sweeps (horizontal starts slightly later
  // than tilted, replicating the exact condition that previously triggered Point-LIO's
  // "lidar loop back" when published as separate messages).
  StoragePacket horiz_c1;
  horiz_c1.lidar_type = LidarProtoType::kLivoxLidarType;
  horiz_c1.handle = 114U;
  horiz_c1.base_time = 1000002000ULL;
  horiz_c1.points = {
    makePoint(1.0f, 0.0f, 0.0f, 1000002000ULL, 0U),
    makePoint(1.1f, 0.0f, 0.0f, 1000050000ULL, 1U),
    makePoint(1.2f, 0.0f, 0.0f, 1000095000ULL, 2U),
  };
  horiz_c1.points_num = static_cast<uint32_t>(horiz_c1.points.size());

  StoragePacket tilted_c1;
  tilted_c1.lidar_type = LidarProtoType::kLivoxLidarType;
  tilted_c1.handle = 113U;
  tilted_c1.base_time = 1000000500ULL;
  tilted_c1.points = {
    makePoint(2.0f, 1.0f, 0.5f, 1000000500ULL, 0U),
    makePoint(2.1f, 1.0f, 0.5f, 1000030000ULL, 1U),
    makePoint(2.2f, 1.0f, 0.5f, 1000098000ULL, 2U),
  };
  tilted_c1.points_num = static_cast<uint32_t>(tilted_c1.points.size());

  const StoragePacket merged_c1 = MergeSynchronizedPackets({horiz_c1, tilted_c1});
  ASSERT_EQ(merged_c1.points_num, 6U);
  ASSERT_EQ(merged_c1.points.size(), 6U);
  EXPECT_EQ(merged_c1.base_time, 1000000500ULL);
  for (std::size_t i = 1U; i < merged_c1.points.size(); ++i) {
    EXPECT_LE(merged_c1.points[i - 1U].offset_time, merged_c1.points[i].offset_time);
  }
  // Every point's relative offset_time is non-negative and strictly <= scan duration.
  EXPECT_EQ(ComputeSafeOffsetTimeNs(merged_c1.points.front().offset_time, merged_c1.base_time), 0U);
  EXPECT_EQ(
    ComputeSafeOffsetTimeNs(merged_c1.points.back().offset_time, merged_c1.base_time), 97500ULL);

  // Cycle 2 (100 ms later): merged base_time advances monotonically without loop-back.
  StoragePacket horiz_c2 = horiz_c1;
  StoragePacket tilted_c2 = tilted_c1;
  for (auto & pt : horiz_c2.points) {
    pt.offset_time += 100000000ULL;
  }
  horiz_c2.base_time = horiz_c2.points.front().offset_time;
  for (auto & pt : tilted_c2.points) {
    pt.offset_time += 100000000ULL;
  }
  tilted_c2.base_time = tilted_c2.points.front().offset_time;

  const StoragePacket merged_c2 = MergeSynchronizedPackets({horiz_c2, tilted_c2});
  EXPECT_GT(merged_c2.base_time, merged_c1.base_time);
  EXPECT_EQ(merged_c2.base_time - merged_c1.base_time, 100000000ULL);
}

TEST(MultiLidarFusionTest, SafeOffsetTimeGuardsUnderflowAndOverflow)
{
  // Point timestamp earlier than base_time must clamp to 0 instead of underflowing uint32_t.
  EXPECT_EQ(ComputeSafeOffsetTimeNs(999999500ULL, 1000000000ULL), 0U);
  EXPECT_EQ(ComputeSafeOffsetTimeNs(1000000000ULL, 1000000000ULL), 0U);
  EXPECT_EQ(ComputeSafeOffsetTimeNs(1000012345ULL, 1000000000ULL), 12345U);

  // Huge delta > UINT32_MAX (~4.29 s) must saturate instead of wrapping around.
  const uint64_t huge_delta =
    static_cast<uint64_t>(std::numeric_limits<uint32_t>::max()) + 5000ULL;
  EXPECT_EQ(
    ComputeSafeOffsetTimeNs(1000000000ULL + huge_delta, 1000000000ULL),
    std::numeric_limits<uint32_t>::max());
}

TEST(MultiLidarFusionTest, MergeEmptyPacketsReturnsEmptyPacket)
{
  const StoragePacket merged_none = MergeSynchronizedPackets({});
  EXPECT_EQ(merged_none.points_num, 0U);
  EXPECT_TRUE(merged_none.points.empty());
  EXPECT_EQ(merged_none.base_time, 0U);

  StoragePacket empty_pkg;
  empty_pkg.lidar_type = LidarProtoType::kLivoxLidarType;
  empty_pkg.handle = 1U;
  empty_pkg.base_time = 123456ULL;
  empty_pkg.points_num = 0U;
  const StoragePacket merged_empty = MergeSynchronizedPackets({empty_pkg});
  EXPECT_EQ(merged_empty.points_num, 0U);
  EXPECT_TRUE(merged_empty.points.empty());
  EXPECT_EQ(merged_empty.base_time, 0U);
}

TEST(MultiLidarFusionTest, Mid360NoiseTagMaskStripsNoiseBitsAndPreservesBit6)
{
  // Clean returns (tag=0) and bit-6 dark tunnel returns (tag=64) must pass.
  EXPECT_FALSE(IsNoisyMid360Tag(0U));
  EXPECT_FALSE(IsNoisyMid360Tag(64U));
  EXPECT_FALSE(IsNoisyMid360Tag(128U));
  EXPECT_FALSE(IsNoisyMid360Tag(192U));

  // Spatial noise (1,2), intensity/dust noise (4,8), near-field drag/self-reflection (16,32),
  // and combinations with bit 6 (65, 80, 96) must be rejected by default mask 0x3F.
  const uint8_t noisy_tags[] = {1U, 2U, 3U, 4U, 8U, 16U, 32U, 48U, 65U, 80U, 96U};
  for (uint8_t t : noisy_tags) {
    EXPECT_TRUE(IsNoisyMid360Tag(t)) << "Expected tag=" << static_cast<int>(t) << " to be noisy";
  }

  // Mask=0 disables tag filtering completely.
  EXPECT_FALSE(IsNoisyMid360Tag(16U, 0U));
  EXPECT_FALSE(IsNoisyMid360Tag(32U, 0U));
  EXPECT_FALSE(IsNoisyMid360Tag(1U, 0U));
}

TEST(MultiLidarFusionTest, PubHandlerFiltersMid360NoisyTagsEndToEnd)
{
  ScopedNoiseTagMask guard(kMid360NoiseTagMask);
  LidarPubHandler handler;
  handler.SetLidarsExtParam(makeTiltedExtrinsic());

  // 7 valid non-zero points with diverse Mid-360 tags; only tag=0 and tag=64 should survive.
  const uint8_t tags[7] = {0U, 1U, 4U, 16U, 32U, 64U, 65U};
  std::vector<LivoxLidarCartesianHighRawPoint> raw_points(7);
  std::memset(raw_points.data(), 0, raw_points.size() * sizeof(LivoxLidarCartesianHighRawPoint));
  for (std::size_t i = 0; i < 7; ++i) {
    raw_points[i].x = static_cast<int32_t>(1000 + i * 100);
    raw_points[i].y = 500;
    raw_points[i].z = 100;
    raw_points[i].reflectivity = 30U;
    raw_points[i].tag = tags[i];
  }

  RawPacket pkt;
  pkt.lidar_type = LidarProtoType::kLivoxLidarType;
  pkt.handle = 113U;
  pkt.extrinsic_enable = true;
  pkt.point_num = static_cast<uint32_t>(raw_points.size());
  pkt.data_type = kLivoxLidarCartesianCoordinateHighData;
  pkt.line_num = 4U;
  pkt.time_stamp = 4000000000ULL;
  pkt.point_interval = 1000ULL;
  pkt.raw_data.resize(raw_points.size() * sizeof(LivoxLidarCartesianHighRawPoint));
  std::memcpy(pkt.raw_data.data(), raw_points.data(), pkt.raw_data.size());

  handler.PointCloudProcess(pkt);
  std::vector<PointXyzlt> cloud;
  handler.GetLidarPointClouds(cloud);

  ASSERT_EQ(cloud.size(), 2U);
  EXPECT_EQ(cloud[0].tag, 0U);
  EXPECT_NEAR(cloud[0].x, 1.0f, 1e-4f);
  EXPECT_EQ(cloud[1].tag, 64U);
  EXPECT_NEAR(cloud[1].x, 1.5f, 1e-4f);

  // Disabling mask (0) lets all 7 non-zero points through.
  PubHandler::SetNoiseTagMask(0U);
  handler.PointCloudProcess(pkt);
  cloud.clear();
  handler.GetLidarPointClouds(cloud);
  EXPECT_EQ(cloud.size(), 7U);
}
