#ifndef LIVOX_ROS_DRIVER2_MULTI_LIDAR_FUSION_HPP_
#define LIVOX_ROS_DRIVER2_MULTI_LIDAR_FUSION_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "comm/comm.h"

namespace livox_ros
{

/// Default Livox Mid-360 noise tag filter mask (0x3F = 63):
///   bits [1:0] (0x03): spatial position noise / flying-pixel dragging
///   bits [3:2] (0x0C): atmospheric / intensity noise (dust/rain/stray light)
///   bits [5:4] (0x30): near-field dragging / self-reflection blooming (tag=16/32)
/// Bit 6 (0x40, tag=64) is intentionally preserved: real-robot measurements confirmed
/// tag=64 carries genuine dark-surface tunnel wall & ceiling points.
constexpr uint8_t kMid360NoiseTagMask = 0x3FU;

inline bool IsNoisyMid360Tag(uint8_t tag, uint8_t noise_mask = kMid360NoiseTagMask)
{
  return (tag & noise_mask) != 0U;
}

template <typename CoordT>
inline bool IsZeroCartesianPoint(CoordT x, CoordT y, CoordT z)
{
  return x == static_cast<CoordT>(0) && y == static_cast<CoordT>(0) && z == static_cast<CoordT>(0);
}

inline bool IsZeroSphericalDepth(uint32_t depth)
{
  return depth == 0U;
}

inline bool ShouldMergePacketWithWindow(
  uint64_t head_time, uint64_t min_base_time, uint64_t merge_window_ns)
{
  return head_time >= min_base_time && (head_time - min_base_time) <= merge_window_ns;
}

inline uint32_t ComputeSafeOffsetTimeNs(uint64_t point_offset_time, uint64_t base_time)
{
  if (point_offset_time <= base_time) {
    return 0U;
  }
  const uint64_t delta = point_offset_time - base_time;
  const uint64_t max_u32 = static_cast<uint64_t>(std::numeric_limits<uint32_t>::max());
  return static_cast<uint32_t>(delta > max_u32 ? max_u32 : delta);
}

inline StoragePacket MergeSynchronizedPackets(const std::vector<StoragePacket> & packets)
{
  StoragePacket merged;
  merged.lidar_type = kLivoxLidarType;
  merged.handle = 0U;
  merged.base_time = 0U;
  merged.points_num = 0U;

  std::size_t total_points = 0U;
  for (const auto & pkg : packets) {
    total_points += pkg.points.size();
  }
  if (total_points == 0U) {
    return merged;
  }

  merged.points.reserve(total_points);
  bool metadata_initialized = false;
  for (const auto & pkg : packets) {
    if (pkg.points.empty()) {
      continue;
    }
    if (!metadata_initialized) {
      merged.lidar_type = pkg.lidar_type;
      merged.handle = pkg.handle;
      metadata_initialized = true;
    }
    merged.points.insert(merged.points.end(), pkg.points.begin(), pkg.points.end());
  }

  std::sort(
    merged.points.begin(), merged.points.end(),
    [](const PointXyzlt & a, const PointXyzlt & b) { return a.offset_time < b.offset_time; });
  merged.base_time = merged.points.front().offset_time;
  merged.points_num = static_cast<uint32_t>(merged.points.size());
  return merged;
}

}  // namespace livox_ros

#endif  // LIVOX_ROS_DRIVER2_MULTI_LIDAR_FUSION_HPP_
