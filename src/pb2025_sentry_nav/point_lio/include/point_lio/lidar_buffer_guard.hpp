#pragma once

#include <cstddef>
#include <deque>
#include <limits>

namespace point_lio
{

/// Bound Point-LIO's pending LiDAR scan queue by dropping the oldest unstarted scans
/// whenever backlog exceeds @p max_pending_frames.
///
/// Key Point-LIO invariant (`li_initialization.cpp::sync_packages`):
/// When @p front_in_flight is true (`lidar_pushed == true`), index 0 of both deques
/// is the active scan currently held by `Measures` awaiting IMU catch-up, and
/// `sync_packages()` will call `pop_front()` on both deques once IMU completes it.
/// Therefore index 0 MUST NEVER be removed while @p front_in_flight is true; trimming
/// removes oldest *pending* frames starting at index 1 instead.
///
/// Setting @p max_pending_frames == 0 disables trimming (default for simulation and
/// fast offline rosbag replay).
///
/// @return Number of stale scan frames dropped from both deques.
template <typename CloudPtrT>
std::size_t trimLidarBacklog(
  std::deque<CloudPtrT> & lidar_buffer,
  std::deque<double> & time_buffer,
  bool front_in_flight,
  std::size_t max_pending_frames)
{
  if (max_pending_frames == 0U) {
    return 0U;
  }

  const std::size_t synced_size =
    (lidar_buffer.size() < time_buffer.size()) ? lidar_buffer.size() : time_buffer.size();
  if (synced_size == 0U) {
    return 0U;
  }

  const std::size_t protected_prefix = front_in_flight ? 1U : 0U;
  const std::size_t max_allowed =
    (max_pending_frames <= std::numeric_limits<std::size_t>::max() - protected_prefix)
      ? (protected_prefix + max_pending_frames)
      : std::numeric_limits<std::size_t>::max();

  if (synced_size <= max_allowed) {
    return 0U;
  }

  const std::size_t to_drop = synced_size - max_allowed;
  if (front_in_flight) {
    const auto drop_begin = static_cast<std::ptrdiff_t>(1);
    const auto drop_end = static_cast<std::ptrdiff_t>(1U + to_drop);
    lidar_buffer.erase(lidar_buffer.begin() + drop_begin, lidar_buffer.begin() + drop_end);
    time_buffer.erase(time_buffer.begin() + drop_begin, time_buffer.begin() + drop_end);
  } else {
    const auto drop_end = static_cast<std::ptrdiff_t>(to_drop);
    lidar_buffer.erase(lidar_buffer.begin(), lidar_buffer.begin() + drop_end);
    time_buffer.erase(time_buffer.begin(), time_buffer.begin() + drop_end);
  }

  return to_drop;
}

}  // namespace point_lio
