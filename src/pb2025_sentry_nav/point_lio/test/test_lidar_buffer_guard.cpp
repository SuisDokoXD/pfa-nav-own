#include <gtest/gtest.h>

#include <deque>
#include <limits>
#include <memory>
#include <vector>

#include "point_lio/lidar_buffer_guard.hpp"

namespace
{

struct FakeCloud
{
  int id{0};
};

using FakeCloudPtr = std::shared_ptr<FakeCloud>;

void pushScans(
  std::deque<FakeCloudPtr> & lidar_buf,
  std::deque<double> & time_buf,
  const std::vector<int> & ids)
{
  for (int id : ids) {
    lidar_buf.push_back(std::make_shared<FakeCloud>(FakeCloud{id}));
    time_buf.push_back(static_cast<double>(id) * 0.1);
  }
}

std::vector<int> extractIds(const std::deque<FakeCloudPtr> & lidar_buf)
{
  std::vector<int> out;
  out.reserve(lidar_buf.size());
  for (const auto & ptr : lidar_buf) {
    out.push_back(ptr->id);
  }
  return out;
}

void expectTimesNear(
  const std::deque<double> & time_buf, const std::vector<double> & expected)
{
  ASSERT_EQ(time_buf.size(), expected.size());
  for (std::size_t i = 0U; i < expected.size(); ++i) {
    EXPECT_NEAR(time_buf[i], expected[i], 1e-12);
  }
}

}  // namespace

TEST(LidarBufferGuardTest, DisabledWhenMaxPendingIsZero)
{
  std::deque<FakeCloudPtr> lidar_buf;
  std::deque<double> time_buf;
  pushScans(lidar_buf, time_buf, {1, 2, 3, 4, 5});

  EXPECT_EQ(point_lio::trimLidarBacklog(lidar_buf, time_buf, false, 0U), 0U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{1, 2, 3, 4, 5}));
  EXPECT_EQ(time_buf.size(), 5U);

  EXPECT_EQ(point_lio::trimLidarBacklog(lidar_buf, time_buf, true, 0U), 0U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{1, 2, 3, 4, 5}));
}

TEST(LidarBufferGuardTest, KeepsAllFramesWhenWithinLimit)
{
  std::deque<FakeCloudPtr> lidar_buf;
  std::deque<double> time_buf;
  pushScans(lidar_buf, time_buf, {10, 11});

  EXPECT_EQ(point_lio::trimLidarBacklog(lidar_buf, time_buf, false, 2U), 0U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{10, 11}));

  // With front_in_flight=true, 1 active + 2 pending = 3 allowed.
  pushScans(lidar_buf, time_buf, {12});
  EXPECT_EQ(point_lio::trimLidarBacklog(lidar_buf, time_buf, true, 2U), 0U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{10, 11, 12}));
}

TEST(LidarBufferGuardTest, DropsOldestFromFrontWhenNotInFlight)
{
  std::deque<FakeCloudPtr> lidar_buf;
  std::deque<double> time_buf;
  pushScans(lidar_buf, time_buf, {1, 2, 3, 4, 5});

  const std::size_t dropped = point_lio::trimLidarBacklog(lidar_buf, time_buf, false, 2U);
  EXPECT_EQ(dropped, 3U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{4, 5}));
  expectTimesNear(time_buf, {0.4, 0.5});
}

TEST(LidarBufferGuardTest, PreservesIndexZeroInFlightScanWhenTrimmingPendingBacklog)
{
  std::deque<FakeCloudPtr> lidar_buf;
  std::deque<double> time_buf;
  pushScans(lidar_buf, time_buf, {100, 101, 102, 103, 104});
  const FakeCloudPtr active_scan = lidar_buf.front();

  // Index 0 (id=100) is held by Measures while waiting for IMU catch-up;
  // only stale pending frames 101 and 102 may be dropped, keeping 100, 103, 104.
  const std::size_t dropped = point_lio::trimLidarBacklog(lidar_buf, time_buf, true, 2U);
  EXPECT_EQ(dropped, 2U);
  ASSERT_EQ(lidar_buf.size(), 3U);
  EXPECT_EQ(lidar_buf.front().get(), active_scan.get());
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{100, 103, 104}));
  expectTimesNear(time_buf, {10.0, 10.3, 10.4});

  // Simulates sync_packages finishing the active scan and popping front.
  lidar_buf.pop_front();
  time_buf.pop_front();
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{103, 104}));
}

TEST(LidarBufferGuardTest, BoundsStartupBurstToFreshRealTimeFrames)
{
  std::deque<FakeCloudPtr> lidar_buf;
  std::deque<double> time_buf;

  // Simulate 16-frame backlog during a temporary stall while frame 0 is in flight.
  std::size_t total_dropped = 0U;
  for (int id = 0; id < 16; ++id) {
    lidar_buf.push_back(std::make_shared<FakeCloud>(FakeCloud{id}));
    time_buf.push_back(static_cast<double>(id) * 0.1);
    const bool in_flight = (id >= 1);
    total_dropped += point_lio::trimLidarBacklog(lidar_buf, time_buf, in_flight, 2U);
  }

  EXPECT_EQ(total_dropped, 13U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{0, 14, 15}));
  expectTimesNear(time_buf, {0.0, 1.4, 1.5});
}

TEST(LidarBufferGuardTest, HandlesEmptyAndOverflowLimitsSafely)
{
  std::deque<FakeCloudPtr> lidar_buf;
  std::deque<double> time_buf;

  EXPECT_EQ(point_lio::trimLidarBacklog(lidar_buf, time_buf, false, 2U), 0U);
  EXPECT_EQ(point_lio::trimLidarBacklog(lidar_buf, time_buf, true, 2U), 0U);

  pushScans(lidar_buf, time_buf, {7});
  EXPECT_EQ(
    point_lio::trimLidarBacklog(
      lidar_buf, time_buf, true, std::numeric_limits<std::size_t>::max()),
    0U);
  EXPECT_EQ(extractIds(lidar_buf), (std::vector<int>{7}));
}
