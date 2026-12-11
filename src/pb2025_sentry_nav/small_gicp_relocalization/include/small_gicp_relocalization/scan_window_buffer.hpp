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

#ifndef SMALL_GICP_RELOCALIZATION__SCAN_WINDOW_BUFFER_HPP_
#define SMALL_GICP_RELOCALIZATION__SCAN_WINDOW_BUFFER_HPP_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cstddef>
#include <deque>
#include <memory>
#include <utility>

namespace small_gicp_relocalization
{

struct TimedScanFrame
{
  double stamp_sec = 0.0;
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
};

/// Sliding time-window scan buffer for non-repetitive LiDARs (e.g., Livox Mid-360).
/// Retains the latest `window_sec` of registered scans across high-rate (4 Hz) GICP ticks so
/// every registration receives full 500 ms geometric rigidity without clearing the buffer.
class ScanWindowBuffer
{
public:
  ScanWindowBuffer(double window_sec = 0.50, std::size_t max_points = 28000U)
  : window_sec_(std::max(0.0, window_sec)), max_points_(std::max<std::size_t>(1000U, max_points))
  {
  }

  void configure(double window_sec, std::size_t max_points)
  {
    window_sec_ = std::max(0.0, window_sec);
    max_points_ = std::max<std::size_t>(1000U, max_points);
    prune();
  }

  void clear()
  {
    frames_.clear();
    total_points_ = 0U;
    has_new_since_snapshot_ = false;
  }

  void pushScan(double stamp_sec, pcl::PointCloud<pcl::PointXYZ>::Ptr cloud)
  {
    if (!cloud || cloud->empty()) {
      return;
    }
    if (!frames_.empty() && stamp_sec < frames_.back().stamp_sec - 1.0) {
      // Clock jump or rosbag loop back: drop stale history cleanly
      clear();
    }
    total_points_ += cloud->size();
    frames_.push_back(TimedScanFrame{stamp_sec, std::move(cloud)});
    has_new_since_snapshot_ = true;
    prune();
  }

  bool empty() const { return frames_.empty(); }
  bool hasNewSinceSnapshot() const { return has_new_since_snapshot_ && !frames_.empty(); }
  std::size_t frameCount() const { return frames_.size(); }
  std::size_t totalPoints() const { return total_points_; }

  pcl::PointCloud<pcl::PointXYZ>::Ptr buildSnapshot()
  {
    auto out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    if (frames_.empty()) {
      has_new_since_snapshot_ = false;
      return out;
    }
    out->points.reserve(total_points_);
    for (const auto & f : frames_) {
      if (f.cloud) {
        out->points.insert(out->points.end(), f.cloud->points.begin(), f.cloud->points.end());
      }
    }
    out->width = static_cast<std::uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
    has_new_since_snapshot_ = false;
    return out;
  }

private:
  void prune()
  {
    if (frames_.empty()) {
      total_points_ = 0U;
      return;
    }
    const double newest = frames_.back().stamp_sec;
    while (frames_.size() > 1U) {
      const bool too_old =
        (window_sec_ > 0.0) && ((newest - frames_.front().stamp_sec) > (window_sec_ + 1e-6));
      const bool too_big = (total_points_ > max_points_);
      if (!too_old && !too_big) {
        break;
      }
      total_points_ -= frames_.front().cloud ? frames_.front().cloud->size() : 0U;
      frames_.pop_front();
    }
  }

  double window_sec_ = 0.50;
  std::size_t max_points_ = 28000U;
  std::deque<TimedScanFrame> frames_;
  std::size_t total_points_ = 0U;
  bool has_new_since_snapshot_ = false;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__SCAN_WINDOW_BUFFER_HPP_
