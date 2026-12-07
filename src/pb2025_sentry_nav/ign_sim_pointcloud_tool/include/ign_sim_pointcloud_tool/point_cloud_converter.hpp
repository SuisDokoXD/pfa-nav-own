// Copyright 2025 Lihan Chen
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

#ifndef IGN_SIM_POINTCLOUD_TOOL__POINT_CLOUD_CONVERTER_HPP_
#define IGN_SIM_POINTCLOUD_TOOL__POINT_CLOUD_CONVERTER_HPP_

#include <Eigen/Geometry>
#include <chrono>
#include <mutex>
#include <string>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"

struct PointXYZIRT
{
  PCL_ADD_POINT4D;
  PCL_ADD_INTENSITY;
  uint16_t ring;
  float time;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
};

POINT_CLOUD_REGISTER_POINT_STRUCT(
  PointXYZIRT, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)(
                 uint16_t, ring, ring)(float, time, time))

namespace ign_sim_pointcloud_tool
{
class PointCloudConverter : public rclcpp::Node
{
public:
  explicit PointCloudConverter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void lidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg);
  void extraLidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg);
  void flushPendingPrimary();

  template <typename T>
  void publishPoints(
    const typename pcl::PointCloud<T>::Ptr & new_pc, const std_msgs::msg::Header & header);

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr extra_pcd_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pcd_pub_;
  rclcpp::TimerBase::SharedPtr pending_flush_timer_;

  int n_scan_;
  int horizon_scan_;
  int extra_horizon_scan_;
  float ang_bottom_;
  float ang_res_y_;
  double extra_max_age_sec_;
  double extra_wait_timeout_sec_;
  float extra_self_filter_radius_sq_{0.0f};
  float extra_self_filter_cx_{0.0f};
  float extra_self_filter_cy_{0.0f};
  float extra_self_filter_z_min_{0.0f};
  float extra_self_filter_z_max_{0.0f};
  bool extra_self_filter_enabled_{false};
  std::string pcd_topic_;
  std::string extra_pcd_topic_;

  Eigen::Affine3f tf_primary_from_extra_{Eigen::Affine3f::Identity()};
  std::mutex sync_mtx_;
  pcl::PointCloud<PointXYZIRT>::Ptr pending_primary_pc_;
  std_msgs::msg::Header pending_primary_header_;
  rclcpp::Time pending_primary_stamp_{0, 0, RCL_ROS_TIME};
  std::chrono::steady_clock::time_point pending_primary_wall_time_;
  bool has_pending_primary_{false};
  pcl::PointCloud<PointXYZIRT>::Ptr latest_extra_pc_;
  rclcpp::Time latest_extra_stamp_{0, 0, RCL_ROS_TIME};
  bool has_extra_pc_{false};
};
}  // namespace ign_sim_pointcloud_tool

#endif  // IGN_SIM_POINTCLOUD_TOOL__POINT_CLOUD_CONVERTER_HPP_
