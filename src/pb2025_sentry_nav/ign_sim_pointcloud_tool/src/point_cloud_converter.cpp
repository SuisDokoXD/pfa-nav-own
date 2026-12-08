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

#include "ign_sim_pointcloud_tool/point_cloud_converter.hpp"

#include <cmath>
#include <cstring>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace ign_sim_pointcloud_tool
{

namespace
{

bool findFloat32XYZOffsets(
  const sensor_msgs::msg::PointCloud2 & msg, uint32_t & ox, uint32_t & oy, uint32_t & oz)
{
  bool has_x = false, has_y = false, has_z = false;
  for (const auto & f : msg.fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {
      continue;
    }
    if (f.name == "x") {
      ox = f.offset; has_x = true;
    } else if (f.name == "y") {
      oy = f.offset; has_y = true;
    } else if (f.name == "z") {
      oz = f.offset; has_z = true;
    }
  }
  const uint32_t step = msg.point_step;
  return has_x && has_y && has_z && !msg.is_bigendian &&
         step >= 12U && ox + 4U <= step && oy + 4U <= step && oz + 4U <= step;
}

}  // namespace
PointCloudConverter::PointCloudConverter(const rclcpp::NodeOptions & options)
: rclcpp::Node("point_cloud_converter", options)
{
  this->declare_parameter<std::string>("pcd_topic", "livox/lidar");
  this->declare_parameter<std::string>("extra_pcd_topic", "");
  this->declare_parameter<std::vector<double>>("extra_pcd_extrinsic", std::vector<double>{});
  this->declare_parameter<int>("n_scan", 32);
  this->declare_parameter<int>("horizon_scan", 1875);
  this->declare_parameter<int>("extra_horizon_scan", 240);
  this->declare_parameter<float>("ang_bottom", 7.0);
  this->declare_parameter<float>("ang_res_y", 1.0);
  this->declare_parameter<double>("extra_max_age_sec", 0.02);
  this->declare_parameter<double>("extra_wait_timeout_sec", 0.06);
  this->declare_parameter<std::string>("sim_imu_topic", "livox/imu");
  this->declare_parameter<double>("sim_extra_range_noise_std", 0.0);
  this->declare_parameter<double>("sim_point_dropout_prob", 0.0);
  this->declare_parameter<double>("sim_dome_ghost_prob", 0.0);
  this->declare_parameter<double>("sim_dome_ghost_min_r", 0.08);
  this->declare_parameter<double>("sim_dome_ghost_max_r", 0.28);
  this->declare_parameter<double>("sim_stray_outlier_prob", 0.0);
  this->declare_parameter<double>("sim_stray_outlier_min_r", 0.40);
  this->declare_parameter<double>("sim_stray_outlier_max_r", 6.0);
  this->declare_parameter<std::vector<double>>("sim_extra_extrinsic_err", std::vector<double>{});
  this->declare_parameter<double>("sim_extra_time_skew_sec", 0.0);
  this->declare_parameter<double>("sim_extra_drop_prob", 0.0);
  this->declare_parameter<int>("sim_noise_seed", 42);

  pcd_topic_ = this->get_parameter("pcd_topic").as_string();
  extra_pcd_topic_ = this->get_parameter("extra_pcd_topic").as_string();
  imu_topic_ = this->get_parameter("sim_imu_topic").as_string();
  n_scan_ = this->get_parameter("n_scan").as_int();
  horizon_scan_ = this->get_parameter("horizon_scan").as_int();
  extra_horizon_scan_ = this->get_parameter("extra_horizon_scan").as_int();
  ang_bottom_ = this->get_parameter("ang_bottom").as_double();
  ang_res_y_ = this->get_parameter("ang_res_y").as_double();
  extra_max_age_sec_ = this->get_parameter("extra_max_age_sec").as_double();
  extra_wait_timeout_sec_ = this->get_parameter("extra_wait_timeout_sec").as_double();
  sim_extra_range_noise_std_ =
    std::max(0.0, this->get_parameter("sim_extra_range_noise_std").as_double());
  sim_point_dropout_prob_ =
    std::min(0.9, std::max(0.0, this->get_parameter("sim_point_dropout_prob").as_double()));
  sim_dome_ghost_prob_ =
    std::min(0.2, std::max(0.0, this->get_parameter("sim_dome_ghost_prob").as_double()));
  sim_dome_ghost_min_r_ = std::max(0.02, this->get_parameter("sim_dome_ghost_min_r").as_double());
  sim_dome_ghost_max_r_ =
    std::max(sim_dome_ghost_min_r_, this->get_parameter("sim_dome_ghost_max_r").as_double());
  sim_stray_outlier_prob_ =
    std::min(0.1, std::max(0.0, this->get_parameter("sim_stray_outlier_prob").as_double()));
  sim_stray_outlier_min_r_ =
    std::max(0.05, this->get_parameter("sim_stray_outlier_min_r").as_double());
  sim_stray_outlier_max_r_ =
    std::max(sim_stray_outlier_min_r_, this->get_parameter("sim_stray_outlier_max_r").as_double());
  sim_extra_time_skew_sec_ = this->get_parameter("sim_extra_time_skew_sec").as_double();
  sim_extra_drop_prob_ =
    std::min(0.9, std::max(0.0, this->get_parameter("sim_extra_drop_prob").as_double()));
  rng_.seed(static_cast<uint32_t>(this->get_parameter("sim_noise_seed").as_int()));

  const auto ext = this->get_parameter("extra_pcd_extrinsic").as_double_array();
  if (ext.size() >= 6) {
    tf_primary_from_extra_ = Eigen::Affine3f::Identity();
    tf_primary_from_extra_.translation() << static_cast<float>(ext[0]),
      static_cast<float>(ext[1]), static_cast<float>(ext[2]);
    const Eigen::AngleAxisf rx(static_cast<float>(ext[3]), Eigen::Vector3f::UnitX());
    const Eigen::AngleAxisf ry(static_cast<float>(ext[4]), Eigen::Vector3f::UnitY());
    const Eigen::AngleAxisf rz(static_cast<float>(ext[5]), Eigen::Vector3f::UnitZ());
    tf_primary_from_extra_.linear() = (rz * ry * rx).toRotationMatrix();
  }

  bool has_ext_err = false;
  const auto ext_err = this->get_parameter("sim_extra_extrinsic_err").as_double_array();
  if (ext_err.size() >= 6) {
    for (size_t i = 0; i < 6; ++i) {
      if (std::abs(ext_err[i]) > 1e-9) {
        has_ext_err = true;
      }
    }
    if (has_ext_err) {
      tf_extra_err_ = Eigen::Affine3f::Identity();
      tf_extra_err_.translation() << static_cast<float>(ext_err[0]),
        static_cast<float>(ext_err[1]), static_cast<float>(ext_err[2]);
      const Eigen::AngleAxisf erx(static_cast<float>(ext_err[3]), Eigen::Vector3f::UnitX());
      const Eigen::AngleAxisf ery(static_cast<float>(ext_err[4]), Eigen::Vector3f::UnitY());
      const Eigen::AngleAxisf erz(static_cast<float>(ext_err[5]), Eigen::Vector3f::UnitZ());
      tf_extra_err_.linear() = (erz * ery * erx).toRotationMatrix();
      tf_primary_from_extra_ = tf_extra_err_ * tf_primary_from_extra_;
    }
  }

  sim_degradation_active_ =
    (sim_extra_range_noise_std_ > 0.0) || (sim_point_dropout_prob_ > 0.0) ||
    (sim_dome_ghost_prob_ > 0.0) || (sim_stray_outlier_prob_ > 0.0) ||
    has_ext_err || (std::abs(sim_extra_time_skew_sec_) > 1e-6) || (sim_extra_drop_prob_ > 0.0);

  if (std::abs(sim_extra_time_skew_sec_) > 1e-6 && !imu_topic_.empty()) {
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PointCloudConverter::imuHandle, this, std::placeholders::_1));
  }

  if (sim_degradation_active_) {
    RCLCPP_WARN(
      this->get_logger(),
      "[SIM_DEGRADE] ACTIVE: extra_range_std=%.3fm dropout=%.1f%% dome_ghost=%.2f%% "
      "stray=%.2f%% ext_err=%s time_skew=%.1fms extra_drop=%.1f%%",
      sim_extra_range_noise_std_, sim_point_dropout_prob_ * 100.0,
      sim_dome_ghost_prob_ * 100.0, sim_stray_outlier_prob_ * 100.0,
      has_ext_err ? "ON" : "OFF", sim_extra_time_skew_sec_ * 1000.0,
      sim_extra_drop_prob_ * 100.0);
  }

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    pcd_topic_, 10, std::bind(&PointCloudConverter::lidarHandle, this, std::placeholders::_1));

  if (!extra_pcd_topic_.empty()) {
    extra_pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      extra_pcd_topic_, 10,
      std::bind(&PointCloudConverter::extraLidarHandle, this, std::placeholders::_1));
    pending_flush_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10),
      std::bind(&PointCloudConverter::flushPendingPrimary, this));
    RCLCPP_INFO(
      this->get_logger(),
      "Merging secondary lidar topic: %s (ext=[%.4f, %.4f, %.4f], max_age=%.3fs, wait_timeout=%.3fs) into %s",
      extra_pcd_topic_.c_str(),
      tf_primary_from_extra_.translation().x(),
      tf_primary_from_extra_.translation().y(),
      tf_primary_from_extra_.translation().z(),
      extra_max_age_sec_,
      extra_wait_timeout_sec_,
      pcd_topic_.c_str());
  }

  pcd_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "velodyne_points", rclcpp::SensorDataQoS());

  RCLCPP_INFO(this->get_logger(), "Listening to lidar topic: %s", pcd_topic_.c_str());
}

void PointCloudConverter::imuHandle(const sensor_msgs::msg::Imu::SharedPtr imu_msg)
{
  std::lock_guard<std::mutex> lk(sync_mtx_);
  latest_imu_omega_ << static_cast<float>(imu_msg->angular_velocity.x),
    static_cast<float>(imu_msg->angular_velocity.y),
    static_cast<float>(imu_msg->angular_velocity.z);
  has_imu_omega_ = true;
}

bool PointCloudConverter::applyRangeNoiseAndDropout(float & ox, float & oy, float & oz)
{
  if (sim_point_dropout_prob_ <= 0.0 && sim_extra_range_noise_std_ <= 0.0) {
    return true;
  }
  std::lock_guard<std::mutex> lk(rng_mtx_);
  if (sim_point_dropout_prob_ > 0.0) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    if (u(rng_) < sim_point_dropout_prob_) {
      return false;
    }
  }
  if (sim_extra_range_noise_std_ > 0.0) {
    const float r = std::sqrt(ox * ox + oy * oy + oz * oz);
    if (r > 1e-4f) {
      std::normal_distribution<float> n(0.0f, static_cast<float>(sim_extra_range_noise_std_));
      const float r_new = std::max(0.05f, r + n(rng_));
      const float scale = r_new / r;
      ox *= scale;
      oy *= scale;
      oz *= scale;
    }
  }
  return true;
}

void PointCloudConverter::injectSyntheticOutliers(
  pcl::PointCloud<PointXYZIRT> & pc, size_t base_pts, const Eigen::Affine3f * sensor_tf,
  float dt_span)
{
  if (base_pts == 0 || (sim_dome_ghost_prob_ <= 0.0 && sim_stray_outlier_prob_ <= 0.0)) {
    return;
  }
  const size_t n_dome = static_cast<size_t>(std::round(base_pts * sim_dome_ghost_prob_));
  const size_t n_stray = static_cast<size_t>(std::round(base_pts * sim_stray_outlier_prob_));
  if (n_dome == 0 && n_stray == 0) {
    return;
  }
  std::lock_guard<std::mutex> lk(rng_mtx_);
  std::uniform_real_distribution<float> az_dist(0.0f, 2.0f * static_cast<float>(M_PI));
  const float el_min = -static_cast<float>(ang_bottom_) * static_cast<float>(M_PI) / 180.0f;
  const float el_max =
    (static_cast<float>(n_scan_ - 1) * static_cast<float>(ang_res_y_) -
    static_cast<float>(ang_bottom_)) * static_cast<float>(M_PI) / 180.0f;
  std::uniform_real_distribution<float> el_dist(el_min, std::max(el_min + 0.01f, el_max));
  std::uniform_real_distribution<float> t_dist(0.0f, dt_span);
  std::uniform_int_distribution<int> ring_dist(0, std::max(0, n_scan_ - 1));

  auto emitBatch = [&](size_t count, float r_min, float r_max) {
    if (count == 0) {
      return;
    }
    std::uniform_real_distribution<float> r_dist(r_min, r_max);
    pc.points.reserve(pc.points.size() + count);
    for (size_t i = 0; i < count; ++i) {
      const float r = r_dist(rng_);
      const float az = az_dist(rng_);
      const float el = el_dist(rng_);
      const float ce = std::cos(el);
      Eigen::Vector3f p(r * ce * std::cos(az), r * ce * std::sin(az), r * std::sin(el));
      if (sensor_tf != nullptr) {
        p = (*sensor_tf) * p;
      }
      PointXYZIRT pt;
      pt.x = p.x();
      pt.y = p.y();
      pt.z = p.z();
      pt.intensity = 0.0f;
      pt.ring = static_cast<uint16_t>(ring_dist(rng_));
      pt.time = t_dist(rng_);
      pc.points.push_back(pt);
    }
  };
  emitBatch(
    n_dome, static_cast<float>(sim_dome_ghost_min_r_), static_cast<float>(sim_dome_ghost_max_r_));
  emitBatch(
    n_stray, static_cast<float>(sim_stray_outlier_min_r_),
    static_cast<float>(sim_stray_outlier_max_r_));
}

void PointCloudConverter::extraLidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg)
{
  if (sim_extra_drop_prob_ > 0.0) {
    std::lock_guard<std::mutex> lk(rng_mtx_);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    if (u(rng_) < sim_extra_drop_prob_) {
      return;
    }
  }
  pcl::PointCloud<PointXYZIRT>::Ptr converted_pc(new pcl::PointCloud<PointXYZIRT>());
  const size_t n_pts = static_cast<size_t>(pc_msg->width) * static_cast<size_t>(pc_msg->height);
  converted_pc->points.reserve(n_pts);

  const int h_scan = std::max(1, extra_horizon_scan_);
  const float dt_step = 0.1f / static_cast<float>(h_scan);
  constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);
  const float ang_bottom_f = static_cast<float>(ang_bottom_);
  const float inv_ang_res_y = 1.0f / static_cast<float>(ang_res_y_);

  Eigen::Affine3f effective_tf = tf_primary_from_extra_;
  if (std::abs(sim_extra_time_skew_sec_) > 1e-6) {
    Eigen::Vector3f omega = Eigen::Vector3f::Zero();
    bool have_omega = false;
    {
      std::lock_guard<std::mutex> lk(sync_mtx_);
      omega = latest_imu_omega_;
      have_omega = has_imu_omega_;
    }
    if (have_omega) {
      const Eigen::Vector3f dtheta = -omega * static_cast<float>(sim_extra_time_skew_sec_);
      const float angle = dtheta.norm();
      if (angle > 1e-6f) {
        Eigen::Affine3f skew_tf = Eigen::Affine3f::Identity();
        skew_tf.linear() = Eigen::AngleAxisf(angle, dtheta / angle).toRotationMatrix();
        effective_tf = skew_tf * effective_tf;
      }
    }
  }

  const auto & rot = effective_tf.linear();
  const auto & tr = effective_tf.translation();
  const float r00 = rot(0, 0), r01 = rot(0, 1), r02 = rot(0, 2), tx = tr.x();
  const float r10 = rot(1, 0), r11 = rot(1, 1), r12 = rot(1, 2), ty = tr.y();
  const float r20 = rot(2, 0), r21 = rot(2, 1), r22 = rot(2, 2), tz = tr.z();

  auto pushPoint = [&](float ox, float oy, float oz, int col_id) {
    if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(oz)) {
      return;
    }
    if (!applyRangeNoiseAndDropout(ox, oy, oz)) {
      return;
    }
    // Compute ring in the secondary sensor's native frame BEFORE applying extrinsic tilt,
    // preserving downward -37 deg floor points that stabilize Point-LIO altitude & roll/pitch!
    const float horiz = std::sqrt(ox * ox + oy * oy);
    const float vertical_angle = std::atan2(oz, horiz) * kRadToDeg;
    const int row_id = static_cast<int>((vertical_angle + ang_bottom_f) * inv_ang_res_y);
    if (row_id < 0 || row_id >= n_scan_) {
      return;
    }
    PointXYZIRT new_point;
    new_point.x = r00 * ox + r01 * oy + r02 * oz + tx;
    new_point.y = r10 * ox + r11 * oy + r12 * oz + ty;
    new_point.z = r20 * ox + r21 * oy + r22 * oz + tz;
    new_point.intensity = 0.0f;
    new_point.ring = static_cast<uint16_t>(row_id);
    new_point.time = static_cast<float>(col_id + 1) * dt_step;
    converted_pc->points.push_back(new_point);
  };

  uint32_t x_off = 0, y_off = 0, z_off = 0;
  const size_t step = pc_msg->point_step;
  int col_id = 0;
  if (findFloat32XYZOffsets(*pc_msg, x_off, y_off, z_off) && pc_msg->data.size() >= n_pts * step) {
    const uint8_t * ptr = pc_msg->data.data();
    for (size_t point_id = 0; point_id < n_pts; ++point_id, ptr += step) {
      const int cur_col = col_id;
      if (++col_id == h_scan) {
        col_id = 0;
      }
      float ox, oy, oz;
      std::memcpy(&ox, ptr + x_off, sizeof(float));
      std::memcpy(&oy, ptr + y_off, sizeof(float));
      std::memcpy(&oz, ptr + z_off, sizeof(float));
      pushPoint(ox, oy, oz, cur_col);
    }
  } else {
    pcl::PointCloud<pcl::PointXYZ> original_pc;
    pcl::fromROSMsg(*pc_msg, original_pc);
    converted_pc->points.reserve(original_pc.points.size());
    for (const auto & old_point : original_pc.points) {
      const int cur_col = col_id;
      if (++col_id == h_scan) {
        col_id = 0;
      }
      pushPoint(old_point.x, old_point.y, old_point.z, cur_col);
    }
  }
  if (sim_degradation_active_) {
    injectSyntheticOutliers(*converted_pc, converted_pc->points.size(), &effective_tf, 0.1f);
  }

  pcl::PointCloud<PointXYZIRT>::Ptr merged_pc;
  std_msgs::msg::Header merged_header;
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    latest_extra_pc_ = converted_pc;
    latest_extra_stamp_ = rclcpp::Time(pc_msg->header.stamp);
    has_extra_pc_ = true;

    // Symmetric pairing: if primary frame of the same sim tick arrived first and is waiting,
    // immediately merge and publish instead of dropping this tilted scan!
    if (has_pending_primary_ && pending_primary_pc_) {
      const double age =
        std::abs((pending_primary_stamp_ - latest_extra_stamp_).seconds());
      if (age <= extra_max_age_sec_) {
        merged_pc = std::move(pending_primary_pc_);
        merged_header = pending_primary_header_;
        has_pending_primary_ = false;
        merged_pc->points.reserve(merged_pc->points.size() + converted_pc->points.size());
        merged_pc->points.insert(
          merged_pc->points.end(),
          converted_pc->points.begin(),
          converted_pc->points.end());
      }
    }
  }

  if (merged_pc) {
    publishPoints<PointXYZIRT>(merged_pc, merged_header);
  }
}

void PointCloudConverter::flushPendingPrimary()
{
  pcl::PointCloud<PointXYZIRT>::Ptr stale_pc;
  std_msgs::msg::Header stale_header;
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    if (has_pending_primary_ && pending_primary_pc_) {
      const double waited = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - pending_primary_wall_time_).count();
      if (waited >= extra_wait_timeout_sec_) {
        stale_pc = std::move(pending_primary_pc_);
        stale_header = pending_primary_header_;
        has_pending_primary_ = false;
      }
    }
  }

  if (stale_pc) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Secondary lidar '%s' did not arrive within %.0f ms; publishing primary frame alone.",
      extra_pcd_topic_.c_str(), extra_wait_timeout_sec_ * 1000.0);
    publishPoints<PointXYZIRT>(stale_pc, stale_header);
  }
}

void PointCloudConverter::lidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg)
{
  pcl::PointCloud<PointXYZIRT>::Ptr converted_pc(new pcl::PointCloud<PointXYZIRT>());
  const size_t n_pts = static_cast<size_t>(pc_msg->width) * static_cast<size_t>(pc_msg->height);
  converted_pc->points.reserve(n_pts);

  const int h_scan = std::max(1, horizon_scan_);
  const float dt_step = 0.1f / static_cast<float>(h_scan);
  constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);
  const float ang_bottom_f = static_cast<float>(ang_bottom_);
  const float inv_ang_res_y = 1.0f / static_cast<float>(ang_res_y_);

  auto pushPoint = [&](float ox, float oy, float oz, int col_id) {
    if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(oz)) {
      return;
    }
    if (!applyRangeNoiseAndDropout(ox, oy, oz)) {
      return;
    }
    const float vertical_angle = std::atan2(oz, std::sqrt(ox * ox + oy * oy)) * kRadToDeg;
    const int row_id = static_cast<int>((vertical_angle + ang_bottom_f) * inv_ang_res_y);
    if (row_id < 0 || row_id >= n_scan_) {
      return;
    }
    PointXYZIRT new_point;
    new_point.x = ox;
    new_point.y = oy;
    new_point.z = oz;
    new_point.intensity = 0.0f;
    new_point.ring = static_cast<uint16_t>(row_id);
    new_point.time = static_cast<float>(col_id + 1) * dt_step;
    converted_pc->points.push_back(new_point);
  };

  uint32_t x_off = 0, y_off = 0, z_off = 0;
  const size_t step = pc_msg->point_step;
  int col_id = 0;
  if (findFloat32XYZOffsets(*pc_msg, x_off, y_off, z_off) && pc_msg->data.size() >= n_pts * step) {
    const uint8_t * ptr = pc_msg->data.data();
    for (size_t point_id = 0; point_id < n_pts; ++point_id, ptr += step) {
      const int cur_col = col_id;
      if (++col_id == h_scan) {
        col_id = 0;
      }
      float ox, oy, oz;
      std::memcpy(&ox, ptr + x_off, sizeof(float));
      std::memcpy(&oy, ptr + y_off, sizeof(float));
      std::memcpy(&oz, ptr + z_off, sizeof(float));
      pushPoint(ox, oy, oz, cur_col);
    }
  } else {
    pcl::PointCloud<pcl::PointXYZ> original_pc;
    pcl::fromROSMsg(*pc_msg, original_pc);
    converted_pc->points.reserve(original_pc.points.size());
    for (const auto & old_point : original_pc.points) {
      const int cur_col = col_id;
      if (++col_id == h_scan) {
        col_id = 0;
      }
      pushPoint(old_point.x, old_point.y, old_point.z, cur_col);
    }
  }
  if (sim_degradation_active_) {
    injectSyntheticOutliers(*converted_pc, converted_pc->points.size(), nullptr, 0.1f);
  }

  if (extra_pcd_topic_.empty()) {
    publishPoints<PointXYZIRT>(converted_pc, pc_msg->header);
    return;
  }

  // Symmetric dual-LiDAR pairing: merge immediately if the matching secondary frame is already
  // cached, otherwise hold primary briefly for extraLidarHandle(T_k) to complete the pair.
  pcl::PointCloud<PointXYZIRT>::Ptr stale_pc;
  std_msgs::msg::Header stale_header;
  pcl::PointCloud<PointXYZIRT>::Ptr merged_pc;
  std_msgs::msg::Header merged_header;
  const rclcpp::Time primary_stamp(pc_msg->header.stamp);
  {
    std::lock_guard<std::mutex> lk(sync_mtx_);
    if (has_pending_primary_ && pending_primary_pc_) {
      stale_pc = std::move(pending_primary_pc_);
      stale_header = pending_primary_header_;
      has_pending_primary_ = false;
    }

    if (has_extra_pc_ && latest_extra_pc_ &&
      std::abs((primary_stamp - latest_extra_stamp_).seconds()) <= extra_max_age_sec_)
    {
      converted_pc->points.reserve(converted_pc->points.size() + latest_extra_pc_->points.size());
      converted_pc->points.insert(
        converted_pc->points.end(),
        latest_extra_pc_->points.begin(),
        latest_extra_pc_->points.end());
      merged_pc = std::move(converted_pc);
      merged_header = pc_msg->header;
    } else {
      pending_primary_pc_ = std::move(converted_pc);
      pending_primary_header_ = pc_msg->header;
      pending_primary_stamp_ = primary_stamp;
      pending_primary_wall_time_ = std::chrono::steady_clock::now();
      has_pending_primary_ = true;
    }
  }

  if (stale_pc) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Secondary lidar '%s' missed a frame before next primary scan; flushing previous primary alone.",
      extra_pcd_topic_.c_str());
    publishPoints<PointXYZIRT>(stale_pc, stale_header);
  }
  if (merged_pc) {
    publishPoints<PointXYZIRT>(merged_pc, merged_header);
  }
}

template <typename T>
void PointCloudConverter::publishPoints(
  const typename pcl::PointCloud<T>::Ptr & new_pc, const std_msgs::msg::Header & header)
{
  new_pc->is_dense = false;

  sensor_msgs::msg::PointCloud2 pc_new_msg;
  pcl::toROSMsg(*new_pc, pc_new_msg);
  pc_new_msg.header = header;

  pcd_pub_->publish(pc_new_msg);
}

}  // namespace ign_sim_pointcloud_tool

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ign_sim_pointcloud_tool::PointCloudConverter)
