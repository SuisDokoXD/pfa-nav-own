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

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "voxel_clearance/clearance_grid.hpp"
#include "voxel_clearance/dynamic_obstacle_tracker.hpp"
#include "voxel_clearance/pose_sync_utils.hpp"

namespace voxel_clearance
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
      ox = f.offset;
      has_x = true;
    } else if (f.name == "y") {
      oy = f.offset;
      has_y = true;
    } else if (f.name == "z") {
      oz = f.offset;
      has_z = true;
    }
  }
  const uint32_t step = msg.point_step;
  return has_x && has_y && has_z && !msg.is_bigendian &&
         step >= 12U && ox + 4U <= step && oy + 4U <= step && oz + 4U <= step;
}

bool findUint8TagOffset(const sensor_msgs::msg::PointCloud2 & msg, uint32_t & otag)
{
  const uint32_t step = msg.point_step;
  for (const auto & f : msg.fields) {
    if (
      f.name == "tag" && f.datatype == sensor_msgs::msg::PointField::UINT8 &&
      f.count >= 1U && f.offset < step)
    {
      otag = f.offset;
      return true;
    }
  }
  return false;
}

void initXYZIHeader(sensor_msgs::msg::PointCloud2 & msg)
{
  msg.height = 1;
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.point_step = 16;
  msg.fields.resize(4);
  const char * names[4] = {"x", "y", "z", "intensity"};
  for (uint32_t i = 0; i < 4; ++i) {
    msg.fields[i].name = names[i];
    msg.fields[i].offset = i * 4U;
    msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg.fields[i].count = 1;
  }
}

inline void appendXYZI(std::vector<uint8_t> & buf, float x, float y, float z, float intensity)
{
  const size_t pos = buf.size();
  buf.resize(pos + 16U);
  float vals[4] = {x, y, z, intensity};
  std::memcpy(buf.data() + pos, vals, 16U);
}

inline void finalizeXYZIMsg(
  sensor_msgs::msg::PointCloud2 & msg, const rclcpp::Time & stamp, const std::string & frame_id)
{
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.width = static_cast<uint32_t>(msg.data.size() / 16U);
  msg.row_step = static_cast<uint32_t>(msg.data.size());
}

}  // namespace

class VoxelClearanceNode : public rclcpp::Node
{
public:
  explicit VoxelClearanceNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("voxel_clearance", options)
  {
    declareAndLoadParameters();
    grid_.setParams(params_);
    pts_buf_.reserve(24576);
    cells_buf_.reserve(8192);
    mapping_cells_buf_.reserve(4096);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    pub_terrain_local_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "terrain_map", rclcpp::QoS(5).reliable());
    pub_terrain_ext_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "terrain_map_ext", rclcpp::QoS(5).reliable());
    pub_mapping_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "mapping_cloud", rclcpp::QoS(5).reliable());
    pub_wall_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "clearance_wall_cloud", rclcpp::QoS(5).reliable());
    pub_low_clearance_map_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "low_clearance_map", rclcpp::QoS(2).reliable());
    pub_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "clearance_markers", rclcpp::QoS(2).reliable());
    pub_dyn_markers_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "dynamic_prediction_markers", rclcpp::QoS(2).reliable());

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 5,
      std::bind(&VoxelClearanceNode::odomCallback, this, std::placeholders::_1));
    sub_scan_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, 5,
      std::bind(&VoxelClearanceNode::scanCallback, this, std::placeholders::_1));
    sub_lifter_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
      lifter_state_topic_, 10,
      std::bind(&VoxelClearanceNode::lifterStateCallback, this, std::placeholders::_1));
    if (!tunnel_mask_topic_.empty()) {
      // ROS 2 Humble forbids intra-process comms on TRANSIENT_LOCAL subscriptions; disable it
      // specifically on this latched static mask while keeping VOLATILE pointclouds zero-copy.
      rclcpp::SubscriptionOptions mask_sub_opts;
      mask_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      sub_tunnel_mask_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        tunnel_mask_topic_, rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mtx_);
          tunnel_mask_ = *msg;
          has_tunnel_mask_ =
            (tunnel_mask_.info.width > 0 && tunnel_mask_.info.height > 0 &&
             tunnel_mask_.info.resolution > 1e-6f);
          RCLCPP_INFO(
            get_logger(),
            "Received static tunnel_mask_map (%ux%u res=%.3fm frame=%s)",
            tunnel_mask_.info.width, tunnel_mask_.info.height,
            tunnel_mask_.info.resolution, tunnel_mask_.header.frame_id.c_str());
        },
        mask_sub_opts);
    }
    if (!prior_map_topic_.empty()) {
      rclcpp::SubscriptionOptions map_sub_opts;
      map_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
      sub_prior_map_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        prior_map_topic_, rclcpp::QoS(1).transient_local().reliable(),
        [this](const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(mtx_);
          buildPriorOpenFloorMaskLocked(*msg);
        },
        map_sub_opts);
    }

    for (const auto & topic : extra_cloud_topics_) {
      if (topic.empty()) {
        continue;
      }
      auto sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          this->extraCloudCallback(msg);
        });
      extra_subs_.push_back(sub);
      RCLCPP_INFO(get_logger(), "Subscribed extra LiDAR cloud topic: %s", topic.c_str());
    }

    dyn_param_handle_ = this->add_on_set_parameters_callback(
      std::bind(&VoxelClearanceNode::onParametersSet, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(publish_rate_hz_, 1.0));
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&VoxelClearanceNode::publishLoop, this));

    RCLCPP_INFO(
      get_logger(),
      "voxel_clearance started: xy_res=%.2fm z_res=%.2fm max_slope=%.1fdeg "
      "max_step=%.2fm project_output_z=%s extra_tag_mask=0x%02X extra_ext=(%.4f,%.4f,%.4f) max_rel_z=%.2f ceil_ign=%.2f",
      params_.xy_resolution, params_.z_resolution, params_.max_traversable_slope_deg,
      params_.max_step_height, project_output_z_ ? "true" : "false",
      static_cast<unsigned>(extra_cloud_tag_filter_mask_),
      extra_cloud_extrinsic_tf_.getOrigin().x(),
      extra_cloud_extrinsic_tf_.getOrigin().y(),
      extra_cloud_extrinsic_tf_.getOrigin().z(),
      params_.max_rel_z, params_.ceiling_ignore_rel_z);
  }

private:
  void declareAndLoadParameters()
  {
    odom_topic_ = declare_parameter<std::string>("odom_topic", "lidar_odometry");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "registered_scan");
    lifter_state_topic_ = declare_parameter<std::string>("lifter_state_topic", "lifter_state");
    tunnel_mask_topic_ = declare_parameter<std::string>("tunnel_mask_topic", "tunnel_mask_map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "");
    use_dynamic_lidar_tf_ = declare_parameter<bool>("use_dynamic_lidar_tf", true);
    extra_cloud_topics_ =
      declare_parameter<std::vector<std::string>>("extra_cloud_topics", std::vector<std::string>{});
    extra_cloud_min_rel_z_ = declare_parameter<double>("extra_cloud_min_rel_z", 0.14);
    extra_cloud_max_range_ = declare_parameter<double>("extra_cloud_max_range", 4.5);
    extra_cloud_sync_to_odom_ = declare_parameter<bool>("extra_cloud_sync_to_odom", true);
    extra_cloud_max_wait_sec_ = declare_parameter<double>("extra_cloud_max_wait_sec", 0.35);
    extra_cloud_stamp_offset_sec_ = declare_parameter<double>("extra_cloud_stamp_offset_sec", 0.0);
    extra_cloud_extrinsic_t_ = declare_parameter<std::vector<double>>(
      "extra_cloud_extrinsic_t", std::vector<double>{0.0, 0.0, 0.0});
    if (extra_cloud_extrinsic_t_.size() >= 3U) {
      extra_cloud_extrinsic_tf_ = tf2::Transform(
        tf2::Quaternion::getIdentity(),
        tf2::Vector3(
          extra_cloud_extrinsic_t_[0],
          extra_cloud_extrinsic_t_[1],
          extra_cloud_extrinsic_t_[2]));
    } else {
      extra_cloud_extrinsic_tf_.setIdentity();
    }
    const int64_t extra_tag_mask = std::clamp<int64_t>(
      declare_parameter<int>("extra_cloud_tag_filter_mask", 0), 0, 255);
    extra_cloud_tag_filter_mask_ = static_cast<uint8_t>(extra_tag_mask);

    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 10.0);
    low_clearance_map_rate_hz_ = declare_parameter<double>("low_clearance_map_rate_hz", 10.0);
    publish_free_cells_local_ = declare_parameter<bool>("publish_free_cells_local", false);
    publish_free_cells_ext_ = declare_parameter<bool>("publish_free_cells_ext", false);
    local_radius_ = declare_parameter<double>("local_radius", 5.0);
    ext_radius_ = declare_parameter<double>("ext_radius", 10.0);
    project_output_z_ = declare_parameter<bool>("project_output_z", true);
    output_projected_z_ = declare_parameter<double>("output_projected_z", 0.25);
    obstacle_intensity_ = declare_parameter<double>("obstacle_intensity", 1.0);
    free_intensity_ = declare_parameter<double>("free_intensity", 0.0);
    treat_low_clearance_as_obstacle_ =
      declare_parameter<bool>("treat_low_clearance_as_obstacle", true);
    freeze_during_lift_ = declare_parameter<bool>("freeze_during_lift", true);
    lifter_jam_timeout_sec_ = declare_parameter<double>("lifter_jam_timeout_sec", 6.0);
    lidar_z_offset_high_ = declare_parameter<double>("lidar_z_offset_high", 0.3003);
    lidar_z_offset_low_ = declare_parameter<double>("lidar_z_offset_low", 0.2181);
    lidar_z_offset_middle_ = declare_parameter<double>("lidar_z_offset_middle", 0.2422);
    current_lidar_z_offset_ = lidar_z_offset_high_;
    params_.lidar_z_offset_high = lidar_z_offset_high_;
    publish_markers_ = declare_parameter<bool>("publish_markers", true);
    log_classify_stats_ = declare_parameter<bool>("log_classify_stats", false);

    params_.xy_resolution = declare_parameter<double>("xy_resolution", params_.xy_resolution);
    params_.z_resolution = declare_parameter<double>("z_resolution", params_.z_resolution);
    params_.grid_radius = declare_parameter<double>("grid_radius", ext_radius_);
    params_.decay_time = declare_parameter<double>("decay_time", params_.decay_time);
    params_.single_hit_decay_time =
      declare_parameter<double>("single_hit_decay_time", params_.single_hit_decay_time);
    params_.transient_obstacle_decay_time = declare_parameter<double>(
      "transient_obstacle_decay_time", params_.transient_obstacle_decay_time);
    params_.transient_decay_max_range = declare_parameter<double>(
      "transient_decay_max_range", params_.transient_decay_max_range);
    params_.persistent_obstacle_hits = declare_parameter<int>(
      "persistent_obstacle_hits", params_.persistent_obstacle_hits);
    params_.z_shift_stale_grace_sec = declare_parameter<double>(
      "z_shift_stale_grace_sec", params_.z_shift_stale_grace_sec);
    params_.low_clearance_latch_time =
      declare_parameter<double>("low_clearance_latch_time", params_.low_clearance_latch_time);
    params_.mapping_max_range =
      declare_parameter<double>("mapping_max_range", params_.mapping_max_range);
    params_.mapping_wall_hold_sec =
      declare_parameter<double>("mapping_wall_hold_sec", params_.mapping_wall_hold_sec);
    params_.min_rel_z = declare_parameter<double>("min_rel_z", params_.min_rel_z);
    params_.max_rel_z = declare_parameter<double>("max_rel_z", params_.max_rel_z);
    params_.dis_ratio_z = declare_parameter<double>("dis_ratio_z", params_.dis_ratio_z);
    params_.ceiling_ignore_rel_z =
      declare_parameter<double>("ceiling_ignore_rel_z", params_.ceiling_ignore_rel_z);
    params_.self_filter_half_x =
      declare_parameter<double>("self_filter_half_x", params_.self_filter_half_x);
    params_.self_filter_half_y =
      declare_parameter<double>("self_filter_half_y", params_.self_filter_half_y);
    params_.self_filter_min_z =
      declare_parameter<double>("self_filter_min_z", params_.self_filter_min_z);
    params_.self_filter_max_z_margin =
      declare_parameter<double>("self_filter_max_z_margin", params_.self_filter_max_z_margin);
    params_.sensor_blind_radius =
      declare_parameter<double>("sensor_blind_radius", params_.sensor_blind_radius);
    sensor_blind_frames_ = declare_parameter<std::vector<std::string>>(
      "sensor_blind_frames", std::vector<std::string>{});
    sensor_blind_offsets_valid_.assign(sensor_blind_frames_.size(), false);
    sensor_blind_offsets_.assign(sensor_blind_frames_.size(), tf2::Vector3(0.0, 0.0, 0.0));
    params_.cluster_z_gap = declare_parameter<double>("cluster_z_gap", params_.cluster_z_gap);
    params_.max_ground_thickness =
      declare_parameter<double>("max_ground_thickness", params_.max_ground_thickness);
    params_.min_ground_points =
      declare_parameter<int>("min_ground_points", params_.min_ground_points);
    params_.min_overhead_points =
      declare_parameter<int>("min_overhead_points", params_.min_overhead_points);
    params_.max_traversable_slope_deg =
      declare_parameter<double>("max_traversable_slope_deg", params_.max_traversable_slope_deg);
    params_.max_step_height =
      declare_parameter<double>("max_step_height", params_.max_step_height);
    params_.despeckle_isolated_obstacles = declare_parameter<bool>(
      "despeckle_isolated_obstacles", params_.despeckle_isolated_obstacles);
    params_.despeckle_two_cell_open_islands = declare_parameter<bool>(
      "despeckle_two_cell_open_islands", params_.despeckle_two_cell_open_islands);
    params_.min_plane_fit_neighbors =
      declare_parameter<int>("min_plane_fit_neighbors", params_.min_plane_fit_neighbors);
    params_.min_obstacle_confirm_frames =
      declare_parameter<int>("min_obstacle_confirm_frames", params_.min_obstacle_confirm_frames);
    params_.require_distinct_scan_confirm = declare_parameter<bool>(
      "require_distinct_scan_confirm", params_.require_distinct_scan_confirm);
    params_.confirm_min_scan_dt = declare_parameter<double>(
      "confirm_min_scan_dt", params_.confirm_min_scan_dt);
    params_.robot_height_high =
      declare_parameter<double>("robot_height_high", params_.robot_height_high);
    params_.robot_height_low =
      declare_parameter<double>("robot_height_low", params_.robot_height_low);
    params_.clearance_margin_high =
      declare_parameter<double>("clearance_margin_high", params_.clearance_margin_high);
    params_.clearance_margin_low =
      declare_parameter<double>("clearance_margin_low", params_.clearance_margin_low);
    params_.max_suspended_overhead_range = declare_parameter<double>(
      "max_suspended_overhead_range", params_.max_suspended_overhead_range);
    params_.lidar_min_vert_angle_deg = declare_parameter<double>(
      "lidar_min_vert_angle_deg", params_.lidar_min_vert_angle_deg);
    params_.lidar_beam_pitch_step_deg = declare_parameter<double>(
      "lidar_beam_pitch_step_deg", params_.lidar_beam_pitch_step_deg);
    params_.extra_cloud_floor_cut_m = std::max(0.0, extra_cloud_min_rel_z_);
    params_.min_low_clearance_confirm_frames = declare_parameter<int>(
      "min_low_clearance_confirm_frames", params_.min_low_clearance_confirm_frames);
    params_.open_sky_clear_frames = declare_parameter<int>(
      "open_sky_clear_frames", params_.open_sky_clear_frames);
    params_.min_tall_obstacle_confirm_frames = declare_parameter<int>(
      "min_tall_obstacle_confirm_frames", params_.min_tall_obstacle_confirm_frames);
    params_.allow_floorless_header_guess = declare_parameter<bool>(
      "allow_floorless_header_guess", params_.allow_floorless_header_guess);
    params_.prior_open_floor_fast_dynamic = declare_parameter<bool>(
      "prior_open_floor_fast_dynamic", params_.prior_open_floor_fast_dynamic);
    params_.prior_open_floor_fast_confirm_frames = std::max(
      1, static_cast<int>(declare_parameter<int>(
        "prior_open_floor_fast_confirm_frames", params_.prior_open_floor_fast_confirm_frames)));

    prior_map_topic_ = declare_parameter<std::string>("prior_map_topic", "");
    prior_open_floor_margin_m_ =
      std::max(0.0, declare_parameter<double>("prior_open_floor_margin_m", 0.25));
    enable_dynamic_prediction_ = declare_parameter<bool>("enable_dynamic_prediction", false);
    log_dynamic_tracker_stats_ = declare_parameter<bool>("log_dynamic_tracker_stats", false);
    dyn_params_.cell_resolution_m = params_.xy_resolution;
    dyn_params_.max_track_range_m =
      declare_parameter<double>("dyn_max_track_range_m", dyn_params_.max_track_range_m);
    dyn_params_.min_predict_speed_mps =
      declare_parameter<double>("dyn_min_predict_speed_mps", dyn_params_.min_predict_speed_mps);
    dyn_params_.max_predict_speed_mps =
      declare_parameter<double>("dyn_max_predict_speed_mps", dyn_params_.max_predict_speed_mps);
    dyn_params_.predict_horizon_sec =
      declare_parameter<double>("dyn_predict_horizon_sec", dyn_params_.predict_horizon_sec);
    dyn_params_.max_predict_horizon_sec =
      declare_parameter<double>("dyn_max_predict_horizon_sec", dyn_params_.max_predict_horizon_sec);
    dyn_params_.max_predict_distance_m =
      declare_parameter<double>("dyn_max_predict_distance_m", dyn_params_.max_predict_distance_m);
    dyn_params_.ttc_max_sec =
      declare_parameter<double>("dyn_ttc_max_sec", dyn_params_.ttc_max_sec);
    dyn_params_.ttc_conflict_dist_m =
      declare_parameter<double>("dyn_ttc_conflict_dist_m", dyn_params_.ttc_conflict_dist_m);
    dyn_params_.min_soft_cost =
      declare_parameter<int>("dyn_min_soft_cost", dyn_params_.min_soft_cost);
    dyn_params_.max_soft_cost =
      declare_parameter<int>("dyn_max_soft_cost", dyn_params_.max_soft_cost);
    dyn_tracker_.setParams(dyn_params_);
  }

  void buildPriorOpenFloorMaskLocked(const nav_msgs::msg::OccupancyGrid & msg)
  {
    has_prior_open_floor_ = false;
    prior_open_floor_mask_.clear();
    prior_map_info_ = msg.info;
    prior_map_frame_ = msg.header.frame_id.empty() ? std::string("map") : msg.header.frame_id;
    const int w = static_cast<int>(msg.info.width);
    const int h = static_cast<int>(msg.info.height);
    if (w <= 0 || h <= 0 || msg.info.resolution <= 1e-6f ||
        msg.data.size() < static_cast<size_t>(w) * static_cast<size_t>(h))
    {
      return;
    }
    const int rad = std::max(
      0, static_cast<int>(std::ceil(prior_open_floor_margin_m_ / msg.info.resolution)));
    const size_t total = static_cast<size_t>(w) * static_cast<size_t>(h);
    std::vector<uint8_t> horiz(total, 0U);
    prior_open_floor_mask_.assign(total, 0U);
    for (int y = 0; y < h; ++y) {
      const size_t row = static_cast<size_t>(y) * static_cast<size_t>(w);
      int bad_count = 0;
      for (int x = 0; x <= std::min(w - 1, rad); ++x) {
        if (msg.data[row + static_cast<size_t>(x)] != 0) {
          ++bad_count;
        }
      }
      for (int x = 0; x < w; ++x) {
        if (bad_count == 0) {
          horiz[row + static_cast<size_t>(x)] = 1U;
        }
        const int leave = x - rad;
        const int enter = x + rad + 1;
        if (leave >= 0 && msg.data[row + static_cast<size_t>(leave)] != 0) {
          --bad_count;
        }
        if (enter < w && msg.data[row + static_cast<size_t>(enter)] != 0) {
          ++bad_count;
        }
      }
    }
    size_t open_cells = 0U;
    for (int x = 0; x < w; ++x) {
      int bad_count = 0;
      for (int y = 0; y <= std::min(h - 1, rad); ++y) {
        if (horiz[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] == 0U) {
          ++bad_count;
        }
      }
      for (int y = 0; y < h; ++y) {
        if (bad_count == 0) {
          prior_open_floor_mask_[static_cast<size_t>(y) * static_cast<size_t>(w) +
                                 static_cast<size_t>(x)] = 1U;
          ++open_cells;
        }
        const int leave = y - rad;
        const int enter = y + rad + 1;
        if (leave >= 0 &&
            horiz[static_cast<size_t>(leave) * static_cast<size_t>(w) +
                  static_cast<size_t>(x)] == 0U)
        {
          --bad_count;
        }
        if (enter < h &&
            horiz[static_cast<size_t>(enter) * static_cast<size_t>(w) +
                  static_cast<size_t>(x)] == 0U)
        {
          ++bad_count;
        }
      }
    }
    has_prior_open_floor_ = true;
    RCLCPP_INFO(
      get_logger(),
      "Received static prior_map (%dx%d res=%.3fm frame=%s): eroded open floor=%zu cells (margin=%.2fm)",
      w, h, msg.info.resolution, prior_map_frame_.c_str(), open_cells, prior_open_floor_margin_m_);
  }

  rcl_interfaces::msg::SetParametersResult onParametersSet(
    const std::vector<rclcpp::Parameter> & parameters)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    for (const auto & p : parameters) {
      const auto & name = p.get_name();
      if (name == "max_traversable_slope_deg") {
        params_.max_traversable_slope_deg = p.as_double();
      } else if (name == "max_ground_thickness") {
        params_.max_ground_thickness = p.as_double();
      } else if (name == "max_step_height") {
        params_.max_step_height = p.as_double();
      } else if (name == "ceiling_ignore_rel_z") {
        params_.ceiling_ignore_rel_z = p.as_double();
      } else if (name == "cluster_z_gap") {
        params_.cluster_z_gap = p.as_double();
      } else if (name == "decay_time") {
        params_.decay_time = p.as_double();
      } else if (name == "single_hit_decay_time") {
        params_.single_hit_decay_time = p.as_double();
      } else if (name == "transient_obstacle_decay_time") {
        params_.transient_obstacle_decay_time = p.as_double();
      } else if (name == "transient_decay_max_range") {
        params_.transient_decay_max_range = p.as_double();
      } else if (name == "persistent_obstacle_hits") {
        params_.persistent_obstacle_hits = static_cast<int>(p.as_int());
      } else if (name == "z_shift_stale_grace_sec") {
        params_.z_shift_stale_grace_sec = p.as_double();
      } else if (name == "mapping_max_range") {
        params_.mapping_max_range = p.as_double();
      } else if (name == "mapping_wall_hold_sec") {
        params_.mapping_wall_hold_sec = p.as_double();
      } else if (name == "open_sky_clear_frames") {
        params_.open_sky_clear_frames = static_cast<int>(p.as_int());
      } else if (name == "min_tall_obstacle_confirm_frames") {
        params_.min_tall_obstacle_confirm_frames = static_cast<int>(p.as_int());
      } else if (name == "despeckle_two_cell_open_islands") {
        params_.despeckle_two_cell_open_islands = p.as_bool();
      } else if (name == "require_distinct_scan_confirm") {
        params_.require_distinct_scan_confirm = p.as_bool();
      } else if (name == "confirm_min_scan_dt") {
        params_.confirm_min_scan_dt = p.as_double();
      } else if (name == "sensor_blind_radius") {
        params_.sensor_blind_radius = p.as_double();
      } else if (name == "robot_height_high") {
        params_.robot_height_high = p.as_double();
      } else if (name == "robot_height_low") {
        params_.robot_height_low = p.as_double();
      } else if (name == "clearance_margin_high") {
        params_.clearance_margin_high = p.as_double();
      } else if (name == "clearance_margin_low") {
        params_.clearance_margin_low = p.as_double();
      } else if (name == "treat_low_clearance_as_obstacle") {
        treat_low_clearance_as_obstacle_ = p.as_bool();
      } else if (name == "project_output_z") {
        project_output_z_ = p.as_bool();
      } else if (name == "output_projected_z") {
        output_projected_z_ = p.as_double();
      } else if (name == "log_classify_stats") {
        log_classify_stats_ = p.as_bool();
      } else if (name == "prior_open_floor_fast_dynamic") {
        params_.prior_open_floor_fast_dynamic = p.as_bool();
      } else if (name == "prior_open_floor_fast_confirm_frames") {
        params_.prior_open_floor_fast_confirm_frames = std::max(1, static_cast<int>(p.as_int()));
      } else if (name == "enable_dynamic_prediction") {
        enable_dynamic_prediction_ = p.as_bool();
        if (!enable_dynamic_prediction_) {
          dyn_tracker_.reset();
        }
      } else if (name == "log_dynamic_tracker_stats") {
        log_dynamic_tracker_stats_ = p.as_bool();
      } else if (name == "extra_cloud_tag_filter_mask") {
        extra_cloud_tag_filter_mask_ =
          static_cast<uint8_t>(std::clamp<int64_t>(p.as_int(), 0, 255));
      }
    }
    grid_.setParams(params_);

    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    return res;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    // Perform non-blocking TF lookups OUTSIDE mtx_ so TF lag never stalls scan/publish threads.
    bool got_t_l2b = false;
    tf2::Transform t_l2b_local = tf2::Transform::getIdentity();
    if (!lidar_frame_.empty() && !base_frame_.empty()) {
      try {
        geometry_msgs::msg::TransformStamped tf_l2b;
        if (tf_buffer_->canTransform(lidar_frame_, base_frame_, msg->header.stamp)) {
          tf_l2b = tf_buffer_->lookupTransform(lidar_frame_, base_frame_, msg->header.stamp);
          tf2::fromMsg(tf_l2b.transform, t_l2b_local);
          got_t_l2b = true;
        } else if (tf_buffer_->canTransform(lidar_frame_, base_frame_, tf2::TimePointZero)) {
          tf_l2b = tf_buffer_->lookupTransform(lidar_frame_, base_frame_, tf2::TimePointZero);
          tf2::fromMsg(tf_l2b.transform, t_l2b_local);
          got_t_l2b = true;
        }
      } catch (const tf2::TransformException &) {
        got_t_l2b = false;
      }
    }
    bool got_dyn_z = false;
    double dyn_lidar_z = 0.0;
    if (use_dynamic_lidar_tf_ && !lidar_frame_.empty()) {
      try {
        if (tf_buffer_->canTransform(base_frame_, lidar_frame_, tf2::TimePointZero)) {
          const auto tf =
            tf_buffer_->lookupTransform(base_frame_, lidar_frame_, tf2::TimePointZero);
          if (std::isfinite(tf.transform.translation.z)) {
            dyn_lidar_z = tf.transform.translation.z;
            got_dyn_z = true;
          }
        }
      } catch (const tf2::TransformException &) {
        got_dyn_z = false;
      }
    }

    std::lock_guard<std::mutex> lock(mtx_);
    tf2::fromMsg(msg->pose.pose, latest_lidar_odom_tf_);
    robot_x_ = msg->pose.pose.position.x;
    robot_y_ = msg->pose.pose.position.y;
    if (got_t_l2b) {
      latest_t_l2b_ = t_l2b_local;
      has_latest_t_l2b_ = true;
    }
    if (has_latest_t_l2b_) {
      // Center self-filter on chassis (base_footprint) instead of off-center LiDAR optical frame
      const tf2::Vector3 base_in_odom = (latest_lidar_odom_tf_ * latest_t_l2b_).getOrigin();
      if (std::isfinite(base_in_odom.x()) && std::isfinite(base_in_odom.y())) {
        robot_x_ = base_in_odom.x();
        robot_y_ = base_in_odom.y();
      }
    }
    if (got_dyn_z) {
      current_lidar_z_offset_ = dyn_lidar_z;
    }
    latest_lidar_odom_z_ = msg->pose.pose.position.z;
    const double base_z = computeGroundBaseZ(
      latest_lidar_odom_tf_, latest_t_l2b_, has_latest_t_l2b_, current_lidar_z_offset_);
    const double odom_t = rclcpp::Time(msg->header.stamp).seconds();
    if (has_vel_odom_pose_ && odom_t > 0.0) {
      if (odom_t < prev_vel_odom_stamp_ - 0.5) {
        robot_vx_ = 0.0;
        robot_vy_ = 0.0;
        prev_vel_odom_x_ = robot_x_;
        prev_vel_odom_y_ = robot_y_;
        prev_vel_odom_stamp_ = odom_t;
      } else {
        const double vdt = odom_t - prev_vel_odom_stamp_;
        if (vdt >= 0.005 && vdt <= 0.5) {
          double ivx = (robot_x_ - prev_vel_odom_x_) / vdt;
          double ivy = (robot_y_ - prev_vel_odom_y_) / vdt;
          const double ispd = std::hypot(ivx, ivy);
          if (ispd > 4.0 && ispd > 1e-6) {
            ivx *= 4.0 / ispd;
            ivy *= 4.0 / ispd;
          }
          robot_vx_ = 0.4 * ivx + 0.6 * robot_vx_;
          robot_vy_ = 0.4 * ivy + 0.6 * robot_vy_;
          prev_vel_odom_x_ = robot_x_;
          prev_vel_odom_y_ = robot_y_;
          prev_vel_odom_stamp_ = odom_t;
        } else if (vdt > 0.5) {
          robot_vx_ = 0.0;
          robot_vy_ = 0.0;
          prev_vel_odom_x_ = robot_x_;
          prev_vel_odom_y_ = robot_y_;
          prev_vel_odom_stamp_ = odom_t;
        }
      }
    } else if (odom_t > 0.0) {
      has_vel_odom_pose_ = true;
      prev_vel_odom_x_ = robot_x_;
      prev_vel_odom_y_ = robot_y_;
      prev_vel_odom_stamp_ = odom_t;
    }
    if (has_odom_ && !(freeze_during_lift_ && !lifter_transformable_)) {
      const double dbz = std::abs(base_z - latest_base_z_);
      const double cos_tilt = std::clamp(latest_lidar_odom_tf_.getBasis()[2][2], -1.0, 1.0);
      const double tilt_deg = std::acos(cos_tilt) * 180.0 / M_PI;
      bool flat_window_jump = false;
      if (tilt_deg < 4.0 && odom_t > 0.0) {
        if (!has_flat_z_ref_ || odom_t < flat_z_ref_stamp_ || (odom_t - flat_z_ref_stamp_) > 0.25) {
          has_flat_z_ref_ = true;
          flat_z_ref_base_z_ = base_z;
          flat_z_ref_stamp_ = odom_t;
        } else if (std::abs(base_z - flat_z_ref_base_z_) >= 0.09) {
          flat_window_jump = true;
          flat_z_ref_base_z_ = base_z;
          flat_z_ref_stamp_ = odom_t;
        }
      } else {
        has_flat_z_ref_ = false;
      }
      if (dbz >= 0.08 || (tilt_deg < 4.0 && dbz >= 0.06) || flat_window_jump) {
        const double epoch_sec =
          (last_scan_stamp_sec_ > 0.0) ? (last_scan_stamp_sec_ + 0.005) : odom_t;
        grid_.markZShiftEpoch(epoch_sec, true);
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "[Z_EPOCH] Abrupt non-lift base_z jump %.3f -> %.3f (dbz=%.3fm tilt=%.1fdeg flat_win=%d): purging stale floor bins",
          latest_base_z_, base_z, dbz, tilt_deg, flat_window_jump ? 1 : 0);
      }
    }
    latest_base_z_ = base_z;
    if (odom_t > 0.0) {
      if (latest_odom_stamp_sec_ > 0.0 && odom_t < latest_odom_stamp_sec_ - 1.0) {
        pending_extra_clouds_.clear();
        last_scan_stamp_sec_ = 0.0;
      }
      pushOdomPoseHistory(odom_pose_history_, {odom_t, latest_lidar_odom_tf_, base_z}, 80);
      latest_odom_stamp_sec_ =
        odom_pose_history_.empty() ? odom_t : odom_pose_history_.back().stamp_sec;
    }
    if (!(freeze_during_lift_ && !lifter_transformable_)) {
      grid_.updateRobotPose(robot_x_, robot_y_, base_z, current_lidar_z_offset_);
    }
    has_odom_ = true;
    drainPendingExtraCloudsLocked();
  }

  bool lookupInterpolatedLidarOdomLocked(
    double target_stamp_sec, tf2::Transform & out_tf, double & out_base_z) const
  {
    if (lookupInterpolatedPose(odom_pose_history_, target_stamp_sec, out_tf, out_base_z)) {
      return true;
    }
    out_tf = latest_lidar_odom_tf_;
    out_base_z = latest_base_z_;
    return has_odom_;
  }

  void lifterStateCallback(const std_msgs::msg::Int32MultiArray::ConstSharedPtr msg)
  {
    if (msg->data.size() < 2) {
      return;
    }
    std::lock_guard<std::mutex> lock(mtx_);
    const int pos = msg->data[0];           // 0=TOP, 1=BOTTOM, 2=MIDDLE
    if (pos < 0 || pos > 2) {
      return;
    }
    const bool was_transformable = lifter_transformable_;
    const double prev_offset = current_lidar_z_offset_;
    const bool first_msg = !has_received_lifter_state_;
    has_received_lifter_state_ = true;
    const bool transformable = (msg->data[1] != 0);
    lifter_transformable_ = transformable;
    lifter_pos_ = pos;

    const double now_sec = this->now().seconds();
    if (!transformable && pos == 0) {
      if (lifter_high_untransformable_since_sec_ < 0.0 ||
          now_sec < lifter_high_untransformable_since_sec_)
      {
        lifter_high_untransformable_since_sec_ = now_sec;
      }
    } else {
      lifter_high_untransformable_since_sec_ = -1.0;
    }

    if (freeze_during_lift_) {
      grid_.setFrozen(!transformable);
      if (!transformable) {
        if (first_msg) {
          if (pos == 1) {
            current_lidar_z_offset_ = lidar_z_offset_low_;
          } else if (pos == 2) {
            current_lidar_z_offset_ = lidar_z_offset_middle_;
          } else {
            current_lidar_z_offset_ = lidar_z_offset_high_;
          }
        }
        if (was_transformable && has_odom_) {
          pre_lift_base_z_ = latest_base_z_;
          has_pre_lift_base_z_ = true;
        }
        // Freeze grid pose & offset strictly at pre-lift values for the entire stroke:
        // lifter_pos_ stays at the starting state (e.g. 0=TOP) while lidar_odometry Z drops
        // by -9..19 cm, so recomputing base_z mid-stroke would falsely drop base_z and turn
        // surrounding flat floors into disconnected-slab obstacles!
        pending_extra_clouds_.clear();
        return;
      }
    }

    if (pos == 1) {
      current_lidar_z_offset_ = lidar_z_offset_low_;
    } else if (pos == 2) {
      current_lidar_z_offset_ = lidar_z_offset_middle_;
    } else if (pos == 0) {
      current_lidar_z_offset_ = lidar_z_offset_high_;
    }
    const bool offset_changed = std::abs(current_lidar_z_offset_ - prev_offset) > 0.01;
    if (has_odom_) {
      latest_base_z_ = computeGroundBaseZ(
        latest_lidar_odom_tf_, latest_t_l2b_, has_latest_t_l2b_, current_lidar_z_offset_);
      grid_.updateRobotPose(robot_x_, robot_y_, latest_base_z_, current_lidar_z_offset_);
    }
    if ((freeze_during_lift_ && !was_transformable && transformable) ||
        (has_odom_ && offset_changed))
    {
      pending_extra_clouds_.clear();
      const bool big_lift_z_shift =
        offset_changed ||
        (has_pre_lift_base_z_ && has_odom_ &&
         (std::abs(latest_base_z_ - pre_lift_base_z_) >= 0.06));
      const double epoch_sec =
        (last_scan_stamp_sec_ > 0.0) ? (last_scan_stamp_sec_ + 0.005) : now_sec;
      grid_.markZShiftEpoch(epoch_sec, big_lift_z_shift);
      has_pre_lift_base_z_ = false;
      has_flat_z_ref_ = false;
    }
  }

  void extractPointsLocked(
    const sensor_msgs::msg::PointCloud2 & cloud_msg,
    const tf2::Transform * opt_tf,
    double min_world_z,
    double max_r2,
    double ref_rx,
    double ref_ry,
    bool range_in_src_frame,
    uint8_t tag_filter_mask = 0U)
  {
    pts_buf_.clear();
    const size_t n_pts = static_cast<size_t>(cloud_msg.width) * static_cast<size_t>(cloud_msg.height);
    if (n_pts == 0) {
      return;
    }
    const bool use_range = (max_r2 < 1e17);
    const bool use_min_z = (min_world_z > -1e8);
    double r00 = 1.0, r01 = 0.0, r02 = 0.0, tx = 0.0;
    double r10 = 0.0, r11 = 1.0, r12 = 0.0, ty = 0.0;
    double r20 = 0.0, r21 = 0.0, r22 = 1.0, tz = 0.0;
    if (opt_tf) {
      const auto & b = opt_tf->getBasis();
      const auto & o = opt_tf->getOrigin();
      r00 = b[0][0]; r01 = b[0][1]; r02 = b[0][2]; tx = o.x();
      r10 = b[1][0]; r11 = b[1][1]; r12 = b[1][2]; ty = o.y();
      r20 = b[2][0]; r21 = b[2][1]; r22 = b[2][2]; tz = o.z();
    }

    uint32_t ox = 0, oy = 0, oz = 0, otag = 0;
    const bool use_tag_filter = (tag_filter_mask != 0U) && findUint8TagOffset(cloud_msg, otag);
    const size_t step = cloud_msg.point_step;
    if (findFloat32XYZOffsets(cloud_msg, ox, oy, oz) && cloud_msg.data.size() >= n_pts * step) {
      if (pts_buf_.capacity() < n_pts) {
        pts_buf_.reserve(n_pts);
      }
      const uint8_t * ptr = cloud_msg.data.data();
      for (size_t i = 0; i < n_pts; ++i, ptr += step) {
        if (use_tag_filter && ((ptr[otag] & tag_filter_mask) != 0U)) {
          continue;
        }
        float fx, fy, fz;
        std::memcpy(&fx, ptr + ox, sizeof(float));
        std::memcpy(&fy, ptr + oy, sizeof(float));
        std::memcpy(&fz, ptr + oz, sizeof(float));
        if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
          continue;
        }
        const double sx = static_cast<double>(fx);
        const double sy = static_cast<double>(fy);
        const double sz = static_cast<double>(fz);
        if (opt_tf) {
          if (use_range && range_in_src_frame && (sx * sx + sy * sy > max_r2)) {
            continue;
          }
          const double wz = r20 * sx + r21 * sy + r22 * sz + tz;
          if (use_min_z && wz < min_world_z) {
            continue;
          }
          const double wx = r00 * sx + r01 * sy + r02 * sz + tx;
          const double wy = r10 * sx + r11 * sy + r12 * sz + ty;
          if (use_range && !range_in_src_frame) {
            const double dx = wx - ref_rx;
            const double dy = wy - ref_ry;
            if (dx * dx + dy * dy > max_r2) {
              continue;
            }
          }
          pts_buf_.push_back({wx, wy, wz});
        } else {
          if (use_min_z && sz < min_world_z) {
            continue;
          }
          if (use_range) {
            const double dx = sx - ref_rx;
            const double dy = sy - ref_ry;
            if (dx * dx + dy * dy > max_r2) {
              continue;
            }
          }
          pts_buf_.push_back({sx, sy, sz});
        }
      }
      return;
    }

    // Rare fallback for non-float32 or big-endian PointCloud2
    pcl::PointCloud<pcl::PointXYZ> pcl_cloud;
    pcl::fromROSMsg(cloud_msg, pcl_cloud);
    pts_buf_.reserve(pcl_cloud.points.size());
    for (const auto & p : pcl_cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      double wx = p.x, wy = p.y, wz = p.z;
      if (opt_tf) {
        if (use_range && range_in_src_frame && (wx * wx + wy * wy > max_r2)) {
          continue;
        }
        const tf2::Vector3 po = (*opt_tf) * tf2::Vector3(wx, wy, wz);
        wx = po.x(); wy = po.y(); wz = po.z();
      }
      if (use_min_z && wz < min_world_z) {
        continue;
      }
      if (use_range && (!opt_tf || !range_in_src_frame)) {
        const double dx = wx - ref_rx;
        const double dy = wy - ref_ry;
        if (dx * dx + dy * dy > max_r2) {
          continue;
        }
      }
      pts_buf_.push_back({wx, wy, wz});
    }
  }

  void resolveSensorOriginsLocked(
    const tf2::Transform & pose_lidar_odom, std::vector<Point3D> & out)
  {
    out.clear();
    if (params_.sensor_blind_radius <= 0.0 || sensor_blind_frames_.empty()) {
      return;
    }
    out.reserve(sensor_blind_frames_.size());
    for (size_t i = 0; i < sensor_blind_frames_.size(); ++i) {
      const auto & frame = sensor_blind_frames_[i];
      if (frame.empty()) {
        continue;
      }
      if (!sensor_blind_offsets_valid_[i]) {
        if (!lidar_frame_.empty() && frame == lidar_frame_) {
          sensor_blind_offsets_[i] = tf2::Vector3(0.0, 0.0, 0.0);
          sensor_blind_offsets_valid_[i] = true;
        } else if (!lidar_frame_.empty()) {
          try {
            const auto tf = tf_buffer_->lookupTransform(
              lidar_frame_, frame, tf2::TimePointZero, tf2::durationFromSec(0.01));
            sensor_blind_offsets_[i] = tf2::Vector3(
              tf.transform.translation.x,
              tf.transform.translation.y,
              tf.transform.translation.z);
            sensor_blind_offsets_valid_[i] = true;
          } catch (const tf2::TransformException &) {
            continue;
          }
        } else {
          continue;
        }
      }
      const tf2::Vector3 p = pose_lidar_odom * sensor_blind_offsets_[i];
      out.push_back({p.x(), p.y(), p.z()});
    }
  }

  void insertPointCloudMsg(
    const sensor_msgs::msg::PointCloud2 & cloud_msg, bool update_output_stamp = true,
    double min_world_z = -1e9, const tf2::Transform * opt_tf = nullptr,
    uint8_t tag_filter_mask = 0U)
  {
    extractPointsLocked(cloud_msg, opt_tf, min_world_z, 1e18, 0.0, 0.0, false, tag_filter_mask);
    const double stamp_sec = rclcpp::Time(cloud_msg.header.stamp).seconds();
    if (params_.sensor_blind_radius > 0.0 && !sensor_blind_frames_.empty()) {
      tf2::Transform pose_tf = latest_lidar_odom_tf_;
      double base_z_tmp = latest_base_z_;
      lookupInterpolatedLidarOdomLocked(stamp_sec, pose_tf, base_z_tmp);
      resolveSensorOriginsLocked(pose_tf, sensor_origins_buf_);
      grid_.insertPoints(pts_buf_, stamp_sec, &sensor_origins_buf_);
    } else {
      grid_.insertPoints(pts_buf_, stamp_sec);
    }
    if (update_output_stamp || !has_cloud_) {
      last_cloud_stamp_ = cloud_msg.header.stamp;
      last_cloud_time_sec_ = stamp_sec;
    }
    has_cloud_ = true;
  }

  void scanCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!has_odom_) {
      return;
    }
    const double scan_t = rclcpp::Time(msg->header.stamp).seconds();
    if (msg->header.frame_id == odom_frame_ || msg->header.frame_id.empty()) {
      insertPointCloudMsg(*msg);
    } else {
      try {
        auto tf = tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, msg->header.stamp,
          rclcpp::Duration::from_seconds(0.1));
        tf2::Transform t_odom_from_src;
        tf2::fromMsg(tf.transform, t_odom_from_src);
        insertPointCloudMsg(*msg, true, -1e9, &t_odom_from_src);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Failed to transform scan to %s: %s",
          odom_frame_.c_str(), ex.what());
        return;
      }
    }
    if (scan_t > 0.0) {
      if (last_scan_stamp_sec_ > 0.0 && scan_t < last_scan_stamp_sec_ - 1.0) {
        last_scan_stamp_sec_ = scan_t;
        pending_extra_clouds_.clear();
      } else {
        last_scan_stamp_sec_ = std::max(last_scan_stamp_sec_, scan_t);
      }
    }
    drainPendingExtraCloudsLocked();
  }

  void drainPendingExtraCloudsLocked()
  {
    if (!has_odom_ || pending_extra_clouds_.empty()) {
      return;
    }
    if (freeze_during_lift_ && !lifter_transformable_) {
      pending_extra_clouds_.clear();
      return;
    }
    std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> remaining;
    while (!pending_extra_clouds_.empty()) {
      auto msg = pending_extra_clouds_.front();
      pending_extra_clouds_.pop_front();
      const double stamp_sec =
        rclcpp::Time(msg->header.stamp).seconds() + extra_cloud_stamp_offset_sec_;
      const auto decision = evaluateExtraCloudSync(
        stamp_sec, latest_odom_stamp_sec_, last_scan_stamp_sec_,
        extra_cloud_sync_to_odom_, extra_cloud_max_wait_sec_);
      if (decision == ExtraCloudSyncDecision::kProcessNow) {
        processExtraCloudLocked(msg);
      } else if (decision == ExtraCloudSyncDecision::kWaitForOdom) {
        remaining.push_back(std::move(msg));
      }
    }
    pending_extra_clouds_ = std::move(remaining);
  }

  void extraCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!has_odom_ || (freeze_during_lift_ && !lifter_transformable_)) {
      return;
    }
    if (!lidar_frame_.empty() && msg->header.frame_id == lidar_frame_) {
      const double stamp_sec =
        rclcpp::Time(msg->header.stamp).seconds() + extra_cloud_stamp_offset_sec_;
      const auto decision = evaluateExtraCloudSync(
        stamp_sec, latest_odom_stamp_sec_, last_scan_stamp_sec_,
        extra_cloud_sync_to_odom_, extra_cloud_max_wait_sec_);
      if (decision == ExtraCloudSyncDecision::kWaitForOdom) {
        pending_extra_clouds_.push_back(msg);
        while (pending_extra_clouds_.size() > 6) {
          pending_extra_clouds_.pop_front();
        }
        return;
      }
      if (decision == ExtraCloudSyncDecision::kDropStale) {
        return;
      }
    }
    processExtraCloudLocked(msg);
  }

  void processExtraCloudLocked(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
  {
    // Keep motion-compensated registered_scan as the sole floor & far-field authority so
    // uncompensated high-density extra clouds (e.g. velodyne_points) ONLY enrich near-field
    // walls, low curbs & doorway headers (<= extra_cloud_max_range_) without smearing 6-10m walls
    // or injecting multi-elevation highland floor noise into /map!
    const double stamp_sec =
      rclcpp::Time(msg->header.stamp).seconds() + extra_cloud_stamp_offset_sec_;
    tf2::Transform pose_tf = latest_lidar_odom_tf_;
    double base_z_at_stamp = latest_base_z_;
    if (!lidar_frame_.empty() && msg->header.frame_id == lidar_frame_ && extra_cloud_sync_to_odom_) {
      if (!lookupValidatedPose(odom_pose_history_, stamp_sec, pose_tf, base_z_at_stamp)) {
        // Dropped Point-LIO odometry frame across a large time/tilt gap: skip projecting this
        // raw uncompensated cloud rather than smearing tilted floor points into r <= 4 m.
        return;
      }
    } else {
      lookupInterpolatedLidarOdomLocked(stamp_sec, pose_tf, base_z_at_stamp);
    }
    const double min_world_z = base_z_at_stamp + extra_cloud_min_rel_z_;
    const double max_r2 = (extra_cloud_max_range_ > 0.0)
      ? (extra_cloud_max_range_ * extra_cloud_max_range_)
      : 1e18;
    if (msg->header.frame_id == odom_frame_) {
      extractPointsLocked(
        *msg, nullptr, min_world_z, max_r2,
        pose_tf.getOrigin().x(), pose_tf.getOrigin().y(), false, extra_cloud_tag_filter_mask_);
      resolveSensorOriginsLocked(pose_tf, sensor_origins_buf_);
      grid_.insertPoints(pts_buf_, stamp_sec, &sensor_origins_buf_);
      if (!has_cloud_) {
        last_cloud_stamp_ = msg->header.stamp;
        last_cloud_time_sec_ = stamp_sec;
        has_cloud_ = true;
      }
      return;
    }
    if (!lidar_frame_.empty() && msg->header.frame_id == lidar_frame_) {
      // Transform directly with timestamp-interpolated 3D Point-LIO lidar_odometry composed with
      // IMU->LiDAR extrinsic_T so extra_cloud aligns identically with registered_scan (0.000 m),
      // while leaving latest_lidar_odom_tf_ / base_z calibration untouched.
      const tf2::Transform cloud_pose_tf = pose_tf * extra_cloud_extrinsic_tf_;
      extractPointsLocked(
        *msg, &cloud_pose_tf, min_world_z, max_r2, 0.0, 0.0, true, extra_cloud_tag_filter_mask_);
      resolveSensorOriginsLocked(cloud_pose_tf, sensor_origins_buf_);
      grid_.insertPoints(pts_buf_, stamp_sec, &sensor_origins_buf_);
      if (!has_cloud_) {
        last_cloud_stamp_ = msg->header.stamp;
        last_cloud_time_sec_ = stamp_sec;
        has_cloud_ = true;
      }
      return;
    }
    try {
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, msg->header.stamp,
          rclcpp::Duration::from_seconds(0.05));
      } catch (const tf2::ExtrapolationException &) {
        tf = tf_buffer_->lookupTransform(
          odom_frame_, msg->header.frame_id, tf2::TimePointZero,
          tf2::durationFromSec(0.05));
      }
      tf2::Transform t_odom_from_src;
      tf2::fromMsg(tf.transform, t_odom_from_src);
      insertPointCloudMsg(*msg, false, min_world_z, &t_odom_from_src, extra_cloud_tag_filter_mask_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Failed to transform extra cloud (%s) to %s: %s",
        msg->header.frame_id.c_str(), odom_frame_.c_str(), ex.what());
    }
  }

  void publishLoop()
  {
    rclcpp::Time stamp;
    double now_sec = 0.0;
    double robot_x = 0.0;
    double robot_y = 0.0;
    int center_ix = 0;
    int center_iy = 0;
    int grid_width = 0;
    int half_width = 0;
    double xy_res = 0.1;
    double h_req_mid = 0.274;
    bool treat_low_as_obs = true;

    int min_confirm = 1;
    int cycle_count = 0;
    const bool want_mapping = (pub_mapping_cloud_->get_subscription_count() > 0);

    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (!has_odom_ || !has_cloud_) {
        return;
      }
      now_sec = last_cloud_time_sec_;
      std::function<bool(double, double)> mask_query;
      if (has_tunnel_mask_) {
        const std::string mask_frame =
          tunnel_mask_.header.frame_id.empty() ? std::string("map") : tunnel_mask_.header.frame_id;
        tf2::Transform tf_mask_from_odom = tf2::Transform::getIdentity();
        bool tf_ok = (mask_frame == odom_frame_);
        if (!tf_ok) {
          try {
            if (tf_buffer_->canTransform(mask_frame, odom_frame_, tf2::TimePointZero)) {
              auto tf_msg =
                tf_buffer_->lookupTransform(mask_frame, odom_frame_, tf2::TimePointZero);
              tf2::fromMsg(tf_msg.transform, tf_mask_from_odom);
              tf_ok = true;
            }
          } catch (const tf2::TransformException &) {
            tf_ok = false;
          }
        }
        if (tf_ok) {
          const auto & info = tunnel_mask_.info;
          const double inv_m_res = 1.0 / static_cast<double>(info.resolution);
          const auto & b = tf_mask_from_odom.getBasis();
          const auto & o = tf_mask_from_odom.getOrigin();
          const double a00 = b[0][0] * inv_m_res;
          const double a01 = b[0][1] * inv_m_res;
          const double t0 = (o.x() - info.origin.position.x) * inv_m_res;
          const double a10 = b[1][0] * inv_m_res;
          const double a11 = b[1][1] * inv_m_res;
          const double t1 = (o.y() - info.origin.position.y) * inv_m_res;
          const int m_w = static_cast<int>(info.width);
          const int m_h = static_cast<int>(info.height);
          const int8_t * m_data = tunnel_mask_.data.data();
          mask_query = [a00, a01, t0, a10, a11, t1, m_w, m_h, m_data](
            double ox, double oy) -> bool {
            const int gx = static_cast<int>(std::floor(a00 * ox + a01 * oy + t0));
            const int gy = static_cast<int>(std::floor(a10 * ox + a11 * oy + t1));
            if (gx < 0 || gx >= m_w || gy < 0 || gy >= m_h) {
              return false;
            }
            return m_data[static_cast<size_t>(gy * m_w + gx)] >= 50;
          };
        }
      }
      std::function<bool(double, double)> prior_open_floor_query;
      if (has_prior_open_floor_) {
        tf2::Transform tf_pf_from_odom = tf2::Transform::getIdentity();
        bool tf_ok = (prior_map_frame_ == odom_frame_);
        if (!tf_ok) {
          try {
            if (tf_buffer_->canTransform(prior_map_frame_, odom_frame_, tf2::TimePointZero)) {
              auto tf_msg =
                tf_buffer_->lookupTransform(prior_map_frame_, odom_frame_, tf2::TimePointZero);
              tf2::fromMsg(tf_msg.transform, tf_pf_from_odom);
              tf_ok = true;
            }
          } catch (const tf2::TransformException &) {
            tf_ok = false;
          }
        }
        if (tf_ok) {
          const auto & info = prior_map_info_;
          const double inv_p_res = 1.0 / static_cast<double>(info.resolution);
          const auto & b = tf_pf_from_odom.getBasis();
          const auto & o = tf_pf_from_odom.getOrigin();
          const double a00 = b[0][0] * inv_p_res;
          const double a01 = b[0][1] * inv_p_res;
          const double t0 = (o.x() - info.origin.position.x) * inv_p_res;
          const double a10 = b[1][0] * inv_p_res;
          const double a11 = b[1][1] * inv_p_res;
          const double t1 = (o.y() - info.origin.position.y) * inv_p_res;
          const int p_w = static_cast<int>(info.width);
          const int p_h = static_cast<int>(info.height);
          const uint8_t * pf_data = prior_open_floor_mask_.data();
          prior_open_floor_query = [a00, a01, t0, a10, a11, t1, p_w, p_h, pf_data](
            double ox, double oy) -> bool {
            const int gx = static_cast<int>(std::floor(a00 * ox + a01 * oy + t0));
            const int gy = static_cast<int>(std::floor(a10 * ox + a11 * oy + t1));
            if (gx < 0 || gx >= p_w || gy < 0 || gy >= p_h) {
              return false;
            }
            return pf_data[static_cast<size_t>(gy * p_w + gx)] != 0U;
          };
        }
      }
      grid_.classify(now_sec, mask_query, want_mapping, prior_open_floor_query);
      ++classify_cycles_;
      cycle_count = classify_cycles_;
      min_confirm = std::max(1, grid_.params().min_obstacle_confirm_frames);
      cells_buf_.assign(grid_.classifiedCells().begin(), grid_.classifiedCells().end());
      if (enable_dynamic_prediction_ && prior_open_floor_query) {
        auto soft_allowed_query = [&](double ox, double oy) -> bool {
          return prior_open_floor_query(ox, oy) && !(mask_query && mask_query(ox, oy));
        };
        dyn_tracker_.update(
          now_sec, robot_x_, robot_y_, robot_vx_, robot_vy_, cells_buf_, soft_allowed_query);
        dyn_tracks_buf_.assign(dyn_tracker_.tracks().begin(), dyn_tracker_.tracks().end());
        dyn_soft_cells_buf_.assign(
          dyn_tracker_.softCells().begin(), dyn_tracker_.softCells().end());
        if (log_dynamic_tracker_stats_) {
          const auto & ds = dyn_tracker_.lastStats();
          const bool dyn_active = (ds.cand_cells > 0U || ds.active_tracks > 0U);
          const double min_log_dt = dyn_active ? 1.0 : 5.0;
          if ((!logged_first_dyn_pred_ && ds.predicted_tracks > 0U) ||
              (now_sec - last_dyn_log_sec_) >= min_log_dt || now_sec < last_dyn_log_sec_ - 0.5)
          {
            logged_first_dyn_pred_ = logged_first_dyn_pred_ || (ds.predicted_tracks > 0U);
            last_dyn_log_sec_ = now_sec;
            RCLCPP_INFO(
              get_logger(),
              "[DYN_TRK] t=%.2f cand=%zu raw=%zu rej_m=%zu tracks=%zu pred=%zu sup=%zu soft=%zu "
              "rej(sz=%zu sp=%zu res=%zu db=%zu) max_v=%.2f",
              now_sec, ds.cand_cells, ds.raw_clusters, ds.rejected_merged, ds.active_tracks,
              ds.predicted_tracks, ds.suppressed_receding, ds.emitted_soft_cells,
              ds.rejected_size_jump, ds.rejected_speed_jump, ds.rejected_ols_res,
              ds.rejected_deadband, ds.max_track_speed_mps);
          }
        }
      } else {
        dyn_tracks_buf_.clear();
        dyn_soft_cells_buf_.clear();
      }
      // Belt-and-suspenders: never emit unmasked LOW_CLEARANCE on top of a genuinely moving
      // dynamic track (e.g., overhanging turret/barrel of a moving enemy robot). Stationary
      // tracks (`!prediction_valid && speed < 0.25`) are ignored so unmapped static tunnel side
      // walls inside SLAM-built prior maps never suppress the real tunnel opening beside them.
      lc_dyn_suppressed_buf_.clear();
      if (!dyn_tracks_buf_.empty()) {
        constexpr double kDynLcSuppressR2 = 0.60 * 0.60;
        constexpr double kDynLcMinMovingSpeedMps = 0.25;
        for (size_t ci = 0; ci < cells_buf_.size(); ++ci) {
          const auto & c = cells_buf_[ci];
          if (c.classification != CellClass::LOW_CLEARANCE) {
            continue;
          }
          if (mask_query && mask_query(c.x, c.y)) {
            continue;
          }
          bool near_track = false;
          for (const auto & tr : dyn_tracks_buf_) {
            if (!tr.prediction_valid && tr.speed < kDynLcMinMovingSpeedMps) {
              continue;
            }
            const double dx = c.x - tr.x;
            const double dy = c.y - tr.y;
            if ((dx * dx + dy * dy) <= kDynLcSuppressR2) {
              near_track = true;
              break;
            }
          }
          if (near_track) {
            if (lc_dyn_suppressed_buf_.empty()) {
              lc_dyn_suppressed_buf_.assign(cells_buf_.size(), 0U);
            }
            lc_dyn_suppressed_buf_[ci] = 1U;
          }
        }
      }
      if (want_mapping) {
        mapping_cells_buf_.assign(grid_.mappingCells().begin(), grid_.mappingCells().end());
      } else {
        mapping_cells_buf_.clear();
      }
      stamp = last_cloud_stamp_;
      robot_x = robot_x_;
      robot_y = robot_y_;
      center_ix = grid_.centerIx();
      center_iy = grid_.centerIy();
      grid_width = grid_.gridWidth();
      half_width = grid_.halfWidth();
      xy_res = grid_.params().xy_resolution;
      h_req_mid = grid_.params().robot_height_high - 0.056;
      // Escalate LOW_CLEARANCE to obstacle if explicitly configured OR if lifter has been
      // continuously stuck untransformable in HIGH past lifter_jam_timeout_sec_ (never during a
      // normal 0.75..1.5 s lowering stroke!).
      const double clk_now_sec = this->now().seconds();
      const bool lifter_jammed_high =
        !lifter_transformable_ && lifter_pos_ == 0 &&
        lifter_high_untransformable_since_sec_ >= 0.0 &&
        (clk_now_sec - lifter_high_untransformable_since_sec_) >= lifter_jam_timeout_sec_;
      treat_low_as_obs = treat_low_clearance_as_obstacle_ || lifter_jammed_high;
      if (log_classify_stats_) {
        const auto & st = grid_.lastStats();
        RCLCPP_INFO(
          get_logger(),
          "[STATS] t=%.2f base_z=%.3f lio_z=%.3f loff=%.4f pos=%d xfm=%d frz=%d low2obs=%d | "
          "hard=%zu(n=%zu,f=%zu) thick=%zu st_live=%zu st_mem=%zu slab=%zu slp=%zu ovhL=%zu ovhF=%zu lc=%zu free=%zu",
          now_sec, latest_base_z_, latest_lidar_odom_z_, current_lidar_z_offset_,
          lifter_pos_, lifter_transformable_ ? 1 : 0, grid_.isFrozen() ? 1 : 0,
          treat_low_as_obs ? 1 : 0,
          st.total_hard, st.near_hard, st.far_hard,
          st.hard_thick, st.hard_step_live, st.hard_step_mem, st.hard_elev_slab,
          st.hard_slope, st.hard_overhead_low, st.hard_far_overhead,
          st.low_clearance, st.free_cells);
      }
    }

    // Wait for temporal-confirmation warmup so slam_toolbox's initial stationary scan
    // already contains real confirmed walls instead of an empty all-inf scan (0x0 /map).
    if (cycle_count < min_confirm) {
      return;
    }

    const auto & cells = cells_buf_;
    const bool want_local = (pub_terrain_local_->get_subscription_count() > 0);
    const bool want_ext = (pub_terrain_ext_->get_subscription_count() > 0);
    const bool want_wall = (pub_wall_cloud_->get_subscription_count() > 0);
    const bool want_lc_map = (pub_low_clearance_map_->get_subscription_count() > 0);
    const bool want_markers = publish_markers_ && (pub_markers_->get_subscription_count() > 0);
    const bool want_dyn_markers =
      publish_markers_ && enable_dynamic_prediction_ &&
      (pub_dyn_markers_->get_subscription_count() > 0);

    sensor_msgs::msg::PointCloud2::UniquePtr local_msg;
    sensor_msgs::msg::PointCloud2::UniquePtr ext_msg;
    sensor_msgs::msg::PointCloud2::UniquePtr wall_msg;
    if (want_local) {
      local_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      initXYZIHeader(*local_msg);
      local_msg->data.reserve(
        publish_free_cells_local_ ? (cells.size() * 16U) : ((cells.size() / 4U + 32U) * 16U));
    }
    if (want_ext) {
      ext_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      initXYZIHeader(*ext_msg);
      ext_msg->data.reserve(
        publish_free_cells_ext_ ? (cells.size() * 24U) : ((cells.size() / 3U + 64U) * 16U));
    }
    if (want_wall) {
      wall_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      initXYZIHeader(*wall_msg);
      wall_msg->data.reserve((cells.size() / 4U + 16U) * 16U);
    }

    const double local_r_sq = local_radius_ * local_radius_;
    const double ext_r_sq = ext_radius_ * ext_radius_;
    const float proj_z_f = static_cast<float>(output_projected_z_);
    const float obs_int_f = static_cast<float>(obstacle_intensity_);
    const float free_int_f = static_cast<float>(free_intensity_);
    const double sub = 0.25 * xy_res;
    const bool expand_2x2 = (xy_res >= 0.08);
    static constexpr double kOff[4][2] = {{-1, -1}, {-1, 1}, {1, -1}, {1, 1}};
    size_t ext_obstacle_count = 0;
    size_t lc_cell_count = 0;

    if (!published_first_obstacles_ || want_local || want_ext || want_wall || want_lc_map) {
      for (size_t ci = 0; ci < cells.size(); ++ci) {
        const auto & c = cells[ci];
        const bool lc_suppressed =
          (ci < lc_dyn_suppressed_buf_.size() && lc_dyn_suppressed_buf_[ci] != 0U);
        if (c.classification == CellClass::LOW_CLEARANCE && !lc_suppressed) {
          ++lc_cell_count;
        }
        const double dx = c.x - robot_x;
        const double dy = c.y - robot_y;
        const double r_sq = dx * dx + dy * dy;
        if (r_sq > ext_r_sq) {
          continue;
        }

        const bool is_obstacle =
          (c.classification == CellClass::HARD_OBSTACLE) ||
          (c.classification == CellClass::LOW_CLEARANCE && (treat_low_as_obs || lc_suppressed));
        const bool is_passable_low_clearance =
          (!treat_low_as_obs && !lc_suppressed && c.classification == CellClass::LOW_CLEARANCE);
        if (is_obstacle) {
          ++ext_obstacle_count;
        }

        if (want_ext || (want_local && r_sq <= local_r_sq)) {
          const float pz = project_output_z_ ? proj_z_f : static_cast<float>(c.surface_z);
          const float pint = is_obstacle ? obs_int_f : (is_passable_low_clearance ? -1.0F : free_int_f);
          const bool in_local = want_local && (r_sq <= local_r_sq);

          if ((is_obstacle || is_passable_low_clearance) && expand_2x2) {
            // Fill 2x2 sub-cell footprint (+/- 0.25*xy_res) matching the 0.05 m SLAM/costmap grid so
            // pointcloud_to_laserscan rays never bleed through 0.10 m voxel gaps, walls stay crisp,
            // and confirmed LOW_CLEARANCE cells carve out stale static-map pixels across the full voxel!
            for (const auto & o : kOff) {
              const float px = static_cast<float>(c.x + o[0] * sub);
              const float py = static_cast<float>(c.y + o[1] * sub);
              if (want_ext) {
                appendXYZI(ext_msg->data, px, py, pz, pint);
              }
              if (in_local) {
                appendXYZI(local_msg->data, px, py, pz, pint);
              }
            }
          } else if (is_obstacle || is_passable_low_clearance) {
            const float px = static_cast<float>(c.x);
            const float py = static_cast<float>(c.y);
            if (want_ext) {
              appendXYZI(ext_msg->data, px, py, pz, pint);
            }
            if (in_local) {
              appendXYZI(local_msg->data, px, py, pz, pint);
            }
          } else {
            // Plain FREE ground cells (intensity == 0.0) are immediately rejected by
            // IntensityVoxelLayer & pointcloud_to_laserscan; omit them unless explicitly enabled
            // (e.g. loop_closure_3d) to slash terrain_map payload and costmap iteration by ~80%.
            const float px = static_cast<float>(c.x);
            const float py = static_cast<float>(c.y);
            if (want_ext && publish_free_cells_ext_) {
              appendXYZI(ext_msg->data, px, py, pz, pint);
            }
            if (in_local && publish_free_cells_local_) {
              appendXYZI(local_msg->data, px, py, pz, pint);
            }
          }
        }

        // Ground-free, ramp-free, overhead-free wall/curb cloud for tunnel_align
        // (intensity 2.0 = fresh live hit <= 0.40s for front_blocked; 1.0 = decaying wall support).
        if (want_wall && c.classification == CellClass::HARD_OBSTACLE && r_sq <= 36.0) {
          appendXYZI(
            wall_msg->data, static_cast<float>(c.x), static_cast<float>(c.y), proj_z_f,
            c.is_live ? 2.0F : 1.0F);
        }
      }
    }

    // Never feed slam_toolbox an all-free/empty initial scan (0 obstacles -> all-inf LaserScan ->
    // 0x0 malformed /map stuck forever while stationary!). Hold back initial publish until real
    // walls are confirmed (>= 10 obstacle cells, or after 50 warmup cycles in an open void).
    if (!published_first_obstacles_) {
      if (ext_obstacle_count < 10 && mapping_cells_buf_.size() < 10 &&
          cycle_count < min_confirm + 50)
      {
        return;
      }
      published_first_obstacles_ = true;
    }

    if (want_local && local_msg) {
      if (!dyn_soft_cells_buf_.empty()) {
        for (const auto & sc : dyn_soft_cells_buf_) {
          const double dx = sc.x - robot_x;
          const double dy = sc.y - robot_y;
          if ((dx * dx + dy * dy) > local_r_sq) {
            continue;
          }
          const float pint = static_cast<float>(sc.cost);
          const float pz = project_output_z_ ? proj_z_f : 0.25F;
          if (expand_2x2) {
            for (const auto & o : kOff) {
              appendXYZI(
                local_msg->data, static_cast<float>(sc.x + o[0] * sub),
                static_cast<float>(sc.y + o[1] * sub), pz, pint);
            }
          } else {
            appendXYZI(
              local_msg->data, static_cast<float>(sc.x), static_cast<float>(sc.y), pz, pint);
          }
        }
      }
      finalizeXYZIMsg(*local_msg, stamp, odom_frame_);
      pub_terrain_local_->publish(std::move(local_msg));
    }

    if (want_ext && ext_msg) {
      if (!dyn_soft_cells_buf_.empty()) {
        for (const auto & sc : dyn_soft_cells_buf_) {
          const double dx = sc.x - robot_x;
          const double dy = sc.y - robot_y;
          if ((dx * dx + dy * dy) > ext_r_sq) {
            continue;
          }
          const float pint = static_cast<float>(sc.cost);
          const float pz = project_output_z_ ? proj_z_f : 0.25F;
          if (expand_2x2) {
            for (const auto & o : kOff) {
              appendXYZI(
                ext_msg->data, static_cast<float>(sc.x + o[0] * sub),
                static_cast<float>(sc.y + o[1] * sub), pz, pint);
            }
          } else {
            appendXYZI(
              ext_msg->data, static_cast<float>(sc.x), static_cast<float>(sc.y), pz, pint);
          }
        }
      }
      finalizeXYZIMsg(*ext_msg, stamp, odom_frame_);
      pub_terrain_ext_->publish(std::move(ext_msg));
    }

    if (want_mapping) {
      auto mapping_msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
      initXYZIHeader(*mapping_msg);
      mapping_msg->data.reserve(
        (mapping_cells_buf_.size() * (expand_2x2 ? 4U : 1U) + 16U) * 16U);
      for (const auto & mc : mapping_cells_buf_) {
        const float pz = project_output_z_ ? proj_z_f : static_cast<float>(mc.surface_z);
        if (expand_2x2) {
          for (const auto & o : kOff) {
            appendXYZI(
              mapping_msg->data,
              static_cast<float>(mc.x + o[0] * sub),
              static_cast<float>(mc.y + o[1] * sub),
              pz, obs_int_f);
          }
        } else {
          appendXYZI(
            mapping_msg->data, static_cast<float>(mc.x), static_cast<float>(mc.y), pz, obs_int_f);
        }
      }
      finalizeXYZIMsg(*mapping_msg, stamp, odom_frame_);
      pub_mapping_cloud_->publish(std::move(mapping_msg));
    }

    if (want_wall && wall_msg) {
      finalizeXYZIMsg(*wall_msg, stamp, odom_frame_);
      pub_wall_cloud_->publish(std::move(wall_msg));
    }

    // Publish 2D low_clearance_map OccupancyGrid (throttled to low_clearance_map_rate_hz_,
    // but flushed immediately whenever LOW_CLEARANCE cell count changes so tunnel detection has 0 lag).
    if (want_lc_map) {
      const double lc_min_period =
        (low_clearance_map_rate_hz_ > 0.0) ? (1.0 / low_clearance_map_rate_hz_) : 0.0;
      const bool lc_changed = (!has_published_lc_map_) || (lc_cell_count != last_lc_cell_count_);
      const bool lc_due = (lc_min_period <= 0.0) || ((now_sec - last_lc_pub_sec_) >= lc_min_period);
      if (lc_changed || lc_due) {
        auto lc_map = std::make_unique<nav_msgs::msg::OccupancyGrid>();
        lc_map->header.stamp = stamp;
        lc_map->header.frame_id = odom_frame_;
        lc_map->info.resolution = static_cast<float>(xy_res);
        lc_map->info.width = static_cast<uint32_t>(grid_width);
        lc_map->info.height = static_cast<uint32_t>(grid_width);
        const int min_ix = center_ix - half_width;
        const int min_iy = center_iy - half_width;
        lc_map->info.origin.position.x = static_cast<double>(min_ix) * xy_res;
        lc_map->info.origin.position.y = static_cast<double>(min_iy) * xy_res;
        lc_map->info.origin.position.z = 0.0;
        lc_map->info.origin.orientation.w = 1.0;
        const size_t map_cells = static_cast<size_t>(grid_width * grid_width);
        lc_map->data.assign(map_cells, static_cast<int8_t>(-1));

        for (size_t ci = 0; ci < cells.size(); ++ci) {
          const auto & c = cells[ci];
          const int gx = c.world_ix - min_ix;
          const int gy = c.world_iy - min_iy;
          if (gx < 0 || gx >= grid_width || gy < 0 || gy >= grid_width) {
            continue;
          }
          const bool lc_suppressed =
            (ci < lc_dyn_suppressed_buf_.size() && lc_dyn_suppressed_buf_[ci] != 0U);
          const size_t idx = static_cast<size_t>(gy * grid_width + gx);
          if (c.classification == CellClass::LOW_CLEARANCE && !lc_suppressed) {
            // Two-tier clearance encoding (both >= 50 for full backwards compatibility):
            //  60  = medium-low (>= 0.274 m in sim, matching MIDDLE height ~0.264 m + 10 mm margin)
            //  100 = ultra-low (< 0.274 m in sim, requires full BOTTOM posture).
            lc_map->data[idx] = (c.clearance_m >= h_req_mid) ? 60 : 100;
          } else {
            lc_map->data[idx] = 0;
          }
        }
        pub_low_clearance_map_->publish(std::move(lc_map));
        has_published_lc_map_ = true;
        last_lc_cell_count_ = lc_cell_count;
        last_lc_pub_sec_ = now_sec;
      }
    }

    // Publish true-3D color-coded RViz markers when subscribed
    if (want_markers) {
      publishMarkers(cells, stamp, xy_res);
    }
    if (want_dyn_markers) {
      publishDynamicMarkers(stamp, xy_res);
    }
  }

  void publishMarkers(
    const std::vector<ClassifiedCell> & cells, const rclcpp::Time & stamp, double xy_res)
  {
    auto makeCubeList = [&](int id, const char * ns, float r, float g, float b, float z_scale) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = odom_frame_;
      m.ns = ns;
      m.id = id;
      m.type = visualization_msgs::msg::Marker::CUBE_LIST;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = xy_res * 0.9;
      m.scale.y = xy_res * 0.9;
      m.scale.z = z_scale;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 0.75F;
      return m;
    };

    auto free_m = makeCubeList(0, "free", 0.2F, 0.85F, 0.3F, 0.03F);
    auto low_m = makeCubeList(1, "low_clearance", 0.95F, 0.85F, 0.1F, 0.08F);
    auto hard_m = makeCubeList(2, "hard_obstacle", 0.95F, 0.2F, 0.2F, 0.25F);

    for (size_t ci = 0; ci < cells.size(); ++ci) {
      const auto & c = cells[ci];
      const bool lc_suppressed =
        (ci < lc_dyn_suppressed_buf_.size() && lc_dyn_suppressed_buf_[ci] != 0U);
      geometry_msgs::msg::Point p;
      p.x = c.x;
      p.y = c.y;
      if (c.classification == CellClass::FREE) {
        p.z = c.surface_z;
        free_m.points.push_back(p);
      } else if (c.classification == CellClass::LOW_CLEARANCE && !lc_suppressed) {
        p.z = c.surface_z + 0.04;
        low_m.points.push_back(p);
      } else if (c.classification == CellClass::HARD_OBSTACLE ||
                 (c.classification == CellClass::LOW_CLEARANCE && lc_suppressed)) {
        p.z = c.surface_z + 0.125;
        hard_m.points.push_back(p);
      }
    }

    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(std::move(free_m));
    arr.markers.push_back(std::move(low_m));
    arr.markers.push_back(std::move(hard_m));
    pub_markers_->publish(arr);
  }

  void publishDynamicMarkers(const rclcpp::Time & stamp, double xy_res)
  {
    visualization_msgs::msg::Marker pred_m;
    pred_m.header.stamp = stamp;
    pred_m.header.frame_id = odom_frame_;
    pred_m.ns = "dynamic_prediction";
    pred_m.id = 3;
    pred_m.type = visualization_msgs::msg::Marker::CUBE_LIST;
    pred_m.action = visualization_msgs::msg::Marker::ADD;
    pred_m.pose.orientation.w = 1.0;
    pred_m.scale.x = xy_res * 0.9;
    pred_m.scale.y = xy_res * 0.9;
    pred_m.scale.z = 0.05F;
    pred_m.color.r = 0.70F;
    pred_m.color.g = 0.25F;
    pred_m.color.b = 0.95F;
    pred_m.color.a = 0.55F;
    for (const auto & sc : dyn_soft_cells_buf_) {
      geometry_msgs::msg::Point p;
      p.x = sc.x;
      p.y = sc.y;
      p.z = latest_base_z_ + 0.06;
      pred_m.points.push_back(p);
    }

    visualization_msgs::msg::MarkerArray arr;
    arr.markers.push_back(std::move(pred_m));

    visualization_msgs::msg::Marker clear_arrows;
    clear_arrows.header.stamp = stamp;
    clear_arrows.header.frame_id = odom_frame_;
    clear_arrows.ns = "dynamic_tracks";
    clear_arrows.action = visualization_msgs::msg::Marker::DELETEALL;
    arr.markers.push_back(std::move(clear_arrows));
    int aid = 100;
    for (const auto & tr : dyn_tracks_buf_) {
      if (!tr.prediction_valid) {
        continue;
      }
      visualization_msgs::msg::Marker arrow;
      arrow.header.stamp = stamp;
      arrow.header.frame_id = odom_frame_;
      arrow.ns = "dynamic_tracks";
      arrow.id = aid++;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      arrow.scale.x = 0.06;
      arrow.scale.y = 0.12;
      arrow.scale.z = 0.14;
      arrow.color.r = 0.85F;
      arrow.color.g = 0.25F;
      arrow.color.b = 1.0F;
      arrow.color.a = 0.90F;
      geometry_msgs::msg::Point p0, p1;
      p0.x = tr.x;
      p0.y = tr.y;
      p0.z = latest_base_z_ + 0.28;
      p1.x = tr.x + tr.vx * 0.6;
      p1.y = tr.y + tr.vy * 0.6;
      p1.z = latest_base_z_ + 0.28;
      arrow.points.push_back(p0);
      arrow.points.push_back(p1);
      arr.markers.push_back(std::move(arrow));
    }
    pub_dyn_markers_->publish(arr);
  }

  std::mutex mtx_;
  ClearanceParams params_;
  ClearanceGrid grid_;
  std::vector<Point3D> pts_buf_;
  std::vector<ClassifiedCell> cells_buf_;
  std::vector<MappingCell> mapping_cells_buf_;
  DynamicTrackerParams dyn_params_;
  DynamicObstacleTracker dyn_tracker_;
  std::vector<DynamicTrackSnapshot> dyn_tracks_buf_;
  std::vector<PredictedSoftCell> dyn_soft_cells_buf_;
  std::vector<uint8_t> lc_dyn_suppressed_buf_;

  std::string odom_topic_;
  std::string scan_topic_;
  std::string lifter_state_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string lidar_frame_;
  std::vector<std::string> sensor_blind_frames_;
  std::vector<tf2::Vector3> sensor_blind_offsets_;
  std::vector<bool> sensor_blind_offsets_valid_;
  std::vector<Point3D> sensor_origins_buf_;
  bool use_dynamic_lidar_tf_ = true;
  std::vector<std::string> extra_cloud_topics_;
  double extra_cloud_min_rel_z_ = 0.08;
  double extra_cloud_max_range_ = 4.5;
  bool extra_cloud_sync_to_odom_ = true;
  double extra_cloud_max_wait_sec_ = 0.35;
  double extra_cloud_stamp_offset_sec_ = 0.0;
  std::vector<double> extra_cloud_extrinsic_t_{0.0, 0.0, 0.0};
  tf2::Transform extra_cloud_extrinsic_tf_{tf2::Transform::getIdentity()};
  uint8_t extra_cloud_tag_filter_mask_ = 0U;
  double latest_lidar_odom_z_ = 0.0;
  double latest_base_z_ = 0.0;
  double latest_odom_stamp_sec_ = 0.0;
  double last_scan_stamp_sec_ = 0.0;
  tf2::Transform latest_lidar_odom_tf_{tf2::Transform::getIdentity()};
  tf2::Transform latest_t_l2b_{tf2::Transform::getIdentity()};
  bool has_latest_t_l2b_ = false;
  std::deque<TimedPose> odom_pose_history_;
  std::deque<sensor_msgs::msg::PointCloud2::ConstSharedPtr> pending_extra_clouds_;

  double publish_rate_hz_ = 10.0;
  double low_clearance_map_rate_hz_ = 10.0;
  bool publish_free_cells_local_ = false;
  bool publish_free_cells_ext_ = false;
  bool has_published_lc_map_ = false;
  size_t last_lc_cell_count_ = 0;
  double last_lc_pub_sec_ = -1e9;
  double local_radius_ = 5.0;
  double ext_radius_ = 10.0;
  bool project_output_z_ = true;
  double output_projected_z_ = 0.25;
  double obstacle_intensity_ = 1.0;
  double free_intensity_ = 0.0;
  bool treat_low_clearance_as_obstacle_ = true;
  bool freeze_during_lift_ = true;
  double lifter_jam_timeout_sec_ = 6.0;
  double lifter_high_untransformable_since_sec_ = -1.0;
  bool publish_markers_ = true;
  bool log_classify_stats_ = false;
  bool enable_dynamic_prediction_ = false;
  bool log_dynamic_tracker_stats_ = false;
  bool logged_first_dyn_pred_ = false;
  double last_dyn_log_sec_ = -1e9;
  double prior_open_floor_margin_m_ = 0.25;
  bool has_vel_odom_pose_ = false;
  double prev_vel_odom_x_ = 0.0;
  double prev_vel_odom_y_ = 0.0;
  double prev_vel_odom_stamp_ = 0.0;
  double robot_vx_ = 0.0;
  double robot_vy_ = 0.0;

  double lidar_z_offset_high_ = 0.3003;
  double lidar_z_offset_low_ = 0.2181;
  double lidar_z_offset_middle_ = 0.2422;
  double current_lidar_z_offset_ = 0.3003;
  int lifter_pos_ = 0;
  bool lifter_transformable_ = true;
  bool has_received_lifter_state_ = false;
  bool has_pre_lift_base_z_ = false;
  double pre_lift_base_z_ = 0.0;
  bool has_flat_z_ref_ = false;
  double flat_z_ref_base_z_ = 0.0;
  double flat_z_ref_stamp_ = 0.0;

  bool has_odom_ = false;
  bool has_cloud_ = false;
  bool published_first_obstacles_ = false;
  int classify_cycles_ = 0;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  rclcpp::Time last_cloud_stamp_{0, 0, RCL_ROS_TIME};
  double last_cloud_time_sec_ = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_scan_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_lifter_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_tunnel_mask_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_prior_map_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> extra_subs_;
  std::string tunnel_mask_topic_;
  std::string prior_map_topic_;
  nav_msgs::msg::OccupancyGrid tunnel_mask_;
  bool has_tunnel_mask_ = false;
  nav_msgs::msg::MapMetaData prior_map_info_;
  std::string prior_map_frame_;
  std::vector<uint8_t> prior_open_floor_mask_;
  bool has_prior_open_floor_ = false;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_terrain_local_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_terrain_ext_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_mapping_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_wall_cloud_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_low_clearance_map_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_dyn_markers_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_param_handle_;
};

}  // namespace voxel_clearance

RCLCPP_COMPONENTS_REGISTER_NODE(voxel_clearance::VoxelClearanceNode)
