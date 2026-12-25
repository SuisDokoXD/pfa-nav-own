// #include <so3_math.h>
#include <malloc.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <filesystem>
#include <cmath>
#include <limits>
#include <mutex>
#include <thread>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>


#include "li_initialization.h"
#include "point_lio/imu_odom_predictor.hpp"
#include "point_lio/lio_health_watchdog.hpp"

using namespace std;

#define PUBFRAME_PERIOD (20)

const float MOV_THRESHOLD = 1.5f;

string root_dir = ROOT_DIR;

int time_log_counter = 0;

bool init_map = false, flg_first_scan = true;

// Time Log Variables
double match_time = 0, solve_time = 0, propag_time = 0, update_time = 0;

bool flg_reset = false, flg_exit = false;
point_lio::LioHealthWatchdog lio_health_watchdog;

//surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
std::deque<PointCloudXYZI::Ptr> depth_feats_world;
pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

V3D euler_cur;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;

int sleep_time = 0;

auto LOGGER = rclcpp::get_logger("laserMapping");

void SigHandle(int sig)
{
  flg_exit = true;
  RCLCPP_WARN(LOGGER, "catch sig %d", sig);
  sig_buffer.notify_all();
}

PointCloudXYZI::Ptr loadPointcloudFromPcd(const std::string & file_path)
{
  auto pcd_ptr = std::make_shared<PointCloudXYZI>();

  if (pcl::io::loadPCDFile(file_path, *pcd_ptr) == -1) {
    RCLCPP_ERROR(LOGGER, "Couldn't read pcd file %s", file_path.c_str());
    return nullptr;
  }

  RCLCPP_INFO(LOGGER, "Loaded %zu points from %s", pcd_ptr->size(), file_path.c_str());
  return pcd_ptr;
}

inline void dump_lio_state_to_log(FILE * fp)
{
  V3D rot_ang;
  if (!use_imu_as_input) {
    rot_ang = SO3ToEuler(kf_output.x_.rot);
  } else {
    rot_ang = SO3ToEuler(kf_input.x_.rot);
  }

  fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
  fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));  // Angle
  if (use_imu_as_input) {
    fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2));  // Pos
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);  // omega
    fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2));  // Vel
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                               // Acc
    fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));  // Bias_g
    fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));  // Bias_a
    fprintf(
      fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1),
      kf_input.x_.gravity(2));  // Bias_a
  } else {
    fprintf(
      fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2));  // Pos
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                            // omega
    fprintf(
      fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2));  // Vel
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                            // Acc
    fprintf(
      fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));  // Bias_g
    fprintf(
      fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));  // Bias_a
    fprintf(
      fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1),
      kf_output.x_.gravity(2));  // Bias_a
  }
  fprintf(fp, "\r\n");
  fflush(fp);
}

void pointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu;
  if (extrinsic_est_en) {
    if (!use_imu_as_input) {
      p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
    } else {
      p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
    }
  } else {
    p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
  }
  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

void MapIncremental()
{
  PointVector points_to_add;
  int cur_pts = feats_down_world->size();
  points_to_add.reserve(cur_pts);

  for (size_t i = 0; i < cur_pts; ++i) {
    /* decide if need add to map */
    if (dyn_filter_params.enable && i < point_is_dynamic_frame.size() &&
        point_is_dynamic_frame[i] != 0)
    {
      continue;
    }
    PointType & point_world = feats_down_world->points[i];
    if (!Nearest_Points[i].empty()) {
      const PointVector & points_near = Nearest_Points[i];

      Eigen::Vector3f center =
        ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) *
        filter_size_map_min;
      bool need_add = true;
      for (int readd_i = 0; readd_i < points_near.size(); readd_i++) {
        Eigen::Vector3f dis_2_center = points_near[readd_i].getVector3fMap() - center;
        if (
          fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&
          fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&
          fabs(dis_2_center.z()) < 0.5 * filter_size_map_min) {
          need_add = false;
          break;
        }
      }
      if (need_add) {
        points_to_add.emplace_back(point_world);
      }
    } else {
      points_to_add.emplace_back(point_world);
    }
  }
  ivox_->AddPoints(points_to_add);
}

void publish_init_map(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFullRes)
{
  int size_init_map = init_feats_world->size();

  sensor_msgs::msg::PointCloud2 laserCloudmsg;

  pcl::toROSMsg(*init_feats_world, laserCloudmsg);

  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "camera_init";
  pubLaserCloudFullRes->publish(laserCloudmsg);
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
point_lio_map::VoxelPcdAccumulator pcd_save_accumulator;

void prune_old_pcd_snapshots()
{
  if (pcd_save_max_saved_files <= 0 || pcd_index <= pcd_save_max_saved_files) {
    return;
  }

  const int old_index = pcd_index - pcd_save_max_saved_files;
  const std::filesystem::path old_points_path =
    std::filesystem::path(ROOT_DIR) / "PCD" / ("scans_" + std::to_string(old_index) + ".pcd");

  std::error_code ec;
  const bool removed = std::filesystem::remove(old_points_path, ec);
  if (ec) {
    RCLCPP_WARN(
      LOGGER, "Failed to remove old 3D point cloud snapshot %s: %s",
      old_points_path.c_str(), ec.message().c_str());
  } else if (removed) {
    RCLCPP_INFO(
      LOGGER, "Removed old 3D point cloud snapshot: %s", old_points_path.c_str());
  }
}

namespace
{

// Pack PCL PointXYZINormal (48 B/pt) into tight 16 B/pt float32 {x, y, z, intensity} PointCloud2.
// Cuts wire/DDS payload by 3x (-66.7%) with zero precision loss for all downstream consumers.
sensor_msgs::msg::PointCloud2::UniquePtr packCloudXYZI(
  const PointCloudXYZI & cloud, const rclcpp::Time & stamp, const std::string & frame_id,
  const std::vector<uint8_t> * dyn_mask = nullptr, bool select_dynamic = false)
{
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.stamp = stamp;
  msg->header.frame_id = frame_id;
  msg->height = 1;
  msg->is_bigendian = false;
  msg->is_dense = true;
  msg->point_step = 16;

  msg->fields.resize(4);
  static constexpr const char * kNames[4] = {"x", "y", "z", "intensity"};
  for (uint32_t i = 0; i < 4; ++i) {
    msg->fields[i].name = kNames[i];
    msg->fields[i].offset = i * 4U;
    msg->fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    msg->fields[i].count = 1;
  }

  const size_t n_in = cloud.points.size();
  const bool use_mask = (dyn_mask != nullptr) && (dyn_mask->size() == n_in);
  size_t n_out = n_in;
  if (use_mask) {
    n_out = 0;
    for (size_t i = 0; i < n_in; ++i) {
      const bool is_dyn = ((*dyn_mask)[i] != 0);
      if (is_dyn == select_dynamic) {
        ++n_out;
      }
    }
  }

  msg->width = static_cast<uint32_t>(n_out);
  msg->row_step = static_cast<uint32_t>(n_out * 16U);
  msg->data.resize(n_out * 16U);

  uint8_t * dst = msg->data.data();
  for (size_t i = 0; i < n_in; ++i) {
    if (use_mask) {
      const bool is_dyn = ((*dyn_mask)[i] != 0);
      if (is_dyn != select_dynamic) {
        continue;
      }
    }
    const auto & pt = cloud.points[i];
    const float xyzi[4] = {pt.x, pt.y, pt.z, pt.intensity};
    std::memcpy(dst, xyzi, 16U);
    dst += 16U;
  }
  return msg;
}

}  // namespace

void publish_frame_world(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFullRes,
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudStatic,
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudDynamic)
{
  if (scan_pub_en) {
    const auto stamp = get_ros_time(lidar_end_time);
    const bool want_full_pub =
      pubLaserCloudFullRes && (pubLaserCloudFullRes->get_subscription_count() > 0);
    const bool want_static_pub =
      pubLaserCloudStatic && (pubLaserCloudStatic->get_subscription_count() > 0);
    const bool want_dyn_pub =
      dyn_filter_params.enable && pubLaserCloudDynamic &&
      (pubLaserCloudDynamic->get_subscription_count() > 0);

    const bool has_mask =
      dyn_filter_params.enable && (point_is_dynamic_frame.size() == feats_down_world->size());
    size_t dyn_count = 0;
    if (has_mask) {
      for (uint8_t flag : point_is_dynamic_frame) {
        if (flag != 0) {
          ++dyn_count;
        }
      }
    }

    // Always publish ALL points on cloud_registered so voxel_clearance / Nav2 / tunnel_align
    // maintain 100% obstacle awareness of dynamic enemy/ally robots.
    if (want_full_pub || (want_static_pub && (!has_mask || dyn_count == 0))) {
      auto full_msg = packCloudXYZI(*feats_down_world, stamp, "camera_init");
      if (want_static_pub && (!has_mask || dyn_count == 0)) {
        // Zero dynamic points in this frame: reuse the already-packed 16 B/pt buffer directly.
        if (want_full_pub) {
          pubLaserCloudFullRes->publish(*full_msg);
        }
        pubLaserCloudStatic->publish(std::move(full_msg));
      } else if (want_full_pub) {
        pubLaserCloudFullRes->publish(std::move(full_msg));
      }
    }

    if (want_static_pub && has_mask && dyn_count > 0) {
      auto static_msg =
        packCloudXYZI(*feats_down_world, stamp, "camera_init", &point_is_dynamic_frame, false);
      pubLaserCloudStatic->publish(std::move(static_msg));
    }

    if (want_dyn_pub) {
      auto dyn_msg = packCloudXYZI(
        *feats_down_world, stamp, "camera_init", has_mask ? &point_is_dynamic_frame : nullptr,
        true);
      if (!has_mask) {
        dyn_msg->width = 0;
        dyn_msg->row_step = 0;
        dyn_msg->data.clear();
      }
      pubLaserCloudDynamic->publish(std::move(dyn_msg));
    }

    PointCloudXYZI::Ptr static_cloud;
    if (pcd_save_en && has_mask && dyn_count > 0) {
      static_cloud.reset(new PointCloudXYZI());
      static_cloud->points.reserve(feats_down_world->size() - dyn_count);
      for (size_t i = 0; i < feats_down_world->size(); ++i) {
        if (point_is_dynamic_frame[i] == 0) {
          static_cloud->points.push_back(feats_down_world->points[i]);
        }
      }
      static_cloud->width = static_cast<uint32_t>(static_cloud->points.size());
      static_cloud->height = 1;
      static_cloud->is_dense = true;
    }

    //--------------------------save map-----------------------------------
    // 1. make sure you have enough memories
    // 2. noted that pcd save will influence the real-time performances
    if (pcd_save_en) {
      if (static_cloud) {
        pcd_save_accumulator.append(*static_cloud, *pcl_wait_save);
      } else {
        pcd_save_accumulator.append(*feats_down_world, *pcl_wait_save);
      }

      static int scan_wait_num = 0;
      scan_wait_num++;
      if (!pcl_wait_save->empty() && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval) {
        pcd_index++;
        string all_points_dir(
          string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
        pcl::PCDWriter pcd_writer;
        RCLCPP_INFO(
          LOGGER, "Saving accumulated 3D point cloud snapshot to %s (%zu points)",
          all_points_dir.c_str(),
          pcl_wait_save->size());
        int ret = pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
        if (ret == 0) {
          RCLCPP_INFO(LOGGER, "Saved accumulated 3D point cloud snapshot: %s", all_points_dir.c_str());
          prune_old_pcd_snapshots();
        } else {
          RCLCPP_ERROR(
            LOGGER, "Failed to save accumulated 3D point cloud snapshot: %s (code %d)",
            all_points_dir.c_str(), ret);
        }
        scan_wait_num = 0;
      }
    }
  }
}

void publish_frame_body(
  const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pubLaserCloudFull_body)
{
  int size = feats_undistort->points.size();
  PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++) {
    pointBodyLidarToIMU(&feats_undistort->points[i], &laserCloudIMUBody->points[i]);
  }

  sensor_msgs::msg::PointCloud2 laserCloudmsg;
  pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
  laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
  laserCloudmsg.header.frame_id = "body";
  pubLaserCloudFull_body->publish(laserCloudmsg);
}

template <typename T>
void set_posestamp(T & out)
{
  // Static variable, initialized to true, only effective on the first call
  static bool is_first_kf = true;

  auto set_output_from_kf = [&](const auto & kf) {
    out.position.x = kf.x_.pos(0);
    out.position.y = kf.x_.pos(1);
    out.position.z = kf.x_.pos(2);
    Eigen::Quaterniond q(kf.x_.rot);
    out.orientation.x = q.coeffs()[0];
    out.orientation.y = q.coeffs()[1];
    out.orientation.z = q.coeffs()[2];
    out.orientation.w = q.coeffs()[3];
  };

  if (!use_imu_as_input) {
    if (enable_prior_pcd && is_first_kf) {
      // Execute only on the first call
      kf_output.x_.pos(0) = init_pose[0];
      kf_output.x_.pos(1) = init_pose[1];
      kf_output.x_.pos(2) = init_pose[2];
      set_output_from_kf(kf_output);
      is_first_kf = false;  // Set is_first_kf to false after the first call
    } else {
      set_output_from_kf(kf_output);
    }
  } else {
    set_output_from_kf(kf_input);
  }
}

void publish_odometry(
  const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pubOdomAftMapped,
  std::shared_ptr<tf2_ros::TransformBroadcaster> & tf_br)
{
  odomAftMapped.header.frame_id = "camera_init";
  odomAftMapped.child_frame_id = "body";
  if (publish_odometry_without_downsample) {
    odomAftMapped.header.stamp = get_ros_time(time_current);
  } else {
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
  }
  set_posestamp(odomAftMapped.pose.pose);

  pubOdomAftMapped->publish(odomAftMapped);

  if (tf_send_en) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "camera_init";
    transform.child_frame_id = "aft_mapped";
    transform.transform.translation.x = odomAftMapped.pose.pose.position.x;
    transform.transform.translation.y = odomAftMapped.pose.pose.position.y;
    transform.transform.translation.z = odomAftMapped.pose.pose.position.z;
    transform.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    transform.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    transform.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    transform.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    transform.header.stamp = odomAftMapped.header.stamp;
    tf_br->sendTransform(transform);
  }
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
  set_posestamp(msg_body_pose.pose);
  // msg_body_pose.header.stamp = ros::Time::now();
  msg_body_pose.header.stamp = get_ros_time(lidar_end_time);
  msg_body_pose.header.frame_id = "camera_init";
  static int jjj = 0;
  jjj++;
  // if (jjj % 2 == 0) // if path is too large, the rvis will crash
  {
    path.poses.emplace_back(msg_body_pose);
    pubPath->publish(path);
  }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto nh = std::make_shared<rclcpp::Node>("laserMapping");

  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(nh);

  readParameters(nh);
  {
    point_lio::LioHealthWatchdogParams wd_params;
    wd_params.reset_confirm_frames = 4;
    lio_health_watchdog.setParams(wd_params);
  }
  bool has_last_good_lio_pose = false;
  Eigen::Vector3d last_good_lio_pos = Eigen::Vector3d::Zero();
  double last_good_lio_yaw = 0.0;
  bool watchdog_reset_pending = false;
  bool watchdog_restore_pose_pending = false;
  pcd_save_accumulator.configure(pcd_save_acc_params);
  if (pcd_save_en) {
    RCLCPP_INFO(
      LOGGER,
      "PCD save enabled: voxel_leaf=%.3fm z=[%.2f, %.2f]m interval=%d max_files=%d max_pts=%zu",
      pcd_save_acc_params.voxel_leaf_size, pcd_save_acc_params.min_z, pcd_save_acc_params.max_z,
      pcd_save_interval, pcd_save_max_saved_files, pcd_save_acc_params.max_points);
  }
  std::cout << "lidar_type: " << lidar_type << '\n';
  ivox_ = std::make_shared<IVoxType>(ivox_options_);
  dyn_voxel_filter.setParams(dyn_filter_params);
  RCLCPP_INFO(
    LOGGER,
    "point_lio dynamic_filter=%s (voxel=%.2fm min_free=%d ray=[%.2f..%.2f]m ttl=%.1fs hold=%.1fs)",
    dyn_filter_params.enable ? "ON" : "OFF", dyn_filter_params.voxel_size_m,
    dyn_filter_params.min_free_hits, dyn_filter_params.ray_min_start_range_m,
    dyn_filter_params.max_ray_range_m, dyn_filter_params.free_ttl_sec,
    dyn_filter_params.dynamic_hold_sec);
  if (nhc_vz_sigma > 0.0 || nhc_max_body_vz > 0.0) {
    RCLCPP_INFO(
      LOGGER,
      "point_lio NHC-Z enabled: sigma=%.3fm/s lift_sigma=%.3fm/s max_body_vz=%.2fm/s",
      nhc_vz_sigma, nhc_vz_lift_sigma, nhc_max_body_vz);
  }

  path.header.stamp = get_ros_time(lidar_end_time);
  path.header.frame_id = "camera_init";

  /*** variables definition for counting ***/
  int frame_num = 0;
  double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0,
         aver_time_solve = 0, aver_time_propag = 0;

  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
  downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

  Lidar_T_wrt_IMU << VEC_FROM_ARRAY(extrinT);
  Lidar_R_wrt_IMU << MAT_FROM_ARRAY(extrinR);

  if (extrinsic_est_en) {
    if (!use_imu_as_input) {
      kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
      kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
    } else {
      kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
      kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
    }
  }

  p_imu->lidar_type = p_pre->lidar_type = lidar_type;
  p_imu->imu_en = imu_en;

  kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input);
  kf_output.init_dyn_share_modified_3h(
    get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
  Eigen::Matrix<double, 24, 24> P_init;  // = MD(18, 18)::Identity() * 0.1;
  reset_cov(P_init);
  kf_input.change_P(P_init);
  Eigen::Matrix<double, 30, 30> P_init_output;  // = MD(24, 24)::Identity() * 0.01;
  reset_cov_output(P_init_output);
  kf_output.change_P(P_init_output);
  Eigen::Matrix<double, 24, 24> Q_input = process_noise_cov_input();
  Eigen::Matrix<double, 30, 30> Q_output = process_noise_cov_output();
  /*** debug record ***/
  FILE * fp;
  string pos_log_dir = root_dir + "/Log/pos_log.txt";
  fp = fopen(pos_log_dir.c_str(), "w");
  open_file();

  /*** ROS subscribe initialization ***/
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox;
  if (p_pre->lidar_type == AVIA) {
    sub_pcl_livox = nh->create_subscription<livox_ros_driver2::msg::CustomMsg>(
      lid_topic, rclcpp::SensorDataQoS(),
      [](const livox_ros_driver2::msg::CustomMsg::SharedPtr msg) { livox_pcl_cbk(msg); });
  } else {
    sub_pcl_pc = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      lid_topic, rclcpp::SensorDataQoS(),
      [](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { standard_pcl_cbk(msg); });
  }
  // IMU subscription is attached below with sub_imu_fast (feeds imu_cbk + 50 Hz predictor).
  auto pub_laser_cloud_full_res =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered", 20);
  auto pub_laser_cloud_static =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered_static", 20);
  auto pub_laser_cloud_dynamic =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered_dynamic", 20);
  auto pub_laser_cloud_full_res_body =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered_body", 20);

  // Optional lifter_state subscription: pauses ever_free promotion during 4-bar lifter strokes.
  std::mutex lifter_mtx;
  bool lifter_transformable = true;
  double lift_settled_since_sec = -1.0;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_lifter_state;
  if ((dyn_filter_params.enable || nhc_vz_sigma > 0.0 || nhc_max_body_vz > 0.0) &&
      !dyn_lifter_state_topic.empty())
  {
    sub_lifter_state = nh->create_subscription<std_msgs::msg::Int32MultiArray>(
      dyn_lifter_state_topic, 10,
      [&](const std_msgs::msg::Int32MultiArray::SharedPtr msg) {
        if (msg->data.size() < 2) {
          return;
        }
        const bool transformable = (msg->data[1] != 0);
        const double now_s = nh->now().seconds();
        std::lock_guard<std::mutex> lk(lifter_mtx);
        if (!transformable) {
          lifter_transformable = false;
          lift_settled_since_sec = -1.0;
        } else {
          if (!lifter_transformable) {
            lift_settled_since_sec = now_s;
          }
          lifter_transformable = true;
        }
      });
  }
  std::vector<Eigen::Vector3d> dyn_pts_world_buf;
  std::size_t dyn_diag_frames = 0;
  std::size_t dyn_diag_pts_sum = 0;
  std::size_t dyn_diag_ekf_skip_sum = 0;
  std::size_t dyn_diag_fallbacks = 0;
  double dyn_diag_ms_sum = 0.0;
  auto pub_laser_cloud_effect =
    nh->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_effected", 20);
  auto pub_laser_cloud_map = nh->create_publisher<sensor_msgs::msg::PointCloud2>("Laser_map", 20);
  auto pub_odom_aft_mapped =
    nh->create_publisher<nav_msgs::msg::Odometry>("aft_mapped_to_init", 20);
  auto pub_odom_fast =
    nh->create_publisher<nav_msgs::msg::Odometry>("aft_mapped_fast", 10);
  point_lio_fast::ImuOdomPredictorParams fast_odom_params;
  fast_odom_params.rate_hz = fast_odom_rate_hz;
  fast_odom_params.max_extrap_sec = 0.20;
  fast_odom_params.max_world_accel_mps2 = 8.0;
  fast_odom_params.max_world_speed_mps = 3.5;
  fast_odom_params.anchor_blend_tau_sec = 0.08;
  point_lio_fast::ImuOdomPredictor imu_odom_predictor(fast_odom_params);
  std::mutex fast_odom_mtx;
  auto publish_fast_odom_if_due = [&](bool force) {
    if (!fast_odom_enable || !pub_odom_fast || pub_odom_fast->get_subscription_count() == 0) {
      return;
    }
    point_lio_fast::PredictedOdomState st;
    {
      std::lock_guard<std::mutex> lk(fast_odom_mtx);
      if (!imu_odom_predictor.shouldPublish(force)) {
        return;
      }
      st = imu_odom_predictor.state();
      imu_odom_predictor.markPublished();
    }
    auto msg = std::make_unique<nav_msgs::msg::Odometry>();
    msg->header.frame_id = "camera_init";
    msg->child_frame_id = "body";
    msg->header.stamp = get_ros_time(st.stamp_sec);
    msg->pose.pose.position.x = st.pos.x();
    msg->pose.pose.position.y = st.pos.y();
    msg->pose.pose.position.z = st.pos.z();
    msg->pose.pose.orientation.x = st.rot.x();
    msg->pose.pose.orientation.y = st.rot.y();
    msg->pose.pose.orientation.z = st.rot.z();
    msg->pose.pose.orientation.w = st.rot.w();
    msg->twist.twist.linear.x = st.vel_body.x();
    msg->twist.twist.linear.y = st.vel_body.y();
    msg->twist.twist.linear.z = st.vel_body.z();
    msg->twist.twist.angular.x = st.omega_body.x();
    msg->twist.twist.angular.y = st.omega_body.y();
    msg->twist.twist.angular.z = st.omega_body.z();
    pub_odom_fast->publish(std::move(msg));
  };
  // Main-thread IMU subscription feeds legacy Point-LIO imu_deque single-threaded (zero data race).
  auto sub_imu = nh->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic, rclcpp::SensorDataQoS(),
    [](const sensor_msgs::msg::Imu::ConstSharedPtr & msg_in) { imu_cbk(msg_in); });
  (void)sub_imu;
  // Dedicated non-blocking callback group + thread for 50 Hz IMU forward-predicted fast odom so
  // 40-130 ms Point-LIO IKF/ikd-tree solves on the main loop NEVER stall odom->base_footprint TF.
  rclcpp::CallbackGroup::SharedPtr fast_odom_cbg;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_fast;
  rclcpp::executors::SingleThreadedExecutor fast_odom_exec;
  std::thread fast_odom_thread;
  if (fast_odom_enable) {
    fast_odom_cbg = nh->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      /*automatically_add_to_executor_with_node=*/false);
    rclcpp::SubscriptionOptions fast_imu_opts;
    fast_imu_opts.callback_group = fast_odom_cbg;
    sub_imu_fast = nh->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, rclcpp::SensorDataQoS(),
      [&](const sensor_msgs::msg::Imu::ConstSharedPtr & msg_in) {
        const double t_imu =
          get_time_sec(msg_in->header.stamp) - timediff_imu_wrt_lidar - time_lag_IMU_wtr_lidar;
        const double acc_scale = (acc_norm > 1e-6) ? (G_m_s2 / acc_norm) : 1.0;
        const Eigen::Vector3d gyro(
          msg_in->angular_velocity.x, msg_in->angular_velocity.y, msg_in->angular_velocity.z);
        const Eigen::Vector3d acc(
          msg_in->linear_acceleration.x * acc_scale, msg_in->linear_acceleration.y * acc_scale,
          msg_in->linear_acceleration.z * acc_scale);
        bool advanced = false;
        {
          std::lock_guard<std::mutex> lk(fast_odom_mtx);
          advanced = imu_odom_predictor.pushAndIntegrateImu(t_imu, gyro, acc);
        }
        if (advanced) {
          publish_fast_odom_if_due(false);
        }
      },
      fast_imu_opts);
    fast_odom_exec.add_callback_group(fast_odom_cbg, nh->get_node_base_interface());
    fast_odom_thread = std::thread([&]() { fast_odom_exec.spin(); });
  }
  (void)sub_imu_fast;
  auto pub_path = nh->create_publisher<nav_msgs::msg::Path>("path", 20);
  // 重力参数一致性自检：只发布诊断，不修改任何参数或滤波器状态（阶段2）。
  auto pub_gravity_diag =
    nh->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  bool gravity_check_ready = false;
  int gravity_check_level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
  string gravity_check_message = "重力自检尚未执行";
  double gravity_check_angle_deg = std::numeric_limits<double>::quiet_NaN();
  double gravity_check_acc_norm = std::numeric_limits<double>::quiet_NaN();
  double gravity_check_gyr_norm = std::numeric_limits<double>::quiet_NaN();
  double gravity_check_scale_ratio = std::numeric_limits<double>::quiet_NaN();
  double gravity_check_last_pub = -1.0e9;
  auto tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(nh);

  //------------------------------------------------------------------------------------------------------
  signal(SIGINT, SigHandle);
  rclcpp::Rate rate(500);
  while (rclcpp::ok()) {
    if (flg_exit) break;
    executor.spin_some();
    if (sync_packages(Measures)) {
      if (flg_reset) {
        RCLCPP_WARN(LOGGER, "reset when rosbag play back");
        Measures.imu.clear();
        p_imu->Reset();
        {
          std::lock_guard<std::mutex> lk(fast_odom_mtx);
          imu_odom_predictor.reset();
        }
        feats_undistort.reset(new PointCloudXYZI());
        if (use_imu_as_input) {
          state_in = state_input();
          if (watchdog_reset_pending && has_last_good_lio_pose) {
            state_in.pos << last_good_lio_pos(0), last_good_lio_pos(1), last_good_lio_pos(2);
            watchdog_restore_pose_pending = true;
          }
          kf_input.change_x(state_in);
          kf_input.change_P(P_init);
        } else {
          state_out = state_output();
          if (watchdog_reset_pending && has_last_good_lio_pose) {
            state_out.pos << last_good_lio_pos(0), last_good_lio_pos(1), last_good_lio_pos(2);
            watchdog_restore_pose_pending = true;
          }
          kf_output.change_x(state_out);
          kf_output.change_P(P_init_output);
        }
        watchdog_reset_pending = false;
        lio_health_watchdog.reset();
        flg_first_scan = true;
        is_first_frame = true;
        flg_reset = false;
        init_map = false;

        {
          ivox_.reset(new IVoxType(ivox_options_));
          dyn_voxel_filter.reset();
          point_is_dynamic_frame.clear();
        }
      }

      if (flg_first_scan) {
        first_lidar_time = Measures.lidar_beg_time;
        flg_first_scan = false;
        if (first_imu_time < 1) {
          first_imu_time = get_time_sec(imu_next.header.stamp);
          printf("first imu time: %f\n", first_imu_time);
        }
        time_current = 0.0;
        if (imu_en) {
          // imu_next = *(imu_deque.front());
          kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);
          kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);
          // kf_output.x_.acc << VEC_FROM_ARRAY(gravity);
          // kf_output.x_.acc *= -1;

          {
            while (Measures.lidar_beg_time >
                   get_time_sec(imu_next.header.stamp))  // if it is needed for the new map?
            {
              imu_deque.pop_front();
              if (imu_deque.empty()) {
                break;
              }
              imu_last = imu_next;
              imu_next = *(imu_deque.front());
              // imu_deque.pop();
            }
          }
        } else {
          kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);   // _init);
          kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);  //_init);
          kf_output.x_.acc << VEC_FROM_ARRAY(gravity);      //_init);
          kf_output.x_.acc *= -1;
          p_imu->imu_need_init_ = false;
          // p_imu->after_imu_init_ = true;
        }
        G_m_s2 =
          std::sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
      }

      double t0, t1, t2, t3, t4, t5, match_start, solve_start;
      match_time = 0;
      solve_time = 0;
      propag_time = 0;
      update_time = 0;
      t0 = omp_get_wtime();

      /*** downsample the feature points in a scan ***/
      t1 = omp_get_wtime();
      p_imu->Process(Measures, feats_undistort);
      if (space_down_sample) {
        downSizeFilterSurf.setInputCloud(feats_undistort);
        downSizeFilterSurf.filter(*feats_down_body);
        sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
      } else {
        feats_down_body = Measures.lidar;
        sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list);
      }
      {
        time_seq = time_compressing<int>(feats_down_body);
        feats_down_size = feats_down_body->points.size();
      }

      if (!p_imu->after_imu_init_)  // !p_imu->UseLIInit &&
      {
        if (!p_imu->imu_need_init_) {
          V3D tmp_gravity;
          if (imu_en) {
            tmp_gravity = -p_imu->mean_acc / p_imu->mean_acc.norm() * G_m_s2;
          } else {
            tmp_gravity << VEC_FROM_ARRAY(gravity_init);
            p_imu->after_imu_init_ = true;
          }
          // V3D tmp_gravity << VEC_FROM_ARRAY(gravity_init);
          M3D rot_init;
          p_imu->Set_init(tmp_gravity, rot_init);
          if (watchdog_restore_pose_pending && has_last_good_lio_pose) {
            const M3D rot_restored =
              Eigen::AngleAxisd(last_good_lio_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
              rot_init;
            kf_input.x_.pos << last_good_lio_pos(0), last_good_lio_pos(1), last_good_lio_pos(2);
            kf_output.x_.pos << last_good_lio_pos(0), last_good_lio_pos(1), last_good_lio_pos(2);
            kf_input.x_.rot = rot_restored;
            kf_output.x_.rot = rot_restored;
            kf_output.x_.acc = -rot_restored.transpose() * kf_output.x_.gravity;
            watchdog_restore_pose_pending = false;
            RCLCPP_WARN(
              LOGGER,
              "[PLIO_WATCHDOG] Restored last good pose (%.2f, %.2f, %.2f) yaw=%.1fdeg after EKF reset",
              last_good_lio_pos(0), last_good_lio_pos(1), last_good_lio_pos(2),
              last_good_lio_yaw * 180.0 / M_PI);
          } else {
            kf_input.x_.rot = rot_init;
            kf_output.x_.rot = rot_init;
            kf_output.x_.acc = -rot_init.transpose() * kf_output.x_.gravity;
          }

          // ---- 重力参数一致性自检（只读：不修改 gravity / rot_init / EKF 状态）----
          if (imu_en) {
            V3D g_param;
            g_param << VEC_FROM_ARRAY(gravity);
            // 与上面 tmp_gravity 采用同一符号约定：重力方向 = -mean_acc
            const V3D g_meas = -p_imu->mean_acc;
            const double gn_p = g_param.norm();
            const double gn_m = g_meas.norm();
            gravity_check_gyr_norm = p_imu->mean_gyro().norm();
            gravity_check_acc_norm = gn_m;
            if (gn_p > 1e-6 && gn_m > 1e-6) {
              double cos_angle = g_param.dot(g_meas) / (gn_p * gn_m);
              cos_angle = std::min(1.0, std::max(-1.0, cos_angle));
              gravity_check_angle_deg = std::acos(cos_angle) * 180.0 / M_PI;
              // 注意：rot_init 与 x_.gravity 由同一套式子生成，二者恒自洽，
              // 所以这里不做"初始化残差"——方向不一致只用夹角表示。
              // 保留的第二个指标是加速度模长与参数模长的比例（单位/标度一致性）。
            }
            // 判据一：初始化窗口是否静止（陀螺均值）——运动中无法判定方向一致性
            // 判据二：加速度模长与 gravity 模长的比例——偏差说明 acc_norm/单位不一致
            const bool gyro_quiet = gravity_check_gyr_norm < 0.05;
            const double norm_ratio =
              (gn_p > 1e-6 && gn_m > 1e-6) ? gn_m * (G_m_s2 / acc_norm) / gn_p : 0.0;
            const bool norm_matched = norm_ratio > 0.0 && std::fabs(norm_ratio - 1.0) < 0.05;
            gravity_check_scale_ratio = norm_ratio;
            if (!gyro_quiet) {
              gravity_check_level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
              gravity_check_message =
                "初始化窗口存在明显运动，无法判定 gravity 参数一致性";
            } else if (!norm_matched) {
              gravity_check_level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
              gravity_check_message =
                "加速度模长与 gravity 模长不成比例，请检查 acc_norm 单位约定与 gravity 模长";
            } else if (gravity_check_angle_deg <= 3.0) {
              gravity_check_level = diagnostic_msgs::msg::DiagnosticStatus::OK;
              gravity_check_message = "gravity 参数与实测重力方向一致";
            } else if (gravity_check_angle_deg <= 10.0) {
              gravity_check_level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
              gravity_check_message =
                "gravity 参数与实测重力方向相差较大，可能坡面起步或参数略旧";
            } else {
              gravity_check_level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
              gravity_check_message =
                "gravity 参数与实测重力方向相差很大：若平地起步则参数需重测，若坡面起步可忽略";
            }
            gravity_check_ready = true;
            if (gravity_check_level == diagnostic_msgs::msg::DiagnosticStatus::OK) {
              RCLCPP_INFO(
                LOGGER, "gravity self-check: OK, angle=%.2f deg, scale_ratio=%.4f",
                gravity_check_angle_deg, gravity_check_scale_ratio);
            } else if (gravity_check_level == diagnostic_msgs::msg::DiagnosticStatus::STALE) {
              RCLCPP_INFO(
                LOGGER, "gravity self-check: skipped (moving start), gyro=%.3f rad/s",
                gravity_check_gyr_norm);
            } else {
              RCLCPP_WARN(
                LOGGER, "gravity self-check: %s (angle=%.2f deg, scale_ratio=%.4f, gyro=%.3f rad/s)",
                gravity_check_message.c_str(), gravity_check_angle_deg,
                gravity_check_scale_ratio, gravity_check_gyr_norm);
            }
          }
        } else {
          continue;
        }
      }

      // 诊断 1 Hz 周期发布：保证初始化之后才启动的订阅者也能收到结果
      if (gravity_check_ready && lidar_end_time - gravity_check_last_pub >= 1.0) {
        diagnostic_msgs::msg::DiagnosticArray diag;
        diag.header.stamp = nh->now();
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = "point_lio/gravity_alignment";
        status.hardware_id = "point_lio";
        status.level = static_cast<uint8_t>(gravity_check_level);
        status.message = gravity_check_message;
        auto add_value = [&status](const string & key, double value) {
          diagnostic_msgs::msg::KeyValue kv;
          kv.key = key;
          if (std::isfinite(value)) {
            char buf[32];
            std::snprintf(buf, sizeof(buf), "%.6f", value);
            kv.value = buf;
          } else {
            kv.value = "nan";
          }
          status.values.push_back(kv);
        };
        add_value("gravity_angle_deg", gravity_check_angle_deg);
        add_value("gravity_norm", gravity_check_acc_norm * (G_m_s2 / acc_norm));
        add_value("gravity_expected_norm", G_m_s2);
        add_value("acc_scale_ratio", gravity_check_scale_ratio);
        add_value("gyro_norm", gravity_check_gyr_norm);
        add_value("init_valid", gravity_check_level == 3 ? 0.0 : 1.0);
        if (gravity.size() == 3) {
          add_value("gravity_x", gravity[0]);
          add_value("gravity_y", gravity[1]);
          add_value("gravity_z", gravity[2]);
        }
        diag.status.push_back(status);
        pub_gravity_diag->publish(diag);
        gravity_check_last_pub = lidar_end_time;
      }
      /*** initialize the map ***/
      if (!init_map) {
        feats_down_world->resize(feats_undistort->size());
        for (int i = 0; i < feats_undistort->size(); i++) {
          {
            pointBodyToWorld(&(feats_undistort->points[i]), &(feats_down_world->points[i]));
          }
        }
        for (const auto & point : *feats_down_world) {
          init_feats_world->points.emplace_back(point);
        }

        if (init_feats_world->size() >= init_map_size) {
          if (enable_prior_pcd) {
            auto map_cloud = loadPointcloudFromPcd(prior_pcd_map_path);
            ivox_->AddPoints(map_cloud->points);
          } else {
            ivox_->AddPoints(init_feats_world->points);
          }
          publish_init_map(pub_laser_cloud_map);
          init_feats_world.reset(new PointCloudXYZI());
          init_map = true;
        } else {
          init_map = false;
        }
        continue;
      }

      /*** ICP and Kalman filter update ***/
      normvec->resize(feats_down_size);
      feats_down_world->resize(feats_down_size);

      Nearest_Points.resize(feats_down_size);

      t2 = omp_get_wtime();

      /*** iterated state estimation ***/
      // NOTE: 这两个容器只通过 operator[] 写入，reserve() 只改 capacity 不改 size()，
      // 越界写是未定义行为。resize() 后 size() 与下面的循环上界一致；
      // 尺寸不变时 resize() 不重新分配，开销与 reserve() 相同。
      const size_t feats_body_size = feats_down_body->size();
      crossmat_list.resize(feats_body_size);
      pbody_list.resize(feats_body_size);
      point_selected_surf.assign(
        std::max<size_t>(static_cast<size_t>(std::max(0, feats_down_size)), feats_body_size), 0U);
      // pbody_ext_list.reserve(feats_body_size);

      for (size_t i = 0; i < feats_body_size; i++) {
        V3D point_this(
          feats_down_body->points[i].x, feats_down_body->points[i].y, feats_down_body->points[i].z);
        pbody_list[i] = point_this;
        if (!extrinsic_est_en)
        // {
        //     if (!use_imu_as_input)
        //     {
        //         point_this = kf_output.x_.offset_R_L_I * point_this + kf_output.x_.offset_T_L_I;
        //     }
        //     else
        //     {
        //         point_this = kf_input.x_.offset_R_L_I * point_this + kf_input.x_.offset_T_L_I;
        //     }
        // }
        // else
        {
          point_this = Lidar_R_wrt_IMU * point_this + Lidar_T_wrt_IMU;
          M3D point_crossmat;
          point_crossmat << SKEW_SYM_MATRX(point_this);
          crossmat_list[i] = point_crossmat;
        }
      }
      dyn_ekf_processed_in_frame = 0;
      dyn_ekf_skipped_in_frame = 0;
      bool nhc_lifting = false;
      {
        bool pre_pause_lift = false;
        if (init_map && (dyn_filter_params.enable || nhc_vz_sigma > 0.0 || nhc_max_body_vz > 0.0)) {
          const double now_s = nh->now().seconds();
          std::lock_guard<std::mutex> lk(lifter_mtx);
          pre_pause_lift = !lifter_transformable ||
                           (lift_settled_since_sec >= 0.0 &&
                            (now_s - lift_settled_since_sec) < dyn_lift_settle_sec);
        }
        nhc_lifting = pre_pause_lift;
        const double pre_r22 = use_imu_as_input ? kf_input.x_.rot(2, 2) : kf_output.x_.rot(2, 2);
        const double pre_tilt_deg =
          std::acos(std::clamp(pre_r22, -1.0, 1.0)) * (180.0 / M_PI);
        const double pre_vz =
          std::abs(use_imu_as_input ? kf_input.x_.vel(2) : kf_output.x_.vel(2));
        const bool pre_tilted = (dyn_max_tilt_deg > 0.0) && (pre_tilt_deg > dyn_max_tilt_deg);
        const bool pre_fast_vz =
          (dyn_max_non_lift_vz_m_s > 0.0) && (pre_vz > dyn_max_non_lift_vz_m_s);
        dyn_ekf_filter_active = dyn_filter_params.enable && init_map &&
                                dyn_voxel_filter.ekfSkipAllowed() && !pre_pause_lift &&
                                !pre_tilted && !pre_fast_vz;
      }
      // Lightweight state-only safety clamp on body-frame vertical velocity during 200 Hz IMU
      // updates (does NOT modify P, preserving full LiDAR-to-velocity cross-covariance while
      // preventing extreme lifter end-stop IMU shocks from launching Z free-fall mid-scan).
      auto clampBodyVzOnly = [&](auto & kf, double cap_vz) {
        if (!init_map || cap_vz <= 0.0) {
          return;
        }
        const Eigen::Vector3d u =
          Eigen::Vector3d(kf.x_.rot(0, 2), kf.x_.rot(1, 2), kf.x_.rot(2, 2)).normalized();
        const Eigen::Vector3d v_cur(kf.x_.vel(0), kf.x_.vel(1), kf.x_.vel(2));
        const double v_bz = u.dot(v_cur);
        if (std::isfinite(v_bz) && std::abs(v_bz) > cap_vz) {
          const Eigen::Vector3d v_clamped = v_cur - (v_bz - std::copysign(cap_vz, v_bz)) * u;
          kf.x_.vel << v_clamped(0), v_clamped(1), v_clamped(2);
        }
      };
      if (!use_imu_as_input) {
        bool imu_upda_cov = false;
        effct_feat_num = 0;
        /**** point by point update ****/
        if (!time_seq.empty()) {
          double pcl_beg_time = Measures.lidar_beg_time;
          idx = -1;
          for (k = 0; k < time_seq.size(); k++) {
            PointType & point_body = feats_down_body->points[idx + time_seq[k]];

            time_current = point_body.curvature / 1000.0 + pcl_beg_time;

            if (is_first_frame) {
              if (imu_en) {
                while (time_current > get_time_sec(imu_next.header.stamp)) {
                  imu_deque.pop_front();
                  if (imu_deque.empty()) break;
                  imu_last = imu_next;
                  imu_next = *(imu_deque.front());
                }
                angvel_avr << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;
                acc_avr << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
              }
              is_first_frame = false;
              imu_upda_cov = true;
              time_update_last = time_current;
              time_predict_last_const = time_current;
            }
            if (imu_en && !imu_deque.empty()) {
              bool last_imu = get_time_sec(imu_next.header.stamp) ==
                              get_time_sec(imu_deque.front()->header.stamp);
              while (get_time_sec(imu_next.header.stamp) < time_predict_last_const &&
                     !imu_deque.empty()) {
                if (!last_imu) {
                  imu_last = imu_next;
                  imu_next = *(imu_deque.front());
                  break;
                } else {
                  imu_deque.pop_front();
                  if (imu_deque.empty()) break;
                  imu_last = imu_next;
                  imu_next = *(imu_deque.front());
                }
              }
              bool imu_comes = time_current > get_time_sec(imu_next.header.stamp);
              while (imu_comes) {
                imu_upda_cov = true;
                angvel_avr << imu_next.angular_velocity.x, imu_next.angular_velocity.y,
                  imu_next.angular_velocity.z;
                acc_avr << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y,
                  imu_next.linear_acceleration.z;

                /*** covariance update ***/
                double dt = get_time_sec(imu_next.header.stamp) - time_predict_last_const;
                kf_output.predict(dt, Q_output, input_in, true, false);
                time_predict_last_const = get_time_sec(imu_next.header.stamp);  // big problem

                {
                  double dt_cov = get_time_sec(imu_next.header.stamp) - time_update_last;

                  if (dt_cov > 0.0) {
                    time_update_last = get_time_sec(imu_next.header.stamp);
                    double propag_imu_start = omp_get_wtime();

                    kf_output.predict(dt_cov, Q_output, input_in, false, true);

                    propag_time += omp_get_wtime() - propag_imu_start;
                    double solve_imu_start = omp_get_wtime();
                    kf_output.update_iterated_dyn_share_IMU();
                    if (nhc_max_body_vz > 0.0) {
                      clampBodyVzOnly(kf_output, nhc_max_body_vz + 0.10);
                    }
                    solve_time += omp_get_wtime() - solve_imu_start;
                  }
                }
                imu_deque.pop_front();
                if (imu_deque.empty()) break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
                imu_comes = time_current > get_time_sec(imu_next.header.stamp);
              }
            }
            if (flg_reset) {
              break;
            }

            double dt = time_current - time_predict_last_const;
            double propag_state_start = omp_get_wtime();
            if (!prop_at_freq_of_imu) {
              double dt_cov = time_current - time_update_last;
              if (dt_cov > 0.0) {
                kf_output.predict(dt_cov, Q_output, input_in, false, true);
                time_update_last = time_current;
              }
            }
            kf_output.predict(dt, Q_output, input_in, true, false);
            propag_time += omp_get_wtime() - propag_state_start;
            time_predict_last_const = time_current;
            double t_update_start = omp_get_wtime();

            if (feats_down_size < 1) {
              RCLCPP_WARN(LOGGER, "No point, skip this scan!\n");
              idx += time_seq[k];
              continue;
            }
            if (!kf_output.update_iterated_dyn_share_modified()) {
              idx = idx + time_seq[k];
              continue;
            }
            solve_start = omp_get_wtime();

            if (publish_odometry_without_downsample) {
              /******* Publish odometry *******/

              publish_odometry(pub_odom_aft_mapped, tf_broadcaster);
              if (runtime_pos_log) {
                euler_cur = SO3ToEuler(kf_output.x_.rot);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " "
                         << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " "
                         << kf_output.x_.vel.transpose() << " " << kf_output.x_.omg.transpose()
                         << " " << kf_output.x_.acc.transpose() << " "
                         << kf_output.x_.gravity.transpose() << " " << kf_output.x_.bg.transpose()
                         << " " << kf_output.x_.ba.transpose() << " "
                         << feats_undistort->points.size() << '\n';
              }
            }

            for (int j = 0; j < time_seq[k]; j++) {
              PointType & point_body_j = feats_down_body->points[idx + j + 1];
              PointType & point_world_j = feats_down_world->points[idx + j + 1];
              pointBodyToWorld(&point_body_j, &point_world_j);
            }

            solve_time += omp_get_wtime() - solve_start;

            update_time += omp_get_wtime() - t_update_start;
            idx += time_seq[k];
            // std::cout << "pbp output effect feat num:" << effct_feat_num << '\n';
          }
        } else {
          if (!imu_deque.empty()) {
            imu_last = imu_next;
            imu_next = *(imu_deque.front());

            while (get_time_sec(imu_next.header.stamp) > time_current &&
                   ((get_time_sec(imu_next.header.stamp) <
                     Measures.lidar_beg_time + lidar_time_inte))) {  // >= ?
              if (is_first_frame) {
                {
                  {
                    while (get_time_sec(imu_next.header.stamp) <
                           Measures.lidar_beg_time + lidar_time_inte) {
                      // meas.imu.emplace_back(imu_deque.front()); should add to initialization
                      imu_deque.pop_front();
                      if (imu_deque.empty()) break;
                      imu_last = imu_next;
                      imu_next = *(imu_deque.front());
                    }
                  }
                  break;
                }
                angvel_avr << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;

                acc_avr << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;

                imu_upda_cov = true;
                time_update_last = time_current;
                time_predict_last_const = time_current;

                is_first_frame = false;
              }
              time_current = get_time_sec(imu_next.header.stamp);

              if (!is_first_frame) {
                double dt = time_current - time_predict_last_const;
                {
                  double dt_cov = time_current - time_update_last;
                  if (dt_cov > 0.0) {
                    kf_output.predict(dt_cov, Q_output, input_in, false, true);
                    time_update_last = time_current;
                  }
                  kf_output.predict(dt, Q_output, input_in, true, false);
                }

                time_predict_last_const = time_current;

                angvel_avr << imu_next.angular_velocity.x, imu_next.angular_velocity.y,
                  imu_next.angular_velocity.z;
                acc_avr << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y,
                  imu_next.linear_acceleration.z;
                // acc_avr_norm = acc_avr * G_m_s2 / acc_norm;
                kf_output.update_iterated_dyn_share_IMU();
                if (nhc_max_body_vz > 0.0) {
                  clampBodyVzOnly(kf_output, nhc_max_body_vz + 0.10);
                }
                imu_deque.pop_front();
                if (imu_deque.empty()) break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              } else {
                imu_deque.pop_front();
                if (imu_deque.empty()) break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              }
            }
          }
        }
      } else {
        bool imu_prop_cov = false;
        effct_feat_num = 0;
        if (!time_seq.empty()) {
          double pcl_beg_time = Measures.lidar_beg_time;
          idx = -1;
          for (k = 0; k < time_seq.size(); k++) {
            PointType & point_body = feats_down_body->points[idx + time_seq[k]];
            time_current = point_body.curvature / 1000.0 + pcl_beg_time;
            if (is_first_frame) {
              while (time_current > get_time_sec(imu_next.header.stamp)) {
                imu_deque.pop_front();
                if (imu_deque.empty()) break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              }
              imu_prop_cov = true;

              is_first_frame = false;
              t_last = time_current;
              time_update_last = time_current;
              {
                input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;
                input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
                input_in.acc = input_in.acc * G_m_s2 / acc_norm;
              }
            }

            while (time_current > get_time_sec(imu_next.header.stamp))  // && !imu_deque.empty())
            {
              imu_deque.pop_front();

              input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                imu_last.angular_velocity.z;
              input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                imu_last.linear_acceleration.z;
              input_in.acc = input_in.acc * G_m_s2 / acc_norm;
              double dt = get_time_sec(imu_last.header.stamp) - t_last;

              double dt_cov = get_time_sec(imu_last.header.stamp) - time_update_last;
              if (dt_cov > 0.0) {
                kf_input.predict(dt_cov, Q_input, input_in, false, true);
                time_update_last = get_time_sec(imu_last.header.stamp);  //time_current;
              }
              kf_input.predict(dt, Q_input, input_in, true, false);
              if (nhc_max_body_vz > 0.0) {
                clampBodyVzOnly(kf_input, nhc_max_body_vz + 0.10);
              }
              t_last = get_time_sec(imu_last.header.stamp);
              imu_prop_cov = true;

              if (imu_deque.empty()) break;
              imu_last = imu_next;
              imu_next = *(imu_deque.front());
              // imu_upda_cov = true;
            }
            if (flg_reset) {
              break;
            }
            double dt = time_current - t_last;
            t_last = time_current;
            double propag_start = omp_get_wtime();

            if (!prop_at_freq_of_imu) {
              double dt_cov = time_current - time_update_last;
              if (dt_cov > 0.0) {
                kf_input.predict(dt_cov, Q_input, input_in, false, true);
                time_update_last = time_current;
              }
            }
            kf_input.predict(dt, Q_input, input_in, true, false);

            propag_time += omp_get_wtime() - propag_start;

            double t_update_start = omp_get_wtime();

            if (feats_down_size < 1) {
              RCLCPP_WARN(LOGGER, "No point, skip this scan!\n");

              idx += time_seq[k];
              continue;
            }
            if (!kf_input.update_iterated_dyn_share_modified()) {
              idx = idx + time_seq[k];
              continue;
            }

            solve_start = omp_get_wtime();

            if (publish_odometry_without_downsample) {
              /******* Publish odometry *******/

              publish_odometry(pub_odom_aft_mapped, tf_broadcaster);
              if (runtime_pos_log) {
                euler_cur = SO3ToEuler(kf_input.x_.rot);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " "
                         << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " "
                         << kf_input.x_.vel.transpose() << " " << kf_input.x_.bg.transpose() << " "
                         << kf_input.x_.ba.transpose() << " " << kf_input.x_.gravity.transpose()
                         << " " << feats_undistort->points.size() << '\n';
              }
            }

            for (int j = 0; j < time_seq[k]; j++) {
              PointType & point_body_j = feats_down_body->points[idx + j + 1];
              PointType & point_world_j = feats_down_world->points[idx + j + 1];
              pointBodyToWorld(&point_body_j, &point_world_j);
            }
            solve_time += omp_get_wtime() - solve_start;

            update_time += omp_get_wtime() - t_update_start;
            idx = idx + time_seq[k];
          }
        } else {
          if (!imu_deque.empty()) {
            imu_last = imu_next;
            imu_next = *(imu_deque.front());
            while (get_time_sec(imu_next.header.stamp) > time_current &&
                   ((get_time_sec(imu_next.header.stamp) <
                     Measures.lidar_beg_time + lidar_time_inte))) {  // >= ?
              if (is_first_frame) {
                {
                  {
                    while (get_time_sec(imu_next.header.stamp) <
                           Measures.lidar_beg_time + lidar_time_inte) {
                      imu_deque.pop_front();
                      if (imu_deque.empty()) break;
                      imu_last = imu_next;
                      imu_next = *(imu_deque.front());
                    }
                  }

                  break;
                }
                imu_prop_cov = true;

                t_last = time_current;
                time_update_last = time_current;
                input_in.gyro << imu_last.angular_velocity.x, imu_last.angular_velocity.y,
                  imu_last.angular_velocity.z;
                input_in.acc << imu_last.linear_acceleration.x, imu_last.linear_acceleration.y,
                  imu_last.linear_acceleration.z;
                input_in.acc = input_in.acc * G_m_s2 / acc_norm;

                is_first_frame = false;
              }
              time_current = get_time_sec(imu_next.header.stamp);

              if (!is_first_frame) {
                double dt = time_current - t_last;

                double dt_cov = time_current - time_update_last;
                if (dt_cov > 0.0) {
                  // kf_input.predict(dt_cov, Q_input, input_in, false, true);
                  time_update_last = get_time_sec(imu_next.header.stamp);  //time_current;
                }
                // kf_input.predict(dt, Q_input, input_in, true, false);

                t_last = get_time_sec(imu_next.header.stamp);

                input_in.gyro << imu_next.angular_velocity.x, imu_next.angular_velocity.y,
                  imu_next.angular_velocity.z;
                input_in.acc << imu_next.linear_acceleration.x, imu_next.linear_acceleration.y,
                  imu_next.linear_acceleration.z;
                input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                imu_deque.pop_front();
                if (imu_deque.empty()) break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              } else {
                imu_deque.pop_front();
                if (imu_deque.empty()) break;
                imu_last = imu_next;
                imu_next = *(imu_deque.front());
              }
            }
          }
        }
      }
      // M3D rot_cur_lidar;
      // {
      //     rot_cur_lidar = state.rot_end;
      // }
      // euler_cur = RotMtoEuler(rot_cur_lidar);
      // geoQuat = tf::createQuaternionMsgFromRollPitchYaw
      //                     (euler_cur(0), euler_cur(1), euler_cur(2));
      /*** Optional ground-vehicle body-frame NHC-Z constraint: (R^T * v_world).z ~= 0 ***/
      if (init_map && (nhc_vz_sigma > 0.0 || nhc_max_body_vz > 0.0)) {
        auto applyNhcZ = [&](auto & kf) {
          using CovMat = typename std::decay<decltype(kf.get_P())>::type;
          constexpr int kDim = CovMat::RowsAtCompileTime;
          const Eigen::Vector3d u =
            Eigen::Vector3d(kf.x_.rot(0, 2), kf.x_.rot(1, 2), kf.x_.rot(2, 2)).normalized();
          const double sigma =
            (nhc_lifting && nhc_vz_lift_sigma > 0.0) ? nhc_vz_lift_sigma : nhc_vz_sigma;
          if (sigma > 0.0) {
            const double R_meas = sigma * sigma;
            CovMat P = kf.get_P();
            const Eigen::Matrix3d P_vv = P.template block<3, 3>(12, 12);
            const double S = u.dot(P_vv * u) + R_meas;
            if (std::isfinite(S) && S > 1e-12) {
              const Eigen::Vector3d K_v = (P_vv * u) / S;
              const Eigen::Vector3d v_cur(kf.x_.vel(0), kf.x_.vel(1), kf.x_.vel(2));
              const Eigen::Vector3d v_upd = v_cur - K_v * u.dot(v_cur);
              kf.x_.vel << v_upd(0), v_upd(1), v_upd(2);
              // Suboptimal Joseph-form covariance update (strictly symmetric PSD, zero tilt distortion)
              Eigen::Matrix<double, kDim, 1> K_sub = Eigen::Matrix<double, kDim, 1>::Zero();
              K_sub.template segment<3>(12) = K_v;
              Eigen::Matrix<double, 1, kDim> H = Eigen::Matrix<double, 1, kDim>::Zero();
              H.template segment<3>(12) = u.transpose();
              const CovMat I_KH = CovMat::Identity() - K_sub * H;
              P = I_KH * P * I_KH.transpose() + R_meas * (K_sub * K_sub.transpose());
              P = 0.5 * (P + P.transpose());
              kf.change_P(P);
            }
          }
          if (nhc_max_body_vz > 0.0) {
            // Keep ceiling at nhc_max_body_vz (0.35 m/s) even during 0.10 m/s 4-bar lifter strokes.
            clampBodyVzOnly(kf, nhc_max_body_vz);
          }
        };
        if (use_imu_as_input) {
          applyNhcZ(kf_input);
        } else {
          applyNhcZ(kf_output);
        }
      }

      /******* T3.2 Point-LIO divergence health watchdog (block dirty/NaN publish + EKF reset) *******/
      {
        const Eigen::Vector3d cur_pos = use_imu_as_input
          ? Eigen::Vector3d(kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2))
          : Eigen::Vector3d(kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2));
        const Eigen::Matrix3d cur_rot = use_imu_as_input
          ? Eigen::Quaterniond(kf_input.x_.rot).toRotationMatrix()
          : Eigen::Quaterniond(kf_output.x_.rot).toRotationMatrix();
        const Eigen::Vector3d cur_vel = use_imu_as_input
          ? Eigen::Vector3d(kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2))
          : Eigen::Vector3d(kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2));
        bool wd_lifting = false;
        {
          const double now_s = nh->now().seconds();
          std::lock_guard<std::mutex> lk(lifter_mtx);
          wd_lifting = !lifter_transformable ||
                       (lift_settled_since_sec >= 0.0 &&
                        (now_s - lift_settled_since_sec) < 0.35);
        }
        const double wd_wall_s = std::chrono::duration<double>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        const auto wd_dec = lio_health_watchdog.evaluateFrame(
          lidar_end_time, cur_pos, cur_rot, cur_vel, wd_lifting, wd_wall_s);
        if (!wd_dec.allow_publish) {
          const bool soft_clamped =
            (wd_dec.fault == point_lio::LioHealthFault::SPEED_EXCEEDED &&
             wd_dec.soft_vel_clamp_recommended && !wd_dec.request_ekf_reset);
          if (soft_clamped) {
            auto clampVelNorm = [](auto & kf, double max_spd) {
              const Eigen::Vector3d v(kf.x_.vel(0), kf.x_.vel(1), kf.x_.vel(2));
              const double n = v.norm();
              if (n > max_spd && n > 1e-9) {
                const Eigen::Vector3d vc = v * (max_spd / n);
                kf.x_.vel << vc(0), vc(1), vc(2);
              }
            };
            if (use_imu_as_input) {
              clampVelNorm(kf_input, 3.0);
            } else {
              clampVelNorm(kf_output, 3.0);
            }
          }
          RCLCPP_ERROR_THROTTLE(
            LOGGER, *nh->get_clock(), 1000,
            "[PLIO_WATCHDOG] Blocked dirty LIO frame (%s): jump=%.2fm dz=%.2fm spd=%.2fm/s "
            "consec=%zu reset=%s%s",
            point_lio::lioHealthFaultToString(wd_dec.fault), wd_dec.pos_jump_m, wd_dec.z_jump_m,
            wd_dec.speed_m_s, lio_health_watchdog.consecutiveFaults(),
            wd_dec.request_ekf_reset ? "YES" : "no",
            soft_clamped ? " (clamped vel -> 3.0m/s)" : "");
          if (wd_dec.request_ekf_reset) {
            watchdog_reset_pending = true;
            flg_reset = true;
            std::lock_guard<std::mutex> lk(fast_odom_mtx);
            imu_odom_predictor.reset();
          }
          rate.sleep();
          continue;
        }
        last_good_lio_pos = cur_pos;
        last_good_lio_yaw = std::atan2(cur_rot(1, 0), cur_rot(0, 0));
        has_last_good_lio_pose = true;
      }

      /******* Publish odometry downsample *******/
      if (!publish_odometry_without_downsample) {
        publish_odometry(pub_odom_aft_mapped, tf_broadcaster);
      }
      if (fast_odom_enable) {
        auto update_fast_anchor = [&](const auto & kf) {
          std::lock_guard<std::mutex> lk(fast_odom_mtx);
          imu_odom_predictor.resetAnchorAndReplay(
            lidar_end_time,
            Eigen::Vector3d(kf.x_.pos(0), kf.x_.pos(1), kf.x_.pos(2)),
            Eigen::Quaterniond(kf.x_.rot).toRotationMatrix(),
            Eigen::Vector3d(kf.x_.vel(0), kf.x_.vel(1), kf.x_.vel(2)),
            Eigen::Vector3d(kf.x_.bg(0), kf.x_.bg(1), kf.x_.bg(2)),
            Eigen::Vector3d(kf.x_.ba(0), kf.x_.ba(1), kf.x_.ba(2)),
            Eigen::Vector3d(kf.x_.gravity(0), kf.x_.gravity(1), kf.x_.gravity(2)));
        };
        if (use_imu_as_input) {
          update_fast_anchor(kf_input);
        } else {
          update_fast_anchor(kf_output);
        }
        publish_fast_odom_if_due(true);
      }

      /*** classify dynamic objects & update 3D free-space visibility BEFORE MapIncremental ***/
      if (dyn_filter_params.enable && feats_down_size > 0) {
        const double t_dyn0 = omp_get_wtime();
        const Eigen::Vector3d sensor_origin =
          use_imu_as_input ? Eigen::Vector3d(kf_input.x_.pos) : Eigen::Vector3d(kf_output.x_.pos);
        dyn_pts_world_buf.resize(feats_down_world->size());
        for (size_t i = 0; i < feats_down_world->size(); ++i) {
          const auto & p = feats_down_world->points[i];
          dyn_pts_world_buf[i] = Eigen::Vector3d(p.x, p.y, p.z);
        }
        bool pause_lift = false;
        {
          const double now_s = nh->now().seconds();
          std::lock_guard<std::mutex> lk(lifter_mtx);
          pause_lift = !lifter_transformable ||
                       (lift_settled_since_sec >= 0.0 &&
                        (now_s - lift_settled_since_sec) < dyn_lift_settle_sec);
        }
        const double cur_r22 = use_imu_as_input ? kf_input.x_.rot(2, 2) : kf_output.x_.rot(2, 2);
        const double cur_tilt_deg =
          std::acos(std::clamp(cur_r22, -1.0, 1.0)) * (180.0 / M_PI);
        const double cur_vz =
          std::abs(use_imu_as_input ? kf_input.x_.vel(2) : kf_output.x_.vel(2));
        const bool is_tilted = (dyn_max_tilt_deg > 0.0) && (cur_tilt_deg > dyn_max_tilt_deg);
        const bool is_fast_vz =
          (dyn_max_non_lift_vz_m_s > 0.0) && (cur_vz > dyn_max_non_lift_vz_m_s);
        const bool pause_free = pause_lift || is_tilted || is_fast_vz;
        const auto dyn_st = dyn_voxel_filter.classifyAndUpdate(
          sensor_origin, dyn_pts_world_buf, lidar_end_time, pause_free, point_is_dynamic_frame,
          pause_lift);
        if (dyn_st.z_jump_reset) {
          RCLCPP_WARN_THROTTLE(
            LOGGER, *nh->get_clock(), 2000,
            "[PLIO_DYN] Non-lift Z-jump reset triggered (z=%.3fm, tilt=%.1fdeg, |vz|=%.2fm/s)",
            sensor_origin.z(), cur_tilt_deg, cur_vz);
        }
        const double dyn_ms = (omp_get_wtime() - t_dyn0) * 1000.0;
        ++dyn_diag_frames;
        dyn_diag_pts_sum += dyn_st.dynamic_points;
        dyn_diag_ekf_skip_sum += dyn_ekf_skipped_in_frame;
        if (dyn_st.fallback_triggered) {
          ++dyn_diag_fallbacks;
        }
        dyn_diag_ms_sum += dyn_ms;
        if (dyn_diag_frames % 50U == 0U) {
          const double n_f = static_cast<double>(dyn_diag_frames);
          RCLCPP_INFO(
            LOGGER,
            "[PLIO_DYN] frames=%zu avg_dyn_pts=%.1f avg_ekf_skip=%.1f fb=%zu avg=%.2fms",
            dyn_diag_frames, static_cast<double>(dyn_diag_pts_sum) / n_f,
            static_cast<double>(dyn_diag_ekf_skip_sum) / n_f, dyn_diag_fallbacks,
            dyn_diag_ms_sum / n_f);
        }
      } else {
        point_is_dynamic_frame.clear();
      }

      /*** add the feature points to map ***/
      t3 = omp_get_wtime();
      if (feats_down_size > 4) {
        if (enable_prior_pcd) {
          sleep_time++;
          if (sleep_time > 200) {
            MapIncremental();
          }
        } else {
          MapIncremental();
        }
      }
      t5 = omp_get_wtime();
      /******* Publish points *******/
      if (path_en) publish_path(pub_path);
      if (scan_pub_en || pcd_save_en) {
        publish_frame_world(
          pub_laser_cloud_full_res, pub_laser_cloud_static, pub_laser_cloud_dynamic);
      }
      if (scan_pub_en && scan_body_pub_en) publish_frame_body(pub_laser_cloud_full_res_body);

      /*** Debug variables Logging ***/
      if (runtime_pos_log) {
        frame_num++;
        aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
        {
          aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + update_time / frame_num;
        }
        aver_time_match = aver_time_match * (frame_num - 1) / frame_num + (match_time) / frame_num;
        aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + solve_time / frame_num;
        aver_time_propag = aver_time_propag * (frame_num - 1) / frame_num + propag_time / frame_num;
        T1[time_log_counter] = Measures.lidar_beg_time;
        s_plot[time_log_counter] = t5 - t0;
        s_plot2[time_log_counter] = feats_undistort->points.size();
        s_plot3[time_log_counter] = aver_time_consu;
        time_log_counter++;
        printf(
          "[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: "
          "%0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f \n",
          t1 - t0, aver_time_match, aver_time_solve, t3 - t1, t5 - t3, aver_time_consu,
          aver_time_icp, aver_time_propag);
        if (!publish_odometry_without_downsample) {
          if (!use_imu_as_input) {
            euler_cur = SO3ToEuler(kf_output.x_.rot);
            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " "
                     << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " "
                     << kf_output.x_.vel.transpose() << " " << kf_output.x_.omg.transpose() << " "
                     << kf_output.x_.acc.transpose() << " " << kf_output.x_.gravity.transpose()
                     << " " << kf_output.x_.bg.transpose() << " " << kf_output.x_.ba.transpose()
                     << " " << feats_undistort->points.size() << '\n';
          } else {
            euler_cur = SO3ToEuler(kf_input.x_.rot);
            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " "
                     << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " "
                     << kf_input.x_.vel.transpose() << " " << kf_input.x_.bg.transpose() << " "
                     << kf_input.x_.ba.transpose() << " " << kf_input.x_.gravity.transpose() << " "
                     << feats_undistort->points.size() << '\n';
          }
        }
        dump_lio_state_to_log(fp);
      }
    } else {
      double gap_sec = 0.0;
      const double now_wall_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      if (lio_health_watchdog.isSensorGapExceeded(now_wall_s, &gap_sec)) {
        RCLCPP_WARN_THROTTLE(
          LOGGER, *nh->get_clock(), 2000,
          "[PLIO_WATCHDOG] No LiDAR scan synchronized for %.2fs (> %.2fs)",
          gap_sec, lio_health_watchdog.params().max_sensor_gap_sec);
      }
    }
    rate.sleep();
  }
  if (fast_odom_thread.joinable()) {
    fast_odom_exec.cancel();
    fast_odom_thread.join();
  }
  //--------------------------save map-----------------------------------
  // 1. make sure you have enough memories
  // 2. noted that pcd save will influence the real-time performances
  if (!pcl_wait_save->empty() && pcd_save_en) {
    string file_name = string("scans.pcd");
    string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
    pcl::PCDWriter pcd_writer;
    RCLCPP_INFO(
      LOGGER,
      "Saving final 3D point cloud to %s (%zu points, in=%zu dedup_skip=%zu z_filt=%zu)",
      all_points_dir.c_str(), pcl_wait_save->size(), pcd_save_accumulator.totalInputPoints(),
      pcd_save_accumulator.totalDedupSkipped(), pcd_save_accumulator.totalZFiltered());
    int ret = pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    if (ret == 0) {
      RCLCPP_INFO(LOGGER, "Saved final 3D point cloud: %s", all_points_dir.c_str());
    } else {
      RCLCPP_ERROR(
        LOGGER, "Failed to save final 3D point cloud: %s (code %d)", all_points_dir.c_str(),
        ret);
    }
  }
  fout_out.close();
  fout_imu_pbp.close();
  return 0;
}
