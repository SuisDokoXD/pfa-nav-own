// #include <../include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp>
#include "Estimator.h"

PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
std::vector<int> time_seq;
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI(10000, 1));
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI(10000, 1));
std::vector<V3D> pbody_list;
std::vector<PointVector> Nearest_Points;
std::shared_ptr<IVoxType> ivox_ = nullptr;  // localmap in ivox
std::vector<float> pointSearchSqDis(NUM_MATCH_POINTS);
std::vector<std::uint8_t> point_selected_surf;
std::vector<M3D> crossmat_list;
int effct_feat_num = 0;
int k = 0;
int idx = -1;
esekfom::esekf<state_input, 24, input_ikfom> kf_input;
esekfom::esekf<state_output, 30, input_ikfom> kf_output;
input_ikfom input_in;
V3D angvel_avr, acc_avr, acc_avr_norm;
int feats_down_size = 0;
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);
double G_m_s2 = 9.81;
point_lio_dyn::DynamicVoxelFilter dyn_voxel_filter;
std::vector<std::uint8_t> point_is_dynamic_frame;
std::size_t dyn_ekf_processed_in_frame = 0;
std::size_t dyn_ekf_skipped_in_frame = 0;
bool dyn_ekf_filter_active = false;

Eigen::Matrix<double, 24, 24> process_noise_cov_input()
{
  Eigen::Matrix<double, 24, 24> cov;
  cov.setZero();
  cov.block<3, 3>(3, 3).diagonal() << gyr_cov_input, gyr_cov_input, gyr_cov_input;
  cov.block<3, 3>(12, 12).diagonal() << acc_cov_input, acc_cov_input, acc_cov_input;
  cov.block<3, 3>(15, 15).diagonal() << b_gyr_cov, b_gyr_cov, b_gyr_cov;
  cov.block<3, 3>(18, 18).diagonal() << b_acc_cov, b_acc_cov, b_acc_cov;
  // MTK::get_cov<process_noise_input>::type cov = MTK::get_cov<process_noise_input>::type::Zero();
  // MTK::setDiagonal<process_noise_input, vect3, 0>(cov, &process_noise_input::ng, gyr_cov_input);// 0.03
  // MTK::setDiagonal<process_noise_input, vect3, 3>(cov, &process_noise_input::na, acc_cov_input); // *dt 0.01 0.01 * dt * dt 0.05
  // MTK::setDiagonal<process_noise_input, vect3, 6>(cov, &process_noise_input::nbg, b_gyr_cov); // *dt 0.00001 0.00001 * dt *dt 0.3 //0.001 0.0001 0.01
  // MTK::setDiagonal<process_noise_input, vect3, 9>(cov, &process_noise_input::nba, b_acc_cov);   //0.001 0.05 0.0001/out 0.01
  return cov;
}

Eigen::Matrix<double, 30, 30> process_noise_cov_output()
{
  Eigen::Matrix<double, 30, 30> cov;
  cov.setZero();
  cov.block<3, 3>(12, 12).diagonal() << vel_cov, vel_cov, vel_cov;
  cov.block<3, 3>(15, 15).diagonal() << gyr_cov_output, gyr_cov_output, gyr_cov_output;
  cov.block<3, 3>(18, 18).diagonal() << acc_cov_output, acc_cov_output, acc_cov_output;
  cov.block<3, 3>(24, 24).diagonal() << b_gyr_cov, b_gyr_cov, b_gyr_cov;
  cov.block<3, 3>(27, 27).diagonal() << b_acc_cov, b_acc_cov, b_acc_cov;
  return cov;
}

Eigen::Matrix<double, 24, 1> get_f_input(state_input & s, const input_ikfom & in)
{
  Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
  vect3 omega;
  in.gyro.boxminus(omega, s.bg);
  vect3 a_inertial = s.rot * (in.acc - s.ba);  // .normalized()
  for (int i = 0; i < 3; i++) {
    res(i) = s.vel[i];
    res(i + 3) = omega[i];
    res(i + 12) = a_inertial[i] + s.gravity[i];
  }
  return res;
}

Eigen::Matrix<double, 30, 1> get_f_output(state_output & s, const input_ikfom & in)
{
  Eigen::Matrix<double, 30, 1> res = Eigen::Matrix<double, 30, 1>::Zero();
  vect3 a_inertial = s.rot * s.acc;  // .normalized()
  for (int i = 0; i < 3; i++) {
    res(i) = s.vel[i];
    res(i + 3) = s.omg[i];
    res(i + 12) = a_inertial[i] + s.gravity[i];
  }
  return res;
}

Eigen::Matrix<double, 24, 24> df_dx_input(state_input & s, const input_ikfom & in)
{
  Eigen::Matrix<double, 24, 24> cov = Eigen::Matrix<double, 24, 24>::Zero();
  cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
  vect3 acc_;
  in.acc.boxminus(acc_, s.ba);
  vect3 omega;
  in.gyro.boxminus(omega, s.bg);
  cov.template block<3, 3>(12, 3) = -s.rot * MTK::hat(acc_);  // .normalized().toRotationMatrix()
  cov.template block<3, 3>(12, 18) = -s.rot;                  //.normalized().toRotationMatrix();
  // Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
  // Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
  // s.S2_Mx(grav_matrix, vec, 21);
  cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity();  // grav_matrix;
  cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
  return cov;
}

Eigen::Matrix<double, 30, 30> df_dx_output(state_output & s, const input_ikfom & in)
{
  Eigen::Matrix<double, 30, 30> cov = Eigen::Matrix<double, 30, 30>::Zero();
  cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
  cov.template block<3, 3>(12, 3) = -s.rot * MTK::hat(s.acc);  // .normalized().toRotationMatrix()
  cov.template block<3, 3>(12, 18) = s.rot;                    //.normalized().toRotationMatrix();
  // Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
  // Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
  // s.S2_Mx(grav_matrix, vec, 21);
  cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity();  // grav_matrix;
  cov.template block<3, 3>(3, 15) = Eigen::Matrix3d::Identity();
  return cov;
}

void h_model_input(
  state_input & s, Eigen::Matrix3d cov_p, Eigen::Matrix3d cov_R,
  esekfom::dyn_share_modified<double> & ekfom_data)
{
  bool match_in_map = false;
  VF(4) pabcd;
  pabcd.setZero();
  normvec->resize(time_seq[k]);
  int effect_num_k = 0;
  // 上界与 laserMapping.cpp 里的 resize 一致：越界即停止消耗本段点，不抛异常。
  const int body_list_size =
    static_cast<int>(std::min(pbody_list.size(), point_selected_surf.size()));
  for (int j = 0; j < time_seq[k] && idx + j + 1 < body_list_size; j++) {
    PointType & point_body_j = feats_down_body->points[idx + j + 1];
    PointType & point_world_j = feats_down_world->points[idx + j + 1];
    pointBodyToWorld(&point_body_j, &point_world_j);
    if (dyn_ekf_filter_active) {
      ++dyn_ekf_processed_in_frame;
      const bool ratio_safe =
        (dyn_ekf_processed_in_frame < 60U) ||
        (static_cast<double>(dyn_ekf_skipped_in_frame) <
         dyn_filter_params.max_dynamic_ratio * static_cast<double>(dyn_ekf_processed_in_frame));
      if (ratio_safe &&
          dyn_voxel_filter.isPointActiveFreeForEkf(
            point_world_j.x, point_world_j.y, point_world_j.z, s.pos(2), lidar_end_time))
      {
        point_selected_surf[idx + j + 1] = false;
        ++dyn_ekf_skipped_in_frame;
        continue;
      }
    }
    V3D p_body = pbody_list[idx + j + 1];
    double p_norm = p_body.norm();
    V3D p_world;
    p_world << point_world_j.x, point_world_j.y, point_world_j.z;
    {
      auto & points_near = Nearest_Points[idx + j + 1];
      ivox_->GetClosestPoint(point_world_j, points_near, NUM_MATCH_POINTS);  //
      if ((points_near.size() <
           NUM_MATCH_POINTS))  // || pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5) // 5)
      {
        point_selected_surf[idx + j + 1] = false;
      } else {
        point_selected_surf[idx + j + 1] = false;
        bool near_span_ok = true;
        if (max_plane_search_dist > 0.0) {
          const double max_sq = max_plane_search_dist * max_plane_search_dist;
          for (const auto & np : points_near) {
            const double dx = np.x - point_world_j.x;
            const double dy = np.y - point_world_j.y;
            const double dz = np.z - point_world_j.z;
            if (dx * dx + dy * dy + dz * dz > max_sq) {
              near_span_ok = false;
              break;
            }
          }
        }
        if (near_span_ok && esti_plane(pabcd, points_near, plane_thr))  //(planeValid)
        {
          float pd2 = fabs(
            pabcd(0) * point_world_j.x + pabcd(1) * point_world_j.y + pabcd(2) * point_world_j.z +
            pabcd(3));
          if (p_norm > match_s * pd2 * pd2) {
            if (plane_huber_thresh > 0.0 && pd2 > plane_huber_thresh) {
              // Exact IRLS Huber sqrt-weight capping outlier plane residual influence at thresh
              const float w = std::sqrt(static_cast<float>(plane_huber_thresh) / pd2);
              pabcd *= w;
            }
            point_selected_surf[idx + j + 1] = true;
            normvec->points[j].x = pabcd(0);
            normvec->points[j].y = pabcd(1);
            normvec->points[j].z = pabcd(2);
            normvec->points[j].intensity = pabcd(3);
            effect_num_k++;
          }
        }
      }
    }
  }
  if (effect_num_k == 0) {
    ekfom_data.valid = false;
    return;
  }
  ekfom_data.M_Noise = laser_point_cov;
  ekfom_data.h_x.resize(effect_num_k, 12);
  ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_num_k, 12);
  ekfom_data.z.resize(effect_num_k);
  int m = 0;

  for (int j = 0; j < time_seq[k] && idx + j + 1 < body_list_size; j++) {
    // ekfom_data.converge = false;
    if (point_selected_surf[idx + j + 1]) {
      V3D norm_vec(normvec->points[j].x, normvec->points[j].y, normvec->points[j].z);

      if (extrinsic_est_en) {
        V3D p_body = pbody_list[idx + j + 1];
        M3D p_crossmat, p_imu_crossmat;
        p_crossmat << SKEW_SYM_MATRX(p_body);
        V3D point_imu = s.offset_R_L_I * p_body + s.offset_T_L_I;
        p_imu_crossmat << SKEW_SYM_MATRX(point_imu);
        V3D C(s.rot.transpose() * norm_vec);
        V3D A(p_imu_crossmat * C);
        V3D B(p_crossmat * s.offset_R_L_I.transpose() * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2),
          VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
      } else {
        M3D point_crossmat = crossmat_list[idx + j + 1];
        V3D C(s.rot.transpose() * norm_vec);  // conjugate().normalized()
        V3D A(point_crossmat * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2),
          VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      }
      ekfom_data.z(m) = -norm_vec(0) * feats_down_world->points[idx + j + 1].x -
                        norm_vec(1) * feats_down_world->points[idx + j + 1].y -
                        norm_vec(2) * feats_down_world->points[idx + j + 1].z -
                        normvec->points[j].intensity;

      m++;
    }
  }
  effct_feat_num += effect_num_k;
}

void h_model_output(
  state_output & s, Eigen::Matrix3d cov_p, Eigen::Matrix3d cov_R,
  esekfom::dyn_share_modified<double> & ekfom_data)
{
  bool match_in_map = false;
  VF(4) pabcd;
  pabcd.setZero();
  normvec->resize(time_seq[k]);
  int effect_num_k = 0;
  const int body_list_size =
    static_cast<int>(std::min(pbody_list.size(), point_selected_surf.size()));
  for (int j = 0; j < time_seq[k] && idx + j + 1 < body_list_size; j++) {
    PointType & point_body_j = feats_down_body->points[idx + j + 1];
    PointType & point_world_j = feats_down_world->points[idx + j + 1];
    pointBodyToWorld(&point_body_j, &point_world_j);
    if (dyn_ekf_filter_active) {
      ++dyn_ekf_processed_in_frame;
      const bool ratio_safe =
        (dyn_ekf_processed_in_frame < 60U) ||
        (static_cast<double>(dyn_ekf_skipped_in_frame) <
         dyn_filter_params.max_dynamic_ratio * static_cast<double>(dyn_ekf_processed_in_frame));
      if (ratio_safe &&
          dyn_voxel_filter.isPointActiveFreeForEkf(
            point_world_j.x, point_world_j.y, point_world_j.z, s.pos(2), lidar_end_time))
      {
        point_selected_surf[idx + j + 1] = false;
        ++dyn_ekf_skipped_in_frame;
        continue;
      }
    }
    V3D p_body = pbody_list[idx + j + 1];
    double p_norm = p_body.norm();
    V3D p_world;
    p_world << point_world_j.x, point_world_j.y, point_world_j.z;
    {
      auto & points_near = Nearest_Points[idx + j + 1];

      ivox_->GetClosestPoint(point_world_j, points_near, NUM_MATCH_POINTS);  //

      if ((points_near.size() <
           NUM_MATCH_POINTS))  // || pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5)
      {
        point_selected_surf[idx + j + 1] = false;
      } else {
        point_selected_surf[idx + j + 1] = false;
        bool near_span_ok = true;
        if (max_plane_search_dist > 0.0) {
          const double max_sq = max_plane_search_dist * max_plane_search_dist;
          for (const auto & np : points_near) {
            const double dx = np.x - point_world_j.x;
            const double dy = np.y - point_world_j.y;
            const double dz = np.z - point_world_j.z;
            if (dx * dx + dy * dy + dz * dz > max_sq) {
              near_span_ok = false;
              break;
            }
          }
        }
        if (near_span_ok && esti_plane(pabcd, points_near, plane_thr))  //(planeValid)
        {
          float pd2 = fabs(
            pabcd(0) * point_world_j.x + pabcd(1) * point_world_j.y + pabcd(2) * point_world_j.z +
            pabcd(3));
          if (p_norm > match_s * pd2 * pd2) {
            if (plane_huber_thresh > 0.0 && pd2 > plane_huber_thresh) {
              // Exact IRLS Huber sqrt-weight capping outlier plane residual influence at thresh
              const float w = std::sqrt(static_cast<float>(plane_huber_thresh) / pd2);
              pabcd *= w;
            }
            point_selected_surf[idx + j + 1] = true;
            normvec->points[j].x = pabcd(0);
            normvec->points[j].y = pabcd(1);
            normvec->points[j].z = pabcd(2);
            normvec->points[j].intensity = pabcd(3);
            effect_num_k++;
          }
        }
      }
    }
  }
  if (effect_num_k == 0) {
    ekfom_data.valid = false;
    return;
  }
  ekfom_data.M_Noise = laser_point_cov;
  ekfom_data.h_x.resize(effect_num_k, 12);
  ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_num_k, 12);
  ekfom_data.z.resize(effect_num_k);
  int m = 0;
  for (int j = 0; j < time_seq[k] && idx + j + 1 < body_list_size; j++) {
    // ekfom_data.converge = false;
    if (point_selected_surf[idx + j + 1]) {
      V3D norm_vec(normvec->points[j].x, normvec->points[j].y, normvec->points[j].z);
      if (extrinsic_est_en) {
        V3D p_body = pbody_list[idx + j + 1];
        M3D p_crossmat, p_imu_crossmat;
        p_crossmat << SKEW_SYM_MATRX(p_body);
        V3D point_imu = s.offset_R_L_I * p_body + s.offset_T_L_I;
        p_imu_crossmat << SKEW_SYM_MATRX(point_imu);
        V3D C(s.rot.transpose() * norm_vec);
        V3D A(p_imu_crossmat * C);
        V3D B(p_crossmat * s.offset_R_L_I.transpose() * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2),
          VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
      } else {
        M3D point_crossmat = crossmat_list[idx + j + 1];
        V3D C(s.rot.transpose() * norm_vec);  // conjugate().normalized()
        V3D A(point_crossmat * C);
        ekfom_data.h_x.block<1, 12>(m, 0) << norm_vec(0), norm_vec(1), norm_vec(2),
          VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      }
      ekfom_data.z(m) = -norm_vec(0) * feats_down_world->points[idx + j + 1].x -
                        norm_vec(1) * feats_down_world->points[idx + j + 1].y -
                        norm_vec(2) * feats_down_world->points[idx + j + 1].z -
                        normvec->points[j].intensity;

      m++;
    }
  }
  effct_feat_num += effect_num_k;
}

void h_model_IMU_output(state_output & s, esekfom::dyn_share_modified<double> & ekfom_data)
{
  std::memset(ekfom_data.satu_check, false, 6);
  ekfom_data.z_IMU.block<3, 1>(0, 0) = angvel_avr - s.omg - s.bg;
  const double acc_scale = (acc_norm > 1e-6) ? (G_m_s2 / acc_norm) : 1.0;
  ekfom_data.z_IMU.block<3, 1>(3, 0) = acc_avr * acc_scale - s.acc - s.ba;
  ekfom_data.R_IMU << imu_meas_omg_cov, imu_meas_omg_cov, imu_meas_omg_cov, imu_meas_acc_cov,
    imu_meas_acc_cov, imu_meas_acc_cov;
  if (check_satu) {
    if (fabs(angvel_avr(0)) >= 0.99 * satu_gyro) {
      ekfom_data.satu_check[0] = true;
      ekfom_data.z_IMU(0) = 0.0;
    }

    if (fabs(angvel_avr(1)) >= 0.99 * satu_gyro) {
      ekfom_data.satu_check[1] = true;
      ekfom_data.z_IMU(1) = 0.0;
    }

    if (fabs(angvel_avr(2)) >= 0.99 * satu_gyro) {
      ekfom_data.satu_check[2] = true;
      ekfom_data.z_IMU(2) = 0.0;
    }

    if (fabs(acc_avr(0)) >= 0.99 * satu_acc) {
      ekfom_data.satu_check[3] = true;
      ekfom_data.z_IMU(3) = 0.0;
    }

    if (fabs(acc_avr(1)) >= 0.99 * satu_acc) {
      ekfom_data.satu_check[4] = true;
      ekfom_data.z_IMU(4) = 0.0;
    }

    if (fabs(acc_avr(2)) >= 0.99 * satu_acc) {
      ekfom_data.satu_check[5] = true;
      ekfom_data.z_IMU(5) = 0.0;
    }
  }
}

void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
  V3D p_body(pi->x, pi->y, pi->z);

  V3D p_global;
  if (extrinsic_est_en) {
    if (!use_imu_as_input) {
      p_global =
        kf_output.x_.rot * (kf_output.x_.offset_R_L_I * p_body + kf_output.x_.offset_T_L_I) +
        kf_output.x_.pos;
    } else {
      p_global = kf_input.x_.rot * (kf_input.x_.offset_R_L_I * p_body + kf_input.x_.offset_T_L_I) +
                 kf_input.x_.pos;
    }
  } else {
    if (!use_imu_as_input) {
      p_global = kf_output.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) +
                 kf_output.x_.pos;  // .normalized()
    } else {
      p_global = kf_input.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) +
                 kf_input.x_.pos;  // .normalized()
    }
  }

  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}