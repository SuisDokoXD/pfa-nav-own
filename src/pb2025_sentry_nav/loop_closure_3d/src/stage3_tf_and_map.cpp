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

#include "loop_closure_3d/stage3_tf_and_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace loop_closure_3d
{
namespace
{

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kMaxMmCoord = 32.0;  // safely inside int16_t (+/- 32767 mm)

inline std::uint16_t saturatingAdd(std::uint16_t cur, std::uint16_t add)
{
  const std::uint32_t sum = static_cast<std::uint32_t>(cur) + static_cast<std::uint32_t>(add);
  return static_cast<std::uint16_t>(std::min<std::uint32_t>(sum, 60000U));
}

}  // namespace

double wrapAngleRad(double rad)
{
  if (!std::isfinite(rad)) {
    return 0.0;
  }
  double a = std::fmod(rad + M_PI, 2.0 * M_PI);
  if (a < 0.0) {
    a += 2.0 * M_PI;
  }
  return a - M_PI;
}

Pose2D Pose2D::fromIsometry3d(const Eigen::Isometry3d & T)
{
  const Eigen::Matrix3d & R = T.rotation();
  return Pose2D{
    T.translation().x(),
    T.translation().y(),
    wrapAngleRad(std::atan2(R(1, 0), R(0, 0)))};
}

Eigen::Isometry3d Pose2D::toIsometry3d() const
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << x, y, 0.0;
  T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return T;
}

Pose2D Pose2D::inverse() const
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Pose2D{
    -(c * x + s * y),
    -(-s * x + c * y),
    wrapAngleRad(-yaw)};
}

Pose2D Pose2D::compose(const Pose2D & rhs) const
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Pose2D{
    x + c * rhs.x - s * rhs.y,
    y + s * rhs.x + c * rhs.y,
    wrapAngleRad(yaw + rhs.yaw)};
}

void Pose2D::transformPoint(double lx, double ly, double & wx, double & wy) const
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  wx = x + c * lx - s * ly;
  wy = y + s * lx + c * ly;
}

Pose2D computeMapToOdom2D(
  const Eigen::Isometry3d & T_map_kf,
  const Eigen::Isometry3d & T_odom_kf)
{
  return Pose2D::fromIsometry3d(T_map_kf).compose(Pose2D::fromIsometry3d(T_odom_kf).inverse());
}

SlewLimitedTf2D::SlewLimitedTf2D(const SlewTfParams & params)
: params_(params)
{
}

void SlewLimitedTf2D::reset()
{
  target_m2o_ = Pose2D::identity();
  published_m2o_ = Pose2D::identity();
}

void SlewLimitedTf2D::setParams(const SlewTfParams & params)
{
  params_ = params;
}

void SlewLimitedTf2D::setTarget(const Pose2D & target_m2o)
{
  if (!std::isfinite(target_m2o.x) || !std::isfinite(target_m2o.y) ||
      !std::isfinite(target_m2o.yaw))
  {
    return;
  }
  target_m2o_ = Pose2D{target_m2o.x, target_m2o.y, wrapAngleRad(target_m2o.yaw)};
}

SlewStepResult SlewLimitedTf2D::step(bool frozen, const Pose2D & robot_odom_pose_2d)
{
  SlewStepResult res;
  res.was_frozen = frozen;

  const Pose2D p_map_pub = published_m2o_.compose(robot_odom_pose_2d);
  const Pose2D p_map_tgt = target_m2o_.compose(robot_odom_pose_2d);

  const double dx = p_map_tgt.x - p_map_pub.x;
  const double dy = p_map_tgt.y - p_map_pub.y;
  const double d_trans = std::hypot(dx, dy);
  const double d_yaw = wrapAngleRad(p_map_tgt.yaw - p_map_pub.yaw);

  if (frozen) {
    res.published_m2o = published_m2o_;
    res.remaining_trans_m = d_trans;
    res.remaining_yaw_rad = std::abs(d_yaw);
    return res;
  }

  constexpr double kEpsTrans = 1e-6;
  constexpr double kEpsYaw = 1e-6;
  if (d_trans <= kEpsTrans && std::abs(d_yaw) <= kEpsYaw) {
    published_m2o_ = target_m2o_;
    res.published_m2o = published_m2o_;
    return res;
  }

  const double max_t = std::max(1e-4, params_.max_trans_step_m);
  const double max_y = std::max(1e-4, params_.max_yaw_step_rad);

  double step_x = dx;
  double step_y = dy;
  double step_t = d_trans;
  if (d_trans > max_t) {
    const double scale = max_t / d_trans;
    step_x *= scale;
    step_y *= scale;
    step_t = max_t;
  }

  const double step_yaw = std::clamp(d_yaw, -max_y, max_y);

  const Pose2D p_map_next{
    p_map_pub.x + step_x,
    p_map_pub.y + step_y,
    wrapAngleRad(p_map_pub.yaw + step_yaw)};

  const double rem_t = std::max(0.0, d_trans - step_t);
  const double rem_y = std::max(0.0, std::abs(d_yaw) - std::abs(step_yaw));
  if (rem_t <= kEpsTrans && rem_y <= kEpsYaw) {
    published_m2o_ = target_m2o_;
  } else {
    published_m2o_ = p_map_next.compose(robot_odom_pose_2d.inverse());
  }

  res.published_m2o = published_m2o_;
  res.robot_trans_step_m = step_t;
  res.robot_yaw_step_rad = std::abs(step_yaw);
  res.remaining_trans_m = rem_t;
  res.remaining_yaw_rad = rem_y;
  res.moved = (step_t > kEpsTrans || std::abs(step_yaw) > kEpsYaw);
  return res;
}

std::size_t Map2DRasterizer::filterDynamicCells2D(
  std::vector<RawPoint2DI> & odom_points,
  const std::vector<std::pair<float, float>> & dynamic_xy_odom,
  double mask_radius_m)
{
  if (odom_points.empty() || dynamic_xy_odom.empty() || mask_radius_m <= 1e-4) {
    return 0;
  }

  const double r = mask_radius_m;
  const double r_sq = r * r;
  const double inv_cell = 1.0 / r;

  auto keyOf = [](std::int32_t cx, std::int32_t cy) -> std::uint64_t {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32U) ^
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
  };

  std::unordered_map<std::uint64_t, std::vector<std::pair<float, float>>> dyn_grid;
  dyn_grid.reserve(dynamic_xy_odom.size());
  for (const auto & dp : dynamic_xy_odom) {
    if (!std::isfinite(dp.first) || !std::isfinite(dp.second)) {
      continue;
    }
    const auto cx = static_cast<std::int32_t>(std::floor(static_cast<double>(dp.first) * inv_cell));
    const auto cy = static_cast<std::int32_t>(std::floor(static_cast<double>(dp.second) * inv_cell));
    dyn_grid[keyOf(cx, cy)].push_back(dp);
  }
  if (dyn_grid.empty()) {
    return 0;
  }

  std::size_t removed = 0;
  std::size_t write_idx = 0;
  for (std::size_t i = 0; i < odom_points.size(); ++i) {
    const auto & pt = odom_points[i];
    // Preserve all FREE / CARVE_FREE observations; only mask OCCUPIED cells (intensity >= 0.5)
    bool is_dyn = false;
    if (pt.intensity >= 0.5f && std::isfinite(pt.x) && std::isfinite(pt.y)) {
      const auto cx = static_cast<std::int32_t>(std::floor(static_cast<double>(pt.x) * inv_cell));
      const auto cy = static_cast<std::int32_t>(std::floor(static_cast<double>(pt.y) * inv_cell));
      for (int dx = -1; dx <= 1 && !is_dyn; ++dx) {
        for (int dy = -1; dy <= 1 && !is_dyn; ++dy) {
          const auto it = dyn_grid.find(keyOf(cx + dx, cy + dy));
          if (it == dyn_grid.end()) {
            continue;
          }
          for (const auto & dp : it->second) {
            const double ddx = static_cast<double>(pt.x - dp.first);
            const double ddy = static_cast<double>(pt.y - dp.second);
            if (ddx * ddx + ddy * ddy <= r_sq) {
              is_dyn = true;
              break;
            }
          }
        }
      }
    }
    if (is_dyn) {
      ++removed;
    } else {
      if (write_idx != i) {
        odom_points[write_idx] = pt;
      }
      ++write_idx;
    }
  }
  odom_points.resize(write_idx);
  return removed;
}

std::shared_ptr<LocalScan2D> Map2DRasterizer::extractLocalScan2D(
  const std::vector<RawPoint2DI> & odom_points,
  const Pose2D & kf_odom_pose,
  const Map2DRasterParams & params)
{
  auto out = std::make_shared<LocalScan2D>();
  if (odom_points.empty() || params.resolution <= 0.0) {
    return out;
  }

  const double max_r = std::min(params.max_range_m, kMaxMmCoord);
  const double max_r_sq = max_r * max_r;
  const double near_r_sq = params.near_range_m * params.near_range_m;
  const Pose2D inv_pose = kf_odom_pose.inverse();
  const double c = std::cos(inv_pose.yaw);
  const double s = std::sin(inv_pose.yaw);
  const double tx = inv_pose.x;
  const double ty = inv_pose.y;

  // terrain_map_ext points are already voxel-unique per scan, so a single O(N) linear pass
  // avoids hash-map overhead and keeps extraction < 0.2 ms per frame.
  out->cells.reserve(odom_points.size());
  for (const auto & pt : odom_points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.intensity)) {
      continue;
    }
    const double px = static_cast<double>(pt.x);
    const double py = static_cast<double>(pt.y);
    const double lx = tx + c * px - s * py;
    const double ly = ty + s * px + c * py;
    const double r_sq = lx * lx + ly * ly;
    if (r_sq > max_r_sq) {
      continue;
    }

    const std::int16_t x_mm = static_cast<std::int16_t>(std::llround(lx * 1000.0));
    const std::int16_t y_mm = static_cast<std::int16_t>(std::llround(ly * 1000.0));
    const std::uint8_t weight = (r_sq <= near_r_sq) ? 2U : 1U;
    std::uint8_t kind = static_cast<std::uint8_t>(ObsKind2D::FREE_2X2);
    if (pt.intensity >= 0.5f) {
      kind = static_cast<std::uint8_t>(ObsKind2D::OCCUPIED);
    } else if (pt.intensity <= -0.5f) {
      kind = static_cast<std::uint8_t>(ObsKind2D::CARVE_FREE);
    }
    out->cells.push_back(LocalObs2D{x_mm, y_mm, kind, weight});
  }
  return out;
}

PoseShiftSummary Map2DRasterizer::computeMaxPoseShift(
  const std::vector<std::pair<std::uint64_t, Pose2D>> & before,
  const std::vector<std::pair<std::uint64_t, Pose2D>> & after,
  double trans_thresh_m,
  double yaw_thresh_deg)
{
  PoseShiftSummary summary;
  if (before.empty() || after.empty()) {
    return summary;
  }

  std::unordered_map<std::uint64_t, Pose2D> before_map;
  before_map.reserve(before.size());
  for (const auto & item : before) {
    before_map.emplace(item.first, item.second);
  }

  for (const auto & item : after) {
    auto it = before_map.find(item.first);
    if (it == before_map.end()) {
      continue;
    }
    const double dt = std::hypot(item.second.x - it->second.x, item.second.y - it->second.y);
    const double dyaw_deg = std::abs(wrapAngleRad(item.second.yaw - it->second.yaw)) * kRadToDeg;
    summary.max_trans_m = std::max(summary.max_trans_m, dt);
    summary.max_yaw_deg = std::max(summary.max_yaw_deg, dyaw_deg);
  }

  summary.exceeds_threshold =
    (summary.max_trans_m > trans_thresh_m) || (summary.max_yaw_deg > yaw_thresh_deg);
  return summary;
}

OccupancyGrid2D Map2DRasterizer::rasterize(
  const std::vector<Frame2D> & keyframes,
  const Frame2D * live_frame,
  const Map2DRasterParams & params)
{
  OccupancyGrid2D grid;
  const double res = params.resolution;
  if (res <= 0.0) {
    return grid;
  }

  std::vector<const Frame2D *> active_frames;
  active_frames.reserve(keyframes.size() + 1);
  for (const auto & f : keyframes) {
    if (f.scan && !f.scan->empty()) {
      active_frames.push_back(&f);
    }
  }
  if (live_frame && live_frame->scan && !live_frame->scan->empty()) {
    active_frames.push_back(live_frame);
  }
  if (active_frames.empty()) {
    return grid;
  }

  // Pass 1: compute global bounding box across all transformed observations.
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  const double half_sub = 0.5 * res;

  for (const Frame2D * f : active_frames) {
    const double c = std::cos(f->map_pose.yaw);
    const double s = std::sin(f->map_pose.yaw);
    const double tx = f->map_pose.x;
    const double ty = f->map_pose.y;
    for (const auto & cell : f->scan->cells) {
      const double lx = static_cast<double>(cell.x_mm) * 1e-3;
      const double ly = static_cast<double>(cell.y_mm) * 1e-3;
      const double wx = tx + c * lx - s * ly;
      const double wy = ty + s * lx + c * ly;
      min_x = std::min(min_x, wx - half_sub);
      min_y = std::min(min_y, wy - half_sub);
      max_x = std::max(max_x, wx + half_sub);
      max_y = std::max(max_y, wy + half_sub);
    }
  }

  if (!std::isfinite(min_x) || !std::isfinite(max_x) || min_x >= max_x || min_y >= max_y) {
    return grid;
  }

  // Quantize bounds outward to bounds_quantum_m chunks so Nav2 StaticLayer does not resize on
  // every single 5 cm step during incremental exploration.
  const double q = std::max(res, params.bounds_quantum_m);
  const double pad = std::max(0.0, params.bounds_padding_m);
  const double origin_x = std::floor((min_x - pad) / q) * q;
  const double origin_y = std::floor((min_y - pad) / q) * q;
  const double top_x = std::ceil((max_x + pad) / q) * q;
  const double top_y = std::ceil((max_y + pad) / q) * q;

  const std::uint32_t width = static_cast<std::uint32_t>(std::ceil((top_x - origin_x) / res));
  const std::uint32_t height = static_cast<std::uint32_t>(std::ceil((top_y - origin_y) / res));
  if (width == 0 || height == 0 || width > params.max_grid_dim || height > params.max_grid_dim) {
    return grid;
  }

  const std::size_t n_cells = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  std::vector<std::uint16_t> occ_w(n_cells, 0);
  std::vector<std::uint16_t> free_w(n_cells, 0);
  std::vector<std::uint16_t> carve_w(n_cells, 0);

  const double inv_res = 1.0 / res;
  static constexpr double kSubOff[4][2] = {{-1.0, -1.0}, {-1.0, 1.0}, {1.0, -1.0}, {1.0, 1.0}};

  // Pass 2: accumulate weighted votes into flat grid.
  for (const Frame2D * f : active_frames) {
    const double c = std::cos(f->map_pose.yaw);
    const double s = std::sin(f->map_pose.yaw);
    const double tx = f->map_pose.x;
    const double ty = f->map_pose.y;
    for (const auto & cell : f->scan->cells) {
      const double lx = static_cast<double>(cell.x_mm) * 1e-3;
      const double ly = static_cast<double>(cell.y_mm) * 1e-3;
      const double wx = tx + c * lx - s * ly;
      const double wy = ty + s * lx + c * ly;
      const std::uint16_t w = static_cast<std::uint16_t>(std::max<std::uint8_t>(1U, cell.weight));

      if (cell.kind == static_cast<std::uint8_t>(ObsKind2D::FREE_2X2)) {
        for (const auto & o : kSubOff) {
          const int gx = static_cast<int>(std::floor((wx + o[0] * half_sub - origin_x) * inv_res));
          const int gy = static_cast<int>(std::floor((wy + o[1] * half_sub - origin_y) * inv_res));
          if (gx >= 0 && gx < static_cast<int>(width) &&
              gy >= 0 && gy < static_cast<int>(height))
          {
            const std::size_t idx =
              static_cast<std::size_t>(gy) * width + static_cast<std::size_t>(gx);
            free_w[idx] = saturatingAdd(free_w[idx], w);
          }
        }
      } else {
        const int gx = static_cast<int>(std::floor((wx - origin_x) * inv_res));
        const int gy = static_cast<int>(std::floor((wy - origin_y) * inv_res));
        if (gx >= 0 && gx < static_cast<int>(width) &&
            gy >= 0 && gy < static_cast<int>(height))
        {
          const std::size_t idx =
            static_cast<std::size_t>(gy) * width + static_cast<std::size_t>(gx);
          if (cell.kind == static_cast<std::uint8_t>(ObsKind2D::OCCUPIED)) {
            occ_w[idx] = saturatingAdd(occ_w[idx], w);
          } else {
            carve_w[idx] = saturatingAdd(carve_w[idx], w);
          }
        }
      }
    }
  }

  // Pass 2b: physically traversed robot core footprints are guaranteed free.
  if (params.robot_clear_radius_m > 0.0) {
    const int rad_cells = static_cast<int>(std::ceil(params.robot_clear_radius_m * inv_res));
    const double rad_sq = params.robot_clear_radius_m * params.robot_clear_radius_m;
    for (const Frame2D * f : active_frames) {
      double clear_x = f->map_pose.x;
      double clear_y = f->map_pose.y;
      f->map_pose.transformPoint(
        params.robot_clear_offset_x_m, params.robot_clear_offset_y_m, clear_x, clear_y);
      const int cx = static_cast<int>(std::floor((clear_x - origin_x) * inv_res));
      const int cy = static_cast<int>(std::floor((clear_y - origin_y) * inv_res));
      for (int dy = -rad_cells; dy <= rad_cells; ++dy) {
        const int gy = cy + dy;
        if (gy < 0 || gy >= static_cast<int>(height)) {
          continue;
        }
        const double wy = origin_y + (static_cast<double>(gy) + 0.5) * res;
        const double dwy = wy - clear_y;
        for (int dx = -rad_cells; dx <= rad_cells; ++dx) {
          const int gx = cx + dx;
          if (gx < 0 || gx >= static_cast<int>(width)) {
            continue;
          }
          const double wx = origin_x + (static_cast<double>(gx) + 0.5) * res;
          const double dwx = wx - clear_x;
          if (dwx * dwx + dwy * dwy <= rad_sq) {
            const std::size_t idx =
              static_cast<std::size_t>(gy) * width + static_cast<std::size_t>(gx);
            carve_w[idx] = saturatingAdd(carve_w[idx], 2U);
          }
        }
      }
    }
  }

  // Pass 3: classify each cell (-1 unknown, 0 free, 100 occupied).
  grid.resolution = res;
  grid.origin_x = origin_x;
  grid.origin_y = origin_y;
  grid.width = width;
  grid.height = height;
  grid.data.assign(n_cells, -1);

  const std::int64_t w_occ = std::max(1, params.occ_weight);
  const std::int64_t w_free = std::max(1, params.free_weight);
  const std::int64_t w_carve = std::max(1, params.carve_weight);
  // Require near-field confirmation (w=2) or >=2 far-field observations once >=2 frames exist,
  // rejecting 1-frame far-field LiDAR noise while still mapping immediately on Frame 0.
  const std::uint16_t min_occ =
    (active_frames.size() >= 2U)
      ? static_cast<std::uint16_t>(std::max(1, params.min_occ_weight))
      : 1U;

  for (std::size_t i = 0; i < n_cells; ++i) {
    if (occ_w[i] == 0 && free_w[i] == 0 && carve_w[i] == 0) {
      continue;
    }
    const std::int64_t occ_score = w_occ * static_cast<std::int64_t>(occ_w[i]);
    const std::int64_t free_score =
      w_free * static_cast<std::int64_t>(free_w[i]) +
      w_carve * static_cast<std::int64_t>(carve_w[i]);
    if (occ_w[i] >= min_occ && occ_score > free_score) {
      grid.data[i] = 100;
    } else if (free_w[i] > 0 || carve_w[i] > 0) {
      grid.data[i] = 0;
    }
  }

  // Pass 4: despeckle isolated 1-px occupied dots (0 occupied 8-neighbors).
  // True voxel_clearance walls are 2x2 sub-cells, so real walls are untouched while
  // stray rotated boundary quantization dots are removed cleanly.
  if (params.despeckle_isolated_1px && width >= 3 && height >= 3) {
    std::vector<std::size_t> to_clear;
    for (std::uint32_t gy = 0; gy < height; ++gy) {
      const std::uint32_t y_lo = (gy > 0) ? (gy - 1) : 0;
      const std::uint32_t y_hi = (gy + 1 < height) ? (gy + 1) : (height - 1);
      for (std::uint32_t gx = 0; gx < width; ++gx) {
        const std::size_t idx = static_cast<std::size_t>(gy) * width + gx;
        if (grid.data[idx] != 100) {
          continue;
        }
        const std::uint32_t x_lo = (gx > 0) ? (gx - 1) : 0;
        const std::uint32_t x_hi = (gx + 1 < width) ? (gx + 1) : (width - 1);
        int nb = 0;
        for (std::uint32_t ny = y_lo; ny <= y_hi && nb == 0; ++ny) {
          for (std::uint32_t nx = x_lo; nx <= x_hi; ++nx) {
            if (nx == gx && ny == gy) {
              continue;
            }
            if (grid.data[static_cast<std::size_t>(ny) * width + nx] == 100) {
              ++nb;
              break;
            }
          }
        }
        if (nb == 0) {
          to_clear.push_back(idx);
        }
      }
    }
    for (std::size_t idx : to_clear) {
      grid.data[idx] = (free_w[idx] > 0 || carve_w[idx] > 0) ? 0 : -1;
    }
    grid.despeckled_count = to_clear.size();
  }

  for (std::int8_t v : grid.data) {
    if (v == 100) {
      ++grid.occupied_count;
    } else if (v == 0) {
      ++grid.free_count;
    }
  }

  return grid;
}

}  // namespace loop_closure_3d
