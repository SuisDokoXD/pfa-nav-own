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

#ifndef LOOP_CLOSURE_3D__STAGE3_TF_AND_MAP_HPP_
#define LOOP_CLOSURE_3D__STAGE3_TF_AND_MAP_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

namespace loop_closure_3d
{

/// Wrap angle into [-pi, pi].
double wrapAngleRad(double rad);

/// Planar 2D rigid pose (x, y, yaw) with zero roll, pitch, and z.
struct Pose2D
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;

  static Pose2D identity() { return Pose2D{0.0, 0.0, 0.0}; }

  static Pose2D fromIsometry3d(const Eigen::Isometry3d & T);
  Eigen::Isometry3d toIsometry3d() const;

  Pose2D inverse() const;
  Pose2D compose(const Pose2D & rhs) const;
  void transformPoint(double lx, double ly, double & wx, double & wy) const;
};

/// Compute lever-arm-free 2D map -> odom transform by projecting both keyframe poses to SE(2)
/// before inverting: SE2(T_map_kf) * SE2(T_odom_kf)^-1.
Pose2D computeMapToOdom2D(
  const Eigen::Isometry3d & T_map_kf,
  const Eigen::Isometry3d & T_odom_kf);

struct SlewTfParams
{
  double max_trans_step_m = 0.08;                // <= 0.08 m per tick (20 Hz -> 1.6 m/s)
  double max_yaw_step_rad = 2.0 * M_PI / 180.0;  // <= 2.0 deg per tick (20 Hz -> 40 deg/s)
};

struct SlewStepResult
{
  Pose2D published_m2o = Pose2D::identity();
  double robot_trans_step_m = 0.0;
  double robot_yaw_step_rad = 0.0;
  double remaining_trans_m = 0.0;
  double remaining_yaw_rad = 0.0;
  bool was_frozen = false;
  bool moved = false;
};

/// Slew-rate-limited 2D map -> odom TF filter with tunnel-traversal freeze support.
/// Slew clamping is performed directly on the robot's pose in `map` frame
/// (published_m2o * robot_odom_pose -> target_m2o * robot_odom_pose) so yaw updates
/// far from the map origin never induce a lateral lever-arm swing.
class SlewLimitedTf2D
{
public:
  explicit SlewLimitedTf2D(const SlewTfParams & params = SlewTfParams());

  void reset();
  void setParams(const SlewTfParams & params);
  void setTarget(const Pose2D & target_m2o);

  /// Advance published map -> odom by one tick toward target_m2o.
  /// When frozen == true, published_m2o stays bit-for-bit constant while target_m2o tracks iSAM2.
  SlewStepResult step(bool frozen, const Pose2D & robot_odom_pose_2d);

  const Pose2D & published() const { return published_m2o_; }
  const Pose2D & target() const { return target_m2o_; }
  const SlewTfParams & params() const { return params_; }

private:
  SlewTfParams params_;
  Pose2D target_m2o_ = Pose2D::identity();
  Pose2D published_m2o_ = Pose2D::identity();
};

enum class ObsKind2D : std::uint8_t
{
  FREE_2X2 = 0,   // 0.10 m voxel center -> stamped onto 2x2 0.05 m sub-cells in map frame
  OCCUPIED = 1,   // 0.05 m hard obstacle sub-cell
  CARVE_FREE = 2  // 0.05 m passable low-clearance cell (strongly carves tunnel openings free)
};

/// Compact 6-byte local-frame 2D observation (millimeter quantized, covers +/- 32.7 m).
struct LocalObs2D
{
  std::int16_t x_mm = 0;
  std::int16_t y_mm = 0;
  std::uint8_t kind = 0;
  std::uint8_t weight = 1;
};

struct LocalScan2D
{
  std::vector<LocalObs2D> cells;
  bool empty() const { return cells.empty(); }
  std::size_t size() const { return cells.size(); }
};

struct RawPoint2DI
{
  float x = 0.0f;
  float y = 0.0f;
  float intensity = 0.0f;
};

struct Frame2D
{
  Pose2D map_pose = Pose2D::identity();
  std::shared_ptr<const LocalScan2D> scan;
};

struct Map2DRasterParams
{
  double resolution = 0.05;
  double max_range_m = 10.0;
  double near_range_m = 5.0;
  double bounds_quantum_m = 1.0;
  double bounds_padding_m = 1.0;
  std::uint32_t max_grid_dim = 2000;
  int occ_weight = 2;
  int free_weight = 3;
  int carve_weight = 6;
  int min_occ_weight = 2;
  double robot_clear_radius_m = 0.25;
  double robot_clear_offset_x_m = 0.0;
  double robot_clear_offset_y_m = 0.0;
  bool despeckle_isolated_1px = true;
  double reproject_trans_thresh_m = 0.05;
  double reproject_yaw_thresh_deg = 1.0;
};

struct PoseShiftSummary
{
  double max_trans_m = 0.0;
  double max_yaw_deg = 0.0;
  bool exceeds_threshold = false;
};

struct OccupancyGrid2D
{
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::vector<std::int8_t> data;  // -1=unknown, 0=free, 100=occupied
  std::size_t occupied_count = 0;
  std::size_t free_count = 0;
  std::size_t despeckled_count = 0;

  bool empty() const { return width == 0 || height == 0 || data.empty(); }
};

/// Pure C++ 2D OccupancyGrid re-rasterizer for iSAM2 keyframe scans (map-agnostic).
class Map2DRasterizer
{
public:
  /// Filter OCCUPIED 2D terrain cells (intensity >= 0.5) falling within mask_radius_m of any
  /// recent dynamic object XY point, while preserving FREE/CARVE_FREE rays and static walls.
  static std::size_t filterDynamicCells2D(
    std::vector<RawPoint2DI> & odom_points,
    const std::vector<std::pair<float, float>> & dynamic_xy_odom,
    double mask_radius_m);

  /// Transform odom-frame terrain_map_ext XYZI points into keyframe local 2D frame and
  /// deduplicate onto a compact local grid.
  static std::shared_ptr<LocalScan2D> extractLocalScan2D(
    const std::vector<RawPoint2DI> & odom_points,
    const Pose2D & kf_odom_pose,
    const Map2DRasterParams & params);

  /// Compute maximum translation and yaw shift across matched keyframe IDs.
  static PoseShiftSummary computeMaxPoseShift(
    const std::vector<std::pair<std::uint64_t, Pose2D>> & before,
    const std::vector<std::pair<std::uint64_t, Pose2D>> & after,
    double trans_thresh_m,
    double yaw_thresh_deg);

  /// Rasterize all keyframe local 2D scans (plus optional live scan) at their optimized 2D poses.
  static OccupancyGrid2D rasterize(
    const std::vector<Frame2D> & keyframes,
    const Frame2D * live_frame,
    const Map2DRasterParams & params);
};

}  // namespace loop_closure_3d

#endif  // LOOP_CLOSURE_3D__STAGE3_TF_AND_MAP_HPP_
