// Copyright 2026 PFA Sentry Navigation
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

#ifndef PB_NAV2_PLUGINS__LAYERS__TUNNEL_CORRIDOR_MATH_HPP_
#define PB_NAV2_PLUGINS__LAYERS__TUNNEL_CORRIDOR_MATH_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace pb_nav2_costmap_2d
{

constexpr uint8_t kCostFree = 0U;
constexpr uint8_t kCostMaxNonInscribed = 252U;
constexpr uint8_t kCostInscribed = 253U;
constexpr uint8_t kCostLethal = 254U;
constexpr uint8_t kCostNoInfo = 255U;

struct CorridorMaskGrid
{
  unsigned int width{0U};
  unsigned int height{0U};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  double cos_neg_yaw{1.0};
  double sin_neg_yaw{0.0};
  std::vector<uint8_t> cells;
  bool valid{false};
  double min_x{0.0};
  double min_y{0.0};
  double max_x{0.0};
  double max_y{0.0};
};

struct OffsetEntry
{
  int di{0};
  int dj{0};
  double dist_m{0.0};
};

struct RigidTransform2D
{
  double tx{0.0};
  double ty{0.0};
  double cos_yaw{1.0};
  double sin_yaw{0.0};
};

inline std::vector<uint8_t> dilateMask8(
  const std::vector<uint8_t> & src, unsigned int width, unsigned int height, int iterations)
{
  if (width == 0U || height == 0U || src.size() != static_cast<size_t>(width) * height) {
    return {};
  }
  std::vector<uint8_t> cur = src;
  if (iterations <= 0) {
    return cur;
  }
  std::vector<uint8_t> next(cur.size(), 0U);
  const int w = static_cast<int>(width);
  const int h = static_cast<int>(height);

  for (int iter = 0; iter < iterations; ++iter) {
    std::fill(next.begin(), next.end(), 0U);
    for (int y = 0; y < h; ++y) {
      const int y0 = std::max(0, y - 1);
      const int y1 = std::min(h - 1, y + 1);
      for (int x = 0; x < w; ++x) {
        if (cur[static_cast<size_t>(y) * width + static_cast<size_t>(x)] == 0U) {
          continue;
        }
        const int x0 = std::max(0, x - 1);
        const int x1 = std::min(w - 1, x + 1);
        for (int ny = y0; ny <= y1; ++ny) {
          const size_t row_off = static_cast<size_t>(ny) * width;
          for (int nx = x0; nx <= x1; ++nx) {
            next[row_off + static_cast<size_t>(nx)] = 1U;
          }
        }
      }
    }
    cur.swap(next);
  }
  return cur;
}

inline void updateMaskWorldBounds(CorridorMaskGrid & grid)
{
  grid.valid = false;
  if (
    grid.width == 0U || grid.height == 0U || grid.resolution <= 1e-9 ||
    grid.cells.size() != static_cast<size_t>(grid.width) * grid.height)
  {
    return;
  }
  unsigned int min_ix = grid.width;
  unsigned int min_iy = grid.height;
  unsigned int max_ix = 0U;
  unsigned int max_iy = 0U;
  bool any = false;
  for (unsigned int iy = 0U; iy < grid.height; ++iy) {
    const size_t row = static_cast<size_t>(iy) * grid.width;
    for (unsigned int ix = 0U; ix < grid.width; ++ix) {
      if (grid.cells[row + ix] != 0U) {
        if (!any) {
          min_ix = max_ix = ix;
          min_iy = max_iy = iy;
          any = true;
        } else {
          if (ix < min_ix) min_ix = ix;
          if (ix > max_ix) max_ix = ix;
          if (iy < min_iy) min_iy = iy;
          if (iy > max_iy) max_iy = iy;
        }
      }
    }
  }
  if (!any) {
    return;
  }
  // Inverse rotation (local -> world) uses +yaw => (cos_neg_yaw, -sin_neg_yaw).
  const double c = grid.cos_neg_yaw;
  const double s = -grid.sin_neg_yaw;
  const double lx0 = static_cast<double>(min_ix) * grid.resolution;
  const double lx1 = static_cast<double>(max_ix + 1U) * grid.resolution;
  const double ly0 = static_cast<double>(min_iy) * grid.resolution;
  const double ly1 = static_cast<double>(max_iy + 1U) * grid.resolution;

  double wx_min = std::numeric_limits<double>::infinity();
  double wy_min = std::numeric_limits<double>::infinity();
  double wx_max = -std::numeric_limits<double>::infinity();
  double wy_max = -std::numeric_limits<double>::infinity();

  const double corners[4][2] = {{lx0, ly0}, {lx1, ly0}, {lx0, ly1}, {lx1, ly1}};
  for (const auto & corner : corners) {
    const double wx = grid.origin_x + corner[0] * c - corner[1] * s;
    const double wy = grid.origin_y + corner[0] * s + corner[1] * c;
    if (wx < wx_min) wx_min = wx;
    if (wx > wx_max) wx_max = wx;
    if (wy < wy_min) wy_min = wy;
    if (wy > wy_max) wy_max = wy;
  }
  grid.min_x = wx_min;
  grid.min_y = wy_min;
  grid.max_x = wx_max;
  grid.max_y = wy_max;
  grid.valid = true;
}

inline CorridorMaskGrid buildCorridorMaskGrid(
  unsigned int width, unsigned int height, double resolution, double origin_x, double origin_y,
  double origin_yaw, const std::vector<int8_t> & data, int8_t occupied_threshold, int dilate_cells)
{
  CorridorMaskGrid grid;
  grid.width = width;
  grid.height = height;
  grid.resolution = resolution;
  grid.origin_x = origin_x;
  grid.origin_y = origin_y;
  grid.cos_neg_yaw = std::cos(-origin_yaw);
  grid.sin_neg_yaw = std::sin(-origin_yaw);

  const size_t total = static_cast<size_t>(width) * height;
  if (width == 0U || height == 0U || resolution <= 1e-9 || data.size() < total) {
    return grid;
  }

  std::vector<uint8_t> binary(total, 0U);
  for (size_t i = 0; i < total; ++i) {
    if (data[i] >= occupied_threshold) {
      binary[i] = 1U;
    }
  }
  grid.cells = dilateMask8(binary, width, height, dilate_cells);
  updateMaskWorldBounds(grid);
  return grid;
}

inline bool queryMaskWorld(const CorridorMaskGrid & grid, double wx, double wy)
{
  if (!grid.valid || grid.resolution <= 1e-9) {
    return false;
  }
  const double dx = wx - grid.origin_x;
  const double dy = wy - grid.origin_y;
  const double lx = dx * grid.cos_neg_yaw - dy * grid.sin_neg_yaw;
  const double ly = dx * grid.sin_neg_yaw + dy * grid.cos_neg_yaw;
  const int ix = static_cast<int>(std::floor(lx / grid.resolution));
  const int iy = static_cast<int>(std::floor(ly / grid.resolution));
  if (ix < 0 || iy < 0 || ix >= static_cast<int>(grid.width) || iy >= static_cast<int>(grid.height))
  {
    return false;
  }
  return grid.cells[static_cast<size_t>(iy) * grid.width + static_cast<size_t>(ix)] != 0U;
}

inline uint8_t computeRelaxedTunnelCost(
  double d_lethal_m, double tunnel_inscribed_radius, double inflation_radius,
  double cost_scaling_factor)
{
  if (d_lethal_m <= tunnel_inscribed_radius) {
    return kCostInscribed;
  }
  if (d_lethal_m > inflation_radius) {
    return kCostFree;
  }
  const double factor = std::exp(-cost_scaling_factor * (d_lethal_m - tunnel_inscribed_radius));
  const long cost = std::lround(static_cast<double>(kCostMaxNonInscribed) * factor);
  return static_cast<uint8_t>(std::clamp(cost, 1L, static_cast<long>(kCostMaxNonInscribed)));
}

inline std::vector<OffsetEntry> buildSortedDiskOffsets(double max_radius_m, double resolution)
{
  std::vector<OffsetEntry> offsets;
  if (max_radius_m <= 0.0 || resolution <= 1e-9) {
    return offsets;
  }
  const int max_cells = static_cast<int>(std::ceil(max_radius_m / resolution));
  const double max_r2 = max_radius_m * max_radius_m + 1e-12;
  offsets.reserve(static_cast<size_t>((2 * max_cells + 1) * (2 * max_cells + 1)));
  for (int dj = -max_cells; dj <= max_cells; ++dj) {
    for (int di = -max_cells; di <= max_cells; ++di) {
      const double dist_m = std::hypot(static_cast<double>(di), static_cast<double>(dj)) * resolution;
      if (dist_m * dist_m <= max_r2) {
        offsets.push_back(OffsetEntry{di, dj, dist_m});
      }
    }
  }
  std::sort(
    offsets.begin(), offsets.end(),
    [](const OffsetEntry & a, const OffsetEntry & b) {
      if (a.dist_m != b.dist_m) {
        return a.dist_m < b.dist_m;
      }
      if (a.dj != b.dj) {
        return a.dj < b.dj;
      }
      return a.di < b.di;
    });
  return offsets;
}

inline void relaxMasterGridInTunnel(
  uint8_t * master_data, unsigned int size_x, unsigned int size_y, double resolution,
  double origin_x, double origin_y, int min_i, int min_j, int max_i, int max_j,
  const CorridorMaskGrid & mask, const RigidTransform2D & master_to_mask,
  const std::vector<OffsetEntry> & offsets, double tunnel_inscribed_radius,
  double inflation_radius, double cost_scaling_factor)
{
  if (master_data == nullptr || !mask.valid || size_x == 0U || size_y == 0U || resolution <= 1e-9)
  {
    return;
  }
  const int i0 = std::max(0, min_i);
  const int j0 = std::max(0, min_j);
  const int i1 = std::min(static_cast<int>(size_x), max_i);
  const int j1 = std::min(static_cast<int>(size_y), max_j);
  if (i0 >= i1 || j0 >= j1) {
    return;
  }

  const int sx = static_cast<int>(size_x);
  const int sy = static_cast<int>(size_y);
  const double fallback_dist = inflation_radius + resolution;

  for (int j = j0; j < j1; ++j) {
    const double wy = origin_y + (static_cast<double>(j) + 0.5) * resolution;
    const size_t row = static_cast<size_t>(j) * size_x;
    for (int i = i0; i < i1; ++i) {
      const size_t idx = row + static_cast<size_t>(i);
      const uint8_t old_cost = master_data[idx];
      // Never touch FREE (0), LETHAL (254), or NO_INFORMATION (255).
      if (old_cost == kCostFree || old_cost >= kCostLethal) {
        continue;
      }

      const double wx = origin_x + (static_cast<double>(i) + 0.5) * resolution;
      const double mask_x =
        master_to_mask.tx + wx * master_to_mask.cos_yaw - wy * master_to_mask.sin_yaw;
      const double mask_y =
        master_to_mask.ty + wx * master_to_mask.sin_yaw + wy * master_to_mask.cos_yaw;
      if (!queryMaskWorld(mask, mask_x, mask_y)) {
        continue;
      }

      double d_lethal = fallback_dist;
      for (const auto & off : offsets) {
        const int ni = i + off.di;
        const int nj = j + off.dj;
        if (ni < 0 || nj < 0 || ni >= sx || nj >= sy) {
          continue;
        }
        if (master_data[static_cast<size_t>(nj) * size_x + static_cast<size_t>(ni)] == kCostLethal)
        {
          d_lethal = off.dist_m;
          break;
        }
      }

      const uint8_t relaxed = computeRelaxedTunnelCost(
        d_lethal, tunnel_inscribed_radius, inflation_radius, cost_scaling_factor);
      if (relaxed < old_cost) {
        master_data[idx] = relaxed;
      }
    }
  }
}

}  // namespace pb_nav2_costmap_2d

#endif  // PB_NAV2_PLUGINS__LAYERS__TUNNEL_CORRIDOR_MATH_HPP_
