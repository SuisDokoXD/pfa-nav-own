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

#ifndef SMALL_GICP_RELOCALIZATION__COARSE_RELOCALIZER_HPP_
#define SMALL_GICP_RELOCALIZATION__COARSE_RELOCALIZER_HPP_

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "pcl/point_cloud.h"
#include "small_gicp/ann/kdtree_omp.hpp"
#include "small_gicp/factors/gicp_factor.hpp"
#include "small_gicp/pcl/pcl_point.hpp"
#include "small_gicp/pcl/pcl_point_traits.hpp"
#include "small_gicp/registration/reduction_omp.hpp"
#include "small_gicp/registration/registration.hpp"

namespace small_gicp_relocalization
{

enum class CoarseRelocStatus
{
  ACCEPTED = 0,
  NO_VALID_CANDIDATE = 1,
  AMBIGUOUS = 2,
  INSUFFICIENT_POINTS = 3,
};

inline const char * coarseRelocStatusToString(CoarseRelocStatus s)
{
  switch (s) {
    case CoarseRelocStatus::ACCEPTED: return "ACCEPTED";
    case CoarseRelocStatus::NO_VALID_CANDIDATE: return "NO_VALID_CANDIDATE";
    case CoarseRelocStatus::AMBIGUOUS: return "AMBIGUOUS";
    case CoarseRelocStatus::INSUFFICIENT_POINTS: return "INSUFFICIENT_POINTS";
  }
  return "UNKNOWN";
}

struct CoarseRelocalizerParams
{
  int num_yaw_bins = 12;              // 30 deg yaw increments covering full 360 deg
  double xy_radius_m = 1.6;           // local XY search disk radius around seed
  double xy_step_m = 0.8;             // XY grid spacing (13 disk points for r=1.6, step=0.8)
  std::size_t min_source_points = 80;
  std::size_t coarse_max_points = 280;
  double coarse_dist_thresh_m = 0.55;  // bounded KdTree cutoff for Stage-1 scoring

  std::size_t top_k_refine = 3;
  double distinct_trans_m = 0.35;
  double distinct_yaw_deg = 22.0;
  double refine_max_dist_sq = 2.5;
  int refine_max_iterations = 25;

  // Acceptance gates (calibrated to small_gicp Mahalanobis + Euclidean fitness)
  double min_gicp_inlier_ratio = 0.78;
  double max_gicp_mean_error = 0.32;
  double verify_dist_thresh_m = 0.25;
  double min_euclid_inlier_ratio = 0.75;
  double max_euclid_mean_dist_m = 0.14;
  // Reject refined basins that wandered far outside the local search disk (blocks jumping
  // across the arena center to the 180-deg symmetric opponent twin in RMUC arenas). <=0 disables.
  double max_refined_xy_from_seed_m = 2.2;

  // Symmetry / ambiguity rejection: reject if a distinct runner-up basin is nearly as good
  double ambiguity_inlier_margin = 0.05;
  double ambiguity_dist_ratio = 1.25;

  int num_threads = 4;
};

struct CoarseRelocResult
{
  CoarseRelocStatus status = CoarseRelocStatus::NO_VALID_CANDIDATE;
  Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
  double gicp_inlier_ratio = 0.0;
  double gicp_mean_error = std::numeric_limits<double>::infinity();
  double euclid_inlier_ratio = 0.0;
  double euclid_mean_dist_m = std::numeric_limits<double>::infinity();
  bool has_runner_up = false;
  double runner_up_euclid_inlier_ratio = 0.0;
  double runner_up_euclid_mean_dist_m = std::numeric_limits<double>::infinity();
  std::size_t hypotheses_evaluated = 0;
  std::size_t refined_evaluated = 0;
  double elapsed_ms = 0.0;

  bool accepted() const noexcept { return status == CoarseRelocStatus::ACCEPTED; }
};

/// Multi-yaw + local-grid coarse kidnap relocalizer with Top-K GICP refinement and
/// geometric symmetry ambiguity rejection. Runs ONLY on fault recovery (0% normal CPU).
class CoarseRelocalizer
{
public:
  explicit CoarseRelocalizer(const CoarseRelocalizerParams & params = CoarseRelocalizerParams{})
  : params_(params)
  {
  }

  void setParams(const CoarseRelocalizerParams & params) { params_ = params; }
  const CoarseRelocalizerParams & params() const { return params_; }

  CoarseRelocResult relocalize(
    const pcl::PointCloud<pcl::PointCovariance> & target,
    const small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> & target_tree,
    const pcl::PointCloud<pcl::PointCovariance> & source_body,
    const Eigen::Isometry3d & T_map_body_seed) const
  {
    const auto t0 = std::chrono::steady_clock::now();
    CoarseRelocResult out;
    out.T_map_body = T_map_body_seed;

    if (target.empty() || source_body.size() < params_.min_source_points) {
      out.status = CoarseRelocStatus::INSUFFICIENT_POINTS;
      out.elapsed_ms = elapsedMs(t0);
      return out;
    }

    // 1. Uniformly subsample body-frame source points for Stage-1 coarse scoring
    std::vector<Eigen::Vector3d> probe_pts;
    const std::size_t n_src = source_body.size();
    const std::size_t max_probe = std::max<std::size_t>(32, params_.coarse_max_points);
    const std::size_t stride = std::max<std::size_t>(1, n_src / max_probe);
    probe_pts.reserve(std::min(n_src, max_probe + 16));
    for (std::size_t i = 0; i < n_src; i += stride) {
      const auto & pt = source_body.points[i];
      if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
        probe_pts.emplace_back(
          static_cast<double>(pt.x), static_cast<double>(pt.y), static_cast<double>(pt.z));
      }
    }
    if (probe_pts.size() < 20) {
      out.status = CoarseRelocStatus::INSUFFICIENT_POINTS;
      out.elapsed_ms = elapsedMs(t0);
      return out;
    }

    // 2. Build local disk XY x multi-yaw hypothesis grid around T_map_body_seed
    struct Hypothesis
    {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      double score = -1e9;
      double inlier_ratio = 0.0;
      double mean_dist = std::numeric_limits<double>::infinity();
    };

    std::vector<Eigen::Vector2d> xy_offsets;
    if (params_.xy_radius_m <= 1e-6 || params_.xy_step_m <= 1e-6) {
      xy_offsets.emplace_back(0.0, 0.0);
    } else {
      const int steps = static_cast<int>(std::floor(params_.xy_radius_m / params_.xy_step_m + 1e-6));
      const double r2 = (params_.xy_radius_m + 1e-4) * (params_.xy_radius_m + 1e-4);
      for (int ix = -steps; ix <= steps; ++ix) {
        const double dx = static_cast<double>(ix) * params_.xy_step_m;
        for (int iy = -steps; iy <= steps; ++iy) {
          const double dy = static_cast<double>(iy) * params_.xy_step_m;
          if (dx * dx + dy * dy <= r2) {
            xy_offsets.emplace_back(dx, dy);
          }
        }
      }
      if (xy_offsets.empty()) {
        xy_offsets.emplace_back(0.0, 0.0);
      }
    }

    const int n_yaws = std::max(1, params_.num_yaw_bins);
    constexpr double kTwoPi = 6.28318530717958647692;
    std::vector<Hypothesis> hyps;
    hyps.reserve(xy_offsets.size() * static_cast<std::size_t>(n_yaws));
    for (const auto & dxy : xy_offsets) {
      for (int iyaw = 0; iyaw < n_yaws; ++iyaw) {
        const double dyaw = (kTwoPi * static_cast<double>(iyaw)) / static_cast<double>(n_yaws);
        Hypothesis h;
        h.T = T_map_body_seed;
        h.T.translation().x() += dxy.x();
        h.T.translation().y() += dxy.y();
        h.T.linear() =
          Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
          T_map_body_seed.linear();
        hyps.push_back(h);
      }
    }
    out.hypotheses_evaluated = hyps.size();

    // 3. Stage 1: Fast parallel bounded-KdTree coarse scoring
    const double coarse_thresh = std::max(0.10, params_.coarse_dist_thresh_m);
    const double coarse_thresh_sq = coarse_thresh * coarse_thresh;
    small_gicp::KnnSetting coarse_knn;
    coarse_knn.max_sq_dist = std::nextafter(coarse_thresh_sq, std::numeric_limits<double>::infinity());

    const int n_threads = std::max(1, params_.num_threads);
#pragma omp parallel for num_threads(n_threads) schedule(static)
    for (std::size_t hi = 0; hi < hyps.size(); ++hi) {
      const Eigen::Matrix3d R = hyps[hi].T.linear();
      const Eigen::Vector3d t = hyps[hi].T.translation();
      std::size_t inliers = 0;
      double dist_sum = 0.0;
      for (const auto & p : probe_pts) {
        const Eigen::Vector3d pm = R * p + t;
        const Eigen::Vector4d q(pm.x(), pm.y(), pm.z(), 1.0);
        std::size_t nn_idx = 0;
        double sq_dist = std::numeric_limits<double>::infinity();
        const std::size_t found =
          target_tree.nearest_neighbor_search(q, &nn_idx, &sq_dist, coarse_knn);
        if (found > 0 && sq_dist <= coarse_thresh_sq) {
          ++inliers;
          dist_sum += std::sqrt(sq_dist);
        }
      }
      const double inl_ratio =
        static_cast<double>(inliers) / static_cast<double>(probe_pts.size());
      const double mean_d =
        (inliers > 0) ? (dist_sum / static_cast<double>(inliers)) : coarse_thresh;
      hyps[hi].inlier_ratio = inl_ratio;
      hyps[hi].mean_dist = mean_d;
      hyps[hi].score = inl_ratio - 0.5 * (mean_d / coarse_thresh);
    }

    std::sort(
      hyps.begin(), hyps.end(),
      [](const Hypothesis & a, const Hypothesis & b) { return a.score > b.score; });

    // Select Top-K spatially/angularly distinct coarse hypotheses for Stage-2 full GICP refinement
    std::vector<Eigen::Isometry3d> seeds;
    const std::size_t want_k = std::max<std::size_t>(1, params_.top_k_refine);
    for (const auto & h : hyps) {
      if (h.inlier_ratio < 0.20) {
        break;
      }
      bool too_close = false;
      for (const auto & s : seeds) {
        if (posesNear(h.T, s, params_.distinct_trans_m, params_.distinct_yaw_deg)) {
          too_close = true;
          break;
        }
      }
      if (!too_close) {
        seeds.push_back(h.T);
        if (seeds.size() >= want_k) {
          break;
        }
      }
    }

    if (seeds.empty()) {
      out.status = CoarseRelocStatus::NO_VALID_CANDIDATE;
      out.elapsed_ms = elapsedMs(t0);
      return out;
    }

    // 4. Stage 2: Full GICP refinement + Euclidean point-to-map verification
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> reg;
    reg.reduction.num_threads = n_threads;
    reg.rejector.max_dist_sq = std::max(0.25, params_.refine_max_dist_sq);
    reg.optimizer.max_iterations = std::max(5, params_.refine_max_iterations);

    struct RefinedCandidate
    {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      bool converged = false;
      double gicp_inlier_ratio = 0.0;
      double gicp_mean_error = std::numeric_limits<double>::infinity();
      double euclid_inlier_ratio = 0.0;
      double euclid_mean_dist = std::numeric_limits<double>::infinity();
      double quality = -1e9;
      bool passes_gate = false;
    };

    std::vector<RefinedCandidate> basins;
    out.refined_evaluated = seeds.size();
    for (const auto & seed : seeds) {
      const auto res = reg.align(target, source_body, target_tree, seed);
      RefinedCandidate cand;
      cand.T = res.T_target_source;
      cand.converged = res.converged;
      cand.gicp_inlier_ratio =
        static_cast<double>(res.num_inliers) / static_cast<double>(source_body.size());
      cand.gicp_mean_error =
        (res.num_inliers > 0) ? (res.error / static_cast<double>(res.num_inliers))
                              : std::numeric_limits<double>::infinity();

      if (res.converged && cand.T.matrix().allFinite()) {
        evaluateEuclideanFitness(
          target_tree, probe_pts, cand.T, params_.verify_dist_thresh_m, n_threads,
          cand.euclid_inlier_ratio, cand.euclid_mean_dist);
        cand.quality =
          cand.euclid_inlier_ratio - 0.5 * (cand.euclid_mean_dist / std::max(0.05, params_.verify_dist_thresh_m));
        const double xy_from_seed =
          (cand.T.translation() - T_map_body_seed.translation()).head<2>().norm();
        const bool within_seed_radius =
          (params_.max_refined_xy_from_seed_m <= 0.0) ||
          (xy_from_seed <= params_.max_refined_xy_from_seed_m);
        cand.passes_gate =
          cand.converged &&
          within_seed_radius &&
          (cand.gicp_inlier_ratio >= params_.min_gicp_inlier_ratio) &&
          (cand.gicp_mean_error <= params_.max_gicp_mean_error) &&
          (cand.euclid_inlier_ratio >= params_.min_euclid_inlier_ratio) &&
          (cand.euclid_mean_dist <= params_.max_euclid_mean_dist_m);
      }

      // Deduplicate distinct converged basins (keep higher-quality representative per basin)
      bool merged = false;
      for (auto & b : basins) {
        if (posesNear(cand.T, b.T, 0.25, 15.0)) {
          if (cand.quality > b.quality) {
            b = cand;
          }
          merged = true;
          break;
        }
      }
      if (!merged) {
        basins.push_back(cand);
      }
    }

    std::sort(
      basins.begin(), basins.end(),
      [](const RefinedCandidate & a, const RefinedCandidate & b) {
        if (a.passes_gate != b.passes_gate) {
          return a.passes_gate > b.passes_gate;
        }
        return a.quality > b.quality;
      });

    if (basins.empty() || !basins.front().passes_gate) {
      if (!basins.empty()) {
        out.gicp_inlier_ratio = basins.front().gicp_inlier_ratio;
        out.gicp_mean_error = basins.front().gicp_mean_error;
        out.euclid_inlier_ratio = basins.front().euclid_inlier_ratio;
        out.euclid_mean_dist_m = basins.front().euclid_mean_dist;
      }
      out.status = CoarseRelocStatus::NO_VALID_CANDIDATE;
      out.elapsed_ms = elapsedMs(t0);
      return out;
    }

    const auto & best = basins.front();
    out.T_map_body = best.T;
    out.gicp_inlier_ratio = best.gicp_inlier_ratio;
    out.gicp_mean_error = best.gicp_mean_error;
    out.euclid_inlier_ratio = best.euclid_inlier_ratio;
    out.euclid_mean_dist_m = best.euclid_mean_dist;

    // 5. Geometric symmetry / ambiguity check against second distinct converged basin
    if (basins.size() >= 2U && basins[1].passes_gate) {
      const auto & second = basins[1];
      out.has_runner_up = true;
      out.runner_up_euclid_inlier_ratio = second.euclid_inlier_ratio;
      out.runner_up_euclid_mean_dist_m = second.euclid_mean_dist;

      const bool inlier_too_close =
        second.euclid_inlier_ratio >= (best.euclid_inlier_ratio - params_.ambiguity_inlier_margin);
      const bool dist_too_close =
        second.euclid_mean_dist <=
        std::max(best.euclid_mean_dist * params_.ambiguity_dist_ratio, best.euclid_mean_dist + 0.015);
      if (inlier_too_close && dist_too_close) {
        out.status = CoarseRelocStatus::AMBIGUOUS;
        out.elapsed_ms = elapsedMs(t0);
        return out;
      }
    }

    out.status = CoarseRelocStatus::ACCEPTED;
    out.elapsed_ms = elapsedMs(t0);
    return out;
  }

private:
  static double elapsedMs(const std::chrono::steady_clock::time_point & t0)
  {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  }

  static double yawFromRotation(const Eigen::Matrix3d & R)
  {
    return std::atan2(R(1, 0), R(0, 0));
  }

  static bool posesNear(
    const Eigen::Isometry3d & a, const Eigen::Isometry3d & b,
    double trans_tol_m, double yaw_tol_deg)
  {
    const double dt = (a.translation() - b.translation()).head<2>().norm();
    if (dt > trans_tol_m) {
      return false;
    }
    double dyaw = yawFromRotation(a.linear()) - yawFromRotation(b.linear());
    constexpr double kPi = 3.14159265358979323846;
    while (dyaw > kPi) dyaw -= 2.0 * kPi;
    while (dyaw < -kPi) dyaw += 2.0 * kPi;
    return (std::abs(dyaw) * 180.0 / kPi) <= yaw_tol_deg;
  }

  static void evaluateEuclideanFitness(
    const small_gicp::KdTree<pcl::PointCloud<pcl::PointCovariance>> & target_tree,
    const std::vector<Eigen::Vector3d> & probe_pts,
    const Eigen::Isometry3d & T_map_body,
    double thresh_m,
    int num_threads,
    double & out_inlier_ratio,
    double & out_mean_dist)
  {
    const double thresh = std::max(0.05, thresh_m);
    const double thresh_sq = thresh * thresh;
    small_gicp::KnnSetting knn;
    knn.max_sq_dist = std::nextafter(thresh_sq, std::numeric_limits<double>::infinity());

    const Eigen::Matrix3d R = T_map_body.linear();
    const Eigen::Vector3d t = T_map_body.translation();
    std::size_t inliers = 0;
    double dist_sum = 0.0;

#pragma omp parallel for num_threads(num_threads) reduction(+:inliers, dist_sum) schedule(static)
    for (std::size_t i = 0; i < probe_pts.size(); ++i) {
      const Eigen::Vector3d pm = R * probe_pts[i] + t;
      const Eigen::Vector4d q(pm.x(), pm.y(), pm.z(), 1.0);
      std::size_t nn_idx = 0;
      double sq_dist = std::numeric_limits<double>::infinity();
      const std::size_t found = target_tree.nearest_neighbor_search(q, &nn_idx, &sq_dist, knn);
      if (found > 0 && sq_dist <= thresh_sq) {
        inliers += 1;
        dist_sum += std::sqrt(sq_dist);
      }
    }

    out_inlier_ratio =
      probe_pts.empty() ? 0.0 : (static_cast<double>(inliers) / static_cast<double>(probe_pts.size()));
    out_mean_dist =
      (inliers > 0) ? (dist_sum / static_cast<double>(inliers))
                    : std::numeric_limits<double>::infinity();
  }

  CoarseRelocalizerParams params_;
};

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__COARSE_RELOCALIZER_HPP_
