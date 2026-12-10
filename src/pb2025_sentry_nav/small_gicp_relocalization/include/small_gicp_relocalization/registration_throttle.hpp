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

#ifndef SMALL_GICP_RELOCALIZATION__REGISTRATION_THROTTLE_HPP_
#define SMALL_GICP_RELOCALIZATION__REGISTRATION_THROTTLE_HPP_

#include <cstddef>

namespace small_gicp_relocalization
{

struct RegistrationThrottleParams
{
  double stationary_period_sec = 1.0;    // 1 Hz when truly stationary & converged (<= 0 disables)
  double stationary_dist_m = 0.03;       // translation threshold to resume full 2 Hz rate
  double stationary_rot_deg = 2.0;       // rotation threshold to resume full 2 Hz rate
  std::size_t backoff_fail_thresh = 3;   // consecutive non-converged steps before backing off
  double backoff_period_sec = 1.0;       // 1 Hz backoff during persistent non-convergence
};

/// Decide whether the 2 Hz registration timer can skip this cycle to save CPU without hurting pose.
inline bool shouldSkipRegistrationCycle(
  bool in_warmup, bool has_prev_reg, bool last_converged, double elapsed_since_reg_sec,
  double moved_dist_m, double rotated_deg, std::size_t consec_not_converged,
  const RegistrationThrottleParams & params)
{
  if (in_warmup || !has_prev_reg) {
    return false;
  }

  // Persistent non-convergence backoff: throttle retries to backoff_period_sec (1 Hz) so
  // repeated failed alignments never trigger a CPU contention storm.
  if (
    params.backoff_period_sec > 0.0 && consec_not_converged >= params.backoff_fail_thresh &&
    elapsed_since_reg_sec < params.backoff_period_sec)
  {
    return true;
  }

  // Motion-adaptive stationary throttle: once converged and stationary, maintain lock at 0.5 Hz
  // and wake up immediately on the next tick when the robot moves.
  if (
    params.stationary_period_sec > 0.0 && last_converged &&
    moved_dist_m < params.stationary_dist_m && rotated_deg < params.stationary_rot_deg &&
    elapsed_since_reg_sec < params.stationary_period_sec)
  {
    return true;
  }

  return false;
}

}  // namespace small_gicp_relocalization

#endif  // SMALL_GICP_RELOCALIZATION__REGISTRATION_THROTTLE_HPP_
