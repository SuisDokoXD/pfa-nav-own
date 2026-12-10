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

#include <gtest/gtest.h>

#include "small_gicp_relocalization/registration_throttle.hpp"

namespace small_gicp_relocalization
{
namespace
{

TEST(RegistrationThrottleTest, NeverSkipsDuringWarmupOrFirstStep)
{
  RegistrationThrottleParams p;
  EXPECT_FALSE(shouldSkipRegistrationCycle(true, true, true, 0.5, 0.0, 0.0, 0, p));
  EXPECT_FALSE(shouldSkipRegistrationCycle(false, false, true, 0.5, 0.0, 0.0, 0, p));
}

TEST(RegistrationThrottleTest, ThrottlesWhenStationaryAndWakesImmediatelyOnMotion)
{
  RegistrationThrottleParams p;
  p.stationary_period_sec = 2.0;
  p.stationary_dist_m = 0.05;
  p.stationary_rot_deg = 3.0;

  // Stationary & converged within 2.0 s window -> skip
  EXPECT_TRUE(shouldSkipRegistrationCycle(false, true, true, 0.5, 0.01, 0.5, 0, p));
  EXPECT_TRUE(shouldSkipRegistrationCycle(false, true, true, 1.5, 0.04, 2.5, 0, p));
  // Reached 2.0 s periodic refresh -> run
  EXPECT_FALSE(shouldSkipRegistrationCycle(false, true, true, 2.0, 0.0, 0.0, 0, p));
  // Moved >= 0.05 m -> immediate wake-up at 0.5 s
  EXPECT_FALSE(shouldSkipRegistrationCycle(false, true, true, 0.5, 0.06, 0.0, 0, p));
  // Rotated >= 3.0 deg -> immediate wake-up at 0.5 s
  EXPECT_FALSE(shouldSkipRegistrationCycle(false, true, true, 0.5, 0.0, 3.5, 0, p));
}

TEST(RegistrationThrottleTest, BacksOffOnPersistentNonConvergence)
{
  RegistrationThrottleParams p;
  p.backoff_fail_thresh = 3;
  p.backoff_period_sec = 1.0;

  // First two failures retry immediately at 2 Hz
  EXPECT_FALSE(shouldSkipRegistrationCycle(false, true, false, 0.5, 0.2, 0.0, 2, p));
  // 3+ consecutive failures back off to 1 Hz
  EXPECT_TRUE(shouldSkipRegistrationCycle(false, true, false, 0.5, 0.2, 0.0, 3, p));
  EXPECT_FALSE(shouldSkipRegistrationCycle(false, true, false, 1.0, 0.2, 0.0, 3, p));
}

}  // namespace
}  // namespace small_gicp_relocalization
