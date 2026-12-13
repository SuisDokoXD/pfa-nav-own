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

#include "voxel_clearance/lifter_height_mapper.hpp"

using voxel_clearance::LifterHeightMapper;
using voxel_clearance::LifterHeightMapperConfig;

TEST(LifterHeightMapperTest, JellyfishAbsoluteHeightMonotonicTopToBottom)
{
  LifterHeightMapperConfig cfg;
  cfg.pos_top_m = 0.0;
  cfg.pos_bottom_m = -0.19179;
  cfg.transform_state_is_absolute_height = true;
  LifterHeightMapper mapper(cfg);

  // Jellyfish lowering TOP (10000) -> MID (5000) -> BOTTOM (0) must decrease monotonically!
  mapper.updateLifterState(0, false, true, 9000);
  const double z1 = mapper.currentPositionMeters(1.0);
  mapper.updateLifterState(2, false, true, 5000);
  const double z2 = mapper.currentPositionMeters(1.1);
  mapper.updateLifterState(1, false, true, 1000);
  const double z3 = mapper.currentPositionMeters(1.2);
  mapper.updateLifterState(1, true, true, 0);
  const double z4 = mapper.currentPositionMeters(1.3);

  EXPECT_NEAR(z1, cfg.pos_bottom_m * 0.1, 1e-5);
  EXPECT_NEAR(z2, cfg.pos_bottom_m * 0.5, 1e-5);
  EXPECT_NEAR(z3, cfg.pos_bottom_m * 0.9, 1e-5);
  EXPECT_NEAR(z4, cfg.pos_bottom_m, 1e-5);
  EXPECT_GT(z1, z2);
  EXPECT_GT(z2, z3);
  EXPECT_GT(z3, z4);
}

TEST(LifterHeightMapperTest, HipAnglePriorityAndTimeoutFallback)
{
  LifterHeightMapperConfig cfg;
  cfg.pos_top_m = 0.0;
  cfg.pos_bottom_m = -0.1109;  // real Jellyfish 11.09 cm stroke
  cfg.hip_q_min_rad = -1.2602;
  cfg.hip_q_max_rad = 0.0;
  cfg.hip_angle_timeout_sec = 0.5;
  LifterHeightMapper mapper(cfg);

  // Coarse lifter_state says TOP (100%)
  mapper.updateLifterState(0, true, true, 10000);
  EXPECT_NEAR(mapper.currentPositionMeters(10.0), 0.0, 1e-5);
  EXPECT_FALSE(mapper.usingHipAngle(10.0));

  // Real hip sensor shows 10% gravity sag below TOP (-1.13418 rad)
  mapper.updateHipAngle(-1.2602 * 0.9, 10.1);
  EXPECT_TRUE(mapper.usingHipAngle(10.2));
  EXPECT_NEAR(mapper.currentPositionMeters(10.2), -0.1109 * 0.1, 1e-5);

  // Hip sensor at exact BOTTOM (0.0 rad)
  mapper.updateHipAngle(0.0, 10.3);
  EXPECT_NEAR(mapper.currentPositionMeters(10.4), -0.1109, 1e-5);

  // Non-finite hip value is ignored
  mapper.updateHipAngle(std::numeric_limits<double>::quiet_NaN(), 10.45);
  EXPECT_NEAR(mapper.currentPositionMeters(10.45), -0.1109, 1e-5);

  // After hip timeout (> 0.5 s), seamlessly falls back to /lifter_state (TOP)
  EXPECT_FALSE(mapper.usingHipAngle(10.9));
  EXPECT_NEAR(mapper.currentPositionMeters(10.9), 0.0, 1e-5);
}

TEST(LifterHeightMapperTest, LegacyTransitionProgressModePreserved)
{
  LifterHeightMapperConfig cfg;
  cfg.pos_top_m = 0.0;
  cfg.pos_bottom_m = -0.19179;
  cfg.transform_state_is_absolute_height = false;
  LifterHeightMapper mapper(cfg);

  mapper.updateLifterState(0, true, true, 10000);
  EXPECT_NEAR(mapper.currentPositionMeters(1.0), 0.0, 1e-5);
  mapper.updateLifterState(0, false, true, 5000);
  EXPECT_NEAR(mapper.currentPositionMeters(1.1), -0.19179 * 0.5, 1e-5);
  mapper.updateLifterState(1, true, true, 10000);
  EXPECT_NEAR(mapper.currentPositionMeters(1.2), -0.19179, 1e-5);
}

TEST(LifterHeightMapperTest, FourBarAngleMappingTracksHipAndSinusoidalFallback)
{
  LifterHeightMapperConfig cfg;
  cfg.pos_top_m = 0.0;
  cfg.pos_bottom_m = -0.1109;
  cfg.hip_q_min_rad = -1.2602;
  cfg.hip_q_max_rad = 0.0;
  cfg.hip_angle_timeout_sec = 0.5;
  cfg.transform_state_is_absolute_height = true;
  LifterHeightMapper mapper(cfg);

  // Direct hip angle TOP (-1.2602) -> 1.234 rad; BOTTOM (0.0) -> 0.040 rad
  mapper.updateHipAngle(-1.2602, 1.0);
  EXPECT_NEAR(mapper.currentFourBarAngleRad(1.1), 1.234, 1e-4);
  mapper.updateHipAngle(0.0, 1.2);
  EXPECT_NEAR(mapper.currentFourBarAngleRad(1.3), 0.040, 1e-4);

  // After hip timeout, falls back to sinusoidal inverse of /lifter_state (50% height -> q ~ 0.514 rad)
  mapper.updateLifterState(2, true, true, 5000);
  const double q_mid = mapper.currentFourBarAngleRad(2.5);
  EXPECT_GT(q_mid, 0.45);
  EXPECT_LT(q_mid, 0.60);
}
