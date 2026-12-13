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

#include <algorithm>
#include <cmath>

#include "pb_omni_pid_pursuit_controller/tunnel_assist_controller.hpp"

namespace pb_omni_pid_pursuit_controller
{

TEST(TunnelAssistWatchdogTest, NeverRaisesOrSpinsUnderLowBeamWhenGoalCanceled)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::CORRIDOR_TRAVERSE;
  in.lifter_valid = true;
  in.lifter_pos = 1;  // BOTTOM
  in.lifter_stationary = true;
  in.enable_lifter_control = true;
  in.overhead_low = true;
  in.spin_zone_blocked = true;
  in.align_active = true;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_TRUE(act.hold_stop_spin);
  EXPECT_TRUE(act.keep_align_locked);
  EXPECT_FALSE(act.command_raise_top);
  EXPECT_FALSE(act.release_to_open_field);
}

TEST(TunnelAssistWatchdogTest, SafelyRaisesToTopOnceClearOfOverheadBeam)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::EXIT_RESTORE;
  in.lifter_valid = true;
  in.lifter_pos = 1;  // BOTTOM
  in.lifter_stationary = true;
  in.enable_lifter_control = true;
  in.overhead_low = false;
  in.spin_zone_blocked = false;
  in.align_active = true;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_TRUE(act.hold_stop_spin);
  EXPECT_TRUE(act.keep_align_locked);
  EXPECT_TRUE(act.command_raise_top);
  EXPECT_FALSE(act.release_to_open_field);
}

TEST(TunnelAssistWatchdogTest, HoldsSpinZeroUntilSpinZoneClearEvenAtTop)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::EXIT_RESTORE;
  in.lifter_valid = true;
  in.lifter_pos = 0;  // TOP
  in.lifter_stationary = true;
  in.enable_lifter_control = true;
  in.overhead_low = false;
  in.spin_zone_blocked = true;  // Still near flank wall
  in.align_active = true;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_TRUE(act.hold_stop_spin);
  EXPECT_FALSE(act.command_raise_top);
  EXPECT_FALSE(act.release_to_open_field);
}

TEST(TunnelAssistWatchdogTest, ReleasesToOpenFieldWhenTopStationaryAndFullyClear)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::EXIT_RESTORE;
  in.lifter_valid = true;
  in.lifter_pos = 0;  // TOP
  in.lifter_stationary = true;
  in.enable_lifter_control = true;
  in.overhead_low = false;
  in.spin_zone_blocked = false;
  in.align_active = true;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_FALSE(act.hold_stop_spin);
  EXPECT_FALSE(act.command_raise_top);
  EXPECT_TRUE(act.release_to_open_field);
}

TEST(TunnelAssistWatchdogTest, WaitsWhileLifterIsMidStrokeBeforeRestoringSpin)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::EXIT_RESTORE;
  in.lifter_valid = true;
  in.lifter_pos = 0;
  in.lifter_stationary = false;  // Still moving
  in.enable_lifter_control = true;
  in.overhead_low = false;
  in.spin_zone_blocked = false;
  in.align_active = true;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_TRUE(act.hold_stop_spin);
  EXPECT_FALSE(act.release_to_open_field);
}

TEST(TunnelAssistWatchdogTest, OpenFieldIdleWithTightWallStillHoldsSpinZero)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::OPEN_FIELD;
  in.lifter_valid = true;
  in.lifter_pos = 0;
  in.lifter_stationary = true;
  in.overhead_low = false;
  in.spin_zone_blocked = true;
  in.align_active = false;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_TRUE(act.hold_stop_spin);
  EXPECT_FALSE(act.release_to_open_field);
}

TEST(TunnelAssistWatchdogTest, StateNamesAreHumanReadable)
{
  EXPECT_STREQ(tunnelStateName(TunnelState::OPEN_FIELD), "OPEN_FIELD");
  EXPECT_STREQ(tunnelStateName(TunnelState::PRE_ALIGN_APPROACH), "PRE_ALIGN_APPROACH");
  EXPECT_STREQ(tunnelStateName(TunnelState::ENTRY_GATE), "ENTRY_GATE");
  EXPECT_STREQ(tunnelStateName(TunnelState::CORRIDOR_TRAVERSE), "CORRIDOR_TRAVERSE");
  EXPECT_STREQ(tunnelStateName(TunnelState::CORRIDOR_BACK_OUT), "CORRIDOR_BACK_OUT");
  EXPECT_STREQ(tunnelStateName(TunnelState::EXIT_RESTORE), "EXIT_RESTORE");
}

TEST(BlockedTunnelRegistryTest, RecordsAndGeneratesRotatedPatchCoveringDoorway)
{
  BlockedTunnelRegistry reg;
  constexpr double kHalfPi = 1.5707963267948966;
  reg.recordBlockedTunnel(4.0, -2.0, kHalfPi, 10.0, 12.0);
  EXPECT_EQ(reg.activeCount(), 1U);

  const auto pts = reg.generateObstaclePoints(11.0, 0.45, 0.45, 0.10);
  // [-0.45, +0.45] step 0.10 -> 10 samples per axis -> 100 points.
  EXPECT_EQ(pts.size(), 100U);

  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  for (const auto & p : pts) {
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  EXPECT_NEAR(min_x, 3.55, 0.02);
  EXPECT_NEAR(max_x, 4.45, 0.02);
  EXPECT_NEAR(min_y, -2.45, 0.02);
  EXPECT_NEAR(max_y, -1.55, 0.02);
}

TEST(BlockedTunnelRegistryTest, MergesNearbyDetectionsAndRefreshesTtl)
{
  BlockedTunnelRegistry reg;
  reg.recordBlockedTunnel(1.0, 2.0, 0.0, 10.0, 12.0);
  reg.recordBlockedTunnel(1.2, 2.1, 0.05, 18.0, 12.0);  // within 0.60 m merge radius
  EXPECT_EQ(reg.activeCount(), 1U);

  // Original expiry (22.0) has passed, but refreshed expiry (30.0) keeps it active at t=25.0
  EXPECT_EQ(reg.pruneExpired(25.0), 0U);
  EXPECT_EQ(reg.activeCount(), 1U);
  EXPECT_EQ(reg.pruneExpired(30.1), 1U);
  EXPECT_EQ(reg.activeCount(), 0U);
}

TEST(BlockedTunnelRegistryTest, PrunesExpiredEntriesCleanly)
{
  BlockedTunnelRegistry reg;
  reg.recordBlockedTunnel(0.0, 0.0, 0.0, 100.0, 12.0);
  reg.recordBlockedTunnel(5.0, 0.0, 0.0, 105.0, 12.0);
  EXPECT_EQ(reg.activeCount(), 2U);

  EXPECT_EQ(reg.pruneExpired(112.1), 1U);
  EXPECT_EQ(reg.activeCount(), 1U);
  const auto pts = reg.generateObstaclePoints(117.1);
  EXPECT_TRUE(pts.empty());
  EXPECT_EQ(reg.activeCount(), 0U);
}

TEST(MidTunnelReversalGateTest, IgnoresSameGoalReversalWhenCorridorIsClear)
{
  EXPECT_FALSE(shouldAcceptMidTunnelPlanReversal(/*goal_changed=*/false, /*front_blocked=*/false));
  EXPECT_TRUE(shouldAcceptMidTunnelPlanReversal(/*goal_changed=*/true, /*front_blocked=*/false));
  EXPECT_TRUE(shouldAcceptMidTunnelPlanReversal(/*goal_changed=*/false, /*front_blocked=*/true));
  EXPECT_TRUE(shouldAcceptMidTunnelPlanReversal(/*goal_changed=*/true, /*front_blocked=*/true));
}

TEST(BlockedTunnelObstacleFilterTest, StripsPointsWithinRobotClearanceBubble)
{
  BlockedTunnelRegistry reg;
  reg.recordBlockedTunnel(4.0, -2.0, 0.0, 10.0, 20.0);
  const auto raw_pts = reg.generateObstaclePoints(11.0, 0.45, 0.45, 0.10);
  ASSERT_EQ(raw_pts.size(), 100U);

  // Robot standing directly on doorway center: entire 0.90x0.90 m patch lies within 0.64 m < 0.75 m.
  const auto on_doorway = filterBlockedObstaclePointsOutsideRobot(
    raw_pts, tunnel_align::Point2D{4.0, -2.0}, 0.75);
  EXPECT_TRUE(on_doorway.empty());

  // Robot halfway backed out (0.60 m from doorway center): near points stripped, far points kept.
  const auto backing_out = filterBlockedObstaclePointsOutsideRobot(
    raw_pts, tunnel_align::Point2D{3.4, -2.0}, 0.75);
  EXPECT_FALSE(backing_out.empty());
  EXPECT_LT(backing_out.size(), raw_pts.size());
  for (const auto & p : backing_out) {
    EXPECT_GE(std::hypot(p.x - 3.4, p.y - (-2.0)), 0.75 - 1e-9);
  }

  // Robot safely clear (>= 1.5 m away): full 100-point doorway plug is published.
  const auto clear_away = filterBlockedObstaclePointsOutsideRobot(
    raw_pts, tunnel_align::Point2D{2.2, -2.0}, 0.75);
  EXPECT_EQ(clear_away.size(), raw_pts.size());
}

}  // namespace pb_omni_pid_pursuit_controller
