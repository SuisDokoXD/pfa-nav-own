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

TEST(TunnelAssistWatchdogTest, OpenFieldIdleLoweredDoesNotForceRaiseTop)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::OPEN_FIELD;
  in.lifter_valid = true;
  in.lifter_pos = 1;  // Manually lowered while parked idle in OPEN_FIELD
  in.lifter_stationary = true;
  in.enable_lifter_control = true;
  in.overhead_low = false;
  in.spin_zone_blocked = false;
  in.align_active = false;

  const auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_FALSE(act.command_raise_top);
  EXPECT_FALSE(act.hold_stop_spin);
  EXPECT_FALSE(act.release_to_open_field);
  EXPECT_FALSE(act.resume_open_field_spin);
}

TEST(TunnelAssistWatchdogTest, OpenFieldIdleResumesSpinOnceExternalGuardClears)
{
  WatchdogSafetyInputs in;
  in.state = TunnelState::OPEN_FIELD;
  in.lifter_valid = true;
  in.lifter_pos = 0;
  in.lifter_stationary = true;
  in.enable_lifter_control = true;
  in.overhead_low = false;
  in.align_active = false;

  // Tight wall / passing robot pauses open-field spin.
  in.spin_zone_blocked = true;
  in.open_field_spin_paused = false;
  auto act = evaluateIdleWatchdogSafety(in);
  EXPECT_TRUE(act.hold_stop_spin);
  EXPECT_FALSE(act.resume_open_field_spin);

  // Once clear, if watchdog previously paused spin, resume it cleanly.
  in.spin_zone_blocked = false;
  in.open_field_spin_paused = true;
  act = evaluateIdleWatchdogSafety(in);
  EXPECT_FALSE(act.hold_stop_spin);
  EXPECT_TRUE(act.resume_open_field_spin);
  EXPECT_FALSE(act.release_to_open_field);

  // Normal clear idle without pause emits no redundant commands.
  in.open_field_spin_paused = false;
  act = evaluateIdleWatchdogSafety(in);
  EXPECT_FALSE(act.hold_stop_spin);
  EXPECT_FALSE(act.resume_open_field_spin);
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

TEST(MidTraverseLiftTest, BeamPhaseHoldsUnderBeamAcrossShortRoofGap)
{
  BeamPhase phase = BeamPhase::BEFORE_BEAM;
  double last_beam_s = 0.0;

  // Enter under the first beam segment at traveled=0.80 m.
  updateTraverseBeamPhase(
    /*overhead_now=*/true, /*beam_under_or_near=*/true,
    /*beam_immediately_ahead=*/true, /*beam_ahead_for_raise=*/true,
    0.80, phase, last_beam_s);
  EXPECT_EQ(phase, BeamPhase::UNDER_BEAM);
  EXPECT_DOUBLE_EQ(last_beam_s, 0.80);

  // Brief roof gap at traveled=1.25 m: 0.45 m ahead is clear, but a beam still exists within 0.95 m.
  // Must stay UNDER_BEAM so the chassis does NOT raise to TOP and immediately slam back to BOTTOM.
  updateTraverseBeamPhase(
    /*overhead_now=*/false, /*beam_under_or_near=*/false,
    /*beam_immediately_ahead=*/false, /*beam_ahead_for_raise=*/true,
    1.25, phase, last_beam_s);
  EXPECT_EQ(phase, BeamPhase::UNDER_BEAM);

  MidTraverseLiftFlags flags;
  MidTraverseLiftInputs in;
  in.now_sec = 10.0;
  in.lifter_pos = 1;
  in.beam_phase = phase;
  in.beam_ahead_for_raise = true;
  EXPECT_EQ(evaluateMidTraverseRaise(in, flags), MidTraverseRaiseAction::NONE);

  // Once strictly past the full roof (0.95 m ahead clear and >= 0.20 m past last_beam_s) -> PAST_BEAM!
  updateTraverseBeamPhase(
    /*overhead_now=*/false, /*beam_under_or_near=*/false,
    /*beam_immediately_ahead=*/false, /*beam_ahead_for_raise=*/false,
    1.50, phase, last_beam_s);
  EXPECT_EQ(phase, BeamPhase::PAST_BEAM);

  in.beam_phase = phase;
  in.beam_ahead_for_raise = false;
  EXPECT_EQ(evaluateMidTraverseRaise(in, flags), MidTraverseRaiseAction::COMMAND_RAISE_TOP);
  EXPECT_TRUE(flags.commanded_top);
}

TEST(MidTraverseLiftTest, MidTraverseLowerClearsTopLatchAndPreventsRaiseWaitDeadlock)
{
  // Regression (2026-12-15 tunnel_v2_verify Crossings #2 & #3):
  // 1) Robot raised to TOP after clearing first beam (commanded_top=true).
  MidTraverseLiftFlags flags;
  MidTraverseLiftInputs in;
  in.now_sec = 14.33;
  in.lifter_pos = 1;
  in.beam_phase = BeamPhase::PAST_BEAM;
  EXPECT_EQ(evaluateMidTraverseRaise(in, flags), MidTraverseRaiseAction::COMMAND_RAISE_TOP);
  EXPECT_TRUE(flags.commanded_top);

  // While waiting for C-board to start moving, holds in HOLD_RAISE_WAIT.
  in.now_sec = 14.37;
  EXPECT_EQ(evaluateMidTraverseRaise(in, flags), MidTraverseRaiseAction::HOLD_RAISE_WAIT);

  // 2) Reaches TOP (pos=0), then encounters a second low beam -> mid_traverse_lower fires ONCE.
  in.now_sec = 16.13;
  in.lifter_pos = 0;
  in.beam_phase = BeamPhase::UNDER_BEAM;
  in.beam_entering = true;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::COMMAND_LOWER);
  EXPECT_FALSE(flags.commanded_top);
  EXPECT_TRUE(flags.commanded_lower);
  EXPECT_DOUBLE_EQ(flags.cmd_time_sec, 16.13);

  // Subsequent ticks while waiting 0.17s for C-board actuation hold cleanly without re-commanding.
  in.now_sec = 16.17;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::HOLD_LOWER_PENDING);
  EXPECT_DOUBLE_EQ(flags.cmd_time_sec, 16.13);

  // 3) Lower completes at pos=1 -> must resume traversing immediately (NO 4.0s HOLD_RAISE_WAIT!).
  in.now_sec = 16.80;
  in.lifter_pos = 1;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::NONE);
  EXPECT_FALSE(flags.commanded_lower);
  EXPECT_EQ(evaluateMidTraverseRaise(in, flags), MidTraverseRaiseAction::NONE);

  // 4) After genuinely clearing the second beam, raising to TOP works cleanly again.
  in.now_sec = 19.50;
  in.beam_phase = BeamPhase::PAST_BEAM;
  in.beam_entering = false;
  EXPECT_EQ(evaluateMidTraverseRaise(in, flags), MidTraverseRaiseAction::COMMAND_RAISE_TOP);
  EXPECT_TRUE(flags.commanded_top);
}

TEST(AxisRefinementTest, UnmaskedEntrySnapsOblique11DegPathTangentToBilateralWalls)
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDeg = kPi / 180.0;
  tunnel_align::TunnelEstimate est;
  est.valid = true;
  est.corridor_width_m = 0.80;
  est.bilateral_overlap_m = 0.70;
  est.axis_heading_rad = -96.4 * kDeg;

  // Regression (Crossing #4): oblique -85.8 deg tangent vs -96.4 deg real walls (-10.6 deg).
  double locked = -85.8 * kDeg;
  for (int i = 0; i < 12; ++i) {
    EXPECT_TRUE(refineLockedTunnelAxis(locked, est, /*has_static_mask=*/false, /*in_traverse=*/false, false));
  }
  EXPECT_NEAR(tunnel_align::normalizeAngleRad(locked - est.axis_heading_rad) / kDeg, 0.0, 0.5);

  // Larger than 20 deg outlier must be rejected at entry.
  double outlier = -71.0 * kDeg;  // 25.4 deg away
  EXPECT_FALSE(refineLockedTunnelAxis(outlier, est, false, false, false));
  EXPECT_DOUBLE_EQ(outlier, -71.0 * kDeg);
}

TEST(AxisRefinementTest, StaticMaskPreservesStrict3Point5DegCapAndLocksDuringTraverse)
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDeg = kPi / 180.0;
  tunnel_align::TunnelEstimate est;
  est.valid = true;
  est.corridor_width_m = 0.80;
  est.bilateral_overlap_m = 0.80;
  est.axis_heading_rad = 95.0 * kDeg;

  double locked = 90.0 * kDeg;  // 5.0 deg off > 3.5 deg cap
  EXPECT_FALSE(refineLockedTunnelAxis(locked, est, /*has_static_mask=*/true, /*in_traverse=*/false, false));
  EXPECT_DOUBLE_EQ(locked, 90.0 * kDeg);

  // Even a tiny 1 deg delta stays locked during traverse when static mask is active.
  est.axis_heading_rad = 91.0 * kDeg;
  EXPECT_FALSE(refineLockedTunnelAxis(locked, est, /*has_static_mask=*/true, /*in_traverse=*/true, false));
  EXPECT_DOUBLE_EQ(locked, 90.0 * kDeg);
}

TEST(AxisRefinementTest, UnmaskedTraverseRefinesGentlyOnlyOnTightWallsBeforePastBeam)
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kDeg = kPi / 180.0;
  tunnel_align::TunnelEstimate est;
  est.valid = true;
  est.corridor_width_m = 0.82;
  est.bilateral_overlap_m = 0.65;
  est.axis_heading_rad = -15.0 * kDeg;

  // Reject past_beam, wide open room (>0.98 m), poor overlap (<0.45 m), and >18 deg jump.
  double locked = 0.0;
  EXPECT_FALSE(refineLockedTunnelAxis(locked, est, false, true, /*past_beam=*/true));
  est.corridor_width_m = 1.05;
  EXPECT_FALSE(refineLockedTunnelAxis(locked, est, false, true, false));
  est.corridor_width_m = 0.82;
  est.bilateral_overlap_m = 0.30;
  EXPECT_FALSE(refineLockedTunnelAxis(locked, est, false, true, false));
  est.bilateral_overlap_m = 0.65;
  est.axis_heading_rad = -20.0 * kDeg;
  EXPECT_FALSE(refineLockedTunnelAxis(locked, est, false, true, false));
  EXPECT_DOUBLE_EQ(locked, 0.0);

  // Accept tight walls within 18 deg, stepping by at most 1.5 deg/tick.
  est.axis_heading_rad = -15.0 * kDeg;
  EXPECT_TRUE(refineLockedTunnelAxis(locked, est, false, true, false));
  EXPECT_NEAR(locked / kDeg, -1.5, 1e-6);  // clamped from 0.12 * (-15) = -1.8 deg
  for (int i = 0; i < 40; ++i) {
    EXPECT_TRUE(refineLockedTunnelAxis(locked, est, false, true, false));
  }
  EXPECT_NEAR(tunnel_align::normalizeAngleRad(locked - est.axis_heading_rad) / kDeg, 0.0, 0.5);
}

TEST(AxisRefinementTest, UnmaskedDoorwayCenterRefinesLaterallyOntoBilateralWalls)
{
  tunnel_align::TunnelEstimate est;
  est.valid = true;
  est.corridor_width_m = 0.80;
  est.bilateral_overlap_m = 0.55;
  est.lateral_offset_m = 0.10;  // robot at y=+0.10 is +0.10 m left of real centerline y=0.00

  const tunnel_align::Point2D robot{0.0, 0.10};
  tunnel_align::Point2D dw{1.0, 0.15};  // stale oblique trigger center

  // Static mask must keep doorway_center untouched.
  EXPECT_FALSE(refineUnmaskedDoorwayCenter(dw, robot, 0.0, est, /*has_static_mask=*/true));
  EXPECT_DOUBLE_EQ(dw.y, 0.15);

  // Wide corridor (>1.00 m) or >0.35 m shift must be rejected.
  est.corridor_width_m = 1.05;
  EXPECT_FALSE(refineUnmaskedDoorwayCenter(dw, robot, 0.0, est, false));
  est.corridor_width_m = 0.80;
  dw.y = 0.50;  // delta_lat = -0.50 m
  EXPECT_FALSE(refineUnmaskedDoorwayCenter(dw, robot, 0.0, est, false));
  EXPECT_DOUBLE_EQ(dw.y, 0.50);

  // Valid unmasked update converges smoothly to (1.0, 0.00) without shifting x.
  dw.y = 0.15;
  EXPECT_TRUE(refineUnmaskedDoorwayCenter(dw, robot, 0.0, est, false));
  EXPECT_NEAR(dw.x, 1.0, 1e-9);
  EXPECT_NEAR(dw.y, 0.10, 1e-6);  // clamped to -0.05 m step (from 0.35 * -0.15 = -0.0525)
  for (int i = 0; i < 20; ++i) {
    EXPECT_TRUE(refineUnmaskedDoorwayCenter(dw, robot, 0.0, est, false));
  }
  EXPECT_NEAR(dw.x, 1.0, 1e-9);
  EXPECT_NEAR(dw.y, 0.00, 1e-3);
}

TEST(TriggerConfirmTicksTest, UnmaskedCloseAlignedNarrowOrBeamFastConfirms)
{
  // Static mask behavior unchanged
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, true, 0.70, 0.50, false, 1.0), 1);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, true, 1.20, 0.50, false, 1.0), 2);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, true, 1.50, 0.10, true, 0.80), 4);

  // Unmasked close-range aligned narrow wall or low-clearance beam fast-confirms
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.55, 0.15, true, 0.0), 1);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.60, -0.30, false, 0.80), 1);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.85, 0.20, false, 0.84), 2);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.90, 0.00, true, 0.95), 2);

  // Misaligned, wide (no beam), or far unmasked triggers keep full confirmation ticks
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.50, 0.31, true, 0.80), 4);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.50, 0.10, false, 0.90), 4);
  EXPECT_EQ(computeTunnelTriggerConfirmTicks(4, false, 0.95, 0.05, true, 0.80), 4);
}

TEST(BeamLookaheadTest, WidensFlatGroundWithoutChangingUphillRampGates)
{
  EXPECT_DOUBLE_EQ(computePreAlignBeamLookaheadM(true, 0.0), 1.65);
  EXPECT_DOUBLE_EQ(computePreAlignBeamLookaheadM(true, 0.10), 1.65);
  EXPECT_DOUBLE_EQ(computePreAlignBeamLookaheadM(false, 0.0), 2.00);
  EXPECT_DOUBLE_EQ(computePreAlignBeamLookaheadM(false, 0.04), 2.00);
  EXPECT_DOUBLE_EQ(computePreAlignBeamLookaheadM(false, 0.08), 1.15);

  EXPECT_DOUBLE_EQ(computeEntryGateBeamLookaheadM(0.0), 2.15);
  EXPECT_DOUBLE_EQ(computeEntryGateBeamLookaheadM(0.04), 2.15);
  EXPECT_DOUBLE_EQ(computeEntryGateBeamLookaheadM(0.08), 0.95);
}

TEST(TraverseAheadHintReleaseTest, ReleasesHintEarlyOnceCleanlyPastBeamAndWalls)
{
  EXPECT_TRUE(shouldPublishTraverseAheadHint(BeamPhase::BEFORE_BEAM, true, false, false, 0.40, 0.50));
  EXPECT_TRUE(shouldPublishTraverseAheadHint(BeamPhase::UNDER_BEAM, true, false, false, 0.40, 0.50));
  EXPECT_TRUE(shouldPublishTraverseAheadHint(BeamPhase::PAST_BEAM, false, false, false, 0.40, 0.50));
  EXPECT_TRUE(shouldPublishTraverseAheadHint(BeamPhase::PAST_BEAM, true, true, false, 0.40, 0.50));
  EXPECT_TRUE(shouldPublishTraverseAheadHint(BeamPhase::PAST_BEAM, true, false, true, 0.40, 0.50));
  EXPECT_TRUE(shouldPublishTraverseAheadHint(BeamPhase::PAST_BEAM, true, false, false, 0.24, 0.50));

  EXPECT_FALSE(shouldPublishTraverseAheadHint(BeamPhase::PAST_BEAM, true, false, false, 0.25, 0.50));
  EXPECT_FALSE(shouldPublishTraverseAheadHint(BeamPhase::PAST_BEAM, true, false, false, 0.15, 0.30));
}

TEST(DivergedGoalReleaseTest, ReleasesPostBeamOutsideWallsAndBlocksInsideOrUnderBeam)
{
  // Single-leg tunnel crossing without a diverged goal stays untouched.
  EXPECT_FALSE(shouldReleaseTraverseOnDivergedGoal(
    /*goal_diverged=*/false, /*eligible_for_exit=*/true,
    BeamPhase::PAST_BEAM, /*walls_valid=*/false, 1.20));

  // Overhead beam or beam ahead blocks release.
  EXPECT_FALSE(shouldReleaseTraverseOnDivergedGoal(
    true, false, BeamPhase::PAST_BEAM, false, 1.20));

  // Still enclosed by bilateral walls blocks release.
  EXPECT_FALSE(shouldReleaseTraverseOnDivergedGoal(
    true, true, BeamPhase::PAST_BEAM, true, 1.20));

  // Before/under beam and not far past mouth blocks release.
  EXPECT_FALSE(shouldReleaseTraverseOnDivergedGoal(
    true, true, BeamPhase::BEFORE_BEAM, false, 0.50));
  EXPECT_FALSE(shouldReleaseTraverseOnDivergedGoal(
    true, true, BeamPhase::UNDER_BEAM, false, 0.50));

  // Post-beam outside bilateral walls releases immediately.
  EXPECT_TRUE(shouldReleaseTraverseOnDivergedGoal(
    true, true, BeamPhase::PAST_BEAM, false, 0.40));

  // Beamless narrow corridor well past mouth outside bilateral walls releases cleanly.
  EXPECT_TRUE(shouldReleaseTraverseOnDivergedGoal(
    true, true, BeamPhase::BEFORE_BEAM, false, 0.80));
}

TEST(UnmaskedLowClearanceWallGuardTest, RejectsOpenFieldAndVehicleAcceptsCorridorAndArch)
{
  const tunnel_align::TunnelEstimatorParams est;
  const tunnel_align::Point2D center{2.0, 0.0};

  // Empty open field -> rejected
  EXPECT_FALSE(hasBilateralWallsForUnmaskedLowClearance({}, center, 0.0, est));

  // Single-side wall only -> rejected
  std::vector<tunnel_align::Point2D> single_wall;
  for (double x = 1.4; x <= 3.0; x += 0.1) {
    single_wall.push_back({x, 0.45});
  }
  EXPECT_FALSE(hasBilateralWallsForUnmaskedLowClearance(single_wall, center, 0.0, est));

  // Centered vehicle cluster (|v| <= 0.28 m) -> rejected
  std::vector<tunnel_align::Point2D> vehicle_cluster;
  for (double x = 1.8; x <= 2.3; x += 0.1) {
    for (double y = -0.25; y <= 0.26; y += 0.1) {
      vehicle_cluster.push_back({x, y});
    }
  }
  EXPECT_FALSE(hasBilateralWallsForUnmaskedLowClearance(vehicle_cluster, center, 0.0, est));

  // Standard 0.85 m corridor -> accepted
  std::vector<tunnel_align::Point2D> corridor;
  for (double x = 1.4; x <= 3.0; x += 0.1) {
    corridor.push_back({x, 0.425});
    corridor.push_back({x, -0.425});
  }
  EXPECT_TRUE(hasBilateralWallsForUnmaskedLowClearance(corridor, center, 0.0, est));

  // Short 0.40 m wide-mouth 1.10 m gantry arch flanked by bilateral pillars -> accepted
  std::vector<tunnel_align::Point2D> arch;
  for (double x = 1.9; x <= 2.301; x += 0.1) {
    arch.push_back({x, 0.55});
    arch.push_back({x, -0.55});
  }
  EXPECT_TRUE(hasBilateralWallsForUnmaskedLowClearance(arch, center, 0.0, est));
}

TEST(TraverseLateralArbitrationTest, MaskedShortTunnelRejectsWideOuterWallMidTunnelSwerve)
{
  // Reproduces bag diag_tunnel_prior_20261225_142924 at t=14.00 s: robot dead-center under beam,
  // wide outer-wall mix (width=1.08 m, lat=-0.16 m) must NOT override mask centerline (+0.02 m).
  TraverseLateralInputs in;
  in.est_valid = true;
  in.est_corridor_width_m = 1.08;
  in.est_bilateral_overlap_m = 0.50;
  in.est_lateral_offset_m = -0.16;
  in.doorway_mask_centered = true;
  in.mask_lat_err_m = 0.02;
  in.past_mouth_s = 0.01;
  in.beam_phase = BeamPhase::UNDER_BEAM;
  in.overhead_now = true;

  auto res = selectTraverseLateralError(in);
  EXPECT_TRUE(res.valid);
  EXPECT_NEAR(res.lat_err_m, 0.02, 1e-9);

  // Tight bilateral wall agreeing with mask (diff=0.03 <= 0.08) IS accepted.
  in.est_corridor_width_m = 0.80;
  in.est_bilateral_overlap_m = 0.45;
  in.est_lateral_offset_m = 0.05;
  res = selectTraverseLateralError(in);
  EXPECT_TRUE(res.valid);
  EXPECT_NEAR(res.lat_err_m, 0.05, 1e-9);

  // Tight bilateral wall disagreeing with mask (diff=0.16 > 0.08) falls back to mask centerline.
  in.est_lateral_offset_m = -0.14;
  res = selectTraverseLateralError(in);
  EXPECT_TRUE(res.valid);
  EXPECT_NEAR(res.lat_err_m, 0.02, 1e-9);
}

TEST(TraverseLateralArbitrationTest, SingleWallExitPushBlockedWhileUnderBeamOrBeforePastBeam)
{
  TraverseLateralInputs in;
  in.est_valid = false;
  in.doorway_mask_centered = false;
  in.past_mouth_s = 0.30;
  in.single_wall_too_close = true;
  in.single_wall_push_lat_err_m = -0.20;

  // Blocked while still under beam or with beam immediately ahead
  in.beam_phase = BeamPhase::UNDER_BEAM;
  EXPECT_FALSE(selectTraverseLateralError(in).valid);

  in.beam_phase = BeamPhase::PAST_BEAM;
  in.overhead_now = true;
  EXPECT_FALSE(selectTraverseLateralError(in).valid);

  in.overhead_now = false;
  in.beam_immediately_ahead = true;
  EXPECT_FALSE(selectTraverseLateralError(in).valid);

  // Allowed strictly when PAST_BEAM and clear of overhead beams, clamped to +-0.14 m
  in.beam_immediately_ahead = false;
  auto res = selectTraverseLateralError(in);
  EXPECT_TRUE(res.valid);
  EXPECT_NEAR(res.lat_err_m, -0.14, 1e-9);

  // Unmasked wide-wall jump under beam falls back to mask_lat_err_m
  in.est_valid = true;
  in.est_corridor_width_m = 1.08;
  in.est_lateral_offset_m = -0.16;
  in.mask_lat_err_m = 0.02;
  in.past_mouth_s = 0.05;
  in.overhead_now = true;
  res = selectTraverseLateralError(in);
  EXPECT_TRUE(res.valid);
  EXPECT_NEAR(res.lat_err_m, 0.02, 1e-9);
}

TEST(MidTraverseLiftTest, StaticMaskUsesCompactPastBeamHysteresis)
{
  // Static-mask mode uses 0.05 m hysteresis (transitions at 0.86 after last_beam_s=0.80)
  BeamPhase phase_masked = BeamPhase::UNDER_BEAM;
  double last_beam_masked = 0.80;
  updateTraverseBeamPhase(false, false, false, false, 0.86, phase_masked, last_beam_masked, 0.05);
  EXPECT_EQ(phase_masked, BeamPhase::PAST_BEAM);

  // Default (unmasked) mode keeps 0.20 m hysteresis
  BeamPhase phase_default = BeamPhase::UNDER_BEAM;
  double last_beam_default = 0.80;
  updateTraverseBeamPhase(false, false, false, false, 0.86, phase_default, last_beam_default);
  EXPECT_EQ(phase_default, BeamPhase::UNDER_BEAM);
  updateTraverseBeamPhase(false, false, false, false, 1.01, phase_default, last_beam_default);
  EXPECT_EQ(phase_default, BeamPhase::PAST_BEAM);
}

TEST(PostBeamGoalReleaseTest, ReleasesImmediatelyWhenNearOrPastLockedGoalWithoutOvershoot)
{
  constexpr double kPi = 3.14159265358979323846;
  const double axis = 14.7 * kPi / 180.0;
  // Bag diag_tunnel_prior_fix_20261225_151324: robot at RAISE_CMD=(1.42, 0.28), goal=(1.434, 0.099)
  const tunnel_align::Point2D robot{1.42, 0.28};
  const tunnel_align::Point2D bag_goal{1.434, 0.099};
  EXPECT_TRUE(shouldReleaseTraverseNearOrPastGoal(
    true, robot, bag_goal, axis, true, BeamPhase::PAST_BEAM, false, 0.78));

  // Goal 0.15 m ahead along axis (<= 0.20 m) -> release cleanly
  EXPECT_TRUE(shouldReleaseTraverseNearOrPastGoal(
    true, {0.0, 0.0}, {0.15, 0.0}, 0.0, true, BeamPhase::PAST_BEAM, false, 0.60));

  // 90-deg L-turn goal past mouth (goal_ahead_s=0.40, lat=1.50, dot < 0.35) -> release cleanly
  EXPECT_TRUE(shouldReleaseTraverseNearOrPastGoal(
    true, {0.0, 0.0}, {0.40, 1.50}, 0.0, true, BeamPhase::PAST_BEAM, false, 0.60));

  // Far straight goal (+2.0 m ahead) -> keep traversing
  EXPECT_FALSE(shouldReleaseTraverseNearOrPastGoal(
    true, {0.0, 0.0}, {2.00, 0.0}, 0.0, true, BeamPhase::PAST_BEAM, false, 0.60));

  // Safety blocks: no goal, not eligible, bilateral walls still valid, or UNDER_BEAM < 0.80 m
  EXPECT_FALSE(shouldReleaseTraverseNearOrPastGoal(
    false, robot, bag_goal, axis, true, BeamPhase::PAST_BEAM, false, 0.78));
  EXPECT_FALSE(shouldReleaseTraverseNearOrPastGoal(
    true, robot, bag_goal, axis, false, BeamPhase::PAST_BEAM, false, 0.78));
  EXPECT_FALSE(shouldReleaseTraverseNearOrPastGoal(
    true, robot, bag_goal, axis, true, BeamPhase::PAST_BEAM, true, 0.78));
  EXPECT_FALSE(shouldReleaseTraverseNearOrPastGoal(
    true, robot, bag_goal, axis, true, BeamPhase::UNDER_BEAM, false, 0.50));
}

TEST(Live3DRaiseArbitrationTest, OverridesOverPaintedMaskOnlyWhenLoweredSeenAndDebounced)
{
  RaiseOverheadInputs in;
  in.use_live_3d_raise_clearance = true;
  in.using_static_mask = true;
  in.has_fresh_live_3d = true;
  in.lifter_valid = true;
  in.lifter_pos = 1;  // BOTTOM
  in.saw_live_3d_beam = true;
  in.mask_overhead = true;   // over-painted mask rim (Crossing #11: edge_d=0.22 m < 0.26 m)
  in.live_3d_overhead = false;  // live 3D sees clear overhead (lc_d=0.34 m > 0.26 m)
  in.clear_confirm_sec = 0.25;

  RaiseOverheadState st;

  // Crossing #11 reproduction: must wait full 0.25 s continuous live-3D clear before overriding.
  in.now_sec = 10.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  EXPECT_TRUE(st.live_clear_timer_active);
  in.now_sec = 10.20;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.now_sec = 10.25;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));

  // Transient live-3D beam hit resets debounce timer immediately and blocks raise.
  in.now_sec = 10.30;
  in.live_3d_overhead = true;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  EXPECT_FALSE(st.live_clear_timer_active);
  in.live_3d_overhead = false;
  in.now_sec = 10.35;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.now_sec = 10.55;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.now_sec = 10.60;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));

  // Safety gate: under-painted static mask (mask=false) MUST stay blocked if live 3D sees beam.
  in.mask_overhead = false;
  in.live_3d_overhead = true;
  in.now_sec = 11.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));

  // Safety gate: never seen live 3D beam this crossing -> stay conservative on static mask.
  in.mask_overhead = true;
  in.live_3d_overhead = false;
  in.saw_live_3d_beam = false;
  in.now_sec = 12.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.now_sec = 13.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.saw_live_3d_beam = true;

  // Safety gate: stale live 3D -> fall back to static mask.
  in.has_fresh_live_3d = false;
  in.now_sec = 14.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.has_fresh_live_3d = true;

  // Safety gate: at TOP (pos == 0) or invalid lifter -> fall back to static mask.
  in.lifter_pos = 0;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.lifter_pos = 1;
  in.lifter_valid = false;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.lifter_valid = true;

  // Feature disabled or unmasked passthrough -> returns mask_overhead unchanged.
  in.use_live_3d_raise_clearance = false;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.use_live_3d_raise_clearance = true;
  in.using_static_mask = false;
  in.mask_overhead = false;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));
  in.mask_overhead = true;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
}

TEST(TunnelAssistControllerTest, Live3DRaiseDoesNotSnapBackToMaskWhenReachingTop)
{
  RaiseOverheadInputs in;
  in.use_live_3d_raise_clearance = true;
  in.using_static_mask = true;
  in.has_fresh_live_3d = true;
  in.lifter_valid = true;
  in.lifter_pos = 1;
  in.saw_live_3d_beam = true;
  in.mask_overhead = true;
  in.live_3d_overhead = false;
  in.clear_confirm_sec = 0.25;

  RaiseOverheadState st;
  in.now_sec = 10.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.now_sec = 10.26;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));
  EXPECT_TRUE(st.live_3d_cleared_mask_rim);

  // Reaches TOP (pos == 0) while still inside over-painted static mask rim -> MUST stay clear!
  in.lifter_pos = 0;
  in.now_sec = 10.60;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));
  EXPECT_TRUE(st.live_3d_cleared_mask_rim);

  // If live 3D suddenly sees a real beam again -> immediately re-blocks!
  in.live_3d_overhead = true;
  in.now_sec = 10.70;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  EXPECT_FALSE(st.live_3d_cleared_mask_rim);

  // Clear again -> raise latch resets cleanly once robot exits the static mask rim.
  in.lifter_pos = 1;
  in.live_3d_overhead = false;
  in.now_sec = 11.00;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(in, st));
  in.now_sec = 11.30;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));
  in.lifter_pos = 0;
  in.mask_overhead = false;
  in.now_sec = 11.60;
  EXPECT_FALSE(evaluateOverheadBlockedForRaise(in, st));
  EXPECT_FALSE(st.live_3d_cleared_mask_rim);
}

TEST(TunnelAssistControllerTest, MidTraverseLowerRetriesAfterTimeout)
{
  MidTraverseLiftFlags flags;
  MidTraverseLiftInputs in;
  in.lifter_pos = 0;
  in.beam_phase = BeamPhase::BEFORE_BEAM;
  in.beam_entering = true;
  in.lifter_timeout_sec = 4.5;

  in.now_sec = 1.0;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::COMMAND_LOWER);
  in.now_sec = 1.5;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::HOLD_LOWER_PENDING);
  in.now_sec = 2.6;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::COMMAND_LOWER);
  in.now_sec = 3.0;
  EXPECT_EQ(evaluateMidTraverseLower(in, flags), MidTraverseLowerAction::HOLD_LOWER_PENDING);
}

TEST(TunnelAssistControllerTest, UnknownLifterPos3NotTreatedAsLowered)
{
  WatchdogSafetyInputs win;
  win.state = TunnelState::EXIT_RESTORE;
  win.lifter_valid = true;
  win.lifter_pos = 3;
  win.lifter_stationary = true;
  win.enable_lifter_control = true;
  win.overhead_low = false;
  win.spin_zone_blocked = false;
  const WatchdogSafetyAction act = evaluateIdleWatchdogSafety(win);
  EXPECT_FALSE(act.command_raise_top);

  RaiseOverheadInputs rin;
  rin.use_live_3d_raise_clearance = true;
  rin.using_static_mask = true;
  rin.has_fresh_live_3d = true;
  rin.lifter_valid = true;
  rin.lifter_pos = 3;
  rin.saw_live_3d_beam = true;
  rin.mask_overhead = true;
  rin.live_3d_overhead = false;
  rin.clear_confirm_sec = 0.25;
  RaiseOverheadState rst;
  rin.now_sec = 1.0;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(rin, rst));
  rin.now_sec = 2.0;
  EXPECT_TRUE(evaluateOverheadBlockedForRaise(rin, rst));
}

}  // namespace pb_omni_pid_pursuit_controller
