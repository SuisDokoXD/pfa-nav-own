#!/usr/bin/env python3
"""Pure-Python unit tests for mission_supervisor.py (no rclpy required)."""

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from mission_supervisor import (  # noqa: E402
    MissionWatchdog,
    OccupancyGridView,
    advance_index_skipping_attached_waits,
    parse_standoff_radii,
    sample_standoff_goals,
)


def make_grid(width=40, height=40, res=0.1, origin_x=0.0, origin_y=0.0, origin_yaw=0.0, fill=0):
    data = [fill] * (width * height)
    return SimpleNamespace(
        info=SimpleNamespace(
            width=width,
            height=height,
            resolution=res,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=origin_x, y=origin_y),
                orientation=SimpleNamespace(
                    x=0.0,
                    y=0.0,
                    z=math.sin(origin_yaw * 0.5),
                    w=math.cos(origin_yaw * 0.5),
                ),
            ),
        ),
        data=data,
    )


def paint_rect(grid, x0, x1, y0, y1, val):
    view = OccupancyGridView(grid)
    for iy in range(grid.info.height):
        wy = grid.info.origin.position.y + (iy + 0.5) * grid.info.resolution
        if not (y0 <= wy <= y1):
            continue
        for ix in range(grid.info.width):
            wx = grid.info.origin.position.x + (ix + 0.5) * grid.info.resolution
            if x0 <= wx <= x1:
                grid.data[iy * view.width + ix] = val


class MissionWatchdogTest(unittest.TestCase):
    def test_accept_timeout(self):
        wd = MissionWatchdog(accept_timeout_sec=10.0)
        wd.start(100.0)
        self.assertEqual(wd.check(109.9), (None, ""))
        code, _ = wd.check(110.0)
        self.assertEqual(code, "accept_timeout")

    def test_oscillation_above_nav2_radius_still_triggers_stuck(self):
        wd = MissionWatchdog(
            stuck_window_sec=12.0,
            stuck_min_progress_m=0.35,
            waypoint_timeout_sec=60.0,
        )
        wd.start(0.0)
        wd.mark_accepted(0.5)
        wd.on_feedback(1.0, 2.00)
        # Oscillating between 2.00 m and 2.65 m (amplitude 0.65 m > SimpleProgressChecker 0.5 m!)
        wd.on_feedback(5.0, 2.65)
        wd.on_feedback(9.0, 2.05)
        self.assertEqual(wd.check(12.5)[0], None)
        code, msg = wd.check(13.1)
        self.assertEqual(code, "stuck")
        self.assertIn("停滞/震荡", msg)

    def test_real_progress_resets_stuck_timer(self):
        wd = MissionWatchdog(stuck_window_sec=10.0, stuck_min_progress_m=0.35)
        wd.start(0.0)
        wd.mark_accepted(0.0)
        wd.on_feedback(0.0, 3.0)
        wd.on_feedback(6.0, 2.5)  # net -0.50 m -> reset timer
        self.assertEqual(wd.check(14.0)[0], None)
        wd.on_feedback(15.0, 0.2)  # inside goal_near_exempt_m=0.25
        self.assertEqual(wd.check(30.0)[0], None)

    def test_hard_deadline(self):
        wd = MissionWatchdog(waypoint_timeout_sec=20.0, stuck_window_sec=100.0)
        wd.start(10.0)
        wd.mark_accepted(11.0)
        wd.on_feedback(12.0, 5.0)
        self.assertEqual(wd.check(30.9)[0], None)
        self.assertEqual(wd.check(31.0)[0], "deadline")


class StandoffSamplingTest(unittest.TestCase):
    def test_avoids_enemy_occupied_cells_and_never_jumps_walls(self):
        static_map = make_grid(40, 40, 0.1, fill=0)
        costmap = make_grid(40, 40, 0.1, fill=0)

        # Vertical wall directly to the RIGHT of goal (2.0, 2.0) at x=2.25
        paint_rect(static_map, 2.20, 2.35, 1.0, 3.0, 100)
        paint_rect(costmap, 2.20, 2.35, 1.0, 3.0, 254)
        # Enemy robot occupying the goal itself and slightly toward -X (1.45..2.05)
        paint_rect(costmap, 1.45, 2.05, 1.80, 2.20, 253)

        cands = sample_standoff_goals(
            goal_x=2.0,
            goal_y=2.0,
            goal_yaw=0.25,
            robot_xy=(1.0, 2.0),
            static_map=static_map,
            costmap=costmap,
            radii=(0.45, 0.75),
            num_angles=8,
        )
        self.assertGreater(len(cands), 0)
        for cx, cy, cyaw in cands:
            self.assertAlmostEqual(cyaw, 0.25)
            # Never behind the wall at x > 2.20
            self.assertLess(cx, 2.20, f"candidate jumped across wall: {(cx, cy)}")
            # Never inside the enemy costmap block
            c = OccupancyGridView(costmap).cost_at_world(cx, cy)
            self.assertLess(c, 180)

    def test_prefers_robot_incoming_direction_on_tie(self):
        cands = sample_standoff_goals(
            goal_x=2.0,
            goal_y=2.0,
            goal_yaw=0.0,
            robot_xy=(0.0, 2.0),
            radii=(0.5,),
            num_angles=4,
        )
        # Nearest aligned candidate should be (1.5, 2.0)
        self.assertAlmostEqual(cands[0][0], 1.5, places=3)
        self.assertAlmostEqual(cands[0][1], 2.0, places=3)

    def test_skip_attached_waits(self):
        steps = [
            {"type": "waypoint", "name": "a1"},
            {"type": "wait", "seconds": 5.0, "auto_aim": True},
            {"type": "wait", "seconds": 2.0, "auto_aim": False},
            {"type": "waypoint", "name": "a2"},
            {"type": "wait", "seconds": 3.0, "auto_aim": True},
        ]
        self.assertEqual(advance_index_skipping_attached_waits(steps, 0), 3)
        self.assertEqual(advance_index_skipping_attached_waits(steps, 3), 5)

    def test_parse_standoff_radii(self):
        self.assertEqual(parse_standoff_radii("0.4, 0.8, 1.2"), (0.4, 0.8, 1.2))
        self.assertEqual(parse_standoff_radii(""), (0.45, 0.75, 1.0))
        with self.assertRaises(ValueError):
            parse_standoff_radii("0.5,-0.2")


if __name__ == "__main__":
    unittest.main()
