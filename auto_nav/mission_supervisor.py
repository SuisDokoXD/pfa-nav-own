#!/usr/bin/env python3
"""Pure-Python mission supervision helpers shared by online_slam_goal and auto_nav_su.

No rclpy dependency so all watchdog, standoff-sampling, and wait-skip logic can be
unit-tested directly on Windows and Linux without starting ROS 2.
"""

from dataclasses import dataclass
import math


def _quat_to_yaw(q) -> float:
    x = float(getattr(q, "x", 0.0))
    y = float(getattr(q, "y", 0.0))
    z = float(getattr(q, "z", 0.0))
    w = float(getattr(q, "w", 1.0))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class OccupancyGridView:
    """Lightweight read-only view over a ROS OccupancyGrid or duck-typed grid object."""

    def __init__(self, msg):
        if msg is None:
            self.valid = False
            self.width = 0
            self.height = 0
            self.resolution = 0.0
            self.origin_x = 0.0
            self.origin_y = 0.0
            self.cos_neg_yaw = 1.0
            self.sin_neg_yaw = 0.0
            self.data = ()
            return

        info = getattr(msg, "info", msg)
        self.width = int(getattr(info, "width", 0))
        self.height = int(getattr(info, "height", 0))
        self.resolution = float(getattr(info, "resolution", 0.0))
        origin = getattr(info, "origin", None)
        if origin is not None and hasattr(origin, "position"):
            self.origin_x = float(origin.position.x)
            self.origin_y = float(origin.position.y)
            yaw = _quat_to_yaw(getattr(origin, "orientation", None))
        elif origin is not None:
            self.origin_x = float(getattr(origin, "x", 0.0))
            self.origin_y = float(getattr(origin, "y", 0.0))
            yaw = float(getattr(origin, "yaw", 0.0))
        else:
            self.origin_x = float(getattr(msg, "origin_x", 0.0))
            self.origin_y = float(getattr(msg, "origin_y", 0.0))
            yaw = float(getattr(msg, "origin_yaw", 0.0))
        self.cos_neg_yaw = math.cos(-yaw)
        self.sin_neg_yaw = math.sin(-yaw)
        self.data = getattr(msg, "data", ())
        self.valid = (
            self.width > 0
            and self.height > 0
            and self.resolution > 1e-9
            and len(self.data) >= self.width * self.height
        )

    def world_to_cell(self, wx: float, wy: float):
        if not self.valid:
            return None
        dx = float(wx) - self.origin_x
        dy = float(wy) - self.origin_y
        lx = dx * self.cos_neg_yaw - dy * self.sin_neg_yaw
        ly = dx * self.sin_neg_yaw + dy * self.cos_neg_yaw
        ix = int(math.floor(lx / self.resolution))
        iy = int(math.floor(ly / self.resolution))
        if 0 <= ix < self.width and 0 <= iy < self.height:
            return ix, iy
        return None

    def cost_at_cell(self, ix: int, iy: int):
        if not self.valid or not (0 <= ix < self.width and 0 <= iy < self.height):
            return None
        return int(self.data[iy * self.width + ix])

    def cost_at_world(self, wx: float, wy: float):
        cell = self.world_to_cell(wx, wy)
        if cell is None:
            return None
        return self.cost_at_cell(cell[0], cell[1])

    def line_of_sight_free(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        max_occ: int = 50,
        skip_start_cells: int = 1,
    ) -> bool:
        """Bresenham ray check ensuring standoff sampling never jumps across a wall."""
        if not self.valid:
            return True
        c0 = self.world_to_cell(x0, y0)
        c1 = self.world_to_cell(x1, y1)
        if c1 is None:
            return False
        if c0 is None:
            val1 = self.cost_at_cell(c1[0], c1[1])
            return val1 is not None and 0 <= val1 < max_occ

        ix0, iy0 = c0
        ix1, iy1 = c1
        dx = abs(ix1 - ix0)
        dy = abs(iy1 - iy0)
        sx = 1 if ix0 < ix1 else -1
        sy = 1 if iy0 < iy1 else -1
        err = dx - dy

        step_idx = 0
        cx, cy = ix0, iy0
        while True:
            if step_idx > skip_start_cells or (cx == ix1 and cy == iy1):
                val = self.cost_at_cell(cx, cy)
                if val is None or val < 0 or val >= max_occ:
                    return False
            if cx == ix1 and cy == iy1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                cx += sx
            if e2 < dx:
                err += dx
                cy += sy
            step_idx += 1
        return True


def sample_standoff_goals(
    goal_x: float,
    goal_y: float,
    goal_yaw: float,
    robot_xy=None,
    static_map=None,
    costmap=None,
    radii=(0.45, 0.75, 1.0),
    num_angles: int = 8,
    static_max_occ: int = 50,
    costmap_max_cost: int = 180,
):
    """Sample wall-free, low-cost standoff poses around an enemy-occupied goal.

    Returns a list of ``(x, y, yaw)`` tuples ordered by smaller radius, lower live
    costmap cost, and better alignment with the robot's incoming direction.
    """
    static_view = OccupancyGridView(static_map) if static_map is not None else None
    cost_view = OccupancyGridView(costmap) if costmap is not None else None
    if static_view is not None and not static_view.valid:
        static_view = None
    if cost_view is not None and not cost_view.valid:
        cost_view = None

    num_angles = max(4, int(num_angles))
    robot_dir = None
    if robot_xy is not None:
        rdx = float(robot_xy[0]) - float(goal_x)
        rdy = float(robot_xy[1]) - float(goal_y)
        rnorm = math.hypot(rdx, rdy)
        if rnorm > 1e-4:
            robot_dir = (rdx / rnorm, rdy / rnorm)

    scored = []
    seen = set()
    for r_raw in radii:
        r = float(r_raw)
        if not math.isfinite(r) or r <= 0.0:
            continue
        for k in range(num_angles):
            ang = 2.0 * math.pi * k / float(num_angles)
            ux = math.cos(ang)
            uy = math.sin(ang)
            cx = float(goal_x) + r * ux
            cy = float(goal_y) + r * uy
            key = (round(cx, 3), round(cy, 3))
            if key in seen:
                continue

            if static_view is not None:
                occ = static_view.cost_at_world(cx, cy)
                if occ is None or occ < 0 or occ >= static_max_occ:
                    continue
                if not static_view.line_of_sight_free(
                    goal_x, goal_y, cx, cy, max_occ=static_max_occ, skip_start_cells=1
                ):
                    continue

            live_cost = 0
            if cost_view is not None:
                c = cost_view.cost_at_world(cx, cy)
                if c is None or c < 0 or c >= costmap_max_cost:
                    continue
                live_cost = c

            align_penalty = 0.0
            if robot_dir is not None:
                dot = ux * robot_dir[0] + uy * robot_dir[1]
                align_penalty = 1.0 - dot  # 0 toward robot, 2 opposite side

            seen.add(key)
            scored.append((r, live_cost, align_penalty, cx, cy))

    scored.sort(key=lambda item: (item[0], item[1], item[2]))
    return [(cx, cy, float(goal_yaw)) for _, _, _, cx, cy in scored]


@dataclass
class MissionWatchdog:
    """In-flight navigation watchdog immune to >=0.5 m oscillation loops."""

    accept_timeout_sec: float = 20.0
    stuck_window_sec: float = 12.0
    stuck_min_progress_m: float = 0.35
    goal_near_exempt_m: float = 0.25
    waypoint_timeout_sec: float = 45.0

    active: bool = False
    accepted: bool = False
    started_at: float = 0.0
    accepted_at: float = 0.0
    last_progress_at: float = 0.0
    best_distance: float = math.inf
    last_distance: float = math.inf
    feedback_seen: bool = False

    def start(self, now_sec: float):
        now = float(now_sec)
        self.active = True
        self.accepted = False
        self.started_at = now
        self.accepted_at = 0.0
        self.last_progress_at = now
        self.best_distance = math.inf
        self.last_distance = math.inf
        self.feedback_seen = False

    def stop(self):
        self.active = False
        self.accepted = False

    def mark_accepted(self, now_sec: float):
        if not self.active:
            return
        now = float(now_sec)
        if not self.accepted:
            self.accepted = True
            self.accepted_at = now
            self.last_progress_at = now

    def on_feedback(self, now_sec: float, distance_remaining: float):
        if not self.active:
            return
        now = float(now_sec)
        if not self.accepted:
            self.mark_accepted(now)
        dist = float(distance_remaining)
        if not math.isfinite(dist) or dist < 0.0:
            return
        self.last_distance = dist
        if not self.feedback_seen:
            self.feedback_seen = True
            self.best_distance = dist
            self.last_progress_at = now
            return
        if dist < self.best_distance - float(self.stuck_min_progress_m):
            self.best_distance = dist
            self.last_progress_at = now

    def check(self, now_sec: float):
        """Return ``(fault_code, reason)`` or ``(None, '')`` when healthy."""
        if not self.active:
            return None, ""
        now = float(now_sec)

        if not self.accepted:
            elapsed = now - self.started_at
            if self.accept_timeout_sec > 0.0 and elapsed >= self.accept_timeout_sec:
                return (
                    "accept_timeout",
                    f"已等待 {elapsed:.1f}s 仍未收到目标 response/status",
                )
            return None, ""

        exec_elapsed = now - self.accepted_at
        if self.waypoint_timeout_sec > 0.0 and exec_elapsed >= self.waypoint_timeout_sec:
            return (
                "deadline",
                f"单点执行超时 ({exec_elapsed:.1f}s >= {self.waypoint_timeout_sec:.1f}s)",
            )

        if self.stuck_window_sec > 0.0:
            stall = now - self.last_progress_at
            if stall >= self.stuck_window_sec:
                if not self.feedback_seen:
                    return (
                        "stuck",
                        f"目标执行 {stall:.1f}s 未收到任何 distance_remaining 反馈",
                    )
                if self.last_distance > self.goal_near_exempt_m:
                    return (
                        "stuck",
                        f"已停滞/震荡 {stall:.1f}s 未见 >= {self.stuck_min_progress_m:.2f}m "
                        f"净进展 (cur={self.last_distance:.2f}m, best={self.best_distance:.2f}m)",
                    )
        return None, ""


def advance_index_skipping_attached_waits(steps, failed_idx: int) -> int:
    """Return the index of the next waypoint after ``failed_idx``, skipping attached waits."""
    idx = int(failed_idx) + 1
    while idx < len(steps) and steps[idx].get("type") == "wait":
        idx += 1
    return idx


def parse_standoff_radii(raw: str):
    """Parse a comma-separated list of positive standoff radii in meters."""
    if not raw or not raw.strip():
        return (0.45, 0.75, 1.0)
    radii = []
    for part in raw.split(","):
        part = part.strip()
        if not part:
            continue
        val = float(part)
        if not math.isfinite(val) or val <= 0.0:
            raise ValueError(f"standoff 半径必须为正数: {part}")
        radii.append(val)
    return tuple(radii) if radii else (0.45, 0.75, 1.0)
