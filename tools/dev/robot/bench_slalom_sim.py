#!/usr/bin/env python3
"""Automated RMUL2027 slalom lap benchmark in Ignition Gazebo.

Sends a SINGLE NavigateToPose goal from (0, 0) to (6, 5), logs exact Gazebo GT
odometry + global plan, verifies all 4 pylons are strictly wrapped with zero
contact, writes a JSON report, and renders a speed-colored trajectory PNG.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from PIL import Image, ImageDraw, ImageFont
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

NS = "/red_standard_robot1"
PYLONS = [(6.0, 1.0), (0.0, 2.0), (6.0, 3.0), (0.0, 4.0)]
PYLON_HALF_SIDE = 0.11
ROBOT_RADIUS_M = 0.315
GOAL_XY = (6.0, 5.0)
START_XY = (0.0, 0.0)


def dist_to_diamond_edge(x: float, y: float, px: float, py: float, half_side: float = PYLON_HALF_SIDE) -> float:
    dx = x - px
    dy = y - py
    c = math.cos(math.pi / 4.0)
    s = math.sin(math.pi / 4.0)
    lx = abs(c * dx + s * dy)
    ly = abs(-s * dx + c * dy)
    ox = max(lx - half_side, 0.0)
    oy = max(ly - half_side, 0.0)
    return math.hypot(ox, oy)


class SlalomBenchNode(Node):
    def __init__(self) -> None:
        super().__init__("slalom_sim_bench")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        self.gt: Optional[Odometry] = None
        self.plan_pts: List[Tuple[float, float]] = []
        self.recording = False
        self.t0_sim: Optional[float] = None
        self.samples: List[Dict[str, float]] = []

        self.create_subscription(
            Odometry, f"{NS}/chassis_odometry_gt", self._on_gt, qos_profile_sensor_data
        )
        self.create_subscription(Path, f"{NS}/plan", self._on_plan, 10)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, f"{NS}/initialpose", 5)
        self.nav_client = ActionClient(self, NavigateToPose, f"{NS}/navigate_to_pose")

    def sim_now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_gt(self, msg: Odometry) -> None:
        self.gt = msg
        if not self.recording:
            return
        now = self.sim_now()
        if self.t0_sim is None:
            self.t0_sim = now
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        spd = math.hypot(vx, vy)
        self.samples.append(
            {"t": now - self.t0_sim, "x": x, "y": y, "vx": vx, "vy": vy, "spd": spd}
        )

    def _on_plan(self, msg: Path) -> None:
        if not self.plan_pts and msg.poses:
            self.plan_pts = [
                (float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses
            ]

    def publish_init_pose(self) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = START_XY[0]
        msg.pose.pose.position.y = START_XY[1]
        msg.pose.pose.orientation.w = 1.0
        self.init_pose_pub.publish(msg)

    def spin_sim(self, sim_sec: float, max_wall_sec: float = 30.0) -> None:
        t_wall = time.time()
        while self.sim_now() <= 0.0 and (time.time() - t_wall) < max_wall_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
        target = self.sim_now() + sim_sec
        while self.sim_now() < target and (time.time() - t_wall) < max_wall_sec:
            rclpy.spin_once(self, timeout_sec=0.03)


def speed_color(spd: float, vmax: float = 3.5) -> Tuple[int, int, int]:
    ratio = max(0.0, min(1.0, spd / max(vmax, 1e-3)))
    if ratio < 0.5:
        u = ratio * 2.0
        return (int(20 + 230 * u), int(180 + 40 * u), int(60 * (1.0 - u)))
    u = (ratio - 0.5) * 2.0
    return (245, int(220 * (1.0 - u) + 30 * u), int(25 * (1.0 - u)))


def read_pgm_rgb(path: str) -> Tuple[int, int, Image.Image]:
    with open(path, "rb") as f:
        data = f.read()
    pos = 0
    tokens = []
    while len(tokens) < 4:
        while pos < len(data) and data[pos] in b" \t\r\n":
            pos += 1
        if data[pos : pos + 1] == b"#":
            while pos < len(data) and data[pos : pos + 1] != b"\n":
                pos += 1
            continue
        start = pos
        while pos < len(data) and data[pos] not in b" \t\r\n":
            pos += 1
        tokens.append(data[start:pos])
    assert tokens[0] == b"P5"
    w, h = int(tokens[1]), int(tokens[2])
    pos += 1
    gray = Image.frombytes("L", (w, h), data[pos : pos + w * h])
    return w, h, gray.convert("RGB")


def render_plot(
    map_yaml: str, report: Dict, samples: List[Dict[str, float]], plan_pts: List[Tuple[float, float]], out_png: str
) -> None:
    with open(map_yaml, "r", encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    img_path = meta["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(map_yaml), img_path)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    w, h, base_img = read_pgm_rgb(img_path)

    scale = 4
    img = base_img.resize((w * scale, h * scale), Image.NEAREST)
    draw = ImageDraw.Draw(img)

    def to_px(wx: float, wy: float) -> Tuple[float, float]:
        cx = (wx - ox) / res
        cy = h - (wy - oy) / res
        return cx * scale, cy * scale

    # Global plan in blue
    if len(plan_pts) >= 2:
        pts_px = [to_px(x, y) for x, y in plan_pts]
        draw.line(pts_px, fill=(30, 110, 255), width=2)

    # Actual GT trace colored by speed
    if len(samples) >= 2:
        vmax_ref = max(2.8, report.get("max_speed_mps", 2.8))
        for i in range(1, len(samples)):
            p0 = to_px(samples[i - 1]["x"], samples[i - 1]["y"])
            p1 = to_px(samples[i]["x"], samples[i]["y"])
            draw.line([p0, p1], fill=speed_color(samples[i]["spd"], vmax_ref), width=4)

    # Draw physical 0.22x0.22 m rotated pylons + closest-approach robot footprint circles
    c45 = math.cos(math.pi / 4.0)
    s45 = math.sin(math.pi / 4.0)
    for idx, (px, py) in enumerate(PYLONS):
        corners = []
        for lx, ly in [(-PYLON_HALF_SIDE, -PYLON_HALF_SIDE), (PYLON_HALF_SIDE, -PYLON_HALF_SIDE), (PYLON_HALF_SIDE, PYLON_HALF_SIDE), (-PYLON_HALF_SIDE, PYLON_HALF_SIDE)]:
            wx = px + c45 * lx - s45 * ly
            wy = py + s45 * lx + c45 * ly
            corners.append(to_px(wx, wy))
        draw.polygon(corners, fill=(240, 110, 10), outline=(0, 0, 0))
        cp = report["closest_points"][idx]
        if cp is not None:
            rx, ry = to_px(cp["x"], cp["y"])
            rr = ROBOT_RADIUS_M / res * scale
            clr = (0, 200, 0) if cp["edge_clearance_m"] >= 0.08 else (235, 20, 20)
            draw.ellipse([rx - rr, ry - rr, rx + rr, ry + rr], outline=clr, width=2)

    # Start & goal markers
    sx, sy = to_px(*START_XY)
    gx, gy = to_px(*GOAL_XY)
    draw.ellipse([sx - 8, sy - 8, sx + 8, sy + 8], fill=(20, 190, 60), outline=(0, 0, 0), width=2)
    draw.ellipse([gx - 8, gy - 8, gx + 8, gy + 8], fill=(20, 80, 240), outline=(0, 0, 0), width=2)

    # Banner header
    hdr_h = 56
    canvas = Image.new("RGB", (img.width, img.height + hdr_h), (245, 245, 245))
    canvas.paste(img, (0, hdr_h))
    cdraw = ImageDraw.Draw(canvas)
    try:
        font_b = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 16)
        font_s = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
    except Exception:
        font_b = font_s = ImageFont.load_default()
    line1 = (
        f"[{report['tag']}] status={report['status']}  lap={report['lap_time_sec']:.2f}s  "
        f"len={report['path_length_m']:.2f}m  avg={report['avg_speed_mps']:.2f}m/s  "
        f"max={report['max_speed_mps']:.2f}m/s  wrap4={report['all_4_wrapped']}"
    )
    clr_str = "  ".join(f"P{i+1}={v:.3f}m" for i, v in enumerate(report["pylon_clearances_m"]))
    line2 = f"Min edge clearance={report['min_edge_clearance_m']:.3f}m ({clr_str})  |  Blue=Plan  Green->Yellow->Red=GT Speed"
    cdraw.text((10, 6), line1, fill=(15, 15, 15), font=font_b)
    cdraw.text((10, 30), line2, fill=(50, 50, 50), font=font_s)

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    canvas.save(out_png)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="slalom_run")
    ap.add_argument("--map", required=True)
    ap.add_argument("--json", required=True)
    ap.add_argument("--plot", required=True)
    ap.add_argument("--timeout", type=float, default=55.0)
    args = ap.parse_args()

    rclpy.init()
    node = SlalomBenchNode()

    print(f"[bench:{args.tag}] Waiting for {NS}/navigate_to_pose action server...")
    if not node.nav_client.wait_for_server(timeout_sec=35.0):
        print("ERROR: navigate_to_pose server not available!", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 2

    # Wait for valid GT pose and settle relocalization
    t_wait = time.time()
    while node.gt is None and time.time() - t_wait < 20.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.gt is None:
        print("ERROR: chassis_odometry_gt never arrived!", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 2

    for _ in range(3):
        node.publish_init_pose()
        node.spin_sim(0.5)
    node.spin_sim(1.5)

    # Send SINGLE goal (6.0, 5.0)
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = GOAL_XY[0]
    goal.pose.pose.position.y = GOAL_XY[1]
    goal.pose.pose.orientation.w = 1.0

    node.samples.clear()
    node.t0_sim = node.sim_now()
    node.recording = True
    print(f"[bench:{args.tag}] Sending goal {GOAL_XY} at sim_t={node.t0_sim:.2f}s ...")
    send_future = node.nav_client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=10.0)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        print("ERROR: Goal rejected!", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    result_future = goal_handle.get_result_async()
    status_str = "TIMEOUT"
    t_start_wall = time.time()
    while not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.02)
        if (node.sim_now() - node.t0_sim) >= args.timeout or (time.time() - t_start_wall) >= (args.timeout * 3.0 + 30.0):
            goal_handle.cancel_goal_async()
            break

    node.recording = False
    lap_time = node.sim_now() - node.t0_sim
    if result_future.done():
        res = result_future.result()
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            status_str = "SUCCEEDED"
        elif res.status == GoalStatus.STATUS_ABORTED:
            status_str = "ABORTED"
        elif res.status == GoalStatus.STATUS_CANCELED:
            status_str = "CANCELED"
        else:
            status_str = f"STATUS_{res.status}"

    samples = node.samples
    path_len = 0.0
    max_spd = 0.0
    for i, s in enumerate(samples):
        if s["spd"] > max_spd:
            max_spd = s["spd"]
        if i > 0:
            path_len += math.hypot(s["x"] - samples[i - 1]["x"], s["y"] - samples[i - 1]["y"])
    avg_spd = (path_len / lap_time) if lap_time > 1e-3 else 0.0

    # Per-pylon exact minimum edge clearance
    pylon_clearances = []
    closest_points = []
    for px, py in PYLONS:
        best_d = 999.0
        best_pt = None
        for s in samples:
            d_edge = dist_to_diamond_edge(s["x"], s["y"], px, py) - ROBOT_RADIUS_M
            if d_edge < best_d:
                best_d = d_edge
                best_pt = {"x": round(s["x"], 4), "y": round(s["y"], 4), "t": round(s["t"], 2), "edge_clearance_m": round(d_edge, 4)}
        pylon_clearances.append(round(best_d, 4))
        closest_points.append(best_pt)

    # Strict wrap checks for all 4 pylons
    w1 = any(s["x"] > 6.15 and 0.2 <= s["y"] <= 1.8 for s in samples)
    w2 = any(s["x"] < -0.15 and 1.2 <= s["y"] <= 2.8 for s in samples)
    w3 = any(s["x"] > 6.15 and 2.2 <= s["y"] <= 3.8 for s in samples)
    w4 = any(s["x"] < -0.15 and 3.2 <= s["y"] <= 4.8 for s in samples)
    wraps = [w1, w2, w3, w4]

    final_xy = (round(samples[-1]["x"], 3), round(samples[-1]["y"], 3)) if samples else (0.0, 0.0)
    goal_err = math.hypot(final_xy[0] - GOAL_XY[0], final_xy[1] - GOAL_XY[1])

    report = {
        "tag": args.tag,
        "status": status_str,
        "lap_time_sec": round(lap_time, 3),
        "path_length_m": round(path_len, 3),
        "avg_speed_mps": round(avg_spd, 3),
        "max_speed_mps": round(max_spd, 3),
        "goal_error_m": round(goal_err, 3),
        "final_xy": list(final_xy),
        "pylon_clearances_m": pylon_clearances,
        "min_edge_clearance_m": round(min(pylon_clearances), 4) if pylon_clearances else 0.0,
        "wraps": wraps,
        "all_4_wrapped": all(wraps),
        "closest_points": closest_points,
        "num_samples": len(samples),
        "num_plan_pts": len(node.plan_pts),
    }

    os.makedirs(os.path.dirname(args.json), exist_ok=True)
    with open(args.json, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    render_plot(args.map, report, samples, node.plan_pts, args.plot)
    print(f"[bench:{args.tag}] RESULT: {json.dumps({k: v for k, v in report.items() if k != 'closest_points'})}")

    node.destroy_node()
    rclpy.shutdown()
    return 0 if status_str == "SUCCEEDED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
