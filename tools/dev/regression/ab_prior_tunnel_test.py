#!/usr/bin/env python3
"""Controlled A/B + All-4-Tunnels benchmark for Prior-Map (slam:=False) + Painted Tunnel Mask on RMUC 2027."""
import json
import math
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState, PointCloud2
from std_msgs.msg import String
import tf2_ros

NS = "/red_standard_robot1"
MAP_DX = 9.685
MAP_DY = 0.010

ENEMY_GANTRY_X = (0.65, 1.20)
ENEMY_GANTRY_Y = (-6.35, -5.55)
ENEMY_CENTER = (0.94, -5.95)


class PriorABNode(Node):
    def __init__(self):
        super().__init__("prior_ab_benchmark")
        self.gt = None
        self.odom = None
        self.mask = None
        self.tme = None
        self.fl_q = 1.234
        self.status = "IDLE"
        self.trace = []
        self.recording = False
        self.leg_t0 = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, f"{NS}/chassis_odometry_gt", lambda m: setattr(self, "gt", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, f"{NS}/odometry", lambda m: setattr(self, "odom", m), qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, f"{NS}/tunnel_mask_map", lambda m: setattr(self, "mask", m), latched_qos)
        self.create_subscription(PointCloud2, f"{NS}/terrain_map_ext", lambda m: setattr(self, "tme", m), 5)
        self.create_subscription(JointState, f"{NS}/joint_states", self._on_js, qos_profile_sensor_data)
        self.create_subscription(String, f"{NS}/tunnel_align_status", self._on_st, 50)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, f"{NS}/initialpose", 5)
        self.nav = ActionClient(self, NavigateToPose, f"{NS}/navigate_to_pose")

    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            if n == "fl_lift_joint":
                self.fl_q = p

    def _on_st(self, msg):
        s = msg.data
        tag = s.split()[0] if s else ""
        if self.recording and tag and (not self.trace or self.trace[-1][1] != tag):
            self.trace.append((round(time.time() - self.leg_t0, 1), tag, round(self.fl_q, 2)))
        self.status = s

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.03)

    def publish_spawn_initpose(self):
        p = PoseWithCovarianceStamped()
        p.header.frame_id = "map"
        p.pose.pose.orientation.w = 1.0
        self.init_pose_pub.publish(p)

    def get_loc_error(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            g = self.gt.pose.pose.position
            ex = tf.transform.translation.x - (g.x + MAP_DX)
            ey = tf.transform.translation.y - (g.y + MAP_DY)
            return math.hypot(ex, ey), (tf.transform.translation.x, tf.transform.translation.y)
        except Exception:
            return None, None

    def wait_ready(self, timeout=55.0):
        t0 = time.time()
        last_init = 0.0
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            now = time.time()
            if self.gt and (now - t0 > 2.5) and (now - last_init > 4.0):
                err, _ = self.get_loc_error()
                if err is None or err > 0.35:
                    self.publish_spawn_initpose()
                    last_init = now
            err, mpos = self.get_loc_error()
            if (self.gt and self.odom and self.mask and self.tme and
                    err is not None and err <= 0.35 and
                    self.nav.wait_for_server(timeout_sec=0.1)):
                self.spin_for(2.0)
                err, mpos = self.get_loc_error()
                print(f"[READY] loc_err={err:.3f}m map_pos=({mpos[0]:+.2f},{mpos[1]:+.2f}) mask_painted={sum(1 for v in self.mask.data if v >= 50)}", flush=True)
                return True, float(err)
        err, _ = self.get_loc_error()
        print(f"[WAIT_READY TIMEOUT] err={err}", flush=True)
        return False, -1.0

    def world_to_map(self, wx, wy):
        return wx + MAP_DX, wy + MAP_DY

    def snapshot_enemy_gantry(self, label, print_ascii=True):
        if not self.gt or not self.odom or not self.tme:
            return None
        g = self.gt.pose.pose.position
        o = self.odom.pose.pose.position
        dx0, dy0 = g.x - o.x, g.y - o.y
        offs = {f.name: f.offset for f in self.tme.fields}
        ox, oy, oi = offs["x"], offs["y"], offs["intensity"]
        step = self.tme.point_step
        data = self.tme.data

        gantry_cells = {}
        x0, x1, y0, y1 = -2.5, 2.5, -6.75, -4.80
        ascii_grid = {}
        for i in range(0, len(data), step):
            x, y = struct.unpack_from("<ff", data, i + ox)
            inten = struct.unpack_from("<f", data, i + oi)[0]
            wx, wy = x + dx0, y + dy0
            if ENEMY_GANTRY_X[0] <= wx <= ENEMY_GANTRY_X[1] and ENEMY_GANTRY_Y[0] <= wy <= ENEMY_GANTRY_Y[1]:
                gk = (int(math.floor(wx / 0.10)), int(math.floor(wy / 0.10)))
                cur = gantry_cells.get(gk, "?")
                if inten > 0.5:
                    gantry_cells[gk] = "#"
                elif inten < -0.5 and cur != "#":
                    gantry_cells[gk] = "L"
                elif cur not in ("#", "L"):
                    gantry_cells[gk] = "."
            if x0 <= wx <= x1 and y0 <= wy <= y1:
                ak = (int(round((wx - x0) / 0.15)), int(round((wy - y0) / 0.15)))
                cur = ascii_grid.get(ak, ".")
                if inten > 0.5:
                    ascii_grid[ak] = "#"
                elif inten < -0.5 and cur != "#":
                    ascii_grid[ak] = "L"
                elif cur not in ("#", "L"):
                    ascii_grid[ak] = "."

        hard = sum(1 for v in gantry_cells.values() if v == "#")
        low = sum(1 for v in gantry_cells.values() if v == "L")
        free = sum(1 for v in gantry_cells.values() if v == ".")
        dist_g = math.hypot(g.x - ENEMY_CENTER[0], g.y - ENEMY_CENTER[1])
        snap = {
            "label": label,
            "robot_gt": [round(g.x, 2), round(g.y, 2)],
            "dist_to_gantry_m": round(dist_g, 2),
            "gantry_hard": hard,
            "gantry_low": low,
            "gantry_free": free,
            "gantry_seen_total": len(gantry_cells),
        }
        print(
            f"[SNAP {label}] gt=({g.x:+.2f},{g.y:+.2f}) dist_gantry={dist_g:.2f}m | "
            f"enemy_gantry: hard={hard} low={low} free={free} seen={len(gantry_cells)}",
            flush=True,
        )
        if print_ascii:
            nx = int(round((x1 - x0) / 0.15)) + 1
            ny = int(round((y1 - y0) / 0.15)) + 1
            rx = int(round((g.x - x0) / 0.15))
            ry = int(round((g.y - y0) / 0.15))
            for iy in range(ny - 1, -1, -1):
                wy = y0 + iy * 0.15
                row = f"  y={wy:+5.2f}|"
                for ix in range(nx):
                    row += "R" if (ix == rx and iy == ry) else ascii_grid.get((ix, iy), " ")
                print(row, flush=True)
        return snap

    def go(self, name, wx, wy, timeout=40.0, tol=0.55, watch_enemy_dists=None):
        mx, my = self.world_to_map(wx, wy)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = mx
        goal.pose.pose.position.y = my
        goal.pose.pose.orientation.w = 1.0

        self.trace = []
        self.leg_t0 = time.time()
        self.recording = True
        gh = None
        for attempt in range(3):
            sf = self.nav.send_goal_async(goal)
            ts = time.time()
            while not sf.done() and (time.time() - ts) < 4.0:
                rclpy.spin_once(self, timeout_sec=0.02)
            if sf.done() and sf.result() is not None and sf.result().accepted:
                gh = sf.result()
                break
        if gh is None:
            self.recording = False
            return {"name": name, "passed": False, "reason": "goal_rejected"}

        rf = gh.get_result_async()
        last_log = self.leg_t0
        enemy_band_ys = []
        loc_errs = []
        watched = set()
        snaps = []
        while not rf.done() and (time.time() - self.leg_t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.025)
            now = time.time()
            gp = self.gt.pose.pose.position
            if -0.8 <= gp.x <= 2.0 and gp.y < -4.0:
                enemy_band_ys.append(gp.y)
            if watch_enemy_dists:
                dg = math.hypot(gp.x - ENEMY_CENTER[0], gp.y - ENEMY_CENTER[1])
                for wd in watch_enemy_dists:
                    if wd not in watched and dg <= wd:
                        watched.add(wd)
                        s = self.snapshot_enemy_gantry(f"{name}_d{wd:.1f}m", print_ascii=True)
                        if s:
                            snaps.append(s)
            if now - last_log >= 3.0:
                dist = math.hypot(gp.x - wx, gp.y - wy)
                lerr, _ = self.get_loc_error()
                if lerr is not None:
                    loc_errs.append(lerr)
                print(
                    f"  [{name} t={now-self.leg_t0:4.1f}s] gt=({gp.x:+.2f},{gp.y:+.2f}) "
                    f"dist={dist:.2f}m lerr={lerr or -1:.2f}m q={self.fl_q:.2f} st={self.status}",
                    flush=True,
                )
                last_log = now

        if not rf.done():
            cf = gh.cancel_goal_async()
            tc = time.time()
            while not cf.done() and (time.time() - tc) < 2.0:
                rclpy.spin_once(self, timeout_sec=0.03)
        self.recording = False
        elapsed = round(time.time() - self.leg_t0, 1)
        gp = self.gt.pose.pose.position
        dist = round(math.hypot(gp.x - wx, gp.y - wy), 2)
        non_idle = [t for t in self.trace if t[1] != "IDLE"]
        passed = dist <= tol
        y_max_band = round(max(enemy_band_ys), 2) if enemy_band_ys else None
        y_min_band = round(min(enemy_band_ys), 2) if enemy_band_ys else None
        detoured_highland = (y_max_band is not None and y_max_band > -5.45)
        print(
            f"[{'PASS' if passed else 'FAIL'}] {name}: {elapsed}s gt=({gp.x:+.2f},{gp.y:+.2f}) "
            f"dist={dist:.2f}m enemy_y=[{y_min_band},{y_max_band}] detour={detoured_highland} "
            f"triggers={len(non_idle)} states={non_idle}",
            flush=True,
        )
        self.spin_for(1.0)
        return {
            "name": name,
            "passed": passed,
            "elapsed_sec": elapsed,
            "final_gt": [round(gp.x, 2), round(gp.y, 2)],
            "final_dist_m": dist,
            "enemy_band_y_min": y_min_band,
            "enemy_band_y_max": y_max_band,
            "detoured_highland": detoured_highland,
            "states": non_idle,
            "max_loc_err_m": round(max(loc_errs), 3) if loc_errs else None,
            "snapshots": snaps,
        }


def main():
    tag = sys.argv[1] if len(sys.argv) > 1 else "patched_B"
    out_json = sys.argv[2] if len(sys.argv) > 2 else f"/tmp/{tag}.json"
    rclpy.init()
    node = PriorABNode()
    ok, init_err = node.wait_ready()
    if not ok:
        sys.exit(2)

    report = {
        "tag": tag,
        "init_loc_err_m": round(init_err, 3),
        "mask_painted_cells": sum(1 for v in node.mask.data if v >= 50),
        "legs": [],
        "extra_snapshots": [],
    }

    # 0a & 0b. One-shot direct cross-arena round-trip (Red Home <-> Blue Home, no intermediate waypoints!)
    report["legs"].append(node.go("0a_DIRECT_RED_TO_BLUE_HOME", +9.69, 0.00, timeout=75.0))
    report["legs"].append(node.go("0b_DIRECT_BLUE_TO_RED_HOME", -9.69, 0.00, timeout=75.0))

    # 1. Red Inner Tunnel direct from spawn
    report["legs"].append(node.go("1_RED_DIRECT", +2.50, +5.95, timeout=40.0))

    # 2 & 3. Blue/Enemy Right-Side Outpost Ramp Tunnel BOTH directions!
    report["legs"].append(node.go("2_BLUE_OUTPOST_DOWN", +4.67, +3.20, timeout=35.0))
    report["legs"].append(node.go("3_BLUE_OUTPOST_UP", +2.50, +5.95, timeout=35.0))

    # 4. Midfield direct -> Enemy Inner Tunnel (NO pre-staging!; y=-5.80 is 0.50m clear of y=-6.30 south parapet)
    report["legs"].append(node.go("4_MIDFIELD_TO_ENEMY_DIRECT", +3.50, -5.80, timeout=45.0, watch_enemy_dists=[6.2, 4.2]))

    # 5. Enemy Inner Tunnel East -> West mouth (-2.50, -5.95)
    report["legs"].append(node.go("5_ENEMY_EAST_TO_WEST", -2.50, -5.95, timeout=35.0))
    s_aligned = node.snapshot_enemy_gantry("BEFORE_6_WEST_ALIGNED", print_ascii=True)
    if s_aligned:
        report["extra_snapshots"].append(s_aligned)

    # 6. Enemy Inner Tunnel West aligned -> East (+3.50, -5.80)
    report["legs"].append(node.go("6_ENEMY_WEST_ALIGNED", +3.50, -5.80, timeout=35.0))

    # 7 & 8. Red Right-Side Outpost Ramp Tunnel BOTH directions!
    report["legs"].append(node.go("7_ENEMY_TO_RED_OUTPOST_DOWN", -4.67, -3.20, timeout=45.0))
    report["legs"].append(node.go("8_RED_OUTPOST_UP", -4.67, -6.40, timeout=35.0))

    with open(out_json, "w") as f:
        json.dump(report, f, indent=2)

    print(f"\n=== SUMMARY ({tag}) ===", flush=True)
    for r in report["legs"]:
        print(
            f"  {r['name']:28s}: {'PASS' if r['passed'] else 'FAIL'} "
            f"{r.get('elapsed_sec',0):5.1f}s dist={r.get('final_dist_m',-1):.2f}m "
            f"detour={r.get('detoured_highland')} enemy_y=[{r.get('enemy_band_y_min')},{r.get('enemy_band_y_max')}]",
            flush=True,
        )

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
