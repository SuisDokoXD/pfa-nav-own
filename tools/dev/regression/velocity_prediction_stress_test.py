#!/usr/bin/env python3
"""High-speed multi-angle dynamic obstacle velocity prediction stress test on rmul_2027.

Runs 10 combat-pressure scenarios with real Ignition Gazebo 6 physics and lightweight RM NPCs:
  H1_HEADON_1.5           : 180 deg head-on clash, enemy 1.5 m/s + 3.14 rad/s spin
  H2_HEADON_2.2           : 180 deg head-on clash, enemy 2.2 m/s + 3.14 rad/s spin
  H3_HEADON_2.8           : 180 deg extreme head-on clash, enemy 2.8 m/s + 3.14 rad/s spin
  C1_CROSS90_1.8          : 90 deg perpendicular T-bone cut-in, enemy 1.8 m/s
  C2_CROSS90_2.5          : 90 deg extreme perpendicular cut-in, enemy 2.5 m/s
  D1_DIAG135_2.2          : 135 deg angled head-on diagonal cut-in, enemy 2.2 m/s
  D2_DIAG45_2.0           : 45 deg oblique front-quarter merge/cut-across, enemy 2.0 m/s
  A1_AMBUSH_2.0           : Blind-corner ambush emerging from behind NW platform at 2.0 m/s
  S1_SPIN_DECOY_6RADS     : Stationary 6.0 rad/s spinner beside lane + 2.0 m/s oncoming enemy
  M1_10CAR_HIGHSPEED_CHAOS: 10 cars total (1 hero + 9 NPCs @ 1.4-2.2 m/s) across 4 combat legs

Records ground-truth separation, contacts (<0.64 m), close passes (<0.78 m), stall time,
live /dynamic_prediction_markers lock-in latency, predicted speed, and false arrows on S1.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from PIL import Image, ImageDraw
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import MarkerArray

WS = Path("/home/tompig/src/sight/pfa-nav-own")
SCRATCH = Path("/home/tompig/.gemini/antigravity-cli/brain/b925222b-9c7a-4183-8dbf-2aa6b75019bc/scratch")
BG_PNG = SCRATCH / "rmul2027_field_clearance.png"
sys.path.insert(0, str(WS / "tools/dev/sim"))
from lightweight_npc import npc_cmd_topic, npc_odom_topic, npc_spawn_z, write_lightweight_npc_sdf  # noqa: E402
from spawn_arena_traffic import PRESETS, avoid_obstacles, yaw_from_quat  # noqa: E402

NS = "/red_standard_robot1"
SPAWN_X = -4.80
SPAWN_Y = 1.80
FIELD_MIN_X = -6.30
FIELD_MIN_Y = -4.30
CELL = 0.05
SCALE = 4
MARGIN = 48

# Exact separation thresholds for new_sentry (~0.58-0.625 m diag) vs rm_npc_robot (0.50 m box)
CONTACT_SEP_M = 0.64
CLOSE_SEP_M = 0.78


def world_to_px(x: float, y: float, img_h: int) -> Tuple[int, int]:
    ny = 173
    px = MARGIN + int(round((x - FIELD_MIN_X) / CELL * SCALE))
    py = MARGIN + int(round(((FIELD_MIN_Y + ny * CELL) - y) / CELL * SCALE))
    return px, min(max(py, 0), img_h - 1)


def cleanup_all() -> None:
    patterns = [
        "[r]viz2",
        "[i]gn gazebo",
        "[r]uby.*ign",
        "[r]os_gz_bridge",
        "[p]arameter_bridge",
        "[p]ointlio_mapping",
        "[v]oxel_clearance_node",
        "[c]omponent_container_isolated",
        "[s]im_cboard_emulator_node",
        "[i]gn_sim_pointcloud_tool",
        "[p]rior_pcd_publisher",
        "[t]unnel_mask_publisher",
        "[r]mua19_robot_base",
        "[r]obot_state_publisher",
        "[s]imple_competition_1v1",
        "[p]ose_bridge",
        "[r]fid_bridge",
        "[j]oy_node",
        "[p]b_teleop_twist_joy",
    ]
    for pat in patterns:
        subprocess.run(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)
    subprocess.run("rm -f /dev/shm/fastrtps_*", shell=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def stop_pg(proc: subprocess.Popen | None) -> None:
    if proc is None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def spawn_npc(name: str, wx: float, wy: float, color: str = "blue", role: str = "standard") -> None:
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as fp:
        sdf_path = Path(fp.name)
    write_lightweight_npc_sdf(sdf_path, name, color=color, role=role)
    try:
        subprocess.run(
            [
                "ros2", "run", "ros_gz_sim", "create",
                "-world", "default", "-file", str(sdf_path), "-name", name,
                "-x", f"{wx:.3f}", "-y", f"{wy:.3f}", "-z", f"{npc_spawn_z(0.0, role):.3f}",
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=15,
        )
    finally:
        sdf_path.unlink(missing_ok=True)


def set_npc_pose(name: str, wx: float, wy: float, wz_z: Optional[float] = None, role: str = "standard") -> bool:
    z = npc_spawn_z(0.0, role) if wz_z is None else wz_z
    res = subprocess.run(
        [
            "ign", "service", "-s", "/world/default/set_pose",
            "--reqtype", "ignition.msgs.Pose",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", "2000",
            "--req", (
                f'name: "{name}" '
                f'position {{ x: {wx:.3f} y: {wy:.3f} z: {z:.3f} }} '
                f'orientation {{ x: 0.0 y: 0.0 z: 0.0 w: 1.0 }}'
            ),
        ],
        capture_output=True,
        text=True,
        timeout=5,
    )
    ok = (res.returncode == 0) and ("data: true" in res.stdout)
    if not ok:
        print(
            f"  [WARN] set_npc_pose({name}, {wx:+.2f}, {wy:+.2f}) rc={res.returncode} "
            f"stdout={res.stdout.strip()!r} stderr={res.stderr.strip()!r}",
            flush=True,
        )
    return ok


def remove_npc(name: str) -> None:
    subprocess.run(
        [
            "ign", "service", "-s", "/world/default/remove",
            "--reqtype", "ignition.msgs.Entity",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", "2000",
            "--req", f'name: "{name}" type: MODEL',
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        timeout=5,
    )


def build_override_yaml(base_yaml: Path, overrides: Dict[str, Any], out_yaml: Path) -> Path:
    lines = base_yaml.read_text(encoding="utf-8").splitlines()
    found = set()
    new_lines = []
    for line in lines:
        replaced = False
        for k, v in overrides.items():
            stripped = line.lstrip()
            if stripped.startswith(f"{k}:"):
                indent = line[: len(line) - len(stripped)]
                val_str = ("true" if v else "false") if isinstance(v, bool) else str(v)
                new_lines.append(f"{indent}{k}: {val_str}")
                found.add(k)
                replaced = True
                break
        if not replaced:
            new_lines.append(line)
    for k, v in overrides.items():
        if k not in found:
            val_str = ("true" if v else "false") if isinstance(v, bool) else str(v)
            new_lines.append(f"    {k}: {val_str}")
    out_yaml.write_text("\n".join(new_lines) + "\n", encoding="utf-8")
    return out_yaml


def build_nav2_override_yaml(base_yaml: Path, overrides: Dict[str, Any], out_yaml: Path) -> Path:
    lines = base_yaml.read_text(encoding="utf-8").splitlines()
    found = set()
    new_lines = []
    for line in lines:
        replaced = False
        for k, v in overrides.items():
            stripped = line.lstrip()
            if stripped.startswith(f"{k}:"):
                indent = line[: len(line) - len(stripped)]
                val_str = ("true" if v else "false") if isinstance(v, bool) else str(v)
                new_lines.append(f"{indent}{k}: {val_str}")
                found.add(k)
                replaced = True
                break
        if not replaced:
            new_lines.append(line)
    out_yaml.write_text("\n".join(new_lines) + "\n", encoding="utf-8")
    return out_yaml


PARK_POS: Dict[str, Tuple[float, float]] = {
    "npc_a": (5.50, 3.30),
    "npc_b": (5.50, -3.30),
}

# Pre-allocated NPC names bridged once by a single shared parameter_bridge (fast, zero restart!).
STRESS_NPC_NAMES = [
    "npc_a", "npc_b",
    "red_ally_1", "red_ally_2", "red_ally_3", "red_ally_4",
    "blue_enemy_1", "blue_enemy_2", "blue_enemy_3", "blue_enemy_4", "blue_enemy_5",
]


class StressHarnessNode(Node):
    def __init__(self, tag: str) -> None:
        super().__init__(
            f"vel_pred_stress_{tag}",
            parameter_overrides=[
                rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)
            ],
        )
        self.gt: Optional[Odometry] = None
        self.clock_t: float = 0.0
        self.npc_odom: Dict[str, Optional[Odometry]] = {}
        self.parked_npcs_ready: bool = False
        self.npc_pubs = {
            n: self.create_publisher(Twist, npc_cmd_topic(n), 10)
            for n in STRESS_NPC_NAMES
        }
        for n in STRESS_NPC_NAMES:
            self.create_subscription(
                Odometry, npc_odom_topic(n),
                lambda msg, name=n: self.npc_odom.__setitem__(name, msg),
                qos_profile_sensor_data,
            )
        self.create_subscription(
            Odometry, f"{NS}/chassis_odometry_gt",
            lambda m: setattr(self, "gt", m), qos_profile_sensor_data)
        self.create_subscription(
            Clock, "/clock",
            lambda m: setattr(self, "clock_t", m.clock.sec + m.clock.nanosec * 1e-9),
            qos_profile_sensor_data)
        self.create_subscription(
            MarkerArray, f"{NS}/dynamic_prediction_markers",
            self._on_dyn_markers, 10)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, f"{NS}/initialpose", 5)
        self.nav = ActionClient(self, NavigateToPose, f"{NS}/navigate_to_pose")

        self.latest_arrows: List[Tuple[float, float, float, float, float]] = []  # (wx, wy, vx, vy, speed)
        self.last_marker_sim_t: float = -1.0
        self.marker_msg_count: int = 0
        self.last_arrows_seq: int = 0

    def _on_dyn_markers(self, msg: MarkerArray) -> None:
        arrows = []
        for m in msg.markers:
            if m.ns == "dynamic_tracks" and m.action == m.ADD and len(m.points) >= 2:
                p0, p1 = m.points[0], m.points[1]
                vx = (p1.x - p0.x) / 0.6
                vy = (p1.y - p0.y) / 0.6
                spd = math.hypot(vx, vy)
                arrows.append((p0.x + SPAWN_X, p0.y + SPAWN_Y, vx, vy, spd))
        self.latest_arrows = arrows
        self.last_marker_sim_t = self.clock_t
        self.marker_msg_count += 1
        self.last_arrows_seq += 1

    def spin_sim(self, sec: float) -> None:
        t0 = self.clock_t
        w0 = time.monotonic()
        while (self.clock_t - t0 < sec) and (time.monotonic() - w0 < max(sec * 6.0, 10.0)):
            rclpy.spin_once(self, timeout_sec=0.02)

    def send_world_vel(self, name: str, vx_w: float, vy_w: float, wz: float) -> None:
        od = self.npc_odom.get(name)
        if od is None:
            return
        yaw = yaw_from_quat(od.pose.pose.orientation) + wz * 0.035
        c, sn = math.cos(yaw), math.sin(yaw)
        tw = Twist()
        tw.linear.x = float(vx_w * c + vy_w * sn)
        tw.linear.y = float(-vx_w * sn + vy_w * c)
        tw.angular.z = float(wz)
        self.npc_pubs[name].publish(tw)

    def wait_ready(self) -> bool:
        w0 = time.monotonic()
        last_init = 0.0
        while time.monotonic() - w0 < 50.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.gt is not None and (time.monotonic() - last_init > 5.0):
                p = PoseWithCovarianceStamped()
                p.header.frame_id = "map"
                p.pose.pose.orientation.w = 1.0
                self.init_pub.publish(p)
                last_init = time.monotonic()
            if self.gt is not None and self.clock_t > 2.0 and self.nav.wait_for_server(timeout_sec=0.05):
                self.spin_sim(2.5)
                print(f"[READY] sim_t={self.clock_t:.1f}s gt=({self.gt.pose.pose.position.x:+.2f},{self.gt.pose.pose.position.y:+.2f})", flush=True)
                return True
        return False

    def move_hero_to(self, wx: float, wy: float, timeout_s: float = 20.0) -> bool:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wx - SPAWN_X)
        goal.pose.pose.position.y = float(wy - SPAWN_Y)
        goal.pose.pose.orientation.w = 1.0
        sf = self.nav.send_goal_async(goal)
        t0 = self.clock_t
        w0 = time.monotonic()
        while not sf.done() and time.monotonic() - w0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not sf.done() or sf.result() is None or not sf.result().accepted:
            return False
        gh = sf.result()
        rf = gh.get_result_async()
        while not rf.done():
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.clock_t - t0 > timeout_s or time.monotonic() - w0 > timeout_s * 5.0:
                cf = gh.cancel_goal_async()
                cw0 = time.monotonic()
                while not cf.done() and time.monotonic() - cw0 < 3.0:
                    rclpy.spin_once(self, timeout_sec=0.02)
                return False
        self.spin_sim(0.5)
        return rf.result().status == GoalStatus.STATUS_SUCCEEDED

    def ensure_intercept_npcs_spawned(self) -> None:
        if self.parked_npcs_ready:
            return
        for n, (px, py) in PARK_POS.items():
            color = "red" if n == "npc_b" else "blue"
            spawn_npc(n, px, py, color=color, role="standard")
        w_wait = time.monotonic()
        while time.monotonic() - w_wait < 5.0:
            rclpy.spin_once(self, timeout_sec=0.03)
            if all(n in self.npc_odom for n in PARK_POS):
                break
        self.spin_sim(0.25)
        self.parked_npcs_ready = True

    def park_intercept_npcs(self) -> None:
        for n in PARK_POS:
            self.send_world_vel(n, 0.0, 0.0, 0.0)
        self.spin_sim(0.15)
        for n, (px, py) in PARK_POS.items():
            set_npc_pose(n, px, py)
            self.send_world_vel(n, 0.0, 0.0, 0.0)

    def run_intercept_scenario(self, spec: Dict[str, Any]) -> Dict[str, Any]:
        name = spec["name"]
        sx, sy = spec["hero_start"]
        gx, gy = spec["hero_goal"]
        print(f"\n--- [{name}] hero ({sx:+.2f},{sy:+.2f})->({gx:+.2f},{gy:+.2f}) ---", flush=True)

        self.ensure_intercept_npcs_spawned()
        self.park_intercept_npcs()

        self.move_hero_to(sx, sy, timeout_s=22.0)
        hero_pos = self.gt.pose.pose.position
        if math.hypot(hero_pos.x - sx, hero_pos.y - sy) > 0.65:
            print(f"  [WARN] hero start drift ({hero_pos.x:+.2f},{hero_pos.y:+.2f}) vs ({sx:+.2f},{sy:+.2f})", flush=True)

        # Relocate scenario NPCs via set_pose (avoids Ignition Gazebo 6 remove_npc plugin leak)
        active_names = set()
        for npc in spec["npcs"]:
            active_names.add(npc["name"])
            self.send_world_vel(npc["name"], 0.0, 0.0, 0.0)
            set_npc_pose(npc["name"], npc["spawn"][0], npc["spawn"][1])
            self.send_world_vel(npc["name"], 0.0, 0.0, 0.0)
        for n, (px, py) in PARK_POS.items():
            if n not in active_names:
                set_npc_pose(n, px, py)
                self.send_world_vel(n, 0.0, 0.0, 0.0)
        w_wait = time.monotonic()
        while time.monotonic() - w_wait < 3.0:
            rclpy.spin_once(self, timeout_sec=0.03)
            all_at_spawn = True
            for npc in spec["npcs"]:
                od = self.npc_odom.get(npc["name"])
                if od is None:
                    all_at_spawn = False
                    break
                np_p = od.pose.pose.position
                if math.hypot(float(np_p.x) - npc["spawn"][0], float(np_p.y) - npc["spawn"][1]) > 0.25:
                    all_at_spawn = False
                    break
            if all_at_spawn:
                break
        self.spin_sim(0.35)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(gx - SPAWN_X)
        goal.pose.pose.position.y = float(gy - SPAWN_Y)
        goal.pose.pose.orientation.w = 1.0

        sim_t0 = self.clock_t
        wall_t0 = time.monotonic()
        sf = self.nav.send_goal_async(goal)
        while not sf.done() and time.monotonic() - wall_t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.02)
        if not sf.done() or sf.result() is None or not sf.result().accepted:
            self.park_intercept_npcs()
            return {"name": name, "status": "REJECTED"}
        gh = sf.result()
        rf = gh.get_result_async()

        npc_triggered = {npc["name"]: False for npc in spec["npcs"]}
        npc_reached = {npc["name"]: False for npc in spec["npcs"]}
        spinner_name = spec.get("spinner_name")

        min_sep = 99.0
        contact_sec = 0.0
        close_sec = 0.0
        stall_sec = 0.0
        contact_events = 0
        in_contact = False
        last_clear_t = -99.0
        prev_sim_t = self.clock_t
        prev_xy = (float(self.gt.pose.pose.position.x), float(self.gt.pose.pose.position.y))

        pred_samples = 0
        pred_valid_samples = 0
        pred_lock_sec: Optional[float] = None
        pred_max_spd = 0.0
        spinner_false_pred_frames = 0
        seen_seq = self.last_arrows_seq
        mover_start_t: Optional[float] = None

        hero_traj = []
        npc_trajs: Dict[str, List[Tuple[float, float]]] = {npc["name"]: [] for npc in spec["npcs"]}
        contact_pts = []
        last_traj_t = -1.0
        last_trace_t = -1.0
        timeout_s = spec.get("timeout_s", 16.0)
        status_str = "TIMEOUT"

        while True:
            rclpy.spin_once(self, timeout_sec=0.015)
            now_s = self.clock_t
            dt = now_s - prev_sim_t
            if dt >= 0.02:
                prev_sim_t = now_s
                hp = self.gt.pose.pose.position
                hx, hy = float(hp.x), float(hp.y)
                hspd = math.hypot(hx - prev_xy[0], hy - prev_xy[1]) / dt
                prev_xy = (hx, hy)

                if hspd < 0.08:
                    stall_sec += dt

                # Drive each NPC according to trigger + target waypoint
                d_min = 99.0
                for npc in spec["npcs"]:
                    n = npc["name"]
                    od = self.npc_odom.get(n)
                    if od is None:
                        continue
                    nx, ny = float(od.pose.pose.position.x), float(od.pose.pose.position.y)
                    d = math.hypot(hx - nx, hy - ny)
                    if d < d_min:
                        d_min = d
                    trig_d = npc.get("trigger_dist", 99.0)
                    if not npc_triggered[n] and d <= trig_d:
                        npc_triggered[n] = True
                        if n != spinner_name and mover_start_t is None:
                            mover_start_t = now_s
                    if not npc_triggered[n] or npc_reached[n] or npc["speed"] <= 1e-4:
                        self.send_world_vel(n, 0.0, 0.0, npc.get("wz", 3.14))
                    else:
                        tx, ty = npc["target"]
                        ddx, ddy = tx - nx, ty - ny
                        td = math.hypot(ddx, ddy)
                        if td < 0.20:
                            npc_reached[n] = True
                            self.send_world_vel(n, 0.0, 0.0, npc.get("wz", 3.14))
                        else:
                            spd = npc["speed"]
                            self.send_world_vel(n, spd * ddx / td, spd * ddy / td, npc.get("wz", 3.14))

                if d_min < min_sep:
                    min_sep = d_min
                if d_min < CLOSE_SEP_M:
                    close_sec += dt
                if d_min < CONTACT_SEP_M:
                    contact_sec += dt
                    contact_pts.append((hx, hy))
                    if not in_contact and (now_s - last_clear_t >= 0.45):
                        contact_events += 1
                    in_contact = True
                elif d_min > CONTACT_SEP_M + 0.06:
                    if in_contact:
                        last_clear_t = now_s
                    in_contact = False

                if now_s - last_trace_t >= 1.0:
                    last_trace_t = now_s
                    npc_bits = []
                    for npc in spec["npcs"]:
                        nn = npc["name"]
                        od = self.npc_odom.get(nn)
                        if od is not None:
                            np_p = od.pose.pose.position
                            nv = od.twist.twist.linear
                            nspd = math.hypot(float(nv.x), float(nv.y))
                            npc_bits.append(
                                f"{nn}=({float(np_p.x):+.2f},{float(np_p.y):+.2f},"
                                f"t={int(npc_triggered[nn])},r={int(npc_reached[nn])},v={nspd:.2f})"
                            )
                    print(
                        f"  [t={now_s - sim_t0:.1f}s] hero=({hx:+.2f},{hy:+.2f},v={hspd:.2f}) "
                        + " ".join(npc_bits),
                        flush=True,
                    )

                if now_s - last_traj_t >= 0.10:
                    last_traj_t = now_s
                    hero_traj.append((hx, hy))
                    for npc in spec["npcs"]:
                        od = self.npc_odom.get(npc["name"])
                        if od is not None:
                            npc_trajs[npc["name"]].append((float(od.pose.pose.position.x), float(od.pose.pose.position.y)))

            # Evaluate new live prediction marker updates
            if self.last_arrows_seq != seen_seq:
                seen_seq = self.last_arrows_seq
                if mover_start_t is not None and any(not npc_reached[npc["name"]] for npc in spec["npcs"] if npc["name"] != spinner_name):
                    pred_samples += 1
                    if self.latest_arrows:
                        has_mover_arrow = False
                        for ax, ay, _vx, _vy, aspd in self.latest_arrows:
                            pred_max_spd = max(pred_max_spd, aspd)
                            if spinner_name and spinner_name in self.npc_odom:
                                sp = self.npc_odom[spinner_name].pose.pose.position
                                d_spinner = math.hypot(ax - sp.x, ay - sp.y)
                                d_nearest_mover = 99.0
                                for mn_spec in spec["npcs"]:
                                    mn = mn_spec["name"]
                                    if mn == spinner_name or mn not in self.npc_odom:
                                        continue
                                    mp = self.npc_odom[mn].pose.pose.position
                                    d_nearest_mover = min(d_nearest_mover, math.hypot(ax - mp.x, ay - mp.y))
                                if d_spinner < 0.55 and d_spinner < d_nearest_mover:
                                    spinner_false_pred_frames += 1
                                    print(
                                        f"  [SPIN_FP] t={now_s - sim_t0:.2f}s arrow=({ax:+.2f},{ay:+.2f}) "
                                        f"v={aspd:.2f} d_spin={d_spinner:.2f}m d_mover={d_nearest_mover:.2f}m",
                                        flush=True,
                                    )
                                    continue
                            has_mover_arrow = True
                        if has_mover_arrow:
                            pred_valid_samples += 1
                            if pred_lock_sec is None:
                                pred_lock_sec = now_s - mover_start_t
                elif spinner_name and spinner_name in self.npc_odom:
                    sp = self.npc_odom[spinner_name].pose.pose.position
                    for ax, ay, _vx, _vy, aspd in self.latest_arrows:
                        d_spinner = math.hypot(ax - sp.x, ay - sp.y)
                        if d_spinner < 0.55:
                            spinner_false_pred_frames += 1
                            print(
                                f"  [SPIN_FP] t={now_s - sim_t0:.2f}s (pre) arrow=({ax:+.2f},{ay:+.2f}) "
                                f"v={aspd:.2f} d_spin={d_spinner:.2f}m",
                                flush=True,
                            )

            if rf.done():
                code = rf.result().status
                status_str = {
                    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
                    GoalStatus.STATUS_ABORTED: "ABORTED",
                    GoalStatus.STATUS_CANCELED: "CANCELED",
                }.get(code, f"CODE_{code}")
                break

            if (now_s - sim_t0 >= timeout_s) or (time.monotonic() - wall_t0 >= timeout_s * 5.0):
                cf = gh.cancel_goal_async()
                cw0 = time.monotonic()
                while not cf.done() and time.monotonic() - cw0 < 3.0:
                    rclpy.spin_once(self, timeout_sec=0.02)
                status_str = "TIMEOUT"
                break

        self.park_intercept_npcs()
        self.spin_sim(0.25)

        ep = self.gt.pose.pose.position
        goal_err = math.hypot(float(ep.x) - gx, float(ep.y) - gy)
        res = {
            "name": name,
            "status": status_str,
            "sim_elapsed_sec": round(self.clock_t - sim_t0, 2),
            "goal_err_m": round(goal_err, 3),
            "min_sep_m": round(min_sep, 3),
            "contact_events": int(contact_events),
            "contact_sec": round(contact_sec, 2),
            "close_sec": round(close_sec, 2),
            "stall_sec": round(stall_sec, 2),
            "pred_valid_ratio": round(pred_valid_samples / max(1, pred_samples), 3) if pred_samples else 0.0,
            "pred_lock_sec": round(pred_lock_sec, 2) if pred_lock_sec is not None else None,
            "pred_max_speed_mps": round(pred_max_spd, 2),
            "spinner_false_pred_frames": int(spinner_false_pred_frames),
            "hero_traj": hero_traj,
            "npc_trajs": npc_trajs,
            "contact_pts": contact_pts,
        }
        print(f"  => status={res['status']} min_sep={res['min_sep_m']:.3f}m contacts={res['contact_events']} ({res['contact_sec']:.2f}s) "
              f"pred_ratio={res['pred_valid_ratio']:.2f} lock={res['pred_lock_sec']}s max_v={res['pred_max_speed_mps']:.2f} "
              f"spin_fp={res['spinner_false_pred_frames']} stall={res['stall_sec']:.2f}s", flush=True)
        return res

    def run_10car_chaos(self, keep_npcs: bool = False) -> Tuple[Dict[str, Any], Any]:
        print("\n--- [M1_10CAR_HIGHSPEED_CHAOS] 10 cars total (1 hero + 9 NPCs @ 1.4-2.2 m/s) ---", flush=True)
        preset = PRESETS["rmul_5v5"]
        speeds = [1.5, 1.4, 2.2, 1.8, 1.9, 1.7, 2.0, 1.6, 2.1]
        wp_idx = {s["name"]: 0 for s in preset["npcs"]}
        for s in preset["npcs"]:
            spawn_npc(s["name"], s["spawn"][0], s["spawn"][1], color=s["color"], role=s["role"])
        w0 = time.monotonic()
        while time.monotonic() - w0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.03)
            if all(s["name"] in self.npc_odom for s in preset["npcs"]):
                break

        def drive_chaos():
            positions = {}
            for s in preset["npcs"]:
                od = self.npc_odom.get(s["name"])
                if od is not None:
                    p = od.pose.pose.position
                    positions[s["name"]] = (float(p.x), float(p.y))
            for idx_s, s in enumerate(preset["npcs"]):
                n = s["name"]
                if n not in positions:
                    continue
                px, py = positions[n]
                wps = s["waypoints"]
                wi = wp_idx[n]
                tx, ty = wps[wi]
                dx, dy = tx - px, ty - py
                dist = math.hypot(dx, dy)
                if dist < 0.25:
                    wi = (wi + 1) % len(wps)
                    wp_idx[n] = wi
                    tx, ty = wps[wi]
                    dx, dy = tx - px, ty - py
                    dist = math.hypot(dx, dy)
                spd = speeds[idx_s % len(speeds)]
                vx_w = (spd * dx / dist) if dist > 1e-3 else 0.0
                vy_w = (spd * dy / dist) if dist > 1e-3 else 0.0
                for on, (ox, oy) in positions.items():
                    if on == n:
                        continue
                    rx, ry = px - ox, py - oy
                    rd = math.hypot(rx, ry)
                    if 1e-3 < rd < 0.85:
                        push = (0.85 - rd) / 0.85 * 1.4
                        vx_w += push * rx / rd
                        vy_w += push * ry / rd
                vx_w, vy_w = avoid_obstacles(px, py, vx_w, vy_w, preset["bounds"], preset["platforms"])
                vm = math.hypot(vx_w, vy_w)
                if vm > spd * 1.15:
                    vx_w, vy_w = vx_w * spd * 1.15 / vm, vy_w * spd * 1.15 / vm
                self.send_world_vel(n, vx_w, vy_w, 3.14)

        legs = [
            ("CHAOS_1_MID_WEST", -0.50, 1.80),
            ("CHAOS_2_MID_SOUTH", 0.40, -2.40),
            ("CHAOS_3_EAST_PUSH", 4.60, 2.60),
            ("CHAOS_4_MID_CENTER", 0.00, 0.00),
        ]
        sim_start = self.clock_t
        wall_start = time.monotonic()
        total_contacts = 0
        total_contact_sec = 0.0
        min_sep = 99.0
        succeeded = 0
        pred_max_spd = 0.0
        hero_traj = []
        contact_pts = []
        last_traj_t = -1.0

        for lname, gx, gy in legs:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(gx - SPAWN_X)
            goal.pose.pose.position.y = float(gy - SPAWN_Y)
            goal.pose.pose.orientation.w = 1.0
            lt0 = self.clock_t
            lw0 = time.monotonic()
            sf = self.nav.send_goal_async(goal)
            while not sf.done() and time.monotonic() - lw0 < 10.0:
                rclpy.spin_once(self, timeout_sec=0.02)
                drive_chaos()
            if not sf.done() or sf.result() is None or not sf.result().accepted:
                continue
            gh = sf.result()
            rf = gh.get_result_async()
            prev_t = self.clock_t
            in_contact = False
            last_clear_t = -99.0
            while not rf.done():
                rclpy.spin_once(self, timeout_sec=0.02)
                now_s = self.clock_t
                dt = now_s - prev_t
                if dt >= 0.05:
                    prev_t = now_s
                    drive_chaos()
                    hp = self.gt.pose.pose.position
                    hx, hy = float(hp.x), float(hp.y)
                    d_min = 99.0
                    for s in preset["npcs"]:
                        od = self.npc_odom.get(s["name"])
                        if od is not None:
                            np_p = od.pose.pose.position
                            d_min = min(d_min, math.hypot(hx - float(np_p.x), hy - float(np_p.y)))
                    min_sep = min(min_sep, d_min)
                    if d_min < CONTACT_SEP_M:
                        total_contact_sec += dt
                        contact_pts.append((hx, hy))
                        if not in_contact and (now_s - last_clear_t >= 0.5):
                            total_contacts += 1
                        in_contact = True
                    elif d_min > CONTACT_SEP_M + 0.06:
                        if in_contact:
                            last_clear_t = now_s
                        in_contact = False
                    for _ax, _ay, _vx, _vy, aspd in self.latest_arrows:
                        pred_max_spd = max(pred_max_spd, aspd)
                    if now_s - last_traj_t >= 0.15:
                        last_traj_t = now_s
                        hero_traj.append((hx, hy))
                if now_s - lt0 > 35.0 or time.monotonic() - lw0 > 120.0:
                    cf = gh.cancel_goal_async()
                    cw0 = time.monotonic()
                    while not cf.done() and time.monotonic() - cw0 < 3.0:
                        rclpy.spin_once(self, timeout_sec=0.02)
                    break
            if rf.done() and rf.result().status == GoalStatus.STATUS_SUCCEEDED:
                succeeded += 1
            print(f"  [{lname}] done={rf.done()} min_sep={min_sep:.3f}m contacts={total_contacts}", flush=True)

        total_sim = max(0.01, self.clock_t - sim_start)
        total_wall = max(0.01, time.monotonic() - wall_start)
        if not keep_npcs:
            for s in preset["npcs"]:
                self.send_world_vel(s["name"], 0.0, 0.0, 0.0)
            self.spin_sim(0.15)
            for s in preset["npcs"]:
                remove_npc(s["name"])
                self.npc_odom.pop(s["name"], None)
        res = {
            "name": "M1_10CAR_HIGHSPEED_CHAOS",
            "status": "SUCCEEDED" if succeeded == len(legs) else f"PARTIAL_{succeeded}/{len(legs)}",
            "succeeded_legs": succeeded,
            "total_legs": len(legs),
            "sim_elapsed_sec": round(total_sim, 2),
            "rtf": round(total_sim / total_wall, 3),
            "min_sep_m": round(min_sep, 3),
            "contact_events": int(total_contacts),
            "contact_sec": round(total_contact_sec, 2),
            "pred_max_speed_mps": round(pred_max_spd, 2),
            "hero_traj": hero_traj,
            "npc_trajs": {},
            "contact_pts": contact_pts,
        }
        print(f"  => {res['status']} rtf={res['rtf']} min_sep={res['min_sep_m']:.3f}m contacts={res['contact_events']} ({res['contact_sec']:.2f}s)", flush=True)
        return res, (drive_chaos if keep_npcs else None)


SCENARIOS: List[Dict[str, Any]] = [
    {
        "name": "H1_HEADON_1.5",
        "hero_start": (0.00, -2.90),
        "hero_goal": (0.00, 2.90),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (0.00, 2.40), "target": (0.00, -3.00), "speed": 1.5, "wz": 3.14}],
    },
    {
        "name": "H2_HEADON_2.2",
        "hero_start": (0.00, -2.90),
        "hero_goal": (0.00, 2.90),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (0.00, 2.40), "target": (0.00, -3.00), "speed": 2.2, "wz": 3.14}],
    },
    {
        "name": "H3_HEADON_2.8",
        "hero_start": (0.00, -2.90),
        "hero_goal": (0.00, 2.90),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (0.00, 2.40), "target": (0.00, -3.00), "speed": 2.8, "wz": 3.14}],
    },
    {
        "name": "C1_CROSS90_1.8",
        "hero_start": (-4.00, -2.15),
        "hero_goal": (0.60, -2.15),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (-0.35, 1.35), "target": (-0.35, -3.40), "speed": 1.8, "wz": 3.14, "trigger_dist": 4.35}],
    },
    {
        "name": "C2_CROSS90_2.5",
        "hero_start": (-4.00, -2.15),
        "hero_goal": (0.60, -2.15),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (-0.35, 2.20), "target": (-0.35, -3.40), "speed": 2.5, "wz": 3.14, "trigger_dist": 4.90}],
    },
    {
        "name": "D1_DIAG135_2.2",
        "hero_start": (-0.20, -2.90),
        "hero_goal": (0.10, 2.80),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (1.05, 1.50), "target": (-1.05, -2.10), "speed": 2.2, "wz": 3.14}],
    },
    {
        "name": "D2_DIAG45_2.0",
        "hero_start": (-4.20, -2.20),
        "hero_goal": (0.60, -2.20),
        "timeout_s": 14.0,
        "npcs": [{"name": "npc_a", "spawn": (-4.50, -3.45), "target": (0.60, -1.65), "speed": 2.0, "wz": 3.14}],
    },
    {
        "name": "A1_AMBUSH_2.0",
        "hero_start": (-0.25, -3.00),
        "hero_goal": (-0.25, 2.80),
        "timeout_s": 14.0,
        "npcs": [{
            "name": "npc_a",
            "spawn": (-2.45, -1.75),
            "target": (1.00, -1.75),
            "speed": 2.0,
            "wz": 3.14,
            "trigger_dist": 3.0,
        }],
    },
    {
        "name": "S1_SPIN_DECOY_6RADS",
        "hero_start": (-0.25, -2.90),
        "hero_goal": (-0.25, 2.90),
        "timeout_s": 14.0,
        "spinner_name": "npc_b",
        "npcs": [
            {"name": "npc_a", "spawn": (-0.25, 2.60), "target": (-0.25, -3.00), "speed": 2.0, "wz": 3.14},
            {"name": "npc_b", "spawn": (1.05, -0.10), "target": (1.05, -0.10), "speed": 0.0, "wz": 6.0, "color": "red"},
        ],
    },
]


def save_summary_png(results: List[Dict[str, Any]], tag: str, out_png: Path) -> None:
    if not BG_PNG.exists():
        return
    cols, rows = 5, 2
    tile = Image.open(BG_PNG).convert("RGB")
    tw, th = tile.size
    canvas = Image.new("RGB", (tw * cols, th * rows), (24, 24, 28))
    for i, r in enumerate(results[: cols * rows]):
        im = tile.copy()
        draw = ImageDraw.Draw(im)
        for _n, pts in r.get("npc_trajs", {}).items():
            for k in range(1, len(pts)):
                draw.line([world_to_px(*pts[k - 1], th), world_to_px(*pts[k], th)], fill=(80, 150, 255), width=3)
        ht = r.get("hero_traj", [])
        for k in range(1, len(ht)):
            draw.line([world_to_px(*ht[k - 1], th), world_to_px(*ht[k], th)], fill=(30, 230, 80), width=4)
        for cx, cy in r.get("contact_pts", []):
            px, py = world_to_px(cx, cy, th)
            draw.ellipse([px - 6, py - 6, px + 6, py + 6], fill=(255, 0, 200), outline=(255, 255, 255), width=1)
        label = (
            f"{r['name']} | {r['status']} | min={r.get('min_sep_m','-')}m "
            f"c={r.get('contact_events',0)} lock={r.get('pred_lock_sec','-')}s"
        )
        draw.rectangle([0, 0, tw, 30], fill=(15, 15, 20))
        draw.text((8, 8), label, fill=(255, 240, 120) if r.get("contact_events", 0) else (120, 255, 150))
        canvas.paste(im, ((i % cols) * tw, (i // cols) * th))
    canvas.resize((tw * cols // 2, th * rows // 2), Image.LANCZOS).save(out_png)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--tag", required=True)
    parser.add_argument("--pred", choices=["on", "off"], required=True)
    parser.add_argument("--skip-chaos", action="store_true")
    parser.add_argument("--scenarios", default="", help="Comma-separated scenario names to run (empty=all)")
    parser.add_argument("--gui", action="store_true", help="Show Ignition Gazebo 3D GUI window (headless:=False)")
    parser.add_argument("--rviz", action="store_true", help="Launch RViz2 with DynamicPrediction toggle")
    parser.add_argument("--keep-open", action="store_true", help="Keep Gazebo + Nav2 + RViz2 + 9 NPCs running after tests finish")
    parser.add_argument("--vc-override", action="append", default=[], help="key=value overrides for voxel_clearance yaml")
    parser.add_argument("--nav-override", action="append", default=[], help="key=value overrides for nav2 yaml")
    args = parser.parse_args()

    def parse_kv(items: List[str]) -> Dict[str, Any]:
        out = {}
        for it in items:
            k, v = it.split("=", 1)
            if v.lower() in ("true", "false"):
                out[k] = v.lower() == "true"
            else:
                try:
                    out[k] = int(v) if "." not in v else float(v)
                except ValueError:
                    out[k] = v
        return out

    vc_over = parse_kv(args.vc_override)
    vc_over["enable_dynamic_prediction"] = (args.pred == "on")
    nav_over = parse_kv(args.nav_override)

    base_vc = WS / "src/pb2025_sentry_nav/voxel_clearance/config/voxel_clearance_params_new_sentry.yaml"
    tmp_vc = SCRATCH / f"vc_override_{args.tag}.yaml"
    build_override_yaml(base_vc, vc_over, tmp_vc)

    base_nav = WS / "src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params_new_sentry.yaml"
    tmp_nav = SCRATCH / f"nav_override_{args.tag}.yaml"
    build_nav2_override_yaml(base_nav, nav_over, tmp_nav)

    cleanup_all()
    nav_log = open(SCRATCH / f"stress_{args.tag}_nav.log", "w")
    gz_proc = nav_proc = bridge_proc = None

    try:
        gz_cmd = [
            "ros2", "launch", "rmu_gazebo_simulator", "bringup_sim.launch.py",
            "world:=rmul_2027",
            "robot_model:=new_sentry_robot",
            f"headless:={'False' if args.gui else 'True'}",
            "enable_referee:=False",
        ]
        gz_proc = subprocess.Popen(gz_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        time.sleep(8.0)

        nav_cmd = [
            "ros2", "launch", "pb2025_nav_bringup", "rm_navigation_simulation_launch.py",
            "world:=rmul_2027",
            "robot_model:=new_sentry_robot",
            "slam:=False",
            "namespace:=red_standard_robot1",
            f"map:={SCRATCH / 'rmul_2027_prior_map.yaml'}",
            f"prior_pcd_file:={SCRATCH / 'rmul_2027_prior.pcd'}",
            f"voxel_clearance_params_file:={tmp_vc}",
            f"params_file:={tmp_nav}",
            f"use_rviz:={'True' if args.rviz else 'False'}",
            "use_voxel_clearance:=True",
            "use_tunnel_align:=True",
            "tunnel_mode:=controller",
        ]
        nav_proc = subprocess.Popen(nav_cmd, stdout=nav_log, stderr=subprocess.STDOUT, start_new_session=True)

        bridge_args = ["ros2", "run", "ros_gz_bridge", "parameter_bridge"]
        for n in STRESS_NPC_NAMES:
            bridge_args.append(f"{npc_cmd_topic(n)}@geometry_msgs/msg/Twist]ignition.msgs.Twist")
            bridge_args.append(f"{npc_odom_topic(n)}@nav_msgs/msg/Odometry[ignition.msgs.Odometry")
        bridge_proc = subprocess.Popen(bridge_args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

        rclpy.init()
        node = StressHarnessNode(args.tag)
        if not node.wait_ready():
            print("[ERROR] Stack failed to reach ready state!", flush=True)
            node.destroy_node()
            rclpy.shutdown()
            return 1

        selected = {s.strip() for s in args.scenarios.split(",") if s.strip()}
        run_specs = [s for s in SCENARIOS if not selected or s["name"] in selected]
        results = []
        keep_driver = None
        for spec in run_specs:
            results.append(node.run_intercept_scenario(spec))
        if not args.skip_chaos and (not selected or "M1_10CAR_HIGHSPEED_CHAOS" in selected):
            chaos_res, keep_driver = node.run_10car_chaos(keep_npcs=args.keep_open)
            results.append(chaos_res)

        out_png = SCRATCH / f"vel_pred_stress_{args.tag}.png"
        save_summary_png(results, args.tag, out_png)

        # Strip heavy traj arrays for readable JSON summary
        slim = []
        for r in results:
            c = dict(r)
            c.pop("hero_traj", None)
            c.pop("npc_trajs", None)
            c.pop("contact_pts", None)
            slim.append(c)

        summary = {
            "tag": args.tag,
            "pred": args.pred,
            "vc_overrides": vc_over,
            "nav_overrides": nav_over,
            "total_contacts": sum(r.get("contact_events", 0) for r in slim),
            "total_contact_sec": round(sum(r.get("contact_sec", 0.0) for r in slim), 2),
            "contact_free_scenarios": sum(1 for r in slim if r.get("contact_events", 0) == 0),
            "total_scenarios": len(slim),
            "spinner_fp_total": sum(r.get("spinner_false_pred_frames", 0) for r in slim),
            "png": str(out_png),
            "scenarios": slim,
        }
        out_json = SCRATCH / f"vel_pred_stress_{args.tag}.json"
        out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(f"\n=== SUMMARY ({args.tag}) ===", flush=True)
        print(json.dumps(summary, indent=2), flush=True)

        if args.keep_open:
            stop_flag = {"stop": False}

            def _on_stop(_signum, _frame):
                stop_flag["stop"] = True

            signal.signal(signal.SIGINT, _on_stop)
            signal.signal(signal.SIGTERM, _on_stop)
            if keep_driver is None:
                preset = PRESETS["rmul_5v5"]
                wp_idx = {s["name"]: 0 for s in preset["npcs"]}
                for s in preset["npcs"]:
                    spawn_npc(s["name"], s["spawn"][0], s["spawn"][1], color=s["color"], role=s["role"])

                def _patrol_fallback():
                    speeds = [1.5, 1.4, 2.2, 1.8, 1.9, 1.7, 2.0, 1.6, 2.1]
                    positions = {}
                    for s in preset["npcs"]:
                        od = node.npc_odom.get(s["name"])
                        if od is not None:
                            p = od.pose.pose.position
                            positions[s["name"]] = (float(p.x), float(p.y))
                    for idx_s, s in enumerate(preset["npcs"]):
                        n = s["name"]
                        if n not in positions:
                            continue
                        px, py = positions[n]
                        wps = s["waypoints"]
                        wi = wp_idx[n]
                        tx, ty = wps[wi]
                        dx, dy = tx - px, ty - py
                        dist = math.hypot(dx, dy)
                        if dist < 0.25:
                            wi = (wi + 1) % len(wps)
                            wp_idx[n] = wi
                            tx, ty = wps[wi]
                            dx, dy = tx - px, ty - py
                            dist = math.hypot(dx, dy)
                        spd = speeds[idx_s % len(speeds)]
                        vx_w = (spd * dx / dist) if dist > 1e-3 else 0.0
                        vy_w = (spd * dy / dist) if dist > 1e-3 else 0.0
                        for on, (ox, oy) in positions.items():
                            if on == n:
                                continue
                            rx, ry = px - ox, py - oy
                            rd = math.hypot(rx, ry)
                            if 1e-3 < rd < 0.85:
                                push = (0.85 - rd) / 0.85 * 1.4
                                vx_w += push * rx / rd
                                vy_w += push * ry / rd
                        vx_w, vy_w = avoid_obstacles(px, py, vx_w, vy_w, preset["bounds"], preset["platforms"])
                        vm = math.hypot(vx_w, vy_w)
                        if vm > spd * 1.15:
                            vx_w, vy_w = vx_w * spd * 1.15 / vm, vy_w * spd * 1.15 / vm
                        node.send_world_vel(n, vx_w, vy_w, 3.14)

                keep_driver = _patrol_fallback

            hero_legs = [
                ("PATROL_MID_WEST", -0.50, 1.80),
                ("PATROL_MID_SOUTH", 0.40, -2.40),
                ("PATROL_EAST_PUSH", 4.60, 2.60),
                ("PATROL_MID_CENTER", 0.00, 0.00),
            ]
            leg_idx = 0
            hero_sf = None
            hero_rf = None
            hero_gh = None
            hero_goal_t0 = 0.0
            print("\n[KEEP_OPEN] Automated stress tests done! Keeping Gazebo + Nav2 + RViz2 + 10 cars (hero + 9 NPCs) actively patrolling until stopped.", flush=True)
            last_drv = 0.0
            while rclpy.ok() and not stop_flag["stop"]:
                rclpy.spin_once(node, timeout_sec=0.025)
                now_w = time.monotonic()
                if now_w - last_drv >= 0.05:
                    keep_driver()
                    last_drv = now_w
                if hero_sf is not None and hero_sf.done():
                    res_gh = hero_sf.result()
                    hero_sf = None
                    if res_gh is not None and res_gh.accepted:
                        hero_gh = res_gh
                        hero_rf = res_gh.get_result_async()
                        hero_goal_t0 = now_w
                    else:
                        hero_gh = None
                        hero_rf = None
                if hero_rf is not None and hero_rf.done():
                    hero_rf = None
                    hero_gh = None
                if hero_rf is not None and (now_w - hero_goal_t0 > 35.0):
                    if hero_gh is not None:
                        hero_gh.cancel_goal_async()
                    hero_rf = None
                    hero_gh = None
                if hero_sf is None and hero_rf is None and not stop_flag["stop"]:
                    lname, gx, gy = hero_legs[leg_idx]
                    leg_idx = (leg_idx + 1) % len(hero_legs)
                    goal = NavigateToPose.Goal()
                    goal.pose.header.frame_id = "map"
                    goal.pose.header.stamp = node.get_clock().now().to_msg()
                    goal.pose.pose.position.x = float(gx - SPAWN_X)
                    goal.pose.pose.position.y = float(gy - SPAWN_Y)
                    goal.pose.pose.orientation.w = 1.0
                    hero_sf = node.nav.send_goal_async(goal)
                    hero_goal_t0 = now_w
                    print(f"[KEEP_OPEN] hero -> {lname} ({gx:+.2f},{gy:+.2f})", flush=True)

        node.destroy_node()
        rclpy.shutdown()
        return 0
    finally:
        stop_pg(bridge_proc)
        stop_pg(nav_proc)
        stop_pg(gz_proc)
        nav_log.close()
        cleanup_all()


if __name__ == "__main__":
    raise SystemExit(main())
