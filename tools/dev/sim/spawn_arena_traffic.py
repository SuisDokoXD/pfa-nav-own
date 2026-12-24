#!/usr/bin/env python3
"""Spawn and drive lightweight multi-car RoboMaster traffic in Ignition Gazebo 6.

Uses a single shared `ros_gz_bridge parameter_bridge` and one 20 Hz Python controller node so
6-car (3v3) and 10-car (5v5) arenas run smoothly near 1.0x RTF on laptop iGPUs/CPUs.

Examples:
  python3 tools/dev/sim/spawn_arena_traffic.py --preset rmul_3v3 --speed 1.2 --wz 3.14
  python3 tools/dev/sim/spawn_arena_traffic.py --preset rmul_5v5 --speed 1.5 --wz 3.14
  python3 tools/dev/sim/spawn_arena_traffic.py --preset rmuc_5v5 --speed 1.8 --wz 3.14
"""

from __future__ import annotations

import argparse
import math
import signal
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lightweight_npc import npc_cmd_topic, npc_odom_topic, npc_spawn_z, write_lightweight_npc_sdf  # noqa: E402


PRESETS: Dict[str, Dict[str, Any]] = {
    "rmul_3v3": {
        "floor_z": 0.0,
        "bounds": (-5.45, 5.45, -3.45, 3.45),
        "platforms": [
            (-3.95, -1.05, -1.50, 3.51),
            (1.05, 3.95, -3.51, 1.50),
        ],
        "npcs": [
            {"name": "red_ally_1", "color": "red", "role": "standard", "spawn": (-4.80, 0.20),
             "waypoints": [(-4.60, -1.60), (-0.80, -1.80), (-0.80, 1.40)]},
            {"name": "red_ally_2", "color": "red", "role": "hero", "spawn": (-4.80, -1.80),
             "waypoints": [(-4.20, -2.75), (0.40, -2.55), (-2.50, -2.65)]},
            {"name": "blue_enemy_1", "color": "blue", "role": "standard", "spawn": (4.80, -1.80),
             "waypoints": [(0.00, -1.40), (0.00, 2.00), (0.00, -2.00)]},
            {"name": "blue_enemy_2", "color": "blue", "role": "standard", "spawn": (4.80, 0.60),
             "waypoints": [(4.20, 2.50), (0.80, 3.35), (4.20, 2.50)]},
            {"name": "blue_enemy_3", "color": "blue", "role": "hero", "spawn": (4.80, 2.40),
             "waypoints": [(4.60, 1.60), (4.60, -2.40)]},
        ],
    },
    "rmul_5v5": {
        "floor_z": 0.0,
        "bounds": (-5.45, 5.45, -3.45, 3.45),
        "platforms": [
            (-3.95, -1.05, -1.50, 3.51),
            (1.05, 3.95, -3.51, 1.50),
        ],
        "npcs": [
            {"name": "red_ally_1", "color": "red", "role": "standard", "spawn": (-4.80, 0.20),
             "waypoints": [(-4.60, -1.60), (-0.80, -1.80), (-0.80, 1.40)]},
            {"name": "red_ally_2", "color": "red", "role": "hero", "spawn": (-4.80, -1.80),
             "waypoints": [(-4.20, -2.75), (0.40, -2.55), (-2.50, -2.65)]},
            {"name": "red_ally_3", "color": "red", "role": "standard", "spawn": (-0.65, -2.70),
             "waypoints": [(-0.70, -2.50), (-0.70, 2.20)]},
            {"name": "red_ally_4", "color": "red", "role": "standard", "spawn": (-4.60, -3.00),
             "waypoints": [(-4.50, -2.90), (-0.50, -3.20), (-4.50, -2.90)]},
            {"name": "blue_enemy_1", "color": "blue", "role": "standard", "spawn": (4.80, -1.80),
             "waypoints": [(0.00, -1.40), (0.00, 2.20), (0.00, -2.20)]},
            {"name": "blue_enemy_2", "color": "blue", "role": "standard", "spawn": (4.80, 0.60),
             "waypoints": [(4.20, 2.50), (0.80, 3.30), (4.20, 2.50)]},
            {"name": "blue_enemy_3", "color": "blue", "role": "hero", "spawn": (4.80, 2.40),
             "waypoints": [(4.60, 1.60), (4.60, -2.40)]},
            {"name": "blue_enemy_4", "color": "blue", "role": "standard", "spawn": (0.75, 2.40),
             "waypoints": [(0.75, 2.40), (0.75, -2.30)]},
            {"name": "blue_enemy_5", "color": "blue", "role": "standard", "spawn": (4.60, -2.90),
             "waypoints": [(4.60, -2.90), (4.60, 2.80), (0.80, 2.80)]},
        ],
    },
    "rmuc_5v5": {
        "floor_z": 0.30,
        "bounds": (-13.0, 13.0, -7.0, 7.0),
        "platforms": [],
        "npcs": [
            {"name": "red_ally_1", "color": "red", "role": "standard", "spawn": (-7.5, 2.5),
             "waypoints": [(-7.0, 2.5), (-1.5, 3.0), (-6.5, 4.5)]},
            {"name": "red_ally_2", "color": "red", "role": "hero", "spawn": (-7.5, -2.5),
             "waypoints": [(-7.0, -2.5), (-1.5, -3.0), (-6.5, -4.5)]},
            {"name": "red_ally_3", "color": "red", "role": "standard", "spawn": (-5.0, 0.0),
             "waypoints": [(-5.0, 2.0), (-5.0, -2.0)]},
            {"name": "red_ally_4", "color": "red", "role": "standard", "spawn": (-3.0, -4.5),
             "waypoints": [(-3.0, -4.5), (2.0, -4.5)]},
            {"name": "blue_enemy_1", "color": "blue", "role": "standard", "spawn": (0.5, 2.0),
             "waypoints": [(0.5, 3.5), (0.5, -3.5)]},
            {"name": "blue_enemy_2", "color": "blue", "role": "standard", "spawn": (3.0, -1.5),
             "waypoints": [(-2.0, -1.5), (3.5, -1.5)]},
            {"name": "blue_enemy_3", "color": "blue", "role": "hero", "spawn": (6.5, 2.0),
             "waypoints": [(6.5, 2.0), (1.0, 2.0)]},
            {"name": "blue_enemy_4", "color": "blue", "role": "standard", "spawn": (6.5, -2.5),
             "waypoints": [(6.5, -2.5), (1.5, -2.5)]},
            {"name": "blue_enemy_5", "color": "blue", "role": "standard", "spawn": (4.0, 4.5),
             "waypoints": [(4.0, 4.5), (-2.0, 4.5)]},
        ],
    },
}


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def avoid_obstacles(
    px: float,
    py: float,
    vx: float,
    vy: float,
    bounds: Tuple[float, float, float, float],
    platforms: List[Tuple[float, float, float, float]],
) -> Tuple[float, float]:
    for x0, x1, y0, y1 in platforms:
        if x0 < px < x1 and y0 < py < y1:
            dl, dr = px - x0, x1 - px
            db, dt = py - y0, y1 - py
            m = min(dl, dr, db, dt)
            if m == dl:
                vx -= 1.4
            elif m == dr:
                vx += 1.4
            elif m == db:
                vy -= 1.4
            else:
                vy += 1.4
    xmin, xmax, ymin, ymax = bounds
    if px < xmin:
        vx += (xmin - px) * 3.0
    elif px > xmax:
        vx += (xmax - px) * 3.0
    if py < ymin:
        vy += (ymin - py) * 3.0
    elif py > ymax:
        vy += (ymax - py) * 3.0
    return vx, vy


class TrafficController(Node):
    def __init__(self, preset: Dict[str, Any], speed: float, wz: float) -> None:
        super().__init__(
            "arena_traffic_controller",
            parameter_overrides=[
                rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)
            ],
        )
        self.specs = preset["npcs"]
        self.bounds = preset["bounds"]
        self.platforms = preset["platforms"]
        self.speed = speed
        self.wz = wz
        self.odoms: Dict[str, Odometry | None] = {s["name"]: None for s in self.specs}
        self.wp_idx: Dict[str, int] = {s["name"]: 0 for s in self.specs}
        self.pubs = {
            s["name"]: self.create_publisher(Twist, npc_cmd_topic(s["name"]), 10)
            for s in self.specs
        }
        for s in self.specs:
            n = s["name"]
            self.create_subscription(
                Odometry,
                npc_odom_topic(n),
                lambda msg, name=n: self.odoms.__setitem__(name, msg),
                qos_profile_sensor_data,
            )
        self.timer = self.create_timer(0.05, self._step)

    def _step(self) -> None:
        positions: Dict[str, Tuple[float, float, float]] = {}
        for s in self.specs:
            od = self.odoms[s["name"]]
            if od is not None:
                p = od.pose.pose.position
                positions[s["name"]] = (float(p.x), float(p.y), yaw_from_quat(od.pose.pose.orientation))

        for s in self.specs:
            name = s["name"]
            if name not in positions:
                continue
            px, py, yaw = positions[name]
            wps = s["waypoints"]
            idx = self.wp_idx[name]
            tx, ty = wps[idx]
            dx, dy = tx - px, ty - py
            dist = math.hypot(dx, dy)
            if dist < 0.25:
                idx = (idx + 1) % len(wps)
                self.wp_idx[name] = idx
                tx, ty = wps[idx]
                dx, dy = tx - px, ty - py
                dist = math.hypot(dx, dy)

            vx_w = (self.speed * dx / dist) if dist > 1e-3 else 0.0
            vy_w = (self.speed * dy / dist) if dist > 1e-3 else 0.0

            for other_name, (ox, oy, _) in positions.items():
                if other_name == name:
                    continue
                rx, ry = px - ox, py - oy
                rd = math.hypot(rx, ry)
                if 1e-3 < rd < 0.90:
                    push = (0.90 - rd) / 0.90 * 1.25
                    vx_w += push * rx / rd
                    vy_w += push * ry / rd

            vx_w, vy_w = avoid_obstacles(px, py, vx_w, vy_w, self.bounds, self.platforms)
            vmag = math.hypot(vx_w, vy_w)
            max_v = self.speed * 1.15
            if vmag > max_v:
                vx_w = vx_w * max_v / vmag
                vy_w = vy_w * max_v / vmag

            c, sn = math.cos(yaw), math.sin(yaw)
            tw = Twist()
            tw.linear.x = float(vx_w * c + vy_w * sn)
            tw.linear.y = float(-vx_w * sn + vy_w * c)
            tw.angular.z = float(self.wz)
            self.pubs[name].publish(tw)

    def stop_all(self) -> None:
        tw = Twist()
        for pub in self.pubs.values():
            pub.publish(tw)


def remove_models(names: List[str]) -> None:
    for name in names:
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


def main() -> int:
    parser = argparse.ArgumentParser(description="Spawn and drive lightweight RM NPC traffic.")
    parser.add_argument("--preset", choices=sorted(PRESETS.keys()), default="rmul_3v3")
    parser.add_argument("--speed", type=float, default=1.2)
    parser.add_argument("--wz", type=float, default=3.14)
    parser.add_argument("--remove-on-exit", action="store_true")
    args = parser.parse_args()

    preset = PRESETS[args.preset]
    floor_z = float(preset["floor_z"])
    spawned_names: List[str] = []
    bridge_args = ["ros2", "run", "ros_gz_bridge", "parameter_bridge"]

    with tempfile.TemporaryDirectory(prefix="rm_npc_") as tmpdir:
        for s in preset["npcs"]:
            name = s["name"]
            sdf_path = write_lightweight_npc_sdf(
                Path(tmpdir) / f"{name}.sdf", name, color=s["color"], role=s["role"]
            )
            sx, sy = s["spawn"]
            sz = npc_spawn_z(floor_z, s["role"])
            subprocess.run(
                [
                    "ros2", "run", "ros_gz_sim", "create",
                    "-world", "default",
                    "-file", str(sdf_path),
                    "-name", name,
                    "-x", f"{sx:.3f}", "-y", f"{sy:.3f}", "-z", f"{sz:.3f}",
                ],
                check=True,
                stdout=subprocess.DEVNULL,
            )
            spawned_names.append(name)
            bridge_args.append(f"{npc_cmd_topic(name)}@geometry_msgs/msg/Twist]ignition.msgs.Twist")
            bridge_args.append(f"{npc_odom_topic(name)}@nav_msgs/msg/Odometry[ignition.msgs.Odometry")

    print(
        f"[arena_traffic] Spawned {len(spawned_names)} lightweight NPCs "
        f"(preset={args.preset}, speed={args.speed:.2f} m/s, wz={args.wz:.2f} rad/s).",
        flush=True,
    )
    bridge = subprocess.Popen(bridge_args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    stop_flag = {"stop": False}

    def _handle_sig(_signum, _frame):
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    rclpy.init()
    node = TrafficController(preset, args.speed, args.wz)
    try:
        while rclpy.ok() and not stop_flag["stop"]:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.stop_all()
        node.destroy_node()
        rclpy.shutdown()
        bridge.terminate()
        try:
            bridge.wait(timeout=3)
        except Exception:
            bridge.kill()
        if args.remove_on_exit:
            remove_models(spawned_names)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
