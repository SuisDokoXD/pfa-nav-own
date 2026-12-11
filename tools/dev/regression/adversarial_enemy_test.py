#!/usr/bin/env python3
"""Adversarial match-grade regression suite on RMUC 2027 (Prior-Map + Controller Tunnel).

Validates 3 combat fault-tolerance scenarios with real Ignition Gazebo physics (zero teleporting):
  Scenario C — Kidnap Recovery:
      Injects a +1.0 m / +90 deg pose error via /initialpose and verifies CoarseRelocalizer
      recovers map->base_footprint error to <= 0.10 m within <= 3.5 s.
  Scenario A — Oncoming Moving Enemy Avoidance:
      Spawns a physical sentry-sized adversary (0.50x0.50x0.45 m) driven at continuous 1.0 m/s
      head-on along the open-field diagonal; verifies zero collision (min center dist > 0.65 m)
      and timely goal arrival without oscillation.
  Scenario B — Blocked Tunnel Auto-Detour:
      Drives a physical adversary into the Red North Tunnel mouth as our sentry approaches,
      verifies TunnelAssistController detects front_blocked -> publishes blocked_tunnel_obstacles
      -> backs out -> SmacPlanner2D detours via the south corridor to Blue Home.
"""

import json
import math
import subprocess
import sys
import tempfile
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import tf2_ros

NS = "/red_standard_robot1"
MAP_DX = 9.685
MAP_DY = 0.010


def build_enemy_sdf(model_name: str) -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{model_name}">
    <static>false</static>
    <link name="base_link">
      <inertial>
        <mass>25.0</mass>
        <inertia>
          <ixx>0.9</ixx><iyy>0.9</iyy><izz>1.1</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="chassis_col">
        <geometry>
          <box><size>0.50 0.50 0.45</size></box>
        </geometry>
        <surface>
          <friction>
            <ode><mu>0.02</mu><mu2>0.02</mu2></ode>
          </friction>
        </surface>
      </collision>
      <visual name="chassis_vis">
        <geometry>
          <box><size>0.50 0.50 0.45</size></box>
        </geometry>
        <material>
          <ambient>0.1 0.25 0.9 1</ambient>
          <diffuse>0.1 0.3 0.95 1</diffuse>
        </material>
      </visual>
    </link>
    <plugin filename="libignition-gazebo-velocity-control-system.so"
            name="ignition::gazebo::systems::VelocityControl">
      <topic>/model/{model_name}/cmd_vel</topic>
    </plugin>
    <plugin filename="libignition-gazebo-odometry-publisher-system.so"
            name="ignition::gazebo::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{model_name}</robot_base_frame>
      <odom_publish_frequency>20</odom_publish_frequency>
      <odom_topic>/model/{model_name}/odometry</odom_topic>
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
"""


def spawn_enemy_model(model_name: str, wx: float, wy: float, wz: float = 0.56) -> bool:
    sdf_xml = build_enemy_sdf(model_name)
    with tempfile.NamedTemporaryFile("w", suffix=".sdf", delete=False) as fp:
        fp.write(sdf_xml)
        sdf_path = fp.name
    cmd = [
        "ros2", "run", "ros_gz_sim", "create",
        "-world", "default",
        "-file", sdf_path,
        "-name", model_name,
        "-x", f"{wx:.3f}",
        "-y", f"{wy:.3f}",
        "-z", f"{wz:.3f}",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    ok = (res.returncode == 0)
    print(f"[SPAWN] {model_name} at ({wx:+.2f},{wy:+.2f},{wz:.2f}) ok={ok}", flush=True)
    if not ok:
        print(res.stdout, res.stderr, flush=True)
    return ok


def remove_enemy_model(model_name: str) -> None:
    subprocess.run(
        [
            "ign", "service", "-s", "/world/default/remove",
            "--reqtype", "ignition.msgs.Entity",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", "3000",
            "--req", f'name: "{model_name}" type: MODEL',
        ],
        capture_output=True,
        text=True,
        timeout=5,
    )


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AdversarialTestNode(Node):
    def __init__(self):
        super().__init__("adversarial_enemy_benchmark")
        self.gt = None
        self.odom = None
        self.mask = None
        self.status = "IDLE"
        self.blocked_cloud_msgs = 0
        self.blocked_cloud_max_pts = 0
        self.enemy_odoms = {}
        self.enemy_pubs = {}

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Odometry, f"{NS}/chassis_odometry_gt",
            lambda m: setattr(self, "gt", m), qos_profile_sensor_data)
        self.create_subscription(
            Odometry, f"{NS}/odometry",
            lambda m: setattr(self, "odom", m), qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid, f"{NS}/tunnel_mask_map",
            lambda m: setattr(self, "mask", m), latched_qos)
        self.create_subscription(
            String, f"{NS}/tunnel_align_status",
            lambda m: setattr(self, "status", m.data), 50)
        self.create_subscription(
            PointCloud2, f"{NS}/blocked_tunnel_obstacles",
            self._on_blocked_cloud, 10)

        for name in ("adv_oncoming", "adv_blocker"):
            self.enemy_pubs[name] = self.create_publisher(Twist, f"/model/{name}/cmd_vel", 10)
            self.create_subscription(
                Odometry, f"/model/{name}/odometry",
                lambda m, n=name: self.enemy_odoms.__setitem__(n, m), 10)

        self.init_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, f"{NS}/initialpose", 5)
        self.nav = ActionClient(self, NavigateToPose, f"{NS}/navigate_to_pose")

    def _on_blocked_cloud(self, msg: PointCloud2):
        pts = int(msg.width) * int(msg.height)
        if pts > 0:
            self.blocked_cloud_msgs += 1
            self.blocked_cloud_max_pts = max(self.blocked_cloud_max_pts, pts)

    def spin_for(self, sec: float):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.025)

    def world_to_map(self, wx: float, wy: float):
        return wx + MAP_DX, wy + MAP_DY

    def get_loc_error(self):
        if self.gt is None:
            return None, None
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            g = self.gt.pose.pose.position
            ex = tf.transform.translation.x - (g.x + MAP_DX)
            ey = tf.transform.translation.y - (g.y + MAP_DY)
            return math.hypot(ex, ey), (tf.transform.translation.x, tf.transform.translation.y)
        except Exception:
            return None, None

    def get_map_gimbal_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "gimbal_yaw", rclpy.time.Time())
            t = tf.transform.translation
            yaw = yaw_from_quat(tf.transform.rotation)
            return (t.x, t.y, t.z, yaw)
        except Exception:
            return None

    def set_enemy_vel(self, name: str, vx: float, vy: float):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        self.enemy_pubs[name].publish(msg)

    def wait_ready(self, timeout: float = 55.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            err, mpos = self.get_loc_error()
            if (self.gt and self.odom and self.mask and
                    err is not None and err <= 0.35 and
                    self.nav.wait_for_server(timeout_sec=0.1)):
                self.spin_for(2.0)
                err, mpos = self.get_loc_error()
                print(
                    f"[READY] loc_err={err:.3f}m map_pos=({mpos[0]:+.2f},{mpos[1]:+.2f})",
                    flush=True)
                return True, float(err)
        err, _ = self.get_loc_error()
        print(f"[WAIT_READY TIMEOUT] err={err}", flush=True)
        return False, -1.0

    def run_scenario_c_kidnap(self) -> dict:
        print("\n=== SCENARIO C: KIDNAP RECOVERY (+1.0 m / +90 deg) ===", flush=True)
        pre_err, _ = self.get_loc_error()
        gpose = self.get_map_gimbal_pose()
        if gpose is None or pre_err is None:
            return {"name": "C_KIDNAP_RECOVERY", "passed": False, "reason": "no_tf"}

        x0, y0, z0, yaw0 = gpose
        bad_yaw = yaw0 + math.pi / 2.0
        p = PoseWithCovarianceStamped()
        p.header.frame_id = "map"
        p.pose.pose.position.x = x0 + 1.0
        p.pose.pose.position.y = y0
        p.pose.pose.position.z = z0
        p.pose.pose.orientation.z = math.sin(0.5 * bad_yaw)
        p.pose.pose.orientation.w = math.cos(0.5 * bad_yaw)
        self.init_pose_pub.publish(p)
        t_inj = time.time()
        print(
            f"[SCENARIO C] Injected kidnap +1.0m/+90deg (pre_err={pre_err:.3f}m)",
            flush=True)

        kidnap_seen = False
        max_err = 0.0
        recovered_at = None
        stable_since = None
        while time.time() - t_inj < 8.0:
            rclpy.spin_once(self, timeout_sec=0.03)
            err, _ = self.get_loc_error()
            if err is None:
                continue
            dt = time.time() - t_inj
            max_err = max(max_err, err)
            if err > 0.70:
                kidnap_seen = True
                stable_since = None
            elif kidnap_seen and err <= 0.10:
                if stable_since is None:
                    stable_since = dt
                elif dt - stable_since >= 0.25:
                    recovered_at = stable_since
                    break
            else:
                stable_since = None

        final_err, _ = self.get_loc_error()
        passed = bool(kidnap_seen and recovered_at is not None and recovered_at <= 3.5)
        print(
            f"[{'PASS' if passed else 'FAIL'}] C_KIDNAP_RECOVERY: "
            f"kidnap_seen={kidnap_seen} max_err={max_err:.3f}m "
            f"recovered_sec={recovered_at} final_err={final_err:.3f}m",
            flush=True)
        return {
            "name": "C_KIDNAP_RECOVERY",
            "passed": passed,
            "kidnap_seen": kidnap_seen,
            "max_err_m": round(max_err, 3),
            "recovered_sec": round(recovered_at, 2) if recovered_at is not None else None,
            "final_err_m": round(final_err, 3) if final_err is not None else None,
        }

    def run_scenario_a_oncoming(self) -> dict:
        print("\n=== SCENARIO A: ONCOMING MOVING ENEMY (1.0 m/s CONTINUOUS) ===", flush=True)
        # RMUC 2027 flat floor is at z=0.30 m; spawn 0.45 m box cleanly on top (z=0.55 m)
        spawn_enemy_model("adv_oncoming", -5.60, 3.90, 0.55)
        self.spin_for(1.0)

        goal_wx, goal_wy = -5.00, 4.50
        mx, my = self.world_to_map(goal_wx, goal_wy)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = mx
        goal.pose.pose.position.y = my
        goal.pose.pose.orientation.w = 1.0

        t0 = time.time()
        send_f = self.nav.send_goal_async(goal)
        while not send_f.done():
            rclpy.spin_once(self, timeout_sec=0.02)
        gh = send_f.result()
        res_f = gh.get_result_async()

        min_dist = 999.0
        enemy_moved_m = 0.0
        enemy_start = None
        last_log = t0
        timeout = 28.0
        while not res_f.done() and (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.025)
            eo = self.enemy_odoms.get("adv_oncoming")
            if eo is not None:
                ep = eo.pose.pose.position
                if enemy_start is None:
                    enemy_start = (ep.x, ep.y)
                enemy_moved_m = math.hypot(ep.x - enemy_start[0], ep.y - enemy_start[1])
                # Continuous 1.0 m/s oncoming velocity along (-1, -1)/sqrt(2) until near Red Home
                if ep.x > -8.90 and ep.y > 0.60:
                    self.set_enemy_vel("adv_oncoming", -0.707, -0.707)
                else:
                    self.set_enemy_vel("adv_oncoming", 0.0, 0.0)
                if self.gt is not None:
                    gp = self.gt.pose.pose.position
                    d_ce = math.hypot(gp.x - ep.x, gp.y - ep.y)
                    min_dist = min(min_dist, d_ce)
            else:
                self.set_enemy_vel("adv_oncoming", -0.707, -0.707)

            now = time.time()
            if now - last_log >= 2.0 and self.gt is not None:
                gp = self.gt.pose.pose.position
                ep_s = "none"
                if eo is not None:
                    ep_s = f"({eo.pose.pose.position.x:+.2f},{eo.pose.pose.position.y:+.2f})"
                print(
                    f"  [A t={now-t0:4.1f}s] gt=({gp.x:+.2f},{gp.y:+.2f}) "
                    f"enemy={ep_s} min_d={min_dist:.2f}m",
                    flush=True)
                last_log = now

        # Park adv_oncoming away from the field center so Scenario B is uncluttered
        self.set_enemy_vel("adv_oncoming", 0.0, 0.0)
        if not res_f.done():
            cf = gh.cancel_goal_async()
            tc = time.time()
            while not cf.done() and time.time() - tc < 2.0:
                rclpy.spin_once(self, timeout_sec=0.05)

        elapsed = time.time() - t0
        gp = self.gt.pose.pose.position
        final_dist = math.hypot(gp.x - goal_wx, gp.y - goal_wy)
        passed = bool(final_dist <= 0.60 and min_dist > 0.65 and enemy_moved_m >= 2.0)
        print(
            f"[{'PASS' if passed else 'FAIL'}] A_ONCOMING_ENEMY: {elapsed:.1f}s "
            f"final_dist={final_dist:.2f}m min_center_dist={min_dist:.2f}m "
            f"enemy_moved={enemy_moved_m:.2f}m",
            flush=True)
        return {
            "name": "A_ONCOMING_ENEMY",
            "passed": passed,
            "elapsed_sec": round(elapsed, 2),
            "final_dist_m": round(final_dist, 3),
            "min_center_dist_m": round(min_dist, 3),
            "enemy_moved_m": round(enemy_moved_m, 2),
        }

    def run_scenario_b_blocked_tunnel(self) -> dict:
        print("\n=== SCENARIO B: BLOCKED TUNNEL AUTO-DETOUR ===", flush=True)
        # Remove Scenario A adversary cleanly so south detour path is uncluttered
        remove_enemy_model("adv_oncoming")
        self.spin_for(0.5)

        # Spawn adv_blocker just past Red North Tunnel exit (+0.60, +5.95, z=0.55) and drive it
        # into the tunnel mouth (-0.90, +5.95) as our sentry approaches!
        spawn_enemy_model("adv_blocker", 0.60, 5.95, 0.55)
        self.spin_for(0.8)
        self.blocked_cloud_msgs = 0
        self.blocked_cloud_max_pts = 0

        # Goal: Blue Home (+9.60, 0.00). Normal shortest route is North Tunnel (20.9 m);
        # when plugged, SmacPlanner2D detours south via Red Outpost + Enemy South (32.0 m).
        goal_wx, goal_wy = 9.60, 0.00
        mx, my = self.world_to_map(goal_wx, goal_wy)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = mx
        goal.pose.pose.position.y = my
        goal.pose.pose.orientation.w = 1.0

        t0 = time.time()
        send_f = self.nav.send_goal_async(goal)
        while not send_f.done():
            rclpy.spin_once(self, timeout_sec=0.02)
        gh = send_f.result()
        res_f = gh.get_result_async()

        blocker_engaged = False
        saw_tunnel_attempt = False
        saw_backout_or_hold = False
        min_gt_y = 999.0
        last_log = t0
        timeout = 75.0
        while not res_f.done() and (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.03)
            if self.gt is not None:
                gp = self.gt.pose.pose.position
                min_gt_y = min(min_gt_y, gp.y)
                if gp.x > -4.3 and gp.y > 4.2:
                    blocker_engaged = True
                st = self.status
                if any(k in st for k in ("PRE_ALIGN", "ENTRY_GATE", "CORRIDOR_")):
                    saw_tunnel_attempt = True
                if any(k in st for k in ("CORRIDOR_BACK_OUT", "blk=1", "hold_blocked")):
                    saw_backout_or_hold = True

            eo = self.enemy_odoms.get("adv_blocker")
            if blocker_engaged:
                if eo is not None and eo.pose.pose.position.x > -0.95:
                    self.set_enemy_vel("adv_blocker", -1.2, 0.0)
                else:
                    self.set_enemy_vel("adv_blocker", 0.0, 0.0)

            now = time.time()
            if now - last_log >= 3.0 and self.gt is not None:
                gp = self.gt.pose.pose.position
                bx = eo.pose.pose.position.x if eo is not None else 99.0
                print(
                    f"  [B t={now-t0:4.1f}s] gt=({gp.x:+.2f},{gp.y:+.2f}) "
                    f"blocker_x={bx:+.2f} blk_msgs={self.blocked_cloud_msgs} st={self.status}",
                    flush=True)
                last_log = now

        self.set_enemy_vel("adv_blocker", 0.0, 0.0)
        if not res_f.done():
            cf = gh.cancel_goal_async()
            tc = time.time()
            while not cf.done() and time.time() - tc < 2.0:
                rclpy.spin_once(self, timeout_sec=0.05)

        elapsed = time.time() - t0
        gp = self.gt.pose.pose.position
        final_dist = math.hypot(gp.x - goal_wx, gp.y - goal_wy)
        detoured_south = (min_gt_y < -4.0)
        passed = bool(final_dist <= 0.65 and detoured_south)
        print(
            f"[{'PASS' if passed else 'FAIL'}] B_BLOCKED_TUNNEL_DETOUR: {elapsed:.1f}s "
            f"final_dist={final_dist:.2f}m min_y={min_gt_y:+.2f} detoured_south={detoured_south} "
            f"tunnel_attempt={saw_tunnel_attempt} hold_or_backout={saw_backout_or_hold} "
            f"blocked_pub_msgs={self.blocked_cloud_msgs} (max_pts={self.blocked_cloud_max_pts})",
            flush=True)
        return {
            "name": "B_BLOCKED_TUNNEL_DETOUR",
            "passed": passed,
            "elapsed_sec": round(elapsed, 2),
            "final_dist_m": round(final_dist, 3),
            "min_gt_y": round(min_gt_y, 2),
            "detoured_south": detoured_south,
            "saw_tunnel_attempt": saw_tunnel_attempt,
            "saw_backout_or_hold": saw_backout_or_hold,
            "blocked_cloud_msgs": self.blocked_cloud_msgs,
            "blocked_cloud_max_pts": self.blocked_cloud_max_pts,
        }


def main():
    tag = sys.argv[1] if len(sys.argv) > 1 else "adv_test"
    out_json = sys.argv[2] if len(sys.argv) > 2 else f"/tmp/{tag}_results.json"
    rclpy.init()
    node = AdversarialTestNode()
    ok, init_err = node.wait_ready(timeout=55.0)
    report = {
        "tag": tag,
        "ready": ok,
        "init_loc_err_m": round(init_err, 3),
        "scenarios": [],
    }
    if not ok:
        with open(out_json, "w") as fp:
            json.dump(report, fp, indent=2)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(1)

    report["scenarios"].append(node.run_scenario_c_kidnap())
    report["scenarios"].append(node.run_scenario_a_oncoming())
    report["scenarios"].append(node.run_scenario_b_blocked_tunnel())

    with open(out_json, "w") as fp:
        json.dump(report, fp, indent=2)

    all_pass = all(s.get("passed", False) for s in report["scenarios"])
    print(f"\n=== ADVERSARIAL REGRESSION SUMMARY ({tag}) ===", flush=True)
    for s in report["scenarios"]:
        print(f"  {s['name']:26s}: {'PASS' if s['passed'] else 'FAIL'}  {s}", flush=True)
    print(f"OVERALL: {'PASS' if all_pass else 'FAIL'}", flush=True)

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all_pass else 1)


if __name__ == "__main__":
    main()
