#!/usr/bin/env bash
set -eo pipefail

# Automated mapless SLAM (Mode A: slam:=True, no prior map, no static tunnel mask)
# regression test on RMUC 2027 with 3-metric voxel health + 2D map speckle audit.
# NOTE: Launches Ignition Gazebo GUI window and cleans up ROS/Gazebo processes + /dev/shm on exit.

REG_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd -- "$REG_DIR/../../.." && pwd)"

TAG="slam_reg"
OUT_DIR="${OUT_DIR:-$WS_ROOT/log/regression}"
ROUTE="left_tunnel"
USE_RVIZ="${USE_RVIZ:-False}"
HEADLESS="${HEADLESS:-True}"
USE_ISAM2="${USE_ISAM2:-False}"
ISAM2_PUBLISH_TF="${ISAM2_PUBLISH_TF:-False}"
ROBOT_MODEL="${ROBOT_MODEL:-new_sentry_robot}"
TUNNEL_MODE="${TUNNEL_MODE:-supervisor}"

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Run mapless SLAM + real-time tunnel traversal regression in Gazebo (RMUC 2027).

Options:
      --tag NAME       Output file prefix (default: $TAG)
      --route NAME     Test route: left_tunnel | outpost (default: $ROUTE)
      --out-dir DIR    Directory for logs, saved map, preview PNG, and JSON (default: $OUT_DIR)
      --isam2          Enable Phase 1 loop_closure_3d (GTSAM iSAM2) & export closed/open-loop PCDs
      --isam2-tf       Enable Stage 3 live slew-limited 2D map->odom TF & async 2D /map (implies --isam2)
      --tunnel-mode M  Tunnel backend: supervisor (default) or controller
      --rviz           Launch RViz during the test
  -h, --help           Show this help

Examples:
  bash tools/regression/run_slam_regression.sh
  bash tools/regression/run_slam_regression.sh --route outpost --tag slam_outpost
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tag)
      TAG="${2:?--tag requires a value}"
      shift 2
      ;;
    --route)
      ROUTE="${2:?--route requires a value}"
      shift 2
      ;;
    --out-dir)
      OUT_DIR="${2:?--out-dir requires a value}"
      shift 2
      ;;
    --isam2)
      USE_ISAM2="True"
      shift
      ;;
    --isam2-tf)
      USE_ISAM2="True"
      ISAM2_PUBLISH_TF="True"
      shift
      ;;
    --tunnel-mode)
      TUNNEL_MODE="${2:?--tunnel-mode requires a value}"
      shift 2
      ;;
    --rviz)
      USE_RVIZ="True"
      shift
      ;;
    --gui)
      HEADLESS="False"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

case "$ROUTE" in
  left_tunnel|outpost) ;;
  *)
    echo "ERROR: Unsupported route '$ROUTE' (expected 'left_tunnel' or 'outpost')" >&2
    exit 2
    ;;
esac

mkdir -p "$OUT_DIR"

set +u
source /opt/ros/humble/setup.bash
source "$WS_ROOT/install/setup.bash"
cd "$WS_ROOT"

GZ_PID=""
NAV_PID=""
cleanup() {
  set +e
  for pid in "$NAV_PID" "$GZ_PID"; do
    [[ -n "$pid" ]] && kill -TERM -"$pid" 2>/dev/null || true
  done
  sleep 2
  bash "$WS_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh" --include-sim --force >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}
trap cleanup EXIT INT TERM

bash "$WS_ROOT/tools/dev/maintenance/kill_ros2_leftovers.sh" --include-sim --force >/dev/null 2>&1 || true
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
sleep 1

echo "[$TAG] Launching Gazebo (rmuc_2027, $ROBOT_MODEL, route=$ROUTE, headless=$HEADLESS)..."
setsid ros2 launch rmu_gazebo_simulator bringup_sim.launch.py \
  world:=rmuc_2027 robot_model:="$ROBOT_MODEL" headless:="$HEADLESS" \
  > "$OUT_DIR/${TAG}_gz.log" 2>&1 &
GZ_PID=$!

for _ in $(seq 1 25); do
  if grep -q "OK creation of entity" "$OUT_DIR/${TAG}_gz.log" 2>/dev/null; then
    sleep 4
    break
  fi
  sleep 1
done

echo "[$TAG] Launching Nav2 SLAM Mode A (slam:=True, isam2=$USE_ISAM2, isam2_tf=$ISAM2_PUBLISH_TF, no prior map, no static mask)..."
slam_extra_args=()
if [[ "$USE_ISAM2" == "True" ]]; then
  slam_extra_args+=(
    use_isam2_loop_closure:=True
    isam2_publish_tf:="$ISAM2_PUBLISH_TF"
    isam2_output_pcd:="$OUT_DIR/${TAG}_isam2.pcd"
    isam2_open_loop_pcd:="$OUT_DIR/${TAG}_openloop.pcd"
    isam2_trajectory_dump:="$OUT_DIR/${TAG}_traj.csv"
  )
fi
setsid ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2027 robot_model:="$ROBOT_MODEL" slam:=True \
  use_voxel_clearance:=True use_tunnel_align:=True tunnel_mode:="$TUNNEL_MODE" use_rviz:="$USE_RVIZ" \
  auto_save_map:=False auto_save_pcd:=False \
  "${slam_extra_args[@]}" \
  > "$OUT_DIR/${TAG}_nav.log" 2>&1 &
NAV_PID=$!

for _ in $(seq 1 25); do
  if ros2 param set /red_standard_robot1/voxel_clearance log_classify_stats true >/dev/null 2>&1; then
    echo "[$TAG] log_classify_stats enabled"
    break
  fi
  sleep 1
done

python3 -u - "$OUT_DIR/${TAG}_results.json" "$OUT_DIR/${TAG}_map" "$TAG" "$ROUTE" <<'PY'
import json
import math
import subprocess
import sys
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import tf2_ros

NS = "/red_standard_robot1"
out_json, map_prefix, run_tag, route_name = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]

ROUTES = {
    "left_tunnel": [
        ("1_SLAM_TO_LEFT_TUNNEL",     -3.30, +5.95, 30.0, 0.75),
        ("2_SLAM_LEFT_TUNNEL_EAST",   +2.50, +5.95, 40.0, 0.65),
        ("3_SLAM_LEFT_TUNNEL_RETURN", -3.30, +5.95, 40.0, 0.75),
        ("4_SLAM_RETURN_TO_BASE",     -8.50, +0.50, 30.0, 0.75),
    ],
    "outpost": [
        ("1_SLAM_TO_OUTPOST_FRONT",   -4.70, -3.20, 30.0, 0.75),
        ("2_SLAM_OUTPOST_UP",         -4.70, -6.30, 40.0, 0.65),
        ("3_SLAM_OUTPOST_RETURN",     -4.70, -3.20, 40.0, 0.75),
        ("4_SLAM_RETURN_TO_BASE",     -8.50, +0.00, 30.0, 0.75),
    ],
}


class SlamRegNode(Node):
    def __init__(self):
        super().__init__("slam_regression_verify")
        self.gt = None
        self.odom = None
        self.map_msg = None
        self.fl_q = 1.234
        self.status = "IDLE"
        self.trace = []
        self.t0 = 0.0
        self.recording = False
        self.shift0 = None
        self.max_drift = 0.0
        self.map_msg_count = 0
        self.prev_m2o = None
        self.idle_m2o_max_dxy = 0.0
        self.idle_m2o_max_dyaw_deg = 0.0
        self.tunnel_m2o_max_dxy = 0.0
        self.tunnel_m2o_max_dyaw_deg = 0.0
        self.m2o_samples = 0
        self.tunnel_m2o_samples = 0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, f"{NS}/chassis_odometry_gt", lambda m: setattr(self, "gt", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, f"{NS}/odometry", lambda m: setattr(self, "odom", m), qos_profile_sensor_data)
        map_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, f"{NS}/map", self._on_map, map_qos)
        self.create_subscription(TFMessage, f"{NS}/tf", self._on_tf, 50)
        self.create_subscription(JointState, f"{NS}/joint_states", self._on_js, qos_profile_sensor_data)
        self.create_subscription(String, f"{NS}/tunnel_align_status", self._on_st, 50)
        self.nav = ActionClient(self, NavigateToPose, f"{NS}/navigate_to_pose")

    def _on_map(self, msg):
        self.map_msg = msg
        self.map_msg_count += 1

    def _on_tf(self, msg):
        for tr in msg.transforms:
            if tr.header.frame_id == "map" and tr.child_frame_id == "odom":
                t = tr.transform.translation
                q = tr.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                cur = (t.x, t.y, yaw)
                self.m2o_samples += 1
                if self.prev_m2o is not None:
                    dxy = math.hypot(cur[0] - self.prev_m2o[0], cur[1] - self.prev_m2o[1])
                    dy = abs(math.atan2(math.sin(cur[2] - self.prev_m2o[2]), math.cos(cur[2] - self.prev_m2o[2]))) * 180.0 / math.pi
                    in_tunnel = bool(self.status) and not self.status.startswith("IDLE")
                    if in_tunnel:
                        self.tunnel_m2o_samples += 1
                        self.tunnel_m2o_max_dxy = max(self.tunnel_m2o_max_dxy, dxy)
                        self.tunnel_m2o_max_dyaw_deg = max(self.tunnel_m2o_max_dyaw_deg, dy)
                    else:
                        self.idle_m2o_max_dxy = max(self.idle_m2o_max_dxy, dxy)
                        self.idle_m2o_max_dyaw_deg = max(self.idle_m2o_max_dyaw_deg, dy)
                self.prev_m2o = cur

    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            if n == "fl_lift_joint":
                self.fl_q = p

    def _on_st(self, msg):
        s = msg.data
        tag = s.split()[0] if s else ""
        if self.recording and tag and (not self.trace or self.trace[-1][1] != tag):
            self.trace.append((round(time.time() - self.t0, 1), tag, round(self.fl_q, 2)))
        self.status = s

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.03)

    def current_drift(self):
        if not self.gt or not self.odom or not self.shift0:
            return 0.0
        g = self.gt.pose.pose.position
        o = self.odom.pose.pose.position
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            mx, my = tf.transform.translation.x, tf.transform.translation.y
        except Exception:
            mx, my = o.x, o.y
        d = math.hypot((g.x - mx) - self.shift0[0], (g.y - my) - self.shift0[1])
        if d > self.max_drift:
            self.max_drift = d
        return d

    def wait_ready(self, timeout=50.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.gt and self.odom and self.map_msg and self.nav.wait_for_server(timeout_sec=0.1):
                self.spin_for(2.0)
                g = self.gt.pose.pose.position
                o = self.odom.pose.pose.position
                try:
                    tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
                    mx, my = tf.transform.translation.x, tf.transform.translation.y
                except Exception:
                    mx, my = o.x, o.y
                self.shift0 = (g.x - mx, g.y - my)
                map_pubs = [p.node_name for p in self.get_publishers_info_by_topic(f"{NS}/map")]
                static_tf_pubs = [p.node_name for p in self.get_publishers_info_by_topic(f"{NS}/tf_static")]
                print(
                    f"[READY] gt0=({g.x:+.2f},{g.y:+.2f}) map0=({mx:+.2f},{my:+.2f}) "
                    f"shift0=({self.shift0[0]:+.2f},{self.shift0[1]:+.2f}) "
                    f"map={self.map_msg.info.width}x{self.map_msg.info.height} "
                    f"map_pubs={map_pubs} static_tf_pubs={static_tf_pubs}",
                    flush=True,
                )
                return True
        print("[WAIT_READY TIMEOUT]", flush=True)
        return False

    def go(self, name, wx, wy, timeout=40.0, tol=0.65):
        g = self.gt.pose.pose.position
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            mx, my = tf.transform.translation.x, tf.transform.translation.y
        except Exception:
            mx, my = self.odom.pose.pose.position.x, self.odom.pose.pose.position.y
        dx_cur, dy_cur = g.x - mx, g.y - my
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = wx - dx_cur
        goal.pose.pose.position.y = wy - dy_cur
        goal.pose.pose.orientation.w = 1.0

        self.trace = []
        self.t0 = time.time()
        self.recording = True
        gh = None
        for _ in range(3):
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
        last_log = self.t0
        leg_max_drift = 0.0
        while not rf.done() and (time.time() - self.t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.03)
            now = time.time()
            dr = self.current_drift()
            leg_max_drift = max(leg_max_drift, dr)
            if now - last_log >= 3.0:
                gp = self.gt.pose.pose.position
                dist = math.hypot(gp.x - wx, gp.y - wy)
                print(
                    f"  [{name} t={now - self.t0:4.1f}s] gt=({gp.x:+.2f},{gp.y:+.2f}) "
                    f"dist={dist:.2f}m drift={dr:.2f}m q={self.fl_q:.2f} st={self.status}",
                    flush=True,
                )
                last_log = now
        if not rf.done():
            cf = gh.cancel_goal_async()
            tc = time.time()
            while not cf.done() and (time.time() - tc) < 2.0:
                rclpy.spin_once(self, timeout_sec=0.03)
        self.recording = False
        elapsed = round(time.time() - self.t0, 1)
        gp = self.gt.pose.pose.position
        dist = round(math.hypot(gp.x - wx, gp.y - wy), 2)
        passed = dist <= tol
        non_idle = [t for t in self.trace if t[1] != "IDLE"]
        print(
            f"[{'PASS' if passed else 'FAIL'}] {name}: {elapsed}s gt=({gp.x:+.2f},{gp.y:+.2f}) "
            f"dist={dist:.2f}m max_drift={leg_max_drift:.2f}m triggers={len(non_idle)} states={non_idle}",
            flush=True,
        )
        self.spin_for(0.8)
        return {
            "name": name,
            "passed": passed,
            "elapsed_sec": elapsed,
            "final_gt": [round(gp.x, 2), round(gp.y, 2)],
            "final_dist_m": dist,
            "max_drift_m": round(leg_max_drift, 3),
            "states": non_idle,
        }


rclpy.init(args=["--ros-args", "-r", f"/tf:={NS}/tf", "-r", f"/tf_static:={NS}/tf_static"])
node = SlamRegNode()
if not node.wait_ready():
    sys.exit(2)

report = {
    "tag": run_tag,
    "route": route_name,
    "shift0": [round(node.shift0[0], 3), round(node.shift0[1], 3)],
    "map_publishers": sorted({p.node_name for p in node.get_publishers_info_by_topic(f"{NS}/map")}),
    "tf_static_publishers": sorted({p.node_name for p in node.get_publishers_info_by_topic(f"{NS}/tf_static")}),
    "legs": [],
}
for name, wx, wy, to, tol in ROUTES[route_name]:
    report["legs"].append(node.go(name, wx, wy, timeout=to, tol=tol))

node.spin_for(1.0)
print(f"[SAVE_MAP] Saving SLAM 2D map to {map_prefix}...", flush=True)
r = subprocess.run(
    [
        "ros2", "run", "nav2_map_server", "map_saver_cli",
        "-t", f"{NS}/map", "-f", map_prefix,
        "--ros-args", "-p", "save_map_timeout:=10.0",
    ],
    capture_output=True,
    text=True,
)
print(f"[SAVE_MAP] rc={r.returncode} {r.stdout.strip()} {r.stderr.strip()}", flush=True)
report["map_saved"] = (r.returncode == 0)
report["map_msg_count"] = node.map_msg_count
report["final_drift_m"] = round(node.current_drift(), 3)
report["max_drift_m"] = round(node.max_drift, 3)
report["m2o_tf_audit"] = {
    "samples": node.m2o_samples,
    "tunnel_samples": node.tunnel_m2o_samples,
    "idle_max_dxy_m": round(node.idle_m2o_max_dxy, 4),
    "idle_max_dyaw_deg": round(node.idle_m2o_max_dyaw_deg, 3),
    "tunnel_max_dxy_m": round(node.tunnel_m2o_max_dxy, 4),
    "tunnel_max_dyaw_deg": round(node.tunnel_m2o_max_dyaw_deg, 3),
}

with open(out_json, "w", encoding="utf-8") as f:
    json.dump(report, f, indent=2)

print("\n=== SLAM REGRESSION SUMMARY ===", flush=True)
for leg in report["legs"]:
    print(
        f"  {leg['name']:26s}: {'PASS' if leg['passed'] else 'FAIL'} "
        f"{leg.get('elapsed_sec', 0):5.1f}s dist={leg.get('final_dist_m', -1):.2f}m "
        f"drift={leg.get('max_drift_m', -1):.2f}m",
        flush=True,
    )
passed_cnt = sum(1 for l in report["legs"] if l["passed"])
print(
    f"  TOTAL PASS: {passed_cnt}/{len(report['legs'])} | "
    f"max_drift={report['max_drift_m']:.3f}m final_drift={report['final_drift_m']:.3f}m",
    flush=True,
)

node.destroy_node()
rclpy.shutdown()
PY

if [[ "$USE_ISAM2" == "True" ]]; then
  echo "[$TAG] Calling /red_standard_robot1/loop_closure_3d/save_optimized_pcd..."
  timeout 25s ros2 service call /red_standard_robot1/loop_closure_3d/save_optimized_pcd \
    std_srvs/srv/Trigger "{}" || echo "[$TAG] WARN: save_optimized_pcd call failed"
fi

echo "=== VOXEL HEALTH + SLAM 2D MAP AUDIT ==="
python3 "$REG_DIR/voxel_health_audit.py" \
  --log "$OUT_DIR/${TAG}_nav.log" \
  --json "$OUT_DIR/${TAG}_results.json" \
  --map-prefix "$OUT_DIR/${TAG}_map" \
  --tag "$TAG" \
  --profile slam_spin \
  --show-locks
