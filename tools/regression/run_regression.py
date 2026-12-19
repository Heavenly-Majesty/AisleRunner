#!/usr/bin/env python3
"""Automated multi-map, dynamic-scenario regression suite for AMR v3.0 stack."""

import argparse
from dataclasses import asdict, dataclass, field
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from amr_fleet_msgs.action import ExecuteDelivery
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


WS_ROOT = Path("/root/amr_ws")
REG_ROOT = Path(__file__).resolve().parent
MAPS_DIR = REG_ROOT / "maps"
REPORTS_DIR = REG_ROOT / "reports"

# Matches delivery_amr.urdf.xacro: chassis_length=0.50, wheel_separation=0.38 + wheel_width=0.04 = 0.42
ROBOT_LENGTH = 0.50
ROBOT_WIDTH = 0.42


# ---------- Exact 2D OBB Geometry & World Parser ----------

@dataclass
class OBB:
    name: str
    x: float
    y: float
    sx: float
    sy: float
    yaw: float = 0.0


def _parse_pose(text: Optional[str]) -> Tuple[float, float, float]:
    if not text:
        return (0.0, 0.0, 0.0)
    vals = [float(v) for v in text.strip().split()]
    if len(vals) >= 6:
        return vals[0], vals[1], vals[5]
    if len(vals) >= 2:
        return vals[0], vals[1], 0.0
    return (0.0, 0.0, 0.0)


def _compose_pose(p1: Tuple[float, float, float], p2: Tuple[float, float, float]) -> Tuple[float, float, float]:
    c, s = math.cos(p1[2]), math.sin(p1[2])
    return (
        p1[0] + c * p2[0] - s * p2[1],
        p1[1] + s * p2[0] + c * p2[1],
        p1[2] + p2[2],
    )


def parse_world_boxes(world_path: Path) -> List[OBB]:
    tree = ET.parse(str(world_path))
    root = tree.getroot()
    world_el = root.find("world") if root.tag == "sdf" else root
    boxes: List[OBB] = []
    if world_el is None:
        return boxes
    for model in world_el.findall("model"):
        static_el = model.find("static")
        if static_el is None or static_el.text.strip().lower() not in ("true", "1"):
            continue
        m_name = model.attrib.get("name", "model")
        m_pose = _parse_pose(model.findtext("pose"))
        for link in model.findall("link"):
            l_name = link.attrib.get("name", "link")
            l_pose = _compose_pose(m_pose, _parse_pose(link.findtext("pose")))
            for col in link.findall("collision"):
                box_el = col.find("./geometry/box/size")
                if box_el is None or not box_el.text:
                    continue
                dims = [float(v) for v in box_el.text.strip().split()]
                if len(dims) < 2:
                    continue
                c_pose = _compose_pose(l_pose, _parse_pose(col.findtext("pose")))
                boxes.append(OBB(f"{m_name}/{l_name}", c_pose[0], c_pose[1], dims[0], dims[1], c_pose[2]))
    return boxes


def _obb_corners(b: OBB) -> List[Tuple[float, float]]:
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    hx, hy = b.sx / 2.0, b.sy / 2.0
    local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    return [(b.x + c * lx - s * ly, b.y + s * lx + c * ly) for lx, ly in local]


def _sat_overlap(ca: List[Tuple[float, float]], cb: List[Tuple[float, float]]) -> bool:
    for poly in (ca, cb):
        for i in range(2):
            p1, p2 = poly[i], poly[i + 1]
            ax, ay = -(p2[1] - p1[1]), (p2[0] - p1[0])
            norm = math.hypot(ax, ay)
            if norm < 1e-12:
                continue
            ax /= norm
            ay /= norm
            pa = [p[0] * ax + p[1] * ay for p in ca]
            pb = [p[0] * ax + p[1] * ay for p in cb]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def _point_to_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    len_sq = dx * dx + dy * dy
    if len_sq < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / len_sq))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def obb_distance(a: OBB, b: OBB) -> float:
    ca, cb = _obb_corners(a), _obb_corners(b)
    if _sat_overlap(ca, cb):
        return 0.0
    best = float("inf")
    for p in ca:
        for i in range(4):
            q1, q2 = cb[i], cb[(i + 1) % 4]
            d = _point_to_seg_dist(p[0], p[1], q1[0], q1[1], q2[0], q2[1])
            if d < best:
                best = d
    for p in cb:
        for i in range(4):
            q1, q2 = ca[i], ca[(i + 1) % 4]
            d = _point_to_seg_dist(p[0], p[1], q1[0], q1[1], q2[0], q2[1])
            if d < best:
                best = d
    return best


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a: float, b: float) -> float:
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


def make_box_sdf(name: str, sx: float, sy: float, sz: float) -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>
      <visual name="v">
        <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        <material><ambient>0.85 0.25 0.15 1</ambient><diffuse>0.85 0.25 0.15 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""


# ---------- ROS 2 Monitor & Action Harness ----------

@dataclass
class CaseResult:
    suite: str
    case: str
    passed: bool
    status: str
    elapsed_sec: float
    collisions: int
    min_clearance_m: float
    closest_obstacle: str
    pose_source: str
    bt_states: List[str] = field(default_factory=list)
    safety_states: List[str] = field(default_factory=list)
    notes: str = ""


class RegressionNode(Node):
    def __init__(self, suf="h") -> None:
        super().__init__(f"amr_regression_{suf}")
        self._lock = threading.Lock()
        self.clock_ticks = 0
        self.scan_ok = False
        self.odom_pose: Optional[Tuple[float, float, float]] = None
        self.odom_vel: Tuple[float, float] = (0.0, 0.0)
        self.cmd_vel: Tuple[float, float] = (0.0, 0.0)
        self.model_pose: Optional[Tuple[float, float, float]] = None
        self.gz_pose: Optional[Tuple[float, float, float]] = None
        self.gz_fail_count = 0
        self.bt_state = ""
        self.safety_state = ""
        self.bt_h, self.sf_h = [], []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        best_effort = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self._on_clock, best_effort)
        self.create_subscription(LaserScan, "/scan", self._on_scan, best_effort)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(String, "/bt/state", self._on_bt_state, 10)
        self.create_subscription(String, "/safety_guard/state", self._on_safety_state, 10)
        self.create_subscription(ModelStates, "/gazebo/model_states", self._on_model_states, 5)
        self.create_subscription(ModelStates, "/model_states", self._on_model_states, 5)

        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.spawn_cli = self.create_client(SpawnEntity, "/spawn_entity")
        self.delete_cli = self.create_client(DeleteEntity, "/delete_entity")

        self._stop_gz = threading.Event()
        self._gz_thread: Optional[threading.Thread] = None

    def start_gz_poller(self) -> None:
        if self._gz_thread is not None and self._gz_thread.is_alive():
            return
        self._stop_gz.clear()
        self._gz_thread = threading.Thread(target=self._poll_gz_pose, daemon=True)
        self._gz_thread.start()

    def stop_gz_poller(self) -> None:
        self._stop_gz.set()
        if self._gz_thread is not None:
            self._gz_thread.join(timeout=2.0)

    def _poll_gz_pose(self) -> None:
        while not self._stop_gz.is_set():
            with self._lock:
                have_topic = self.model_pose is not None
                too_many_fails = self.gz_fail_count >= 5
            if have_topic or too_many_fails:
                time.sleep(0.5)
                continue
            try:
                out = subprocess.check_output(
                    ["gz", "model", "-m", "delivery_amr", "-p"],
                    stderr=subprocess.DEVNULL,
                    timeout=1.5,
                    text=True,
                )
                for line in reversed(out.strip().splitlines()):
                    parts = line.strip().split()
                    if len(parts) == 6:
                        vals = [float(v) for v in parts]
                        with self._lock:
                            self.gz_pose = (vals[0], vals[1], vals[5])
                            self.gz_fail_count = 0
                        break
            except Exception:
                with self._lock:
                    self.gz_fail_count += 1
            time.sleep(0.25)

    def _on_clock(self, _: Clock) -> None:
        with self._lock:
            self.clock_ticks += 1

    def _on_scan(self, _: LaserScan) -> None:
        with self._lock:
            self.scan_ok = True

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        t = msg.twist.twist
        with self._lock:
            self.odom_pose = (p.x, p.y, yaw_from_quat(q))
            self.odom_vel = (t.linear.x, t.angular.z)

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            self.cmd_vel = (msg.linear.x, msg.angular.z)

    def _on_bt_state(self, msg: String) -> None:
        with self._lock:
            self.bt_state = msg.data
            if msg.data and (not self.bt_h or self.bt_h[-1] != msg.data): self.bt_h.append(msg.data)

    def _on_safety_state(self, msg: String) -> None:
        with self._lock:
            self.safety_state = msg.data
            if msg.data and (not self.sf_h or self.sf_h[-1] != msg.data): self.sf_h.append(msg.data)

    def _on_model_states(self, msg: ModelStates) -> None:
        if "delivery_amr" in msg.name:
            idx = msg.name.index("delivery_amr")
            p = msg.pose[idx].position
            q = msg.pose[idx].orientation
            with self._lock:
                self.model_pose = (p.x, p.y, yaw_from_quat(q))

    def get_map_tf_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            return (t.x, t.y, yaw_from_quat(q))
        except Exception:
            return None

    def get_truth_pose(self) -> Tuple[Optional[Tuple[float, float, float]], str]:
        with self._lock:
            if self.model_pose is not None:
                return self.model_pose, "model_states"
            if self.gz_pose is not None:
                return self.gz_pose, "gz_model"
        tfp = self.get_map_tf_pose()
        if tfp is not None:
            return tfp, "tf_map"
        return None, "none"

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.05
        self.initpose_pub.publish(msg)

    def discover_action_name(self) -> Optional[str]:
        target_type = "amr_fleet_msgs/action/ExecuteDelivery_SendGoal"
        for srv_name, srv_types in self.get_service_names_and_types():
            if target_type in srv_types and srv_name.endswith("/_action/send_goal"):
                return srv_name[: -len("/_action/send_goal")]
        return None

    def make_pose_stamped(self, x: float, y: float, yaw: float = 0.0) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = "map"
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        return ps

    def spawn_box(self, name: str, x: float, y: float, sx: float, sy: float, sz: float = 0.80) -> bool:
        if not self.spawn_cli.wait_for_service(timeout_sec=5.0):
            return False
        req = SpawnEntity.Request()
        req.name = name
        req.xml = make_box_sdf(name, sx, sy, sz)
        req.reference_frame = "world"
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.position.z = float(sz / 2.0)
        req.initial_pose.orientation.w = 1.0
        fut = self.spawn_cli.call_async(req)
        deadline = time.monotonic() + 8.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not fut.done() or fut.result() is None:
            return False
        return bool(fut.result().success)

    def delete_entity(self, name: str) -> bool:
        if not self.delete_cli.wait_for_service(timeout_sec=3.0):
            return False
        req = DeleteEntity.Request()
        req.name = name
        fut = self.delete_cli.call_async(req)
        deadline = time.monotonic() + 6.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not fut.done() or fut.result() is None:
            return False
        return bool(fut.result().success)


# ---------- Stack Lifecycle ----------

def start_process(cmd: List[str], log_path: Path) -> subprocess.Popen:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_file = open(log_path, "w", encoding="utf-8")
    return subprocess.Popen(
        cmd,
        stdout=log_file,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        env=os.environ.copy(),
    )


def kill_process_group(proc: Optional[subprocess.Popen]) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGINT)
        for _ in range(25):
            if proc.poll() is not None:
                return
            time.sleep(0.2)
        os.killpg(pgid, signal.SIGTERM)
        for _ in range(15):
            if proc.poll() is not None:
                return
            time.sleep(0.2)
        os.killpg(pgid, signal.SIGKILL)
        proc.wait(timeout=3.0)
    except ProcessLookupError:
        pass
    except Exception:
        pass


def status_to_str(status: int) -> str:
    return {
        GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
        GoalStatus.STATUS_CANCELED: "CANCELED",
        GoalStatus.STATUS_ABORTED: "ABORTED",
        GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
    }.get(status, f"STATUS_{status}")


class CollisionTracker:
    def __init__(self, static_boxes: List[OBB]) -> None:
        self.static_boxes = list(static_boxes)
        self.dynamic_boxes: Dict[str, OBB] = {}
        self.collisions = 0
        self.min_clearance = float("inf")
        self.closest = "none"
        self.pose_source = "none"
        self.bt_states: List[str] = []
        self.safety_states: List[str] = []
        self._in_collision = False

    def sample(self, node: RegressionNode) -> Tuple[Optional[Tuple[float, float, float]], float]:
        pose, src = node.get_truth_pose()
        if src != "none":
            self.pose_source = src
        with node._lock:
            bt = node.bt_state
            sf = node.safety_state
        if bt and (not self.bt_states or self.bt_states[-1] != bt):
            self.bt_states.append(bt)
        if sf and (not self.safety_states or self.safety_states[-1] != sf):
            self.safety_states.append(sf)
        if pose is None:
            return None, float("inf")
        robot = OBB("delivery_amr", pose[0], pose[1], ROBOT_LENGTH, ROBOT_WIDTH, pose[2])
        min_d = float("inf")
        closest_name = "none"
        for obs in self.static_boxes + list(self.dynamic_boxes.values()):
            d = obb_distance(robot, obs)
            if d < min_d:
                min_d = d
                closest_name = obs.name
        if min_d < self.min_clearance:
            self.min_clearance = min_d
            self.closest = closest_name
        if min_d <= 0.0:
            if not self._in_collision:
                self.collisions += 1
                self._in_collision = True
        else:
            self._in_collision = False
        return pose, min_d


def wait_for_stack_ready(
    node: RegressionNode,
    spawn_xy_yaw: Tuple[float, float, float],
    timeout_sec: float = 55.0,
) -> ActionClient:
    sx, sy, syaw = spawn_xy_yaw
    deadline = time.monotonic() + timeout_sec
    last_init_pub = 0.0
    action_name: Optional[str] = None
    while time.monotonic() < deadline:
        now = time.monotonic()
        with node._lock:
            ready_sensors = node.clock_ticks >= 5 and node.scan_ok and node.odom_pose is not None
        if ready_sensors and now - last_init_pub >= 1.0:
            node.publish_initial_pose(sx, sy, syaw)
            last_init_pub = now
        if action_name is None:
            action_name = node.discover_action_name()
        tfp = node.get_map_tf_pose()
        tf_ok = tfp is not None and math.hypot(tfp[0] - sx, tfp[1] - sy) < 0.8
        if ready_sensors and tf_ok and action_name is not None:
            client = ActionClient(node, ExecuteDelivery, action_name)
            if client.wait_for_server(timeout_sec=5.0):
                print(f"[ready] action={action_name} tf=({tfp[0]:.2f},{tfp[1]:.2f})")
                return client
        time.sleep(0.25)
    raise RuntimeError("Timed out waiting for sim/nav/AMCL/task_dispatcher readiness")


# ---------- Generic Delivery Case Runner ----------

def run_delivery_case(
    suite: str,
    case: str,
    node: RegressionNode,
    client: ActionClient,
    static_boxes: List[OBB],
    pickup: Tuple[float, float],
    dropoff: Tuple[float, float],
    dwell_sec: float = 0.5,
    loops: int = 1,
    timeout_sec: float = 120.0,
    hook=None,
) -> CaseResult:
    print(f"  [START] {case} {pickup}->{dropoff}", flush=True)
    with node._lock:
        node.bt_h = [node.bt_state] if node.bt_state else []
        node.sf_h = [node.safety_state] if node.safety_state else []
    tracker = CollisionTracker(static_boxes)
    goal = ExecuteDelivery.Goal()
    goal.pickup_pose = node.make_pose_stamped(pickup[0], pickup[1], 0.0)
    goal.dropoff_pose = node.make_pose_stamped(dropoff[0], dropoff[1], 0.0)
    goal.dwell_sec = float(dwell_sec)
    goal.loop_count = int(loops)

    fb_state = {"phase": "", "dist": float("inf")}

    def on_feedback(fb_msg) -> None:
        fb_state["phase"] = fb_msg.feedback.phase
        fb_state["dist"] = fb_msg.feedback.dist_to_target

    t0 = time.monotonic()
    send_fut = client.send_goal_async(goal, feedback_callback=on_feedback)
    while not send_fut.done() and time.monotonic() - t0 < 10.0:
        time.sleep(0.05)
    if not send_fut.done() or send_fut.result() is None or not send_fut.result().accepted:
        return CaseResult(suite, case, False, "REJECTED", time.monotonic() - t0, 0, float("inf"), "none", "none", notes="Goal rejected")

    goal_handle = send_fut.result()
    res_fut = goal_handle.get_result_async()
    hook_state = {"notes": "", "ok": True, "done": False}

    try:
        while not res_fut.done() and time.monotonic() - t0 < timeout_sec:
            pose, _ = tracker.sample(node)
            if hook is not None:
                stop_now = hook(node, goal_handle, tracker, fb_state, pose, time.monotonic() - t0, hook_state)
                if stop_now:
                    break
            time.sleep(0.1)

        elapsed = time.monotonic() - t0
        if not res_fut.done() and not hook_state["done"]:
            goal_handle.cancel_goal_async()
            deadline = time.monotonic() + 5.0
            while not res_fut.done() and time.monotonic() < deadline:
                time.sleep(0.1)
            return CaseResult(
                suite, case, False, "TIMEOUT", round(elapsed, 2),
                tracker.collisions, round(tracker.min_clearance, 3), tracker.closest,
                tracker.pose_source, list(node.bt_h), list(node.sf_h),
                notes=hook_state["notes"] or f"phase={fb_state['phase']}",
            )

        res_wrap = res_fut.result()
        status_str = status_to_str(res_wrap.status) if res_wrap else "NO_RESULT"
        passed = (
            res_wrap is not None
            and res_wrap.status == GoalStatus.STATUS_SUCCEEDED
            and res_wrap.result.completed_loops == loops
            and tracker.collisions == 0
            and hook_state["ok"]
        )
        if case == "w12_cancel_inflight" and res_wrap is not None and res_wrap.status == GoalStatus.STATUS_CANCELED:
            t_end = time.monotonic() + 1.5
            while time.monotonic() < t_end:
                tracker.sample(node); time.sleep(0.1)
            with node._lock:
                lin, ang = node.odom_vel
                cl, ca = node.cmd_vel
            ok_s = abs(lin) < 0.06 and abs(ang) < 0.12 and abs(cl) < 0.05 and abs(ca) < 0.10
            hook_state["notes"] = "settled=%s odom=(%.3f,%.3f) cmd=(%.3f,%.3f)" % (ok_s, lin, ang, cl, ca)
            passed = tracker.collisions == 0 and ok_s
        elif hook_state["done"]:
            passed = tracker.collisions == 0 and hook_state["ok"]
        notes = hook_state["notes"]
        if res_wrap and res_wrap.result.message:
            notes = f"{notes} | msg={res_wrap.result.message}".strip(" |")
        print(f"  [{'PASS' if passed else 'FAIL'}] {case:32s} status={status_str:9s} t={elapsed:6.1f}s col={tracker.collisions} clr={tracker.min_clearance:5.3f}m ({tracker.closest}) {notes}", flush=True)
        return CaseResult(
            suite, case, passed, status_str, round(elapsed, 2),
            tracker.collisions, round(tracker.min_clearance, 3), tracker.closest,
            tracker.pose_source, list(node.bt_h), list(node.sf_h), notes=notes,
        )
    finally:
        for dyn_name in list(tracker.dynamic_boxes.keys()):
            node.delete_entity(dyn_name)
            tracker.dynamic_boxes.pop(dyn_name, None)


# ---------- Suite Definitions ----------

def run_warehouse_12x10(node: RegressionNode, client: ActionClient, static_boxes: List[OBB]) -> List[CaseResult]:
    results: List[CaseResult] = []
    suite = "warehouse_12x10"

    # 1. Baseline main aisle round-trip
    results.append(run_delivery_case(
        suite, "w12_baseline_aisle", node, client, static_boxes,
        pickup=(-2.0, -0.5), dropoff=(3.5, -0.5), dwell_sec=0.5, loops=1, timeout_sec=110.0,
    ))

    # 2. Cross-aisle through 2.2m north rack gap
    results.append(run_delivery_case(
        suite, "w12_cross_aisle", node, client, static_boxes,
        pickup=(3.5, -0.5), dropoff=(-0.9, 3.2), dwell_sec=0.5, loops=1, timeout_sec=120.0,
    ))

    # 3. Cancel in-flight & confirm robot settles cleanly
    cancel_ctx = {"start_pose": None, "cancel_sent": False, "cancel_ts": 0.0}

    def cancel_hook(n, gh, tr, fb, pose, _elapsed, hs):
        if pose is None or hs["done"]:
            return False
        if cancel_ctx["start_pose"] is None:
            cancel_ctx["start_pose"] = pose
            return False
        moved = math.hypot(pose[0] - cancel_ctx["start_pose"][0], pose[1] - cancel_ctx["start_pose"][1])
        if not cancel_ctx["cancel_sent"] and moved >= 0.60:
            cancel_ctx["cancel_sent"] = True
            cancel_ctx["cancel_ts"] = time.monotonic()
            gh.cancel_goal_async()
        elif cancel_ctx["cancel_sent"] and time.monotonic() - cancel_ctx["cancel_ts"] > 1.5:
            with n._lock:
                lin, ang = n.odom_vel
                clin, cang = n.cmd_vel
            stopped = abs(lin) < 0.06 and abs(ang) < 0.12 and abs(clin) < 0.05 and abs(cang) < 0.10
            hs["ok"] = stopped
            hs["notes"] = f"moved={moved:.2f}m odom_v=({lin:.3f},{ang:.3f}) cmd_v=({clin:.3f},{cang:.3f})"
            hs["done"] = True
            return True
        return False

    c_res = run_delivery_case(
        suite, "w12_cancel_inflight", node, client, static_boxes,
        pickup=(3.5, -0.5), dropoff=(-2.0, -0.5), dwell_sec=0.5, loops=1, timeout_sec=60.0, hook=cancel_hook,
    )
    if c_res.status != "CANCELED":
        c_res.passed = False
        c_res.notes = f"expected CANCELED got {c_res.status} | {c_res.notes}"
    results.append(c_res)

    # 4. Dynamic full-aisle barrier -> AEB / halt with zero collision -> remove & recover
    bar_ctx = {"spawned": False, "removed": False, "spawn_ts": 0.0, "min_v": 99.0, "safety_hit": False, "min_d_bar": 99.0}

    def barrier_hook(n, _gh, tr, fb, pose, _elapsed, hs):
        if pose is None:
            return False
        rx, ry, ryaw = pose
        with n._lock:
            lin = abs(n.odom_vel[0])
            sf_low = n.safety_state.lower()
            bt_low = n.bt_state.lower()
        if (
            not bar_ctx["spawned"]
            and fb["phase"] == "TO_DROPOFF"
            and -1.2 <= rx <= 1.2
            and -1.0 <= ry <= 0.8
            and abs(ryaw) < 0.35
            and lin > 0.10
        ):
            bx = rx + 1.65
            by = -0.10
            sx, sy = 0.30, 2.85  # spans y in [-1.525, 1.325], seals 3.0 m main aisle
            if n.spawn_box("dyn_barrier", bx, by, sx, sy, 0.80):
                tr.dynamic_boxes["dyn_barrier"] = OBB("dyn_barrier", bx, by, sx, sy, 0.0)
                bar_ctx["spawned"] = True
                bar_ctx["spawn_ts"] = time.monotonic()
            else:
                hs["ok"] = False
                hs["notes"] = "spawn_entity dyn_barrier failed"
        elif bar_ctx["spawned"] and not bar_ctx["removed"]:
            bar_ctx["min_v"] = min(bar_ctx["min_v"], lin)
            if any(k in sf_low or k in bt_low for k in ("stop", "aeb", "brake", "halt", "block", "emerg")):
                bar_ctx["safety_hit"] = True
            b_obb = tr.dynamic_boxes.get("dyn_barrier")
            if b_obb is not None:
                d = obb_distance(OBB("r", rx, ry, ROBOT_LENGTH, ROBOT_WIDTH, ryaw), b_obb)
                bar_ctx["min_d_bar"] = min(bar_ctx["min_d_bar"], d)
            if time.monotonic() - bar_ctx["spawn_ts"] >= 8.0:
                n.delete_entity("dyn_barrier")
                tr.dynamic_boxes.pop("dyn_barrier", None)
                bar_ctx["removed"] = True
                bar_ctx["safety_hit"] = any(s.upper() not in ("", "PASS") for s in n.sf_h)
                halted_or_flagged = bar_ctx["min_v"] < 0.05 or bar_ctx["safety_hit"]
                hs["ok"] = bar_ctx["min_d_bar"] > 0.02 and halted_or_flagged
                hs["notes"] = f"min_d_bar={bar_ctx['min_d_bar']:.3f}m min_v={bar_ctx['min_v']:.3f} safety_hit={bar_ctx['safety_hit']}"
        return False

    b_res = run_delivery_case(
        suite, "w12_dynamic_barrier_aeb_recover", node, client, static_boxes,
        pickup=(-2.0, -0.5), dropoff=(3.8, -0.5), dwell_sec=0.5, loops=1, timeout_sec=140.0, hook=barrier_hook,
    )
    if not bar_ctx["spawned"]:
        b_res.passed = False
        b_res.notes = "barrier never triggered (robot did not reach eastbound trigger window)"
    results.append(b_res)

    # 5. Dynamic small offset obstacle -> zero collision & complete delivery
    box_ctx = {"spawned": False}

    def box_hook(n, _gh, tr, fb, pose, _elapsed, hs):
        if pose is None or box_ctx["spawned"]:
            return False
        rx, ry, ryaw = pose
        with n._lock:
            lin = abs(n.odom_vel[0])
        if (
            fb["phase"] == "TO_DROPOFF"
            and 0.5 <= rx <= 2.5
            and -1.0 <= ry <= 0.8
            and abs(ryaw) > 2.70
            and lin > 0.10
        ):
            bx = rx - 1.90
            by = ry + 0.12
            if n.spawn_box("dyn_box", bx, by, 0.45, 0.45, 0.80):
                tr.dynamic_boxes["dyn_box"] = OBB("dyn_box", bx, by, 0.45, 0.45, 0.0)
                box_ctx["spawned"] = True
                hs["notes"] = f"dyn_box@({bx:.2f},{by:.2f})"
            else:
                hs["ok"] = False
                hs["notes"] = "spawn_entity dyn_box failed"
        return False

    o_res = run_delivery_case(
        suite, "w12_dynamic_box_avoid", node, client, static_boxes,
        pickup=(3.8, -0.5), dropoff=(-2.0, -0.5), dwell_sec=0.5, loops=1, timeout_sec=110.0, hook=box_hook,
    )
    if not box_ctx["spawned"]:
        o_res.passed = False
        o_res.notes = "dyn_box never triggered"
    results.append(o_res)
    ac = {"on": False, "rm": False, "t0": 0.0, "mv": 99.0, "md": 99.0}
    def aeb_h(n, _gh, tr, fb, pose, _el, hs):
        if pose is None: return False
        rx, ry, ryaw = pose
        with n._lock: lin = abs(n.odom_vel[0])
        if not ac["on"] and fb["phase"] == "TO_DROPOFF" and -1.2 <= rx <= 1.2 and -1.0 <= ry <= 0.8 and abs(ryaw) < 0.35 and lin > 0.12:
            if n.spawn_box("dyn_aeb", rx + 0.85, -0.10, 0.30, 2.85, 0.80):
                tr.dynamic_boxes["dyn_aeb"] = OBB("dyn_aeb", rx + 0.85, -0.10, 0.30, 2.85, 0.0)
                ac["on"], ac["t0"] = True, time.monotonic()
            else:
                hs["ok"], hs["notes"] = False, "spawn dyn_aeb failed"
        elif ac["on"] and not ac["rm"]:
            ac["mv"] = min(ac["mv"], lin)
            bo = tr.dynamic_boxes.get("dyn_aeb")
            if bo is not None: ac["md"] = min(ac["md"], obb_distance(OBB("r", rx, ry, ROBOT_LENGTH, ROBOT_WIDTH, ryaw), bo))
            if time.monotonic() - ac["t0"] >= 5.0:
                n.delete_entity("dyn_aeb"); tr.dynamic_boxes.pop("dyn_aeb", None); ac["rm"] = True
                trp = [f"SF:{s}" for s in n.sf_h if s.upper() not in ("", "PASS")] + [f"BT:{s}" for s in n.bt_h if "STOP" in s.upper()]
                hs["ok"] = ac["md"] > 0.02 and ac["mv"] < 0.05 and bool(trp)
                hs["notes"] = "min_d=%.3fm min_v=%.3f trip=%s" % (ac["md"], ac["mv"], trp or "NONE")
        return False
    a_res = run_delivery_case(suite, "w12_close_aeb_hardstop", node, client, static_boxes, (-2.0, -0.5), (3.8, -0.5), 0.5, 1, 130.0, hook=aeb_h)
    if not ac["on"]: a_res.passed, a_res.notes = False, "dyn_aeb never triggered"
    results.append(a_res)
    return results


def run_slalom(node: RegressionNode, client: ActionClient, static_boxes: List[OBB]) -> List[CaseResult]:
    suite = "warehouse_slalom_1p8m"
    return [
        run_delivery_case(
            suite, "slalom_s_curve_delivery", node, client, static_boxes,
            pickup=(-3.40, 0.50), dropoff=(3.40, -1.50), dwell_sec=0.5, loops=1, timeout_sec=160.0,
        ),
        run_delivery_case(
            suite, "slalom_return_trip", node, client, static_boxes,
            pickup=(3.40, -1.50), dropoff=(-3.40, 0.50), dwell_sec=0.5, loops=1, timeout_sec=160.0,
        ),
    ]


def run_choke(node: RegressionNode, client: ActionClient, static_boxes: List[OBB]) -> List[CaseResult]:
    suite = "warehouse_choke_1p4m"
    return [
        run_delivery_case(
            suite, "choke_1p4m_cross", node, client, static_boxes,
            pickup=(-3.60, 0.80), dropoff=(3.40, 0.00), dwell_sec=0.5, loops=1, timeout_sec=130.0,
        ),
    ]


SUITE_CONFIG = {
    "warehouse_12x10": {
        "world": WS_ROOT / "src/amr_bringup/worlds/warehouse_12x10.world",
        "map": WS_ROOT / "src/amr_slam/maps/warehouse_12x10_map.yaml",
        "spawn": (-2.0, -0.5, 0.0),
        "runner": run_warehouse_12x10,
    },
    "warehouse_slalom_1p8m": {
        "world": MAPS_DIR / "warehouse_slalom_1p8m.world",
        "map": MAPS_DIR / "warehouse_slalom_1p8m.yaml",
        "spawn": (-3.40, 0.50, 0.0),
        "runner": run_slalom,
    },
    "warehouse_choke_1p4m": {
        "world": MAPS_DIR / "warehouse_choke_1p4m.world",
        "map": MAPS_DIR / "warehouse_choke_1p4m.yaml",
        "spawn": (-3.60, 0.80, 0.0),
        "runner": run_choke,
    },
}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--suites",
        default="warehouse_12x10,warehouse_slalom_1p8m",
        help="Comma-separated suites to run",
    )
    args = parser.parse_args()
    selected = [s.strip() for s in args.suites.split(",") if s.strip()]
    for s in selected:
        if s not in SUITE_CONFIG:
            print(f"[ERROR] Unknown suite: {s}. Choices: {list(SUITE_CONFIG)}")
            return 2

    REPORTS_DIR.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    all_results: List[CaseResult] = []

    rclpy.init()
    try:
        for suite_name in selected:
            cfg = SUITE_CONFIG[suite_name]
            world_path: Path = cfg["world"]
            map_path: Path = cfg["map"]
            sx, sy, syaw = cfg["spawn"]
            if not world_path.exists() or not map_path.exists():
                print(f"[ERROR] Missing world/map for {suite_name}: {world_path} / {map_path}")
                return 2

            print(f"\n========== SUITE: {suite_name} ==========")
            static_boxes = parse_world_boxes(world_path)
            print(f"[world] parsed {len(static_boxes)} static OBB collision boxes from {world_path.name}")

            sim_proc = nav_proc = disp_proc = None
            node = RegressionNode(suite_name)
            executor = MultiThreadedExecutor(num_threads=4)
            executor.add_node(node)
            spin_thread = threading.Thread(target=executor.spin, daemon=True)
            spin_thread.start()
            node.start_gz_poller()

            try:
                log_dir = REPORTS_DIR / f"logs_{ts}_{suite_name}"
                sim_proc = start_process([
                    "ros2", "launch", "amr_bringup", "sim_headless.launch.py",
                    f"world:={world_path}", f"spawn_x:={sx}", f"spawn_y:={sy}",
                    f"spawn_yaw:={syaw}", "enable_foxglove:=false",
                ], log_dir / "sim.log")
                time.sleep(4.0)
                nav_proc = start_process([
                    "ros2", "launch", "amr_navigation", "navigation_v2_bt.launch.py",
                    f"map:={map_path}",
                ], log_dir / "nav.log")
                disp_proc = start_process([
                    "ros2", "launch", "amr_task_dispatcher", "task_dispatcher.launch.py",
                ], log_dir / "dispatcher.log")

                client = wait_for_stack_ready(node, (sx, sy, syaw))
                suite_results = cfg["runner"](node, client, static_boxes)
                all_results.extend(suite_results)
            except Exception as exc:
                print(f"  [FAIL] suite {suite_name} aborted: {exc}")
                all_results.append(CaseResult(
                    suite_name, f"{suite_name}_bootstrap", False, "ERROR",
                    0.0, 0, float("inf"), "none", "none", notes=str(exc),
                ))
            finally:
                node.stop_gz_poller()
                kill_process_group(disp_proc)
                kill_process_group(nav_proc)
                kill_process_group(sim_proc)
                executor.shutdown()
                spin_thread.join(timeout=2.0)
                node.destroy_node()
                time.sleep(2.0)
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    report_path = REPORTS_DIR / f"regression_{ts}.json"
    summary = {
        "timestamp": ts,
        "total": len(all_results),
        "passed": sum(1 for r in all_results if r.passed),
        "failed": sum(1 for r in all_results if not r.passed),
        "results": [asdict(r) for r in all_results],
    }
    report_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    print("\n================ REGRESSION SUMMARY ================")
    print(f"Passed: {summary['passed']} / {summary['total']}   Report: {report_path}")
    return 0 if summary["failed"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
