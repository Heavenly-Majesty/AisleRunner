#!/usr/bin/env python3
import math
import signal
import threading
import time
from typing import Optional, Tuple

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time

from amr_fleet_msgs.action import ExecuteDelivery
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


class TaskDispatcherNode(Node):
    def __init__(self):
        super().__init__('amr_task_dispatcher')

        self._map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self._base_frame = str(self.declare_parameter('base_frame', 'base_footprint').value)
        self._goal_topic = str(self.declare_parameter('goal_topic', '/goal_pose').value)
        self._cmd_vel_topic = str(self.declare_parameter('cmd_vel_topic', '/cmd_vel').value)
        self._bt_state_topic = str(self.declare_parameter('bt_state_topic', '/bt/state').value)
        self._safety_state_topic = str(
            self.declare_parameter('safety_state_topic', '/safety_guard/state').value
        )

        self._goal_tolerance_m = float(self.declare_parameter('goal_tolerance_m', 0.25).value)
        self._settle_lin_vel = float(self.declare_parameter('settle_lin_vel', 0.03).value)
        self._settle_ang_vel = float(self.declare_parameter('settle_ang_vel', 0.08).value)
        self._settle_hold_sec = float(self.declare_parameter('settle_hold_sec', 0.5).value)
        self._min_leg_wait_sec = float(self.declare_parameter('min_leg_wait_sec', 0.4).value)
        self._leg_timeout_sec = float(self.declare_parameter('leg_timeout_sec', 120.0).value)
        self._feedback_period_sec = float(
            self.declare_parameter('feedback_period_sec', 0.2).value
        )
        self._sub_wait_sec = float(self.declare_parameter('goal_sub_wait_sec', 3.0).value)

        self._cb_group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._active_lock = threading.Lock()
        self._is_busy = False
        self._shutdown_requested = False

        self._bt_state = 'UNKNOWN'
        self._safety_state = 'UNKNOWN'
        self._has_cmd_vel = False
        self._last_vx = 0.0
        self._last_wz = 0.0
        self._last_tf_warn_mono = 0.0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)

        self._goal_pub = self.create_publisher(PoseStamped, self._goal_topic, 10)
        self.create_subscription(
            Twist, self._cmd_vel_topic, self._on_cmd_vel, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            String, self._bt_state_topic, self._on_bt_state, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            String,
            self._safety_state_topic,
            self._on_safety_state,
            10,
            callback_group=self._cb_group,
        )

        self._action_server = ActionServer(
            self,
            ExecuteDelivery,
            'execute_delivery',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f"TaskDispatcher ready: action='/execute_delivery', goal_topic='{self._goal_topic}', "
            f"tol={self._goal_tolerance_m:.2f}m, timeout={self._leg_timeout_sec:.0f}s"
        )

    def request_shutdown(self):
        self._shutdown_requested = True

    def _on_cmd_vel(self, msg: Twist):
        with self._state_lock:
            self._has_cmd_vel = True
            self._last_vx = float(msg.linear.x)
            self._last_wz = float(msg.angular.z)

    def _on_bt_state(self, msg: String):
        with self._state_lock:
            self._bt_state = str(msg.data)

    def _on_safety_state(self, msg: String):
        with self._state_lock:
            self._safety_state = str(msg.data)

    def _get_snapshot(self) -> Tuple[str, str, bool, float, float]:
        with self._state_lock:
            return (
                self._bt_state,
                self._safety_state,
                self._has_cmd_vel,
                self._last_vx,
                self._last_wz,
            )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _safe_elapsed(self, ref_sec: float) -> Tuple[float, float]:
        now = self._now_sec()
        dt = now - ref_sec
        if dt < 0.0:
            # 仿真时钟重置时保护性重置基准
            return 0.0, now
        return dt, ref_sec

    def _lookup_robot_pose(self) -> Optional[PoseStamped]:
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time()
            )
            pose = PoseStamped()
            pose.header.frame_id = self._map_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = tf_msg.transform.translation.x
            pose.pose.position.y = tf_msg.transform.translation.y
            pose.pose.position.z = 0.0
            pose.pose.orientation = tf_msg.transform.rotation
            return pose
        except TransformException as ex:
            mono = time.monotonic()
            if mono - self._last_tf_warn_mono >= 3.0:
                self._last_tf_warn_mono = mono
                self.get_logger().warn(
                    f'TF {self._map_frame} -> {self._base_frame} unavailable: {ex}'
                )
            return None

    def _normalize_pose(self, src: PoseStamped) -> PoseStamped:
        out = PoseStamped()
        out.header.frame_id = src.header.frame_id if src.header.frame_id else self._map_frame
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x = float(src.pose.position.x)
        out.pose.position.y = float(src.pose.position.y)
        out.pose.position.z = 0.0
        q = src.pose.orientation
        norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if norm2 < 1e-6:
            out.pose.orientation.x = 0.0
            out.pose.orientation.y = 0.0
            out.pose.orientation.z = 0.0
            out.pose.orientation.w = 1.0
        else:
            inv = 1.0 / math.sqrt(norm2)
            out.pose.orientation.x = q.x * inv
            out.pose.orientation.y = q.y * inv
            out.pose.orientation.z = q.z * inv
            out.pose.orientation.w = q.w * inv
        return out

    def _publish_stop_goal(self):
        cur = self._lookup_robot_pose()
        if cur is not None:
            self._goal_pub.publish(cur)
            self.get_logger().info('Published current pose to /goal_pose to stop navigation.')

    def _publish_feedback(
        self,
        goal_handle,
        phase: str,
        current_loop: int,
        dist: float,
        elapsed_sec: float,
        lap_elapsed_sec: float,
    ):
        bt_state, safety_state, _, _, _ = self._get_snapshot()
        fb = ExecuteDelivery.Feedback()
        fb.phase = phase
        fb.current_loop = int(current_loop)
        fb.dist_to_target = float(dist if math.isfinite(dist) else -1.0)
        fb.elapsed_sec = float(elapsed_sec)
        fb.current_lap_sec = float(lap_elapsed_sec)
        fb.bt_state = bt_state
        fb.safety_state = safety_state
        goal_handle.publish_feedback(fb)

    def _wait_goal_subscriber(self, goal_handle) -> bool:
        deadline = time.monotonic() + self._sub_wait_sec
        while rclpy.ok() and not self._shutdown_requested and not goal_handle.is_cancel_requested:
            if self._goal_pub.get_subscription_count() > 0:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.1)
        return False

    def _navigate_leg(
        self,
        goal_handle,
        target_pose: PoseStamped,
        phase: str,
        loop_idx: int,
        task_start_sec: float,
        lap_start_sec: float,
    ) -> Tuple[str, str]:
        goal_msg = self._normalize_pose(target_pose)
        tx = goal_msg.pose.position.x
        ty = goal_msg.pose.position.y

        if not self._wait_goal_subscriber(goal_handle):
            if goal_handle.is_cancel_requested:
                return 'CANCELED', 'Canceled while waiting for /goal_pose subscriber.'
            if self._shutdown_requested:
                return 'FAILED', 'Node shutting down.'
            return 'FAILED', f'No subscriber on {self._goal_topic} (is goal_to_plan_bridge running?).'

        self._goal_pub.publish(goal_msg)
        self.get_logger().info(
            f'[Loop {loop_idx}] {phase}: sent goal ({tx:.2f}, {ty:.2f}) in {goal_msg.header.frame_id}'
        )

        leg_start_sec = self._now_sec()
        leg_start_mono = time.monotonic()
        settle_since_sec: Optional[float] = None
        last_fb_mono = 0.0
        prev_pose_xy: Optional[Tuple[float, float]] = None
        prev_pose_mono = 0.0

        while rclpy.ok() and not self._shutdown_requested:
            if goal_handle.is_cancel_requested:
                self._publish_stop_goal()
                return 'CANCELED', f'Canceled during {phase} (loop {loop_idx}).'

            leg_elapsed, leg_start_sec = self._safe_elapsed(leg_start_sec)
            task_elapsed, task_start_sec = self._safe_elapsed(task_start_sec)
            lap_elapsed, lap_start_sec = self._safe_elapsed(lap_start_sec)

            # 墙钟双保险超时，防止仿真 /clock 暂停时无限卡死
            wall_elapsed = time.monotonic() - leg_start_mono
            if leg_elapsed > self._leg_timeout_sec or wall_elapsed > max(
                self._leg_timeout_sec * 3.0, 60.0
            ):
                self._publish_stop_goal()
                return (
                    'FAILED',
                    f'Timeout ({self._leg_timeout_sec:.0f}s) during {phase} (loop {loop_idx}).',
                )

            cur = self._lookup_robot_pose()
            dist = float('inf')
            tf_speed = float('inf')
            now_mono = time.monotonic()
            if cur is not None:
                cx = cur.pose.position.x
                cy = cur.pose.position.y
                dist = math.hypot(tx - cx, ty - cy)
                if prev_pose_xy is not None and now_mono > prev_pose_mono:
                    tf_speed = math.hypot(cx - prev_pose_xy[0], cy - prev_pose_xy[1]) / (
                        now_mono - prev_pose_mono
                    )
                prev_pose_xy = (cx, cy)
                prev_pose_mono = now_mono

            if now_mono - last_fb_mono >= self._feedback_period_sec:
                last_fb_mono = now_mono
                self._publish_feedback(
                    goal_handle, phase, loop_idx, dist, task_elapsed, lap_elapsed
                )

            _, _, has_cmd, vx, wz = self._get_snapshot()
            vel_settled = (
                (abs(vx) <= self._settle_lin_vel and abs(wz) <= self._settle_ang_vel)
                if has_cmd
                else (tf_speed <= self._settle_lin_vel)
            )

            if leg_elapsed >= self._min_leg_wait_sec and dist <= self._goal_tolerance_m and vel_settled:
                if settle_since_sec is None:
                    settle_since_sec = self._now_sec()
                else:
                    held, settle_since_sec = self._safe_elapsed(settle_since_sec)
                    if held >= self._settle_hold_sec:
                        self.get_logger().info(
                            f'[Loop {loop_idx}] {phase} reached (err={dist:.3f}m, leg={leg_elapsed:.1f}s)'
                        )
                        return 'OK', ''
            else:
                settle_since_sec = None

            time.sleep(0.1)

        return 'FAILED', 'Node shutting down.'

    def _dwell(
        self,
        goal_handle,
        phase: str,
        dwell_sec: float,
        loop_idx: int,
        task_start_sec: float,
        lap_start_sec: float,
    ) -> Tuple[str, str]:
        if dwell_sec <= 0.0:
            return 'OK', ''
        start_sec = self._now_sec()
        last_fb_mono = 0.0
        while rclpy.ok() and not self._shutdown_requested:
            if goal_handle.is_cancel_requested:
                return 'CANCELED', f'Canceled during {phase} (loop {loop_idx}).'
            elapsed, start_sec = self._safe_elapsed(start_sec)
            if elapsed >= dwell_sec:
                return 'OK', ''
            now_mono = time.monotonic()
            if now_mono - last_fb_mono >= self._feedback_period_sec:
                last_fb_mono = now_mono
                task_elapsed, task_start_sec = self._safe_elapsed(task_start_sec)
                lap_elapsed, lap_start_sec = self._safe_elapsed(lap_start_sec)
                self._publish_feedback(
                    goal_handle, phase, loop_idx, 0.0, task_elapsed, lap_elapsed
                )
            time.sleep(0.1)
        return 'FAILED', 'Node shutting down.'

    def goal_callback(self, goal_request):
        with self._active_lock:
            if self._shutdown_requested or self._is_busy:
                self.get_logger().warn(
                    'Rejecting delivery goal: another task is running or node is shutting down.'
                )
                return GoalResponse.REJECT
            self._is_busy = True
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel request accepted for active delivery task.')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        req = goal_handle.request
        loops = max(1, int(req.loop_count))
        dwell_sec = max(0.0, float(req.dwell_sec))

        result = ExecuteDelivery.Result()
        result.success = False
        result.completed_loops = 0
        result.total_elapsed_sec = 0.0
        result.lap_times_sec = []

        task_start_sec = self._now_sec()
        lap_times = []

        try:
            for loop_idx in range(1, loops + 1):
                lap_start_sec = self._now_sec()

                stages = (
                    ('TO_PICKUP', req.pickup_pose, 'nav'),
                    ('LOADING', None, 'dwell'),
                    ('TO_DROPOFF', req.dropoff_pose, 'nav'),
                    ('UNLOADING', None, 'dwell'),
                )
                for phase, pose, kind in stages:
                    if kind == 'nav':
                        status, msg = self._navigate_leg(
                            goal_handle, pose, phase, loop_idx, task_start_sec, lap_start_sec
                        )
                    else:
                        status, msg = self._dwell(
                            goal_handle, phase, dwell_sec, loop_idx, task_start_sec, lap_start_sec
                        )

                    if status == 'CANCELED':
                        total_elapsed, task_start_sec = self._safe_elapsed(task_start_sec)
                        result.message = msg
                        result.total_elapsed_sec = float(total_elapsed)
                        result.lap_times_sec = [float(x) for x in lap_times]
                        if not self._shutdown_requested and goal_handle.is_active:
                            self._publish_feedback(
                                goal_handle, 'CANCELED', loop_idx, 0.0, total_elapsed, 0.0
                            )
                            goal_handle.canceled()
                        return result

                    if status != 'OK':
                        total_elapsed, task_start_sec = self._safe_elapsed(task_start_sec)
                        result.message = msg
                        result.total_elapsed_sec = float(total_elapsed)
                        result.lap_times_sec = [float(x) for x in lap_times]
                        if not self._shutdown_requested and goal_handle.is_active:
                            self._publish_feedback(
                                goal_handle, 'FAILED', loop_idx, -1.0, total_elapsed, 0.0
                            )
                            goal_handle.abort()
                        return result

                lap_elapsed, lap_start_sec = self._safe_elapsed(lap_start_sec)
                lap_times.append(float(lap_elapsed))
                result.completed_loops = int(loop_idx)
                self.get_logger().info(f'Loop {loop_idx}/{loops} completed in {lap_elapsed:.2f}s.')

            total_elapsed, task_start_sec = self._safe_elapsed(task_start_sec)
            result.success = True
            result.message = f'Completed {loops} delivery loop(s).'
            result.total_elapsed_sec = float(total_elapsed)
            result.lap_times_sec = [float(x) for x in lap_times]
            self._publish_feedback(goal_handle, 'COMPLETED', loops, 0.0, total_elapsed, 0.0)
            goal_handle.succeed()
            return result
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Unhandled error in execute_callback: {exc}')
            total_elapsed, task_start_sec = self._safe_elapsed(task_start_sec)
            result.message = f'Unhandled error: {exc}'
            result.total_elapsed_sec = float(total_elapsed)
            result.lap_times_sec = [float(x) for x in lap_times]
            if not self._shutdown_requested and goal_handle.is_active:
                goal_handle.abort()
            return result
        finally:
            with self._active_lock:
                self._is_busy = False


def main(args=None):
    rclpy.init(args=args)
    node = TaskDispatcherNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)

    stop_event = threading.Event()

    def _handle_signal(signum, frame):
        node.request_shutdown()
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    exec_thread = threading.Thread(target=executor.spin, daemon=True)
    exec_thread.start()

    try:
        while rclpy.ok() and not stop_event.is_set():
            stop_event.wait(0.2)
        if rclpy.ok():
            node.get_logger().info('TaskDispatcher shutting down cleanly.')
    except (KeyboardInterrupt, ExternalShutdownException):
        node.request_shutdown()
    finally:
        executor.shutdown(timeout_sec=2.0)
        exec_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
