#!/usr/bin/env python3
from collections import deque
from contextlib import asynccontextmanager
from datetime import datetime
import asyncio
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any, Dict, List, Optional, Set
import uuid

from action_msgs.msg import GoalStatus
from amr_fleet_msgs.action import ExecuteDelivery
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from geometry_msgs.msg import PoseStamped, Twist
from pydantic import BaseModel, Field
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener


BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / 'static'
STATIONS_FILE = BASE_DIR / 'stations.json'

DEFAULT_STATIONS: List[Dict[str, Any]] = [
    {'id': 'A', 'name': 'A 取货区 (东)', 'x': 1.5, 'y': -0.5, 'yaw_deg': 0.0},
    {'id': 'B', 'name': 'B 卸货/起点 (西)', 'x': -2.0, 'y': -0.5, 'yaw_deg': 180.0},
]

# 可通过环境变量覆盖，适配不同话题命名
ACTION_NAME = os.getenv('AMR_ACTION_NAME', '/execute_delivery')
MAP_FRAME = os.getenv('AMR_MAP_FRAME', 'map')
BASE_FRAME = os.getenv('AMR_BASE_FRAME', 'base_footprint')
BT_STATE_TOPIC = os.getenv('AMR_BT_STATE_TOPIC', '/bt/state')
SAFETY_STATE_TOPIC = os.getenv('AMR_SAFETY_STATE_TOPIC', '/safety_guard/state')
CLEARANCE_TOPIC = os.getenv('AMR_CLEARANCE_TOPIC', '/safety_guard/min_clearance')
ITTC_TOPIC = os.getenv('AMR_ITTC_TOPIC', '/safety_guard/min_ittc')
ESTOP_TOPIC = os.getenv('AMR_ESTOP_TOPIC', '/safety_guard/estop_active')
CMD_VEL_TOPIC = os.getenv('AMR_CMD_VEL_TOPIC', '/cmd_vel')


def _now_iso() -> str:
    return datetime.now().strftime('%H:%M:%S')


def _finite(val: Any) -> Optional[float]:
    if val is None:
        return None
    try:
        f = float(val)
    except (TypeError, ValueError):
        return None
    return round(f, 4) if math.isfinite(f) else None


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def _make_pose_stamped(x: float, y: float, yaw_deg: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = MAP_FRAME
    yaw_rad = math.radians(float(yaw_deg))
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(yaw_rad * 0.5)
    pose.pose.orientation.w = math.cos(yaw_rad * 0.5)
    return pose


def load_stations() -> List[Dict[str, Any]]:
    if STATIONS_FILE.exists():
        try:
            data = json.loads(STATIONS_FILE.read_text(encoding='utf-8'))
            if isinstance(data, list) and data:
                return data
        except Exception:
            pass
    return DEFAULT_STATIONS


class PoseInput(BaseModel):
    x: float
    y: float
    yaw_deg: float = 0.0


class TaskCreateRequest(BaseModel):
    name: str = Field(default='', max_length=64)
    pickup: PoseInput
    dropoff: PoseInput
    dwell_sec: float = Field(default=2.0, ge=0.0, le=60.0)
    loop_count: int = Field(default=1, ge=1, le=50)


class FleetRosBridge:
    def __init__(self):
        self._lock = threading.Lock()
        self._node: Optional[Node] = None
        self._executor: Optional[MultiThreadedExecutor] = None
        self._exec_thread: Optional[threading.Thread] = None
        self._action_client: Optional[ActionClient] = None
        self._tf_buffer: Optional[Buffer] = None
        self._tf_listener: Optional[TransformListener] = None
        self._started = False
        self._shutting_down = False

        # 任务状态（全部受 self._lock 保护）
        self._queue: List[Dict[str, Any]] = []
        self._active_task: Optional[Dict[str, Any]] = None
        self._history: deque = deque(maxlen=50)
        self._active_goal_handle: Any = None
        self._cancel_pending: bool = False
        self._active_dispatch_id: Optional[str] = None
        self._action_server_ready: bool = False
        self._last_tf_mono: float = 0.0

        self._telemetry: Dict[str, Any] = {
            'pose': None,
            'cmd_vel': {'vx': None, 'wz': None},
            'bt_state': 'UNKNOWN',
            'safety_state': 'UNKNOWN',
            'min_clearance': None,
            'min_ittc': None,
            'estop_active': None,
            'last_msg_age_sec': None,
        }
        self._last_any_msg_mono: float = 0.0

    def start(self):
        if self._started:
            return
        if not rclpy.ok():
            rclpy.init()

        cb_group = ReentrantCallbackGroup()
        node = Node('amr_fleet_console_bridge')
        # 控制台内部定时器使用壁钟（use_sim_time=False），防止 /clock 暂停导致 UI 冻结
        self._node = node
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node, spin_thread=False)
        self._action_client = ActionClient(
            node, ExecuteDelivery, ACTION_NAME, callback_group=cb_group
        )

        node.create_subscription(
            String, BT_STATE_TOPIC, self._on_bt_state, 10, callback_group=cb_group
        )
        node.create_subscription(
            String, SAFETY_STATE_TOPIC, self._on_safety_state, 10, callback_group=cb_group
        )
        node.create_subscription(
            Float32, CLEARANCE_TOPIC, self._on_clearance, 10, callback_group=cb_group
        )
        node.create_subscription(
            Float32, ITTC_TOPIC, self._on_ittc, 10, callback_group=cb_group
        )
        node.create_subscription(
            Bool, ESTOP_TOPIC, self._on_estop, 10, callback_group=cb_group
        )
        node.create_subscription(
            Twist, CMD_VEL_TOPIC, self._on_cmd_vel, 10, callback_group=cb_group
        )

        # 所有 ROS 交互集中在 executor 线程内驱动（10 Hz）
        node.create_timer(0.1, self._ros_tick, callback_group=cb_group)

        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        self._executor = executor

        def _spin():
            try:
                executor.spin()
            except (ExternalShutdownException, KeyboardInterrupt):
                pass

        self._exec_thread = threading.Thread(target=_spin, name='rclpy_console_spin', daemon=True)
        self._exec_thread.start()
        self._started = True

    def shutdown(self):
        if not self._started:
            return
        with self._lock:
            self._shutting_down = True
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2.0)
        if self._exec_thread is not None:
            self._exec_thread.join(timeout=2.0)
        if self._action_client is not None:
            self._action_client.destroy()
        if self._node is not None:
            self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self._started = False

    def _touch(self):
        self._last_any_msg_mono = time.monotonic()

    def _on_bt_state(self, msg: String):
        with self._lock:
            self._telemetry['bt_state'] = str(msg.data)
            self._touch()

    def _on_safety_state(self, msg: String):
        with self._lock:
            self._telemetry['safety_state'] = str(msg.data)
            self._touch()

    def _on_clearance(self, msg: Float32):
        with self._lock:
            self._telemetry['min_clearance'] = _finite(msg.data)
            self._touch()

    def _on_ittc(self, msg: Float32):
        with self._lock:
            self._telemetry['min_ittc'] = _finite(msg.data)
            self._touch()

    def _on_estop(self, msg: Bool):
        with self._lock:
            self._telemetry['estop_active'] = bool(msg.data)
            self._touch()

    def _on_cmd_vel(self, msg: Twist):
        with self._lock:
            self._telemetry['cmd_vel'] = {
                'vx': _finite(msg.linear.x),
                'wz': _finite(msg.angular.z),
            }
            self._touch()

    def _update_tf(self):
        if self._tf_buffer is None:
            return
        try:
            tf_msg = self._tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
            t = tf_msg.transform.translation
            r = tf_msg.transform.rotation
            pose = {
                'x': _finite(t.x),
                'y': _finite(t.y),
                'yaw_deg': _finite(_yaw_from_quat(r.x, r.y, r.z, r.w)),
            }
            with self._lock:
                self._telemetry['pose'] = pose
                self._last_tf_mono = time.monotonic()
        except TransformException:
            pass

    def _ros_tick(self):
        with self._lock:
            if self._shutting_down:
                return
        self._update_tf()

        if self._action_client is None:
            return
        server_ready = bool(self._action_client.server_is_ready())

        goal_to_send: Optional[Dict[str, Any]] = None
        goal_handle_to_cancel: Any = None

        with self._lock:
            self._action_server_ready = server_ready
            if (
                self._active_task is not None
                and self._cancel_pending
                and self._active_goal_handle is not None
                and self._active_task.get('status') != 'CANCELING'
            ):
                self._active_task['status'] = 'CANCELING'
                goal_handle_to_cancel = self._active_goal_handle
            elif self._active_task is None and self._queue and server_ready:
                task = self._queue.pop(0)
                task['status'] = 'SENDING'
                task['started_at'] = _now_iso()
                task['feedback'] = {
                    'phase': 'SENDING',
                    'current_loop': 1,
                    'dist_to_target': None,
                    'elapsed_sec': 0.0,
                    'current_lap_sec': 0.0,
                    'bt_state': self._telemetry['bt_state'],
                    'safety_state': self._telemetry['safety_state'],
                }
                self._active_task = task
                self._active_dispatch_id = task['id']
                self._active_goal_handle = None
                self._cancel_pending = False
                goal_to_send = dict(task)

        if goal_handle_to_cancel is not None:
            try:
                goal_handle_to_cancel.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                if self._node is not None:
                    self._node.get_logger().error(f'cancel_goal_async failed: {exc}')

        if goal_to_send is not None:
            self._send_goal(goal_to_send)

    def _send_goal(self, task: Dict[str, Any]):
        task_id = task['id']
        goal_msg = ExecuteDelivery.Goal()
        goal_msg.pickup_pose = _make_pose_stamped(
            task['pickup']['x'], task['pickup']['y'], task['pickup']['yaw_deg']
        )
        goal_msg.dropoff_pose = _make_pose_stamped(
            task['dropoff']['x'], task['dropoff']['y'], task['dropoff']['yaw_deg']
        )
        goal_msg.dwell_sec = float(task['dwell_sec'])
        goal_msg.loop_count = int(task['loop_count'])

        try:
            send_future = self._action_client.send_goal_async(
                goal_msg,
                feedback_callback=lambda fb, tid=task_id: self._on_feedback(fb, tid),
            )
            send_future.add_done_callback(lambda fut, tid=task_id: self._on_goal_response(fut, tid))
        except Exception as exc:  # noqa: BLE001
            self._finalize_active(task_id, 'ERROR', f'Failed to send goal: {exc}')

    def _on_goal_response(self, future, task_id: str):
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self._finalize_active(task_id, 'ERROR', f'Goal response exception: {exc}')
            return

        if not goal_handle.accepted:
            self._finalize_active(
                task_id, 'REJECTED', 'Goal rejected (action server busy or shutting down).'
            )
            return

        cancel_now = False
        with self._lock:
            if self._active_task is None or self._active_dispatch_id != task_id:
                return
            self._active_goal_handle = goal_handle
            self._active_task['goal_id'] = bytes(goal_handle.goal_id.uuid).hex()[:12]
            if self._cancel_pending:
                self._active_task['status'] = 'CANCELING'
                cancel_now = True
            else:
                self._active_task['status'] = 'RUNNING'

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda fut, tid=task_id: self._on_result(fut, tid))

        if cancel_now:
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass

    def _on_feedback(self, feedback_msg, task_id: str):
        fb = feedback_msg.feedback
        with self._lock:
            if self._active_task is None or self._active_dispatch_id != task_id:
                return
            self._active_task['feedback'] = {
                'phase': str(fb.phase),
                'current_loop': int(fb.current_loop),
                'dist_to_target': _finite(fb.dist_to_target),
                'elapsed_sec': _finite(fb.elapsed_sec),
                'current_lap_sec': _finite(fb.current_lap_sec),
                'bt_state': str(fb.bt_state),
                'safety_state': str(fb.safety_state),
            }

    def _on_result(self, future, task_id: str):
        try:
            wrapped = future.result()
        except Exception as exc:  # noqa: BLE001
            self._finalize_active(task_id, 'ERROR', f'Result exception: {exc}')
            return

        status_code = wrapped.status
        res = wrapped.result
        if status_code == GoalStatus.STATUS_SUCCEEDED and res.success:
            status_text = 'SUCCEEDED'
        elif status_code == GoalStatus.STATUS_CANCELED:
            status_text = 'CANCELED'
        elif status_code == GoalStatus.STATUS_ABORTED:
            status_text = 'ABORTED'
        else:
            status_text = 'ERROR'

        lap_times = [_finite(x) for x in list(res.lap_times_sec)]
        self._finalize_active(
            task_id,
            status_text,
            str(res.message),
            completed_loops=int(res.completed_loops),
            total_elapsed_sec=_finite(res.total_elapsed_sec),
            lap_times_sec=[x for x in lap_times if x is not None],
        )

    def _finalize_active(
        self,
        task_id: str,
        status: str,
        message: str,
        completed_loops: int = 0,
        total_elapsed_sec: Optional[float] = None,
        lap_times_sec: Optional[List[float]] = None,
    ):
        with self._lock:
            if self._active_task is None or self._active_dispatch_id != task_id:
                return
            done = dict(self._active_task)
            done.pop('feedback', None)
            done['status'] = status
            done['message'] = message
            done['completed_loops'] = completed_loops
            done['total_elapsed_sec'] = total_elapsed_sec
            done['lap_times_sec'] = lap_times_sec or []
            done['finished_at'] = _now_iso()
            self._history.appendleft(done)
            self._active_task = None
            self._active_dispatch_id = None
            self._active_goal_handle = None
            self._cancel_pending = False

    def enqueue_task(self, req: TaskCreateRequest) -> Dict[str, Any]:
        task_id = uuid.uuid4().hex[:8]
        name = req.name.strip() or f'配送 #{task_id[:4]}'
        task = {
            'id': task_id,
            'name': name,
            'pickup': {
                'x': round(float(req.pickup.x), 3),
                'y': round(float(req.pickup.y), 3),
                'yaw_deg': round(float(req.pickup.yaw_deg), 1),
            },
            'dropoff': {
                'x': round(float(req.dropoff.x), 3),
                'y': round(float(req.dropoff.y), 3),
                'yaw_deg': round(float(req.dropoff.yaw_deg), 1),
            },
            'dwell_sec': round(float(req.dwell_sec), 2),
            'loop_count': int(req.loop_count),
            'status': 'QUEUED',
            'created_at': _now_iso(),
        }
        with self._lock:
            self._queue.append(task)
            pos = len(self._queue)
            return {'task': dict(task), 'queue_position': pos}

    def request_cancel_active(self) -> Dict[str, Any]:
        with self._lock:
            if self._active_task is None:
                return {'ok': False, 'message': 'No active task to cancel.'}
            self._cancel_pending = True
            return {'ok': True, 'task_id': self._active_task['id']}

    def remove_queued_task(self, task_id: str) -> bool:
        with self._lock:
            for idx, item in enumerate(self._queue):
                if item['id'] == task_id:
                    self._queue.pop(idx)
                    return True
            return False

    def clear_queue(self) -> int:
        with self._lock:
            cnt = len(self._queue)
            self._queue.clear()
            return cnt

    def get_snapshot(self) -> Dict[str, Any]:
        now_mono = time.monotonic()
        with self._lock:
            age = (
                round(now_mono - self._last_any_msg_mono, 2)
                if self._last_any_msg_mono > 0.0
                else None
            )
            tf_age = round(now_mono - self._last_tf_mono, 2) if self._last_tf_mono > 0.0 else None
            telemetry = dict(self._telemetry)
            telemetry['last_msg_age_sec'] = _finite(age)
            telemetry['tf_age_sec'] = _finite(tf_age)
            return {
                'ts': _now_iso(),
                'action_name': ACTION_NAME,
                'action_server_ready': self._action_server_ready,
                'telemetry': telemetry,
                'active_task': dict(self._active_task) if self._active_task is not None else None,
                'queue': [dict(t) for t in self._queue],
                'history': [dict(h) for h in self._history],
            }


class WebSocketHub:
    def __init__(self):
        self._clients: Set[WebSocket] = set()

    async def connect(self, ws: WebSocket):
        await ws.accept()
        self._clients.add(ws)

    def disconnect(self, ws: WebSocket):
        self._clients.discard(ws)

    async def broadcast_json(self, payload: Dict[str, Any]):
        if not self._clients:
            return
        text = json.dumps(payload, allow_nan=False, ensure_ascii=False)
        stale: List[WebSocket] = []
        for ws in list(self._clients):
            try:
                await ws.send_text(text)
            except Exception:
                stale.append(ws)
        for ws in stale:
            self._clients.discard(ws)


bridge = FleetRosBridge()
hub = WebSocketHub()


async def _broadcast_loop():
    while True:
        try:
            snap = bridge.get_snapshot()
            await hub.broadcast_json(snap)
        except Exception:
            pass
        await asyncio.sleep(0.2)


@asynccontextmanager
async def lifespan(app: FastAPI):
    bridge.start()
    task = asyncio.create_task(_broadcast_loop())
    try:
        yield
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        bridge.shutdown()


app = FastAPI(title='AMR v3.0 Fleet Console', lifespan=lifespan)


@app.get('/')
async def serve_index():
    index_path = STATIC_DIR / 'index.html'
    if not index_path.exists():
        raise HTTPException(status_code=404, detail='index.html not found')
    return FileResponse(index_path)


@app.get('/api/state')
async def get_state():
    return bridge.get_snapshot()


@app.get('/api/stations')
async def get_stations():
    return {'stations': load_stations()}


@app.post('/api/tasks', status_code=201)
async def create_task(req: TaskCreateRequest):
    return bridge.enqueue_task(req)


@app.post('/api/tasks/cancel')
async def cancel_active_task():
    res = bridge.request_cancel_active()
    if not res['ok']:
        raise HTTPException(status_code=409, detail=res['message'])
    return res


@app.delete('/api/tasks/queue/{task_id}')
async def delete_queued_task(task_id: str):
    if not bridge.remove_queued_task(task_id):
        raise HTTPException(status_code=404, detail='Queued task not found')
    return {'ok': True, 'task_id': task_id}


@app.post('/api/tasks/queue/clear')
async def clear_task_queue():
    removed = bridge.clear_queue()
    return {'ok': True, 'removed': removed}


@app.websocket('/ws')
async def websocket_endpoint(ws: WebSocket):
    await hub.connect(ws)
    try:
        snap = bridge.get_snapshot()
        await ws.send_text(json.dumps(snap, allow_nan=False, ensure_ascii=False))
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        hub.disconnect(ws)
