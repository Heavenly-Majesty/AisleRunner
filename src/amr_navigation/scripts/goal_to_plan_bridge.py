
#!/usr/bin/env python3
import signal

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose


class GoalToPlanBridge(Node):
    def __init__(self):
        super().__init__('goal_to_plan_bridge')

        plan_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.plan_pub = self.create_publisher(Path, '/plan', plan_qos)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.on_goal_pose, 10
        )
        self.planner_client = ActionClient(
            self, ComputePathToPose, 'compute_path_to_pose'
        )
        self.get_logger().info(
            'GoalToPlanBridge ready: click Publish Pose (/goal_pose) in Foxglove.'
        )

    def on_goal_pose(self, msg: PoseStamped):
        if not self.planner_client.server_is_ready():
            self.get_logger().warn(
                'planner_server action (/compute_path_to_pose) not ready yet.'
            )
            return

        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = msg
        if not goal_msg.goal.header.frame_id:
            goal_msg.goal.header.frame_id = 'map'
        # 使用当前仿真时间，避免 Foxglove 宿主机时间戳与 Gazebo sim_time 冲突
        goal_msg.goal.header.stamp = self.get_clock().now().to_msg()
        goal_msg.planner_id = 'GridBased'
        goal_msg.use_start = False  # 自动使用 AMCL 发布的最新 map -> base_footprint 位姿

        self.get_logger().info(
            f"Requesting A* path to ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) "
            f"in frame '{goal_msg.goal.header.frame_id}'"
        )
        send_future = self.planner_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Goal rejected by planner_server.')
            return
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_plan_result)

    def on_plan_result(self, future):
        path = future.result().result.path
        if not path.poses:
            self.get_logger().warn(
                'Planner returned an empty path (check if goal is inside an obstacle).'
            )
            return

        # 抬升 2cm 防止 Foxglove 地面网格遮挡紫线
        for pose in path.poses:
            pose.pose.position.z = 0.02
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()

        self.plan_pub.publish(path)
        self.get_logger().info(
            f'Published global path ({len(path.poses)} waypoints) to /plan.'
        )


def main(args=None):
    rclpy.init(args=args)
    node = GoalToPlanBridge()

    # 在 rclpy.init() 之后注册信号处理，同时接管 SIGINT 和 SIGTERM，
    # 避免退出时信号竞争或只处理了 KeyboardInterrupt 导致残留
    stop_requested = False

    def _handle_signal(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
        if rclpy.ok():
            node.get_logger().info('GoalToPlanBridge shutting down cleanly.')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
