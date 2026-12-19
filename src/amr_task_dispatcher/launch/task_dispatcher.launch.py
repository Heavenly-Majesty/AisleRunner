from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock) if true',
        ),
        Node(
            package='amr_task_dispatcher',
            executable='task_dispatcher_node',
            name='amr_task_dispatcher',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim_time,
                    'map_frame': 'map',
                    'base_frame': 'base_footprint',
                    'goal_topic': '/goal_pose',
                    'cmd_vel_topic': '/cmd_vel',
                    'bt_state_topic': '/bt/state',
                    'safety_state_topic': '/safety_guard/state',
                    'goal_tolerance_m': 0.25,
                    'settle_lin_vel': 0.03,
                    'settle_ang_vel': 0.08,
                    'settle_hold_sec': 0.5,
                    'leg_timeout_sec': 120.0,
                    'feedback_period_sec': 0.2,
                }
            ],
        ),
    ])
