import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_amr_slam = get_package_share_directory('amr_slam')
    pkg_amr_nav = get_package_share_directory('amr_navigation')

    default_map_path = os.path.join(pkg_amr_slam, 'maps', 'warehouse_12x10_map.yaml')
    params_file = os.path.join(pkg_amr_nav, 'config', 'nav2_params.yaml')

    map_yaml_file = LaunchConfiguration('map')
    declare_map_cmd = DeclareLaunchArgument(
        'map',
        default_value=default_map_path,
        description='Full path to map yaml file to load',
    )

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[params_file, {'yaml_filename': map_yaml_file}],
    )

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[params_file],
    )

    planner_server_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[params_file],
        remappings=[('/plan', '/nav2_raw_plan')],
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_nav',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 10.0,
                'node_names': ['map_server', 'amcl', 'planner_server'],
            }
        ],
    )

    goal_bridge_node = Node(
        package='amr_navigation',
        executable='goal_to_plan_bridge.py',
        name='goal_to_plan_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    pure_pursuit_node = Node(
        package='amr_controller',
        executable='pure_pursuit_node',
        name='amr_pure_pursuit_controller',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'plan_topic': '/plan',
                'cmd_vel_topic': '/cmd_vel_pp',
                'base_frame': 'base_footprint',
            }
        ],
    )

    behavior_bt_node = Node(
        package='amr_behavior_bt',
        executable='behavior_bt_node',
        name='amr_behavior_bt',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'scan_topic': '/scan',
                'plan_topic': '/plan',
                'pp_cmd_topic': '/cmd_vel_pp',
                'cmd_out_topic': '/cmd_vel_bt',
                'robot_front_x': 0.25,
                'corridor_half_width': 0.26,
                'laser_x_offset': 0.18,
                'min_valid_range': 0.22,
            }
        ],
    )

    safety_guard_node = Node(
        package='amr_safety_guard',
        executable='safety_guard_node',
        name='amr_safety_guard',
        output='screen',
        parameters=[
            {
                'use_sim_time': True,
                'scan_topic': '/scan',
                'cmd_in_topic': '/cmd_vel_bt',
                'cmd_out_topic': '/cmd_vel',
                'robot_front_x': 0.25,
                'corridor_half_width': 0.26,
                'laser_x_offset': 0.18,
                'laser_y_offset': 0.0,
                'laser_yaw_offset': 0.0,
                'min_valid_range': 0.22,
                'stop_dist': 0.25,
                'ittc_stop_sec': 0.8,
            }
        ],
    )

    return LaunchDescription([
        declare_map_cmd,
        map_server_node,
        amcl_node,
        planner_server_node,
        lifecycle_manager_node,
        goal_bridge_node,
        pure_pursuit_node,
        behavior_bt_node,
        safety_guard_node,
    ])