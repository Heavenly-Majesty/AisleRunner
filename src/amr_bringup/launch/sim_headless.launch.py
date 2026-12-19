import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_amr_bringup = get_package_share_directory('amr_bringup')
    pkg_amr_desc = get_package_share_directory('amr_description')

    default_world = os.path.join(pkg_amr_bringup, 'worlds', 'warehouse_12x10.world')

    world = LaunchConfiguration('world')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    enable_foxglove = LaunchConfiguration('enable_foxglove')

    xacro_file = os.path.join(pkg_amr_desc, 'urdf', 'delivery_amr.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items(),
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    spawn_amr = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'delivery_amr',
            '-topic', '/robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw,
        ],
        output='screen',
    )

    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        condition=IfCondition(enable_foxglove),
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world, description='Gazebo world file path'),
        DeclareLaunchArgument('spawn_x', default_value='-2.0', description='Initial robot X (m)'),
        DeclareLaunchArgument('spawn_y', default_value='-0.5', description='Initial robot Y (m)'),
        DeclareLaunchArgument('spawn_z', default_value='0.02', description='Initial robot Z (m)'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='Initial robot Yaw (rad)'),
        DeclareLaunchArgument('enable_foxglove', default_value='true', description='Launch foxglove_bridge on :8765'),
        gzserver,
        robot_state_pub,
        spawn_amr,
        foxglove_bridge,
    ])
