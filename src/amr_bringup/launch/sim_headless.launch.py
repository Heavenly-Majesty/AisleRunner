import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    pkg_amr_desc = get_package_share_directory('amr_description')

    # 解析四轮商用配送小车 Xacro 模型为标准 URDF 字符串
    xacro_file = os.path.join(pkg_amr_desc, 'urdf', 'delivery_amr.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # 1. 启动无界面 Gazebo 服务端（沿用障碍物测试场地）
    world_path = os.path.join(
    get_package_share_directory('amr_bringup'),
    'worlds',
    'warehouse_12x10.world',
    )
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_path}.items()
    )

    # 2. 启动机器人状态发布器（发布自定义小车的 /robot_description 与 TF 树）
    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # 3. 从 /robot_description 话题在场地空位生成四轮配送小车
    spawn_amr = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'delivery_amr',
            '-topic', '/robot_description',
            '-x', '-2.0', '-y', '-0.5', '-z', '0.02'
        ],
        output='screen'
    )

    # 4. 启动 Foxglove WebSocket 桥接服务
    foxglove_bridge = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'use_sim_time': True
        }],
        output='screen'
    )

    return LaunchDescription([
        gzserver,
        robot_state_pub,
        spawn_amr,
        foxglove_bridge
    ])