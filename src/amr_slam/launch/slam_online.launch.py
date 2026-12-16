import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')
    pkg_amr_slam = get_package_share_directory('amr_slam')

    slam_params_file = os.path.join(
        pkg_amr_slam, 'config', 'mapper_params_online_async.yaml'
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params_file
        }.items()
    )

    return LaunchDescription([slam_launch])