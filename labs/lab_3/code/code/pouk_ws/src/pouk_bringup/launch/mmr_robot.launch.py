import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory('pouk_bringup')
    default_params = os.path.join(bringup_dir, 'config', 'mmr_robot.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'lab4a.launch.py')
            ),
            launch_arguments={
                'sim': 'false',
                'params_file': LaunchConfiguration('params_file'),
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),
    ])