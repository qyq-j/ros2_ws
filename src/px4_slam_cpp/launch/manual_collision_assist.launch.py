"""Compatibility entry point; configuration and nodes live in px4_collision_assist."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_model', default_value='iris_mr20_2mmw'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('px4_collision_assist'), 'launch', 'manual_collision_assist.launch.py'))),
    ])
