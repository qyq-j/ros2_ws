"""Live horizontal obstacle candidates from an already-running physical LIO."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('px4_collision_assist'))
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=str(share/'config/mid360s_hardware_obstacle.yaml')),
        Node(package='px4_collision_assist', executable='local_obstacle_mapper',
             name='local_obstacle_mapper', output='screen',
             parameters=[LaunchConfiguration('config_file'),
                         {'use_sim_time': False, 'publish_to_px4': False}]),
    ])
