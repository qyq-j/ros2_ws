"""Open a PGO-derived route preview, optionally with standalone live map localization."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start(context):
    directory = Path(LaunchConfiguration('scene_directory').perform(context)).expanduser().resolve()
    scene = json.loads((directory / 'scene.json').read_text())
    reference = directory / 'localization' / 'sc_seeded' / scene['map_id']
    planner_share = Path(get_package_share_directory('inspection_planner'))
    localizer_share = Path(get_package_share_directory('sc_global_localization'))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(planner_share / 'launch/waypoints.launch.py')),
            launch_arguments={
                'scene_dir': str(directory), 'rviz': LaunchConfiguration('rviz'),
                'waypoint_height': LaunchConfiguration('waypoint_height'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(localizer_share / 'launch/localization_pipeline.launch.py')),
            condition=IfCondition(LaunchConfiguration('localization')),
            launch_arguments={
                'reference_dir': str(reference), 'map_pcd': str(reference / 'map.pcd'),
                'map_frame': 'inspection_map', 'cloud_topic': '/livo/body_cloud',
                'odom_topic': '/aft_mapped_to_init', 'use_sim_time': 'false', 'rviz': 'false',
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene_directory'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('waypoint_height', default_value='1.0'),
        DeclareLaunchArgument('localization', default_value='false'),
        OpaqueFunction(function=start),
    ])
