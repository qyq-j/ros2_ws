"""Bind the existing SC worker to EGO's inspection scene and navigation pose."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    scene_directory = Path(LaunchConfiguration('scene_directory').perform(context)).expanduser().resolve()
    scene = json.loads((scene_directory / 'scene.json').read_text())
    reference = scene_directory / 'localization' / 'sc_seeded' / scene['map_id']
    share = Path(get_package_share_directory('sc_global_localization'))
    use_sim_time = LaunchConfiguration('use_sim_time')
    return [
        Node(
            package='sc_global_localization', executable='scene_adapter',
            name='sc_scene_adapter', output='screen',
            additional_env={'PYTHONNOUSERSITE': '1', 'OPENBLAS_NUM_THREADS': '1'},
            parameters=[{
                'scene_directory': str(scene_directory),
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'scene_owned_search': True,
                'cloud_topic': LaunchConfiguration('cloud_topic'),
                'input_body_frame': LaunchConfiguration('input_body_frame'),
                'base_to_slam_body': ParameterValue(LaunchConfiguration('base_to_slam_body')),
            }],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/sc_localizer.launch.py')),
            launch_arguments={
                'reference_dir': str(reference), 'map_pcd': str(reference / 'map.pcd'),
                'scene_directory': str(scene_directory),
                'cloud_topic': '/sc/scene_body_cloud', 'odom_topic': '/sc/scene_body_odom',
                'map_frame': 'inspection_map', 'use_sim_time': use_sim_time,
                'scene_context_required': 'true', 'scene_owned_search': 'true', 'managed_mode': 'true',
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene_directory'),
        DeclareLaunchArgument('base_to_slam_body'),
        DeclareLaunchArgument('cloud_topic', default_value='/cloud_registered_body'),
        DeclareLaunchArgument('input_body_frame', default_value='body'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_bounded_reacquisition', default_value='false',
                              description='Accepted from inspection_scene. SceneNode owns local recovery.'),
        OpaqueFunction(function=start),
    ])
