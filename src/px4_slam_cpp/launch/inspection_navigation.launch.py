"""Inspection task only; reuse the independent GNSS-denied localization."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from px4_slam_cpp_launch import vehicle_argument


def generate_launch_description():
    pkg = get_package_share_directory('px4_slam_cpp')
    defaults = {'scene_name': 'site_01', 'scene_root': os.path.expanduser('~/ros2_ws/maps/scenes'),
                'px4_namespace': 'uav_1', 'use_sim_time': 'true',
                'fastlio_lidar_topic': '/livox/lidar', 'fastlio_imu_topic': '/livox/imu',
                'perception_lidar_topic': '/livox/lidar_points',
                'ego_max_vel': '0.5', 'global_resolution': '0.5', 'global_clearance': '0.8',
                'global_height_margin': '5.0', 'enable_bounded_reacquisition': 'true',
                'execute_mission': 'false', 'rviz': 'false'}
    return LaunchDescription([vehicle_argument(),
        *[DeclareLaunchArgument(name, default_value=value) for name,value in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'inspection_scene.launch.py')),
            launch_arguments={**{name: LaunchConfiguration(name) for name in defaults},
                              'vehicle_model': LaunchConfiguration('vehicle_model'),
                              'scene_mode': 'inspection', 'localization_backend': 'sc_seeded',
                              'inspection_external_localization': 'true',
                              'gnssless_lio_ev': 'true', 'fastlio_reference_pose_assist': 'false',
                              'manual_assist_position_only': 'false', 'publish_sensor_clock': 'false',
                              'start_livox_cloud_bridge': 'false'}.items())
    ])
