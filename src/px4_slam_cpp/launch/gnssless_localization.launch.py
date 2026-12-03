"""Permanent LIO/EV owner and automatic Position-only collision assist."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from px4_slam_cpp_launch import vehicle_argument, sensor_default, camera_default


def validate_mode(context):
    # Legacy command lines must not accidentally restore internal history.
    for key in ('fastlio_history_accumulate', 'fastlio_history_publish', 'fastlio_path_en'):
        if LaunchConfiguration(key).perform(context).strip().lower() != 'false':
            raise ValueError(key+' must be false for permanent localization. '
                             'Start survey_record.launch.py for live preview.')
    if LaunchConfiguration('task_mode').perform(context) != 'localization':
        raise ValueError('No localization restart for surveys: keep task_mode:=localization '
                         'and start survey_record.launch.py')
    return []


def generate_launch_description():
    pkg = get_package_share_directory('px4_slam_cpp')
    defaults = {
        'px4_namespace': 'uav_1', 'use_sim_time': 'true',
        'publish_sensor_clock': 'false',
        'fastlio_params_file': os.path.join(get_package_share_directory('mid360s_gazebo'),
                                           'config', 'fastlio_mid360s_localization.yaml'),
        'fastlio_lidar_topic': '/livox/lidar', 'fastlio_imu_topic': '/livox/imu',
        'perception_lidar_topic': sensor_default('perception_topic'),
        'start_livox_cloud_bridge': 'true', 'fastlio_imu_reliable': 'true',
        'fastlio_startup_stable_s': '5.0', 'fastlio_startup_min_frames': '50',
        'gnssless_ev_pose_frame': 'local_ned',
        'use_rgb_camera': 'true', 'rgb_camera_config': camera_default(),
        'fastlio_history_accumulate': 'false', 'fastlio_history_publish': 'false',
        'fastlio_path_en': 'false', 'start_flight_path': 'false',
        'manual_assist_use_sim_ray_evidence': 'false',
        'manual_assist_sim_ray_topic': '/mid360s/obstacle_ray_cloud',
        'manual_assist_corridor_mode': 'false', 'manual_assist_rviz': 'false',
    }
    return LaunchDescription([vehicle_argument(),
        DeclareLaunchArgument('task_mode', default_value='localization',
                              description='Compatibility argument; tasks no longer change LIO mode'),
        *[DeclareLaunchArgument(name, default_value=value) for name,value in defaults.items()],
        OpaqueFunction(function=validate_mode),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'gnssless_survey_localization.launch.py')),
            launch_arguments={**{name: LaunchConfiguration(name) for name in defaults},
                              'vehicle_model': LaunchConfiguration('vehicle_model'),
                              'enable_legacy_manual_assist': 'true'}.items())
    ])
