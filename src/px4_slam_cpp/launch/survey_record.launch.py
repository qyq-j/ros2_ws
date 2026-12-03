"""Raw survey plus independent bounded preview; never restart localization."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from px4_slam_cpp_launch import vehicle_argument


def generate_launch_description():
    pkg = get_package_share_directory('px4_slam_cpp')
    defaults = {'scene_name': 'site_01', 'px4_namespace': 'uav_1',
                'scene_root': os.path.expanduser('~/ros2_ws/maps/scenes'),
                'use_sim_time': 'true', 'fastlio_lidar_topic': '/livox/lidar',
                'fastlio_imu_topic': '/livox/imu', 'rviz': 'true',
                'fastlio_params_file': os.path.join(get_package_share_directory('mid360s_gazebo'),
                                                   'config', 'fastlio_mid360s_localization.yaml')}
    return LaunchDescription([vehicle_argument(),
        *[DeclareLaunchArgument(name, default_value=value) for name,value in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'inspection_scene.launch.py')),
            launch_arguments={**{name: LaunchConfiguration(name) for name in defaults},
                              'vehicle_model': LaunchConfiguration('vehicle_model'),
                              'scene_mode': 'record', 'record_external_localization': 'true',
                              'record_external_preview': 'true',
                              'record_require_live_history': 'false',
                              'record_live_map': 'false', 'record_gnssless_lio_ev': 'false',
                              'manual_assist_position_only': 'false',
                              'fastlio_reference_pose_assist': 'false',
                              'publish_sensor_clock': 'false'}.items())
    ])
