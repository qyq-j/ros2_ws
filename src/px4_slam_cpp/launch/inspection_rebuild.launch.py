"""Estimator and map archive only. Called in an isolated domain by inspection_survey."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from px4_slam_cpp_launch import AXES, vehicle_argument, mount_default, sensor_default


def check_isolation(context):
    del context
    if os.environ.get("EGO_INSPECTION_OFFLINE") != "1" or not 180 <= int(os.environ.get("ROS_DOMAIN_ID", "0")) < 220:
        raise RuntimeError("Use ros2 run px4_slam_cpp inspection_survey rebuild; this internal launch requires an isolated replay domain")
    return []


def generate_launch_description():
    pkg = get_package_share_directory('px4_slam_cpp')
    return LaunchDescription([OpaqueFunction(function=check_isolation),
        vehicle_argument(),
        *[DeclareLaunchArgument('fastlio_body_'+axis, default_value=mount_default(axis,.08 if axis=='z' else 0.)) for axis in AXES],
        DeclareLaunchArgument('params_file'), DeclareLaunchArgument('map_file'),
        DeclareLaunchArgument('lidar_topic', default_value=sensor_default('lidar_topic')),
        DeclareLaunchArgument('imu_topic', default_value=sensor_default('imu_topic')),
        DeclareLaunchArgument('reference_pose_assist', default_value='true'),
        DeclareLaunchArgument('native_offline_mode', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'fastlio_runtime.launch.py')),
            launch_arguments={'use_sim_time': 'true', 'fastlio_start': 'true', 'fastlio_global_backend': 'true',
                'vehicle_model': LaunchConfiguration('vehicle_model'),
                **{'fastlio_body_'+axis: LaunchConfiguration('fastlio_body_'+axis) for axis in AXES},
                'fastlio_params_file': LaunchConfiguration('params_file'), 'fastlio_pcd_save': 'false',
                'fastlio_history_accumulate': 'true', 'fastlio_history_publish': 'true', 'fastlio_path_en': 'true',
                'fastlio_map_file_path': LaunchConfiguration('map_file'),
                'fastlio_offline_native': LaunchConfiguration('native_offline_mode'),
                'fastlio_lidar_topic': LaunchConfiguration('lidar_topic'), 'fastlio_imu_topic': LaunchConfiguration('imu_topic'),
                'fastlio_reference_pose_assist': LaunchConfiguration('reference_pose_assist')}.items())
    ])
