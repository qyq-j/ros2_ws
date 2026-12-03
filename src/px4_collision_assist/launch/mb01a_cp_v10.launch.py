"""MB-01A first-survey launch: raw LiDAR -> geometric rotor filter -> FAST-LIO2; deskewed body cloud -> horizontal CP.

Run this wrapper INSTEAD OF the old mb01a_unified.launch.py; never run both.
The original unified launch remains untouched, and all PX4 safety limits remain active.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as V
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    assist=get_package_share_directory('px4_collision_assist')
    slam=get_package_share_directory('px4_slam_cpp')
    geometry=os.path.join(assist,'config','mb01a_rotor_geometry.yaml')
    original=os.path.join(slam,'launch','mb01a_unified.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_model',default_value='MB-01A'),
        DeclareLaunchArgument('px4_namespace',default_value='uav_1'),
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('publish_sensor_clock',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='false'),
        DeclareLaunchArgument('collision_assist',default_value='true'),
        DeclareLaunchArgument('collision_dry_run',default_value='true'),
        DeclareLaunchArgument('fastlio_imu_topic',default_value='/livox/imu'),
        DeclareLaunchArgument('fastlio_imu_reliable',default_value='true'),
        Node(package='px4_collision_assist',executable='rotor_echo_filter',name='rotor_echo_filter',
             output='screen',parameters=[geometry,{'use_sim_time':ParameterValue(V('use_sim_time'),value_type=bool)}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(original),launch_arguments={
            'vehicle_model':V('vehicle_model'),
            'px4_namespace':V('px4_namespace'),
            'use_sim_time':V('use_sim_time'),
            'publish_sensor_clock':V('publish_sensor_clock'),
            'rviz':V('rviz'),
            'collision_assist':V('collision_assist'),
            'collision_dry_run':V('collision_dry_run'),
            'map_source':'realtime',
            'fastlio_lidar_topic':'/livox/lidar_rotor_filtered',
            'fastlio_imu_topic':V('fastlio_imu_topic'),
            'fastlio_imu_reliable':V('fastlio_imu_reliable'),
        }.items()),
        LogInfo(msg='MB-01A v10: rotor-masked Livox CustomMsg -> FAST-LIO2; deskewed real pointcloud -> 72-sector live-pointcloud horizontal Collision Prevention. Default DRY-RUN.'),
    ])
