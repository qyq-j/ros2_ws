"""MB-01A survey: one ROS launch for LIO + EV + camera TF + ROI collision + RViz.

Prerequisite: Gazebo/PX4 SITL, Micro XRCE-DDS Agent, and Gazebo sensor plugins
already running. DO NOT simultaneously run older gnssless or mapper launches.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as V
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from px4_slam_cpp_launch import model_mount


def generate_launch_description():
    slam = get_package_share_directory('px4_slam_cpp')
    assist = get_package_share_directory('px4_collision_assist')
    mb_mount = list(model_mount('MB-01A')['base_to_fastlio_body'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('px4_namespace',default_value='uav_1'),
        DeclareLaunchArgument('fastlio_lidar_topic',default_value='/livox/lidar'),
        DeclareLaunchArgument('fastlio_imu_topic',default_value='/livox/imu'),
        DeclareLaunchArgument('fastlio_imu_reliable',default_value='true'),
        DeclareLaunchArgument('publish_sensor_clock',default_value='true'),
        DeclareLaunchArgument('publish_to_px4',default_value='false',
            description='DRY RUN by default; explicitly set true only after verifying sole obstacle publisher.'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('survey_align_map',default_value='true',
            description='TRUE only for first-time survey. For historical-map reuse use existing localization TF.'),
        DeclareLaunchArgument('rviz_config',default_value=os.path.join(assist,'config','mb01a_survey_dashboard.rviz')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam,'launch','gnssless_survey_localization.launch.py')),
            launch_arguments={
                'vehicle_model':'MB-01A',
                'px4_namespace':V('px4_namespace'),
                'use_sim_time':V('use_sim_time'),
                'publish_sensor_clock':V('publish_sensor_clock'),
                'fastlio_lidar_topic':V('fastlio_lidar_topic'),
                'fastlio_imu_topic':V('fastlio_imu_topic'),
                'fastlio_imu_reliable':V('fastlio_imu_reliable'),
                'gnssless_ev_pose_frame':'local_ned',
                'use_rgb_camera':'true',
                'enable_legacy_manual_assist':'false',
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(assist,'launch','local_obstacle_mapper.launch.py')),
            launch_arguments={
                'vehicle_model':'MB-01A',
                'px4_namespace':V('px4_namespace'),
                'use_sim_time':V('use_sim_time'),
                'publish_to_px4':V('publish_to_px4'),
            }.items()),
        Node(package='px4_collision_assist',executable='mb01a_viz_bridge.py',
            name='mb01a_viz_bridge',output='screen',
            parameters=[{
                'use_sim_time':ParameterValue(V('use_sim_time'), value_type=bool),
                'survey_align_map':ParameterValue(V('survey_align_map'),value_type=bool),
                'base_to_lio_body':mb_mount,
                'lio_odom_topic':'/Odometry',
                'px4_odom_topic':'/odom',
            }]),
        Node(package='rviz2', executable='rviz2',name='mb01a_survey_rviz',
            output='screen',condition=IfCondition(V('rviz')),
            arguments=['-d',V('rviz_config')],
            parameters=[{'use_sim_time':ParameterValue(V('use_sim_time'),value_type=bool)}]),
        LogInfo(msg='MB-01A dashboard started. Legacy collision assist DISABLED; only realtime horizontal mapper active. '
                    'LIVE PX4 collision output requires publish_to_px4:=true. '
                    'Prerequisites: PX4/Gazebo + DDS Agent running.')
    ])
