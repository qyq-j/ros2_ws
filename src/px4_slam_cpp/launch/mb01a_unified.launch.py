"""MB-01A GNSS-denied survey: FAST-LIO2 + sensor clock + PX4 EV + live horizontal assist + RViz.

Prerequisites: PX4 SITL/Gazebo and uXRCE-DDS Agent running once.
Do not run the legacy manual_collision_assist simultaneously.
This launch is for FIRST-TIME survey, not historic-map relocalization.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as V, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from px4_slam_cpp_launch import model_mount


def generate_launch_description():
    slam=get_package_share_directory('px4_slam_cpp')
    assist=get_package_share_directory('px4_collision_assist')
    mount=list(model_mount('MB-01A')['base_to_fastlio_body'])
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_model', default_value='MB-01A'),
        DeclareLaunchArgument('px4_namespace',default_value='uav_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_sensor_clock', default_value='true'),
        DeclareLaunchArgument('fastlio_lidar_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('fastlio_imu_topic', default_value='/livox/imu'),
        DeclareLaunchArgument('fastlio_imu_reliable', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Start/stop RViz2; algorithm stack is unaffected.'),
        DeclareLaunchArgument('collision_assist', default_value='false',
                              description='Enable/disable local live horizontal assistance. OFF by default.'),
        DeclareLaunchArgument('collision_dry_run', default_value='true',
                              description='When assistance is enabled, do not send to PX4 unless explicitly false.'),
        DeclareLaunchArgument('map_source', default_value='realtime',
                              description='realtime: deskewed pointcloud only; no history-map or Gazebo ray input.'),
        DeclareLaunchArgument('rviz_config',default_value=os.path.join(assist,'config','mb01a_survey_dashboard.rviz')),
        DeclareLaunchArgument('survey_align_map',default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam,'launch','gnssless_survey_localization.launch.py')),
            launch_arguments={
                'vehicle_model':V('vehicle_model'),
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
            condition=IfCondition(V('collision_assist')),
            launch_arguments={
                'vehicle_model':V('vehicle_model'),
                'px4_namespace':V('px4_namespace'),
                'use_sim_time':V('use_sim_time'),
                'map_source':V('map_source'),
                'publish_to_px4': PythonExpression([
                    "'true' if ('",V('collision_assist'),"'.lower() == 'true' and '",
                    V('collision_dry_run'),"'.lower() == 'false') else 'false'"
                ]),
            }.items()),
        Node(package='px4_collision_assist', executable='mb01a_viz_bridge.py',
             name='mb01a_viz_bridge', output='screen',
             condition=IfCondition(V('rviz')),
             parameters=[{
                 'use_sim_time':ParameterValue(V('use_sim_time'), value_type=bool),
                 'survey_align_map':ParameterValue(V('survey_align_map'),value_type=bool),
                 'base_to_lio_body':mount,
                 'lio_odom_topic':'/Odometry',
                 'px4_odom_topic':'/odom',
             }]),
        Node(package='rviz2', executable='rviz2',name='mb01a_survey_rviz',
             output='screen',condition=IfCondition(V('rviz')),
             arguments=['-d',V('rviz_config')],
             parameters=[{'use_sim_time':ParameterValue(V('use_sim_time'),value_type=bool)}]),
        LogInfo(msg='MB-01A: FAST-LIO2 + PX4 EV + sensor clock active; '
                    'old collision assist OFF. collision_assist:=true enables new ROI node; '
                    'collision_dry_run:=false makes it publish to PX4. PX4 CP_DIST is NOT automatically changed; set it separately when disarmed. First survey only.')
    ])
