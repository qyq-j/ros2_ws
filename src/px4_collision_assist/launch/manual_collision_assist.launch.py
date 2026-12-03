"""Manual PX4 collision assistance, independent of SLAM and planning."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from px4_collision_assist_launch import AXES, vehicle_argument, mount_default, mount_vector


def generate_launch_description():
    pkg = get_package_share_directory('px4_collision_assist')
    value = LaunchConfiguration
    return LaunchDescription([
        vehicle_argument(),
        *[DeclareLaunchArgument('fastlio_body_' + axis, default_value=mount_default(axis),
                                description='Legacy alias for sensor_' + axis) for axis in AXES],
        *[DeclareLaunchArgument('sensor_' + axis, default_value=value('fastlio_body_' + axis)) for axis in AXES],
        DeclareLaunchArgument('px4_namespace', default_value='uav_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('start_sensor_pipeline', default_value='false',
                              description='Start the included PX4 odometry adapter only when no /odom source is running'),
        DeclareLaunchArgument('publish_sensor_clock', default_value='false'),
        DeclareLaunchArgument('sensor_clock_imu_topic', default_value=PythonExpression([
            "'/livox/imu' if '", value('vehicle_model'), "' == 'MB-01A' else '/sim/imu'"])),
        DeclareLaunchArgument('use_gazebo_rays', default_value='false',
                              description='Opt-in legacy Gazebo LaserScanStamped bridge; not needed for Mid360S CustomMsg.'),
        DeclareLaunchArgument('use_ray_evidence', default_value=value('use_gazebo_rays'),
                              description='Trust ray_return=1/2 only from explicit hit/no-return cloud (e.g. /mid360s/obstacle_ray_cloud); ordinary PointCloud2 must use false'),
        DeclareLaunchArgument('gazebo_scan_topic', default_value='',
                              description='Empty selects one unique mid360s Gazebo LaserScanStamped topic'),
        DeclareLaunchArgument('cloud_topic', default_value=PythonExpression([
            "'/manual_collision_assist/ray_cloud' if '", value('use_gazebo_rays'),
            "'.lower() == 'true' else ('/livox/lidar_points' if '",
            value('vehicle_model'), "' == 'MB-01A' else '/rplidar_ros/out')"])),
        DeclareLaunchArgument('odometry_topic', default_value='/odom'),
        DeclareLaunchArgument('odometry_frame', default_value='odom'),
        DeclareLaunchArgument('corridor_mode', default_value='false',
                              description='Raw radial bins for PX4 CP_CORRIDOR=1 only; keep false with legacy controller'),
        DeclareLaunchArgument('position_mode_only', default_value='true',
                              description='Publish PX4 obstacle_distance only with fresh POSCTL vehicle status; never during OFFBOARD.'),
        DeclareLaunchArgument('config_file', default_value=os.path.join(pkg, 'config', 'manual_collision_assist.yaml')),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='px4_collision_assist', executable='collision_assist_clock', name='sensor_clock_bridge',
             output='screen', condition=IfCondition(PythonExpression([
                 "'", value('start_sensor_pipeline'), "'.lower() == 'true' and '",
                 value('publish_sensor_clock'), "'.lower() == 'true'"])),
             parameters=[{'use_sim_time': False, 'imu_topic': value('sensor_clock_imu_topic')}]),
        Node(package='px4_collision_assist', executable='collision_assist_odometry', name='odom_tf_publisher',
             output='screen', condition=IfCondition(value('start_sensor_pipeline')),
             parameters=[{'use_sim_time': value('use_sim_time'), 'px4_namespace': value('px4_namespace')}],
             remappings=[('/odom', value('odometry_topic'))]),
        Node(package='px4_collision_assist', executable='gazebo_obstacle_rays', name='gazebo_obstacle_rays',
             output='screen', condition=IfCondition(value('use_gazebo_rays')),
             parameters=[{'use_sim_time': value('use_sim_time'),
                          'gazebo_scan_topic': ParameterValue(value('gazebo_scan_topic'), value_type=str),
                          'output_topic': value('cloud_topic')}]),
        Node(package='px4_collision_assist', executable='manual_collision_assist', name='manual_collision_assist',
             output='screen', parameters=[value('config_file'), {
                 'use_sim_time': value('use_sim_time'), 'px4_namespace': value('px4_namespace'),
                 'cloud_topic': value('cloud_topic'), 'odometry_topic': value('odometry_topic'),
                 'odometry_frame': value('odometry_frame'),
                 'position_mode_only': ParameterValue(value('position_mode_only'), value_type=bool),
                 'use_ray_evidence': ParameterValue(value('use_ray_evidence'), value_type=bool),
                 'corridor_mode': ParameterValue(value('corridor_mode'), value_type=bool),
                 'base_to_sensor': mount_vector()}]),
        Node(package='rviz2', executable='rviz2', name='manual_collision_rviz', output='screen',
             condition=IfCondition(value('rviz')),
             arguments=['-d', os.path.join(pkg, 'config', 'manual_collision_assist.rviz')],
             parameters=[{'use_sim_time': value('use_sim_time')}]),
    ])
