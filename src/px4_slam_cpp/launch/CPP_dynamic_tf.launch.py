import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from px4_slam_cpp_launch import AXES, vehicle_argument, vehicle_default, mount_default, camera_default, mount_vector, sensor_default


def generate_launch_description():
    pkg = get_package_share_directory('px4_slam_cpp')
    use_sim_time = LaunchConfiguration('use_sim_time')
    px4_namespace = LaunchConfiguration('px4_namespace')

    return LaunchDescription([
        vehicle_argument(),
        *[DeclareLaunchArgument('fastlio_body_'+axis, default_value=mount_default(axis, .08 if axis=='z' else 0.)) for axis in AXES],
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_sensor_clock', default_value='false'),
        DeclareLaunchArgument('start_sensor_time_fixer', default_value=vehicle_default(False, True)),
        DeclareLaunchArgument('start_livox_cloud_bridge', default_value=vehicle_default(True, False)),
        DeclareLaunchArgument('fastlio_lidar_topic', default_value=sensor_default('lidar_topic')),
        DeclareLaunchArgument('perception_lidar_topic', default_value=sensor_default('perception_topic')),
        DeclareLaunchArgument('publish_radar_mounts', default_value=vehicle_default(False, True)),
        DeclareLaunchArgument('use_radar_sensors', default_value=vehicle_default(False, True)),
        DeclareLaunchArgument('use_rgb_camera', default_value=vehicle_default(True, False)),
        DeclareLaunchArgument('rgb_camera_config', default_value=camera_default()),
        DeclareLaunchArgument('sensor_clock_imu_topic', default_value=sensor_default('imu_topic')),
        DeclareLaunchArgument(
            'px4_namespace',
            default_value='',
            description='PX4 uXRCE-DDS namespace, e.g. px4_1.'),

        Node(package='px4_slam_cpp', executable='sensor_clock_bridge',
             name='sensor_clock_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('publish_sensor_clock')),
             parameters=[{'use_sim_time': False,
                          'imu_topic': LaunchConfiguration('sensor_clock_imu_topic')}]),

        # One owner per complete stack. Recorder-only launches create no bridge.
        # Keep raw CustomMsg (including point offsets) untouched for FAST-LIO.
        Node(package='mid360s_gazebo', executable='mid360s_cloud_bridge',
             name='mid360s_cloud_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('start_livox_cloud_bridge')),
             parameters=[{'use_sim_time': use_sim_time,
                          'input_topic': LaunchConfiguration('fastlio_lidar_topic'),
                          'output_topic': LaunchConfiguration('perception_lidar_topic')}]),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='tf_map_to_odom',
            arguments=['--frame-id','map','--child-frame-id','odom'],
            parameters=[{'use_sim_time': use_sim_time}]),

        Node(
            package='px4_slam_cpp',
            executable='odom_tf_publisher',
            name='odom_tf_publisher',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'use_sim_time': use_sim_time,
                'px4_namespace': px4_namespace,
            }]),

        Node(
            package='px4_slam_cpp',
            executable='radar_tf_publisher',
            name='radar_tf_publisher',
            output='screen',
            emulate_tty=True,
            parameters=[{'use_sim_time': use_sim_time,
                         'publish_radar_mounts': LaunchConfiguration('publish_radar_mounts'),
                         'lidar_xyz': mount_vector(AXES[:3]),
                         'lidar_rpy': mount_vector(AXES[3:])}]),

        Node(package='px4_slam_cpp', executable='camera_extrinsics_node',
             name='camera_extrinsics', output='screen',
             condition=IfCondition(LaunchConfiguration('use_rgb_camera')),
             parameters=[LaunchConfiguration('rgb_camera_config'), {'use_sim_time': use_sim_time}]),

        Node(
            package='px4_slam_cpp',
            executable='sensor_time_fixer',
            name='sensor_time_fixer',
            output='screen',
            emulate_tty=True,
            condition=IfCondition(LaunchConfiguration('start_sensor_time_fixer')),
            parameters=[{'use_sim_time': use_sim_time,
                         'use_radar_sensors': LaunchConfiguration('use_radar_sensors')}]),
    ])
