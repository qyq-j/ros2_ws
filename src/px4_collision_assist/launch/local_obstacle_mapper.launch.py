"""Live deskewed pointcloud-only horizontal assistance; candidate output by default."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from px4_collision_assist_launch import AXES, vehicle_argument, mount_default, mount_vector


def generate_launch_description():
    pkg = get_package_share_directory('px4_collision_assist')
    val = LaunchConfiguration
    return LaunchDescription([
        vehicle_argument(),
        *[DeclareLaunchArgument('fastlio_body_' + a, default_value=mount_default(a)) for a in AXES],
        *[DeclareLaunchArgument('sensor_' + a, default_value=val('fastlio_body_' + a)) for a in AXES],
        DeclareLaunchArgument('px4_namespace', default_value='uav_1'),
        DeclareLaunchArgument('map_source', default_value='realtime'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_to_px4', default_value='false',
                              description='FALSE by default. TRUE only after verifying sole obstacle_distance publisher.'),
        DeclareLaunchArgument('config_file',
                              default_value=os.path.join(pkg, 'config', 'local_obstacle_mapper.yaml')),
        Node(package='px4_collision_assist', executable='local_obstacle_mapper',
             name='local_obstacle_mapper', output='screen',
             parameters=[val('config_file'), os.path.join(pkg, 'config', 'mb01a_rotor_geometry.yaml'), {
                 'use_sim_time': ParameterValue(val('use_sim_time'), value_type=bool),
                 'px4_namespace': val('px4_namespace'),
                 'map_source': val('map_source'),
                 'base_to_sensor': mount_vector(),
                 'publish_to_px4': ParameterValue(val('publish_to_px4'), value_type=bool),

             }]),
    ])
