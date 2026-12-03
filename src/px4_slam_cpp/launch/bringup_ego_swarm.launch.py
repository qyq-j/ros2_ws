from px4_slam_cpp_launch import vehicle_argument, vehicle_default, camera_default
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    px4_namespace = LaunchConfiguration('px4_namespace')
    rviz = LaunchConfiguration('rviz')
    mission_file = LaunchConfiguration('mission_file')
    map_size_x = LaunchConfiguration('ego_map_size_x')
    map_size_y = LaunchConfiguration('ego_map_size_y')
    map_size_z = LaunchConfiguration('ego_map_size_z')
    local_update_xy = LaunchConfiguration('ego_local_update_range_xy')
    local_update_z = LaunchConfiguration('ego_local_update_range_z')
    rolling_threshold = LaunchConfiguration('ego_rolling_recenter_threshold')
    planning_horizon = LaunchConfiguration('ego_planning_horizon')
    max_vel = LaunchConfiguration('ego_max_vel')
    max_acc = LaunchConfiguration('ego_max_acc')
    resolution = LaunchConfiguration('ego_resolution')
    inflation = LaunchConfiguration('ego_inflation')
    pkg = get_package_share_directory('px4_slam_cpp')
    bridge_pkg = get_package_share_directory('px4_slam_ego_bridge')

    tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'CPP_dynamic_tf.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time, 'px4_namespace': px4_namespace,
            'vehicle_model': LaunchConfiguration('vehicle_model'),
            'publish_sensor_clock': LaunchConfiguration('publish_sensor_clock'),
            'publish_radar_mounts': LaunchConfiguration('use_radar_sensors'),
            'use_radar_sensors': LaunchConfiguration('use_radar_sensors'),
            'use_rgb_camera': LaunchConfiguration('use_rgb_camera'),
            'rgb_camera_config': LaunchConfiguration('rgb_camera_config')}.items())
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'CPP_sensors_filters.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time, 'use_radar_sensors': LaunchConfiguration('use_radar_sensors')}.items())
    mission_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'navigation_ego_swarm.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'px4_namespace': px4_namespace,
            'mission_file': mission_file,
            'ego_map_size_x': map_size_x,
            'ego_map_size_y': map_size_y,
            'ego_map_size_z': map_size_z,
            'ego_local_update_range_xy': local_update_xy,
            'ego_local_update_range_z': local_update_z,
            'ego_rolling_recenter_threshold': rolling_threshold,
            'ego_planning_horizon': planning_horizon,
            'ego_max_vel': max_vel,
            'ego_max_acc': max_acc,
            'ego_resolution': resolution,
            'ego_inflation': inflation,
        }.items())

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(bridge_pkg, 'config', 'ego_planning.rviz')],
        parameters=[{'use_sim_time': use_sim_time}], condition=IfCondition(rviz))

    return LaunchDescription([
        vehicle_argument(),
        DeclareLaunchArgument('publish_sensor_clock', default_value='false'),
        DeclareLaunchArgument('use_radar_sensors', default_value=vehicle_default(False, True)),
        DeclareLaunchArgument('use_rgb_camera', default_value=vehicle_default(True, False)),
        DeclareLaunchArgument('rgb_camera_config', default_value=camera_default()),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('px4_namespace', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('ego_map_size_x', default_value='25.0'),
        DeclareLaunchArgument('ego_map_size_y', default_value='25.0'),
        DeclareLaunchArgument('ego_map_size_z', default_value='15.0'),
        DeclareLaunchArgument('ego_local_update_range_xy', default_value='9.0'),
        DeclareLaunchArgument('ego_local_update_range_z', default_value='6.0'),
        DeclareLaunchArgument('ego_rolling_recenter_threshold', default_value='2.0'),
        DeclareLaunchArgument('ego_planning_horizon', default_value='7.5'),
        DeclareLaunchArgument('ego_max_vel', default_value='1.0'),
        DeclareLaunchArgument('ego_max_acc', default_value='1.0'),
        DeclareLaunchArgument('ego_resolution', default_value='0.10'),
        DeclareLaunchArgument('ego_inflation', default_value='0.15'),
        DeclareLaunchArgument(
            'mission_file',
            default_value=os.path.join(pkg, 'mission_file', 'mission.json')),
        tf_launch, sensors_launch, mission_launch, rviz_node,
    ])
