import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    px4_namespace = LaunchConfiguration('px4_namespace')
    rviz = LaunchConfiguration('rviz')

    pkg = get_package_share_directory('px4_slam_cpp')
    bridge_pkg = get_package_share_directory('px4_slam_ego_bridge')

    tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'CPP_dynamic_tf.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'px4_namespace': px4_namespace,
        }.items())

    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'CPP_sensors_filters.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    rviz_node = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', os.path.join(bridge_pkg, 'config', 'ego_planning.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('px4_namespace', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        LogInfo(msg='=== Stage 1: sensor preprocessing + time alignment + TF + cloud fusion ==='),
        tf_launch,
        sensors_launch,
        rviz_node,
    ])
