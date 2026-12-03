import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('localizer')
    config = LaunchConfiguration('config')
    map_pcd = LaunchConfiguration('map_pcd')
    use_current = LaunchConfiguration('use_current_pose')
    use_rviz = LaunchConfiguration('rviz')

    args = [
        DeclareLaunchArgument('config',
                              default_value=os.path.join(share, 'config', 'localizer.yaml')),
        DeclareLaunchArgument('map_pcd', default_value='',
                              description='已保存的地图 pcd 绝对路径'),
        DeclareLaunchArgument('init_x', default_value='0.0'),
        DeclareLaunchArgument('init_y', default_value='0.0'),
        DeclareLaunchArgument('init_z', default_value='0.0'),
        DeclareLaunchArgument('init_yaw', default_value='0.0'),
        DeclareLaunchArgument('init_pitch', default_value='0.0'),
        DeclareLaunchArgument('init_roll', default_value='0.0'),
        DeclareLaunchArgument('use_current_pose', default_value='false',
                              description='true 时用当前 lio_odom 位姿作初值'),
        DeclareLaunchArgument('odom_topic', default_value='/fastlio2/lio_odom'),
        DeclareLaunchArgument('rviz', default_value='false'),
    ]

    localizer = Node(
        package='localizer',
        executable='localizer_node',
        name='localizer_node',
        output='screen',
        parameters=[{'config_path': config}],
    )

    client = Node(
        package='localizer',
        executable='relocalize_client.py',
        name='relocalize_client',
        output='screen',
        parameters=[{
            'map_pcd': map_pcd,
            'init_x': LaunchConfiguration('init_x'),
            'init_y': LaunchConfiguration('init_y'),
            'init_z': LaunchConfiguration('init_z'),
            'init_yaw': LaunchConfiguration('init_yaw'),
            'init_pitch': LaunchConfiguration('init_pitch'),
            'init_roll': LaunchConfiguration('init_roll'),
            'use_current_pose': use_current,
            'odom_topic': LaunchConfiguration('odom_topic'),
        }],
    )

    rviz = Node(
        condition=IfCondition(use_rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(share, 'rviz', 'localizer.rviz')],
        output='screen',
    )

    return LaunchDescription(args + [localizer, client, rviz])