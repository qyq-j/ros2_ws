from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('output_topic', default_value='/livox/lidar_points'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='mid360s_gazebo', executable='mid360s_cloud_bridge',
             name='mid360s_cloud_bridge', output='screen',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                          'input_topic': LaunchConfiguration('input_topic'),
                          'output_topic': LaunchConfiguration('output_topic')}]),
    ])
