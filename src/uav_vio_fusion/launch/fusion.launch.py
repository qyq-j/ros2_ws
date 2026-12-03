from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    defaults = {
        'lio_topic': '/btc/odom',
        'vio_topic': '/odom',
        'imu_topic': '/sim/imu',
        'use_sim_time': 'true',
        'config': PathJoinSubstitution([FindPackageShare('uav_vio_fusion'), 'config', 'fusion.yaml']),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        Node(
            package='uav_vio_fusion', executable='fuse_odometry', name='uav_vio_fusion', output='screen',
            parameters=[LaunchConfiguration('config'), {
                'lio_topic': LaunchConfiguration('lio_topic'),
                'vio_topic': LaunchConfiguration('vio_topic'),
                'imu_topic': LaunchConfiguration('imu_topic'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
    ])
