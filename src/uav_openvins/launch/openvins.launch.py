from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'config_file': '',
        'left_topic': '/sim_camera/stereo/left/image_raw',
        'right_topic': '/sim_camera/stereo/right/image_raw',
        'imu_topic': '/sim/imu',
        'odom_topic': '/uav_vio/openvins_odom',
        'use_sim_time': 'true',
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        Node(
            package='uav_openvins',
            executable='openvins_node',
            output='screen',
            parameters=[{
                'config_file': ParameterValue(LaunchConfiguration('config_file'), value_type=str),
                'odom_topic': LaunchConfiguration('odom_topic'),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
            remappings=[
                (defaults['left_topic'], LaunchConfiguration('left_topic')),
                (defaults['right_topic'], LaunchConfiguration('right_topic')),
                (defaults['imu_topic'], LaunchConfiguration('imu_topic')),
            ],
        ),
    ])
