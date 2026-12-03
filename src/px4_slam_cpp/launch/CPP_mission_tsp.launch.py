from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    px4_namespace = LaunchConfiguration('px4_namespace')
    mission_file = LaunchConfiguration('mission_file')

    default_mission_file = PathJoinSubstitution([
        FindPackageShare('px4_slam_cpp'), 'mission_file', 'mission.json'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'px4_namespace',
            default_value=''),
        DeclareLaunchArgument('mission_file', default_value=default_mission_file),
        LogInfo(msg='Mission loading + waypoint ordering is implemented by mission_loader_manager.'),
        Node(
            package='px4_slam_cpp',
            executable='mission_loader_manager',
            name='mission_manager',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'px4_namespace': px4_namespace,
                'mission_file': mission_file,
            }]),
    ])
