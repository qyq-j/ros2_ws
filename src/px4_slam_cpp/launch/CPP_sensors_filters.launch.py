from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from px4_slam_cpp_launch import vehicle_argument, sensor_default


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    filters = [
        ('filter_front', '/mr20_front_pc/fixed', '/mr20_front/filtered', 0.50, 0.05),
        ('filter_left', '/mr20_left_pc/fixed', '/mr20_left/filtered', 0.35, 0.05),
        ('filter_right', '/mr20_right_pc/fixed', '/mr20_right/filtered', 0.35, 0.05),
        ('filter_back', '/mr20_back_pc/fixed', '/mr20_back/filtered', 0.35, 0.05),
        ('mid360s', LaunchConfiguration('perception_lidar_topic'), '/unitree_lidar/filtered', 1.00, -5.0),
    ]

    actions = [vehicle_argument(),
               DeclareLaunchArgument('perception_lidar_topic', default_value=sensor_default('perception_topic')),
               DeclareLaunchArgument('use_sim_time', default_value='false'),
               DeclareLaunchArgument('use_radar_sensors', default_value='true')]
    for name, input_topic, output_topic, ego_radius, ground_margin in filters:
        actions.append(Node(
            package='px4_slam_cpp',
            executable='mr20_filter',
            name=name,
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_radar_sensors')) if name!='mid360s' else None,
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': input_topic,
                'output_topic': output_topic,
                'ego_radius': ego_radius,
                'ground_margin': ground_margin,
                'publish_empty_cloud': True,
            }]))

    actions.append(Node(
        package='px4_slam_cpp',
        executable='merge_pointclouds',
        name='merge_pointcloud',
        output='screen',
        emulate_tty=True,
        parameters=[{'use_sim_time': use_sim_time,
                     'use_radar_sensors': LaunchConfiguration('use_radar_sensors')}]))

    return LaunchDescription(actions)
