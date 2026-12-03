from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("pgo")
    pgo_config = LaunchConfiguration("pgo_config")
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription([
        DeclareLaunchArgument(
            "pgo_config",
            default_value=PathJoinSubstitution([share, "config", "pgo_fastlivo2.yaml"]),
        ),
        DeclareLaunchArgument("use_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("dense_rgb", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("rgb_spool_limit_mib", default_value="2048"),
        Node(
            package="pgo",
            executable="pgo_node",
            name="pgo_node",
            output="screen",
            parameters=[{
                "config_path": pgo_config,
                "dense_rgb": ParameterValue(LaunchConfiguration("dense_rgb"), value_type=bool),
                "rgb_spool_limit_mib": ParameterValue(
                    LaunchConfiguration("rgb_spool_limit_mib"), value_type=int
                ),
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="fastlivo_pgo_rviz",
            output="screen",
            arguments=["-d", PathJoinSubstitution([share, "rviz", "fastlivo_pgo.rviz"])],
            condition=IfCondition(use_rviz),
        ),
    ])
