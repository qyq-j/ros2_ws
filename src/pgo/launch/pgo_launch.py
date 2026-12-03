import launch
import launch_ros.actions
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    lio_config = LaunchConfiguration("lio_config")
    pgo_config = LaunchConfiguration("pgo_config")
    use_rviz = LaunchConfiguration("use_rviz")

    return launch.LaunchDescription(
        [
            DeclareLaunchArgument(
                "lio_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("fastlio2"), "config", "lio.yaml"]
                ),
                description="LIO 参数文件；仿真用 lio_sim.yaml",
            ),
            DeclareLaunchArgument(
                "pgo_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("pgo"), "config", "pgo.yaml"]
                ),
                description="PGO 参数文件",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="是否同时启动 rviz2",
            ),
            launch_ros.actions.Node(
                package="fastlio2",
                namespace="fastlio2",
                executable="lio_node",
                name="lio_node",
                output="screen",
                parameters=[{"config_path": lio_config}],
            ),
            launch_ros.actions.Node(
                package="pgo",
                namespace="pgo",
                executable="pgo_node",
                name="pgo_node",
                output="screen",
                parameters=[{"config_path": pgo_config}],
            ),
            launch_ros.actions.Node(
                package="rviz2",
                namespace="pgo",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=[
                    "-d",
                    PathJoinSubstitution([FindPackageShare("pgo"), "rviz", "pgo.rviz"]),
                ],
                condition=IfCondition(use_rviz),
            ),
        ]
    )