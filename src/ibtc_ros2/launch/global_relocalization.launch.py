"""Standalone iBTC, with optional localizer initialization."""
import pathlib
import tempfile
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    ws=pathlib.Path.home()/'indoor_uav_ws'
    config=yaml.safe_load((pathlib.Path(get_package_share_directory('localizer'))/'config/localizer.yaml').read_text())
    config.update(cloud_topic='/ibtc/body_cloud',odom_topic='/ibtc/odom',map_frame='ibtc_reference')
    path=pathlib.Path(tempfile.mkdtemp(prefix='ibtc_localizer_'))/'localizer.yaml';path.write_text(yaml.safe_dump(config))
    return LaunchDescription([
        DeclareLaunchArgument('trajectory_file'),DeclareLaunchArgument('vehicle_model',default_value='MB-01A'),
        DeclareLaunchArgument('enable_handoff',default_value='false'),
        DeclareLaunchArgument('reference_manifest',default_value=str(ws/'datasets/ibtc/derived/reference_20261102_175923_frontend_20261103_091557/offline/frames.txt')),
        Node(package='tf2_ros',executable='static_transform_publisher',name='ibtc_reference_display_frame',
             arguments=['--frame-id','ibtc_reference','--child-frame-id','ibtc_reference_display']),
        Node(package='ibtc_ros2',executable='online_node.py',output='screen',parameters=[{
            'trajectory_file':LaunchConfiguration('trajectory_file'),'reference_manifest':LaunchConfiguration('reference_manifest'),
            'vehicle_model':LaunchConfiguration('vehicle_model'),
            'enable_handoff':ParameterValue(LaunchConfiguration('enable_handoff'),value_type=bool)}]),
        Node(package='localizer',executable='localizer_node',namespace='ibtc_localizer',
             condition=IfCondition(LaunchConfiguration('enable_handoff')),output='screen',
             parameters=[{'config_path':str(path)}],remappings=[('/tf','/ibtc/localizer_tf')]),
    ])
