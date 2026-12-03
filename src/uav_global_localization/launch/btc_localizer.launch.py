from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('uav_global_localization'))
    defaults = {'map_dir': ('', str), 'use_sim_time': ('false', bool),
                'btc_config': (str(share/'config/btc_sim.yaml'), str),
                'cloud_topic': ('/livox/lidar_points', str), 'query_frames': ('10', int),
                'submap_stride': ('10', int), 'submap_half_frames': ('5', int),
                'confirmations': ('3', int), 'use_full_reference': ('true', bool),
                'top_k_candidates': ('3', int), 'max_query_age_s': ('60.0', float),
                'single_view_references': ('true', bool), 'tf_wait_timeout_s': ('0.3', float),
                'tf_queue_size': ('16', int), 'confirmation_tracking': ('true', bool),
                'geometric_seeding': ('true', bool)}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v[0]) for k, v in defaults.items()],
        Node(package='uav_global_localization', executable='btc_localizer', output='screen',
             parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=v[1])
                          for k, v in defaults.items()}])])
