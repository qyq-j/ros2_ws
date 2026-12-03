"""SC initialization/recovery + existing localizer ICP tracking; no PX4 outputs."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    defaults={'nearby_confirmation':'true','rviz':'false','cloud_topic':'/btc/body_cloud','odom_topic':'/btc/odom','use_sim_time':'false',
              'candidate_regions':'6','region_separation':'8.0','seed_translation_step':'2.0','proposal_max_distance':'0.7','query_frames':'10','tracking_hz':'2.0','publish_tf':'true',
              'enable_bounded_reacquisition':'false','map_frame':'map'}
    arguments=[DeclareLaunchArgument('reference_dir'),DeclareLaunchArgument('map_pcd')]+[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
    sc_args={k:LaunchConfiguration(k) for k in ['nearby_confirmation','map_frame','reference_dir','map_pcd','rviz','cloud_topic','odom_topic','use_sim_time','candidate_regions','region_separation','seed_translation_step','proposal_max_distance','query_frames']}
    sc_args['managed_mode']='true'
    common={'map_frame':LaunchConfiguration('map_frame'),'map_pcd':LaunchConfiguration('map_pcd'),'cloud_topic':LaunchConfiguration('cloud_topic'),'odom_topic':LaunchConfiguration('odom_topic'),
            'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    return LaunchDescription(arguments+[
        Node(package='sc_global_localization',executable='localizer_tracking_node',name='localizer_tracking',output='screen',
             parameters=[common,{'update_hz':ParameterValue(LaunchConfiguration('tracking_hz'),value_type=float),
                                  'publish_tf':ParameterValue(LaunchConfiguration('publish_tf'),value_type=bool),
                                  'enable_bounded_reacquisition':ParameterValue(LaunchConfiguration('enable_bounded_reacquisition'),value_type=bool)}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('sc_global_localization'),'launch','sc_localizer.launch.py'])),launch_arguments=sc_args.items()),
        Node(package='sc_global_localization',executable='localization_coordinator',name='localization_coordinator',output='screen',
             parameters=[{'odom_topic':LaunchConfiguration('odom_topic')}])])
