from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    share=FindPackageShare('sc_global_localization')
    required=[DeclareLaunchArgument('reference_dir', description='Directory containing poses.txt and patches/'),
              DeclareLaunchArgument('map_pcd', description='Full reference map, same coordinate system as poses.txt')]
    defaults={'nearby_confirmation':'true','managed_mode':'false','rviz':'false','cloud_topic':'/btc/body_cloud','odom_topic':'/btc/odom',
              'map_frame':'map','scene_directory':'','scene_context_required':'false','scene_owned_search':'false',
              'use_sim_time':'false','query_frames':'10','candidate_regions':'6',
              'region_separation':'8.0','seed_translation_step':'2.0','proposal_max_distance':'0.7'}
    params=[PathJoinSubstitution([share,'config','sc.yaml']),
            {k:LaunchConfiguration(k) for k in ['reference_dir','map_pcd','cloud_topic','odom_topic','map_frame','scene_directory']} ,
            {'nearby_confirmation':ParameterValue(LaunchConfiguration('nearby_confirmation'),value_type=bool),
             'managed_mode':ParameterValue(LaunchConfiguration('managed_mode'),value_type=bool),
             'scene_context_required':ParameterValue(LaunchConfiguration('scene_context_required'),value_type=bool),
             'scene_owned_search':ParameterValue(LaunchConfiguration('scene_owned_search'),value_type=bool),
             'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool),
             **{k:ParameterValue(LaunchConfiguration(k),value_type=float) for k in ['region_separation','seed_translation_step','proposal_max_distance']},
             'candidate_regions':ParameterValue(LaunchConfiguration('candidate_regions'),value_type=int),
             'query_frames':ParameterValue(LaunchConfiguration('query_frames'),value_type=int)}]
    return LaunchDescription(required+[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[
        Node(package='sc_global_localization',executable='sc_localizer',name='sc_global_localizer',
             parameters=params,additional_env={'OMP_NUM_THREADS':'2','OPENBLAS_NUM_THREADS':'1','PYTHONNOUSERSITE':'1'},output='screen',sigterm_timeout='30'),
        Node(package='rviz2',executable='rviz2',condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d',PathJoinSubstitution([share,'rviz','sc_online.rviz'])],
             parameters=[{'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}])])
