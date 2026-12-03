from launch import LaunchService,LaunchDescription
from launch.actions import GroupAction,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap,PushRosNamespace
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
prefix='/sc_pipeline_smoke'
topics=['/sc/status','/sc/global_offset','/sc/search_enabled','/sc/reset_search','/sc/map','/sc/query_raw','/sc/query_aligned','/sc/candidate_regions','/localization/status','/localization/mode','/localization/current_pose','/localization/map_to_odom','/localization/initial_offset','/localization/reset']
share=Path(get_package_share_directory('sc_global_localization'))
fixture=Path.home()/'indoor_uav_ws/tools/sc_gicp/check_yaw/ref'
args={'reference_dir':str(fixture),'map_pcd':str(fixture/'patches/0.pcd'),'cloud_topic':prefix+'/cloud','odom_topic':prefix+'/odom','publish_tf':'false','rviz':'false'}
service=LaunchService();service.include_launch_description(LaunchDescription([GroupAction([PushRosNamespace('sc_pipeline_smoke')]+[SetRemap(src=t,dst=prefix+t) for t in topics]+[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/localization_pipeline.launch.py')),launch_arguments=args.items())])]))
raise SystemExit(service.run())
