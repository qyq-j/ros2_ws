import pathlib
import uuid
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    raise RuntimeError('Use separate global_relocalization.launch.py and mapping_frontend.launch.py; see SPLIT_START.md')
    ws=pathlib.Path.home()/'indoor_uav_ws'
    share=pathlib.Path(get_package_share_directory('fast_livo'))
    seq='ibtc_online_'+uuid.uuid4().hex
    directory=ws/'src/FASTLIO2_ROS2/fast_livo/Log/result'
    directory.mkdir(parents=True,exist_ok=True)
    trajectory=directory/(seq+'.txt')
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='false'),
        DeclareLaunchArgument('reference_manifest',default_value=str(ws/'datasets/ibtc/derived/reference_20261102_175923_frontend_20261103_091557/offline/frames.txt')),
        LogInfo(msg='Current sensor-time trajectory: '+str(trajectory)),
        # Register the independent reference frame in TF for RViz discovery.
        # This does not assert any alignment with camera_init or the aircraft.
        Node(package='tf2_ros',executable='static_transform_publisher',name='ibtc_reference_display_frame',
             arguments=['--x','0','--y','0','--z','0','--roll','0','--pitch','0','--yaw','0',
                        '--frame-id','ibtc_reference','--child-frame-id','ibtc_reference_display']),
        Node(package='fast_livo',executable='fastlivo_mapping',name='laserMapping',output='screen',
             parameters=[str(share/'config/sim.yaml'),str(share/'config/camera_sim.yaml'),
                         {'evo.pose_output_en':True,'evo.seq_name':seq,'pcd_save.pcd_save_en':False,
                          'pcd_save.colmap_output_en':False,'extrin_calib.Pcl':[0.0,-0.06,-0.112]}],
             remappings=[('/aft_mapped_to_init','/fastlio2/lio_odom')]),
        Node(package='fast_livo',executable='world_to_body.py',name='world_to_body',output='screen'),
        Node(package='ibtc_ros2',executable='online_node.py',name='ibtc_online_test',output='screen',
             parameters=[{'trajectory_file':str(trajectory),'reference_manifest':LaunchConfiguration('reference_manifest')}]),
        Node(package='rviz2',executable='rviz2',condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d',str(share/'rviz_cfg/fast_livo2.rviz')]),
    ])
