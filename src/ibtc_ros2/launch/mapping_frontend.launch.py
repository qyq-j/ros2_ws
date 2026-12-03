"""Standalone FAST-LIVO2 calibrated for the selected Gazebo model."""
import pathlib
import sys
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory,get_package_prefix

def setup(context):
    sys.path.insert(0,str(pathlib.Path(get_package_prefix('ibtc_ros2'))/'lib/ibtc_ros2'))
    from model_calibration import calibration
    ws=pathlib.Path.home()/'indoor_uav_ws';share=pathlib.Path(get_package_share_directory('fast_livo'))
    trajectory_text=LaunchConfiguration('trajectory_file').perform(context).strip()
    trajectory=None
    if trajectory_text:
        trajectory=pathlib.Path(trajectory_text).expanduser().resolve()
        expected=ws/'src/FASTLIO2_ROS2/fast_livo/Log/result';expected.mkdir(parents=True,exist_ok=True)
        if trajectory.parent!=expected or trajectory.suffix!='.txt':raise ValueError('trajectory_file must be a .txt in '+str(expected))
        if trajectory.exists() and trajectory.stat().st_size:raise ValueError('Choose a fresh trajectory_file')
    vehicle_model = LaunchConfiguration('vehicle_model').perform(context)
    R,P=calibration(ws,vehicle_model)
    image_topic = '/sim_camera/stereo/left/image_raw' if vehicle_model == 'MB-02' else '/sim_camera/rgb/image_raw'
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    bounded = LaunchConfiguration('bounded_memory').perform(context).lower() == 'true'
    save_pcd = LaunchConfiguration('pcd_save_en').perform(context).lower() == 'true'
    if bounded and save_pcd:
        raise ValueError('Full in-memory PCD saving requires bounded_memory:=false; localization tests should use pcd_save_en:=false')
    limits = {'memory.bounded': bounded}
    if bounded:
        limits.update({'local_map.map_sliding_en': True, 'local_map.half_map_size': 80,
                       'local_map.sliding_thresh': 4.0,
                       'memory.max_visual_points': int(LaunchConfiguration('max_visual_points').perform(context)),
                       'memory.retained_image_frames': int(LaunchConfiguration('retained_image_frames').perform(context)),
                       'memory.max_lio_voxels': int(LaunchConfiguration('max_lio_voxels').perform(context))})
    return [Node(package='fast_livo',executable='fastlivo_mapping',name='laserMapping',output='screen',sigterm_timeout='120',sigkill_timeout='20',
        parameters=[str(share/'config/sim.yaml'),str(share/'config/camera_sim.yaml'),{
            'common.img_topic': image_topic, 'use_sim_time': use_sim_time,
            'evo.pose_output_en':trajectory is not None,'evo.seq_name':trajectory.stem if trajectory else '01',
            'publish.btc_inputs_en':LaunchConfiguration('publish_btc_inputs').perform(context).lower()=='true',
            'uav.gravity_align_en':LaunchConfiguration('gravity_align_en').perform(context).lower()=='true',
            'pcd_save.pcd_save_en':LaunchConfiguration('pcd_save_en').perform(context).lower()=='true',
            'extrin_calib.Rcl':R.reshape(-1).tolist(),'extrin_calib.Pcl':P.tolist()}, limits],
        remappings=[('/aft_mapped_to_init','/fastlio2/lio_odom'),
                    ('/fastlivo/body_cloud','/btc/body_cloud'),('/fastlivo/odom','/btc/odom')]),
        Node(package='rviz2',executable='rviz2',condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d',LaunchConfiguration('rviz_config').perform(context)],
             parameters=[{'use_sim_time': use_sim_time}])]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('trajectory_file',default_value=''),DeclareLaunchArgument('vehicle_model',default_value='MB-01A'),
        DeclareLaunchArgument('publish_btc_inputs',default_value='false'),
        DeclareLaunchArgument('bounded_memory', default_value='true'),
        DeclareLaunchArgument('max_visual_points', default_value='40000'),
        DeclareLaunchArgument('retained_image_frames', default_value='600'),
        DeclareLaunchArgument('max_lio_voxels', default_value='20000'),
        DeclareLaunchArgument('rviz',default_value='false'),DeclareLaunchArgument('rviz_config',default_value=str(pathlib.Path(get_package_share_directory('ibtc_ros2'))/'rviz/frontend_live.rviz')),DeclareLaunchArgument('pcd_save_en',default_value='false'),
        DeclareLaunchArgument('gravity_align_en',default_value='true'),
        DeclareLaunchArgument('use_sim_time',default_value='false'),OpaqueFunction(function=setup)])
