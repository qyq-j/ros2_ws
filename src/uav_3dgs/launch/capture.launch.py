"""Read current calibration/config; record only, never start a frontend/control."""
import sys
from pathlib import Path
import numpy as np
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory,get_package_prefix


def setup(context):
    value=lambda k:LaunchConfiguration(k).perform(context)
    ws=Path(value('workspace')).expanduser().resolve()
    sys.path.insert(0,str(Path(get_package_prefix('ibtc_ros2'))/'lib/ibtc_ros2'))
    from model_calibration import calibration
    Rcl,Pcl=calibration(ws,value('vehicle_model'))
    share=Path(get_package_share_directory('fast_livo'))
    camera=yaml.safe_load((share/'config/camera_sim.yaml').read_text())['/laserMapping']['ros__parameters']['camera']
    config=yaml.safe_load((share/'config/sim.yaml').read_text())['/laserMapping']['ros__parameters']
    ext=config['extrin_calib'];Ril=np.array(ext['extrinsic_R']).reshape(3,3);til=np.array(ext['extrinsic_T'])
    Rci=Rcl@Ril.T;tci=Pcl-Rci@til
    settings={'session_dir':value('session_dir'),'image_topic':config['common']['img_topic'],
              'odom_topic':value('odom_topic'),'cloud_topic':value('cloud_topic'),
              'frontend_node':value('frontend_node'),'world_frame':'camera_init','body_frame':'fastlivo_body',
              'width':int(camera['cam_width']),'height':int(camera['cam_height']),
              'intrinsics':[float(camera[k]) for k in ['cam_fx','cam_fy','cam_cx','cam_cy']],
              'distortion':[float(camera[k]) for k in ['cam_d0','cam_d1','cam_d2','cam_d3']],
              'R_camera_body':Rci.reshape(-1).tolist(),'t_camera_body':tci.tolist(),
              'expected_Rcl':Rcl.reshape(-1).tolist(),'expected_Pcl':Pcl.tolist(),
              'expected_Ril':Ril.reshape(-1).tolist(),'expected_til':til.tolist(),
              'vehicle_model':value('vehicle_model'),'config_source':str(share),
              'image_interval':float(value('image_interval')),'max_frames':int(value('max_frames')),
              'image_time_offset':float(config['time_offset']['img_time_offset'])+float(config['time_offset']['exposure_time_init'])}
    if float(camera.get('scale',1.))!=1.:raise ValueError('capture currently requires camera.scale=1; resize/calibration must be explicit')
    return [Node(package='uav_3dgs',executable='capture',output='screen',parameters=[settings])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('session_dir'),
        DeclareLaunchArgument('workspace',default_value=str(Path.home()/'indoor_uav_ws')),
        DeclareLaunchArgument('vehicle_model',default_value='MB-01A'),
        DeclareLaunchArgument('frontend_node',default_value='/laserMapping'),
        DeclareLaunchArgument('odom_topic',default_value='/btc/odom'),
        DeclareLaunchArgument('cloud_topic',default_value='/btc/body_cloud'),
        DeclareLaunchArgument('image_interval',default_value='0.5'),
        DeclareLaunchArgument('max_frames',default_value='300'),OpaqueFunction(function=setup)])
