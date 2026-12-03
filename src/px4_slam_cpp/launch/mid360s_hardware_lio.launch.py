"""Physical Mid360S + SI IMU + independent FAST-LIO. No PX4, EV or flight nodes."""
import ipaddress
import json
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    value=lambda key:LaunchConfiguration(key).perform(context)
    lidar_ip=str(ipaddress.IPv4Address(value('lidar_ip')))
    host_ip=str(ipaddress.IPv4Address(value('host_ip')))
    driver=Path(get_package_share_directory('livox_ros_driver2'))
    slam=Path(get_package_share_directory('px4_slam_cpp'))
    assist=Path(get_package_share_directory('px4_collision_assist'))
    config=json.loads((driver/'config/MID360s_config.json').read_text())
    config['Mid360s']['host_net_info'][0]['host_ip']=host_ip
    config['lidar_configs'][0]['ip']=lidar_ip
    folder=Path(tempfile.mkdtemp(prefix='mid360s_hardware_'))
    network=folder/'network.json';network.write_text(json.dumps(config,indent=2)+'\n')
    return [
        LogInfo(msg=f'PHYSICAL_MID360S: {lidar_ip} -> {host_ip}; config={network}; independent LIO, no PX4'),
        Node(package='livox_ros_driver2',executable='livox_ros_driver2_node',name='livox_hardware_driver',
            output='screen',parameters=[{'xfer_format':1,'multi_topic':0,'data_src':0,
                'publish_freq':10.0,'output_data_type':0,'frame_id':'mid360s_lidar',
                'user_config_path':str(network),'lvx_file_path':'','cmdline_input_bd_code':''}],
            remappings=[('/livox/imu','/livox/imu_native')]),
        Node(package='px4_slam_cpp',executable='livox_imu_si',name='livox_imu_si',output='screen',
            parameters=[{'use_sim_time':False,'input_topic':'/livox/imu_native',
                'output_topic':'/livox/imu','acceleration_scale':9.80665,'output_frame':'mid360s_imu'}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam/'launch/fastlio_runtime.launch.py')),
            launch_arguments={'vehicle_model':'iris_mr20_2mmw','use_sim_time':'false',
                'fastlio_start':'true','fastlio_global_backend':'false','fastlio_pcd_save':'false',
                'fastlio_params_file':value('fastlio_params_file'),
                'fastlio_lidar_topic':'/livox/lidar','fastlio_imu_topic':'/livox/imu',
                'fastlio_imu_reliable':'false','fastlio_reference_pose_assist':'false',
                'fastlio_reference_motion_calibration':'false',
                **{'fastlio_body_'+axis:'0.0' for axis in ('x','y','z','roll','pitch','yaw')}}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(assist/'launch/mid360s_hardware_obstacle.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_horizontal_obstacle'))),
    ]


def generate_launch_description():
    slam=Path(get_package_share_directory('px4_slam_cpp'))
    return LaunchDescription([
        DeclareLaunchArgument('lidar_ip',default_value='192.0.2.37'),
        DeclareLaunchArgument('host_ip',default_value='192.0.2.220'),
        DeclareLaunchArgument('start_horizontal_obstacle',default_value='false',
                             description='Bare sensor horizontal candidates only; never publishes to PX4.'),
        DeclareLaunchArgument('fastlio_params_file',default_value=str(slam/'config/fastlio_mid360s_hardware.yaml')),
        OpaqueFunction(function=start),
    ])
