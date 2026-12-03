"""Always-on GNSS-denied survey positioning; NO recording or autonomous flight nodes.

Start once after PX4/Agent boot. Keep this launch running throughout Position
manual survey and stop-recording. The separate record-only scene launch may
start/stop without restarting LIO, EV, PX4 odometry, clock, TF or obstacle assist.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler, EmitEvent, OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from px4_slam_cpp_launch import vehicle_argument, model_mount, camera_default, sensor_default


def _check_model(context):
    model = LaunchConfiguration('vehicle_model').perform(context)
    if model != 'MB-01A':
        raise ValueError('gnssless_survey_localization requires vehicle_model:=MB-01A')
    sim_evidence = LaunchConfiguration('manual_assist_use_sim_ray_evidence').perform(context).lower()
    if sim_evidence == 'true' and LaunchConfiguration('use_sim_time').perform(context).lower() != 'true':
        raise ValueError('Simulation no-return evidence requires use_sim_time:=true; physical CustomMsg is hit-only')
    return []


def generate_launch_description():
    pkg = get_package_share_directory('px4_slam_cpp')
    assist_pkg = get_package_share_directory('px4_collision_assist')
    v = LaunchConfiguration
    # Fatal node exits must shut down localization rather than leave partial
    # sensor/flight-related infrastructure silently running.
    bridge = Node(package='px4_slam_ego_bridge', executable='lio_px4_ev_bridge',
                  name='lio_px4_ev_bridge', output='screen', parameters=[{
                      'use_sim_time': v('use_sim_time'),
                      'px4_namespace': v('px4_namespace'),
                      'base_to_lio_body': list(model_mount('MB-01A')['base_to_fastlio_body']),
                      'lio_odom_topic': '/Odometry',
                      'tracking_status_topic': '/fastlio/tracking_status',
                      'pose_frame_mode': v('gnssless_ev_pose_frame'),
                      'gravity_align_mode': 'stationary_imu',
                      'gravity_imu_topic': v('fastlio_imu_topic'),
                  }])
    return LaunchDescription([
        vehicle_argument(),
        DeclareLaunchArgument('px4_namespace', default_value='uav_1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('publish_sensor_clock', default_value='false'),
        DeclareLaunchArgument('fastlio_params_file',
                              default_value=os.path.join(get_package_share_directory('mid360s_gazebo'), 'config', 'fastlio_mid360s_sim.yaml'),
                              description='Select FAST-LIO YAML without changing original survey profile.'),
        DeclareLaunchArgument('fastlio_lidar_topic', default_value='/livox/lidar'),
        DeclareLaunchArgument('fastlio_imu_topic', default_value='/livox/imu'),
        DeclareLaunchArgument('perception_lidar_topic', default_value=sensor_default('perception_topic')),
        DeclareLaunchArgument('start_livox_cloud_bridge', default_value='true'),
        DeclareLaunchArgument('fastlio_imu_reliable', default_value='false'),
        DeclareLaunchArgument('fastlio_startup_stable_s', default_value='5.0'),
        DeclareLaunchArgument('fastlio_startup_min_frames', default_value='50'),
        DeclareLaunchArgument('fastlio_history_accumulate', default_value='true'),
        DeclareLaunchArgument('fastlio_history_publish', default_value='true'),
        DeclareLaunchArgument('fastlio_path_en', default_value='true'),
        DeclareLaunchArgument('start_flight_path', default_value='true'),
        DeclareLaunchArgument('gnssless_ev_pose_frame', default_value='local_ned'),
        DeclareLaunchArgument('use_rgb_camera', default_value='true'),
        DeclareLaunchArgument('enable_legacy_manual_assist', default_value='true',
            description='Enable raw-live-cloud horizontal Position assist; newer dashboard sets false'),
        DeclareLaunchArgument('manual_assist_use_sim_ray_evidence', default_value='false',
            description='Opt-in Mid360S simulator PointCloud2 with real hit/no-return evidence; never use for physical lidar'),
        DeclareLaunchArgument('manual_assist_sim_ray_topic', default_value='/mid360s/obstacle_ray_cloud'),
        DeclareLaunchArgument('manual_assist_corridor_mode', default_value='false',
            description='Pair raw radial bins with verified PX4 CP_CORRIDOR=1; do not enable separately'),
        OpaqueFunction(function=_check_model),
        DeclareLaunchArgument('manual_assist_rviz', default_value='false',
            description='Show original horizontal collision-assist RViz panel; no extra obstacle publisher'),
        DeclareLaunchArgument('rgb_camera_config', default_value=camera_default()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'CPP_dynamic_tf.launch.py')),
            launch_arguments={
                'vehicle_model': v('vehicle_model'),
                'use_sim_time': v('use_sim_time'),
                'px4_namespace': v('px4_namespace'),
                'publish_sensor_clock': v('publish_sensor_clock'),
                'sensor_clock_imu_topic': v('fastlio_imu_topic'),
                'fastlio_lidar_topic': v('fastlio_lidar_topic'),
                'perception_lidar_topic': v('perception_lidar_topic'),
                'start_livox_cloud_bridge': v('start_livox_cloud_bridge'),
                'start_sensor_time_fixer': 'false',
                'use_radar_sensors': 'false', 'publish_radar_mounts': 'false',
                'use_rgb_camera': v('use_rgb_camera'),
                'rgb_camera_config': v('rgb_camera_config'),
            }.items()),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='survey_enu_tf', arguments=[
                 '--yaw', '-1.5707963267948966', '--frame-id', 'map', '--child-frame-id', 'ego_map']),
        Node(package='px4_slam_ego_bridge', executable='ego_odom_bridge',
             name='survey_odom', parameters=[{'use_sim_time': v('use_sim_time')}]),
        Node(package='px4_slam_ego_bridge', executable='ego_flight_path_node',
             name='survey_flight_path', condition=IfCondition(v('start_flight_path')), parameters=[{
                 'use_sim_time': v('use_sim_time'),
                 'input_topic': '/ego/odom', 'output_topic': '/ego/flight_path'}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'fastlio_runtime.launch.py')),
            launch_arguments={
                'vehicle_model': v('vehicle_model'),
                'use_sim_time': v('use_sim_time'),
                'fastlio_start': 'true',
                'fastlio_global_backend': 'false',
                'fastlio_history_accumulate': v('fastlio_history_accumulate'),
                'fastlio_history_publish': v('fastlio_history_publish'),
                'fastlio_path_en': v('fastlio_path_en'),
                'fastlio_lidar_topic': v('fastlio_lidar_topic'),
                'fastlio_imu_topic': v('fastlio_imu_topic'),
                'fastlio_imu_reliable': v('fastlio_imu_reliable'),
                'fastlio_startup_stable_s': v('fastlio_startup_stable_s'),
                'fastlio_startup_min_frames': v('fastlio_startup_min_frames'),
                'fastlio_params_file': v('fastlio_params_file'),
                'fastlio_reference_pose_assist': 'false',
                'fastlio_reference_motion_calibration': 'false',
                'fastlio_pcd_save': 'false',
            }.items()),
        bridge,
        RegisterEventHandler(OnProcessExit(target_action=bridge,
            on_exit=[EmitEvent(event=Shutdown(reason='Independent LIO EV bridge exited'))])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(assist_pkg, 'launch', 'manual_collision_assist.launch.py')),
            condition=IfCondition(v('enable_legacy_manual_assist')),
            launch_arguments={
                'vehicle_model': v('vehicle_model'),
                'px4_namespace': v('px4_namespace'),
                'use_sim_time': v('use_sim_time'),
                'start_sensor_pipeline': 'false',
                'publish_sensor_clock': 'false',
                'use_gazebo_rays': 'false',
                'use_ray_evidence': v('manual_assist_use_sim_ray_evidence'),
                'cloud_topic': PythonExpression([
                    "'", v('manual_assist_sim_ray_topic'), "' if '",
                    v('manual_assist_use_sim_ray_evidence'), "'.lower() == 'true' else '",
                    v('perception_lidar_topic'), "'"]),
                'odometry_topic': '/odom',
                'position_mode_only': 'true',
                'corridor_mode': v('manual_assist_corridor_mode'),
                'rviz': v('manual_assist_rviz'),
            }.items()),
        LogInfo(msg='GNSSLESS_LOCALIZATION: persist FAST-LIO + EV; Position collision assist is optional. '
                    'Start record_external_localization:=true only AFTER EKF2 stable. '
                    'Stopping the separate recorder MUST NOT stop this launch.'),
    ])
