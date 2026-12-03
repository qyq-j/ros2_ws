import os
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from px4_slam_cpp_launch import AXES, vehicle_argument, mount_default, sensor_default


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _start_fastlio(context):
    start = _as_bool(LaunchConfiguration('fastlio_start').perform(context))
    if not start:
        return [LogInfo(msg='FAST-LIO internal start disabled; expecting /Odometry and registered body scans from an external FAST-LIO instance.')]

    params_file = LaunchConfiguration('fastlio_params_file').perform(context).strip()
    lidar_topic = LaunchConfiguration('fastlio_lidar_topic').perform(context).strip()
    imu_topic = LaunchConfiguration('fastlio_imu_topic').perform(context).strip()
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    map_file_path = LaunchConfiguration('fastlio_map_file_path').perform(context).strip()
    pcd_save = _as_bool(LaunchConfiguration('fastlio_pcd_save').perform(context))
    reference_assist = LaunchConfiguration('fastlio_reference_pose_assist').perform(context).strip()
    offline_native = _as_bool(LaunchConfiguration('fastlio_offline_native').perform(context))
    if offline_native and _as_bool(reference_assist):
        raise ValueError('Native pure-LIO offline mapping must not use PX4 reference pose assistance')
    motion_calibration = LaunchConfiguration('fastlio_reference_motion_calibration').perform(context).strip().lower()
    if motion_calibration not in ('auto', 'true', 'false'):
        raise ValueError('fastlio_reference_motion_calibration must be auto, true or false')
    # The reference pose and the aligner must describe the same physical IMU
    # origin. Do not give the backend an independent hard-coded lever arm.
    body_translation = [float(LaunchConfiguration('fastlio_body_' + axis).perform(context))
                        for axis in ('x', 'y', 'z')]
    body_rpy = [float(LaunchConfiguration('fastlio_body_' + axis).perform(context)) for axis in AXES[3:]]
    if not all(math.isfinite(value) for value in body_translation+body_rpy):
        raise ValueError('FAST-LIO body translation must be finite')

    if map_file_path:
        map_dir = os.path.dirname(os.path.expanduser(map_file_path))
        if map_dir:
            os.makedirs(map_dir, exist_ok=True)

    params = []
    if params_file:
        params.append(params_file)

    # NOTE: this SeaosRobotics FAST_LIO_ROS2 revision does NOT declare
    # publish.map_en. /Laser_map publication is provided by the patched
    # laserMapping.cpp installed by scripts/fetch_fast_lio_ros2.sh.
    overrides = {
        'use_sim_time': use_sim_time,
        'common.lid_topic': lidar_topic,
        'common.imu_topic': imu_topic,
        'publish.scan_publish_en': True,
        'publish.dense_publish_en': True,
        'publish.scan_bodyframe_pub_en': True,
        'pcd_save.pcd_save_en': pcd_save,
        'mapping.reference_body_translation': body_translation,
        'mapping.reference_body_rpy': body_rpy,
    }
    # Optional startup overrides. Offline/global mapping always needs history.
    for argument, parameter in (( 'fastlio_history_accumulate', 'mapping.history_accumulate_en'),
                                ('fastlio_history_publish', 'publish.history_map_en'),
                                ('fastlio_path_en', 'publish.path_en')):
        setting = LaunchConfiguration(argument).perform(context).strip().lower()
        if setting not in ('', 'true', 'false'):
            raise ValueError(argument+' must be empty (YAML), true or false')
        if setting:
            overrides[parameter] = setting == 'true'
    if _as_bool(LaunchConfiguration('fastlio_global_backend').perform(context)):
        overrides.update({'mapping.history_accumulate_en': True, 'publish.history_map_en': True})
    imu_reliable = LaunchConfiguration('fastlio_imu_reliable').perform(context).strip().lower()
    if imu_reliable not in ('', 'true', 'false'):
        raise ValueError('fastlio_imu_reliable must be empty (YAML), true or false')
    if imu_reliable:
        overrides['common.imu_reliable'] = _as_bool(imu_reliable)
    # Empty overrides preserve the selected/captured YAML, including old bags.
    for argument,parameter in (
            ('fastlio_startup_stable_s','mapping.startup_stable_s'),
            ('fastlio_startup_min_frames','mapping.startup_min_frames')):
        value=LaunchConfiguration(argument).perform(context).strip()
        if value:
            number=float(value) if argument.endswith('_s') else int(value)
            if not math.isfinite(number) or number < (0 if argument.endswith('_s') else 1):
                raise ValueError('Invalid '+argument)
            overrides[parameter]=number
    if map_file_path:
        overrides['map_file_path'] = os.path.expanduser(map_file_path)
    if offline_native:
        # Independent replay does not estimate a PX4/LIO reference transform:
        # requiring unassisted motion calibration here deadlocked map export.
        overrides.update({
            'mapping.reference_pose_assist': False,
            'mapping.reference_motion_calibration': False,
            'mapping.reference_odometry_topic': '',
            'mapping.reference_state_topic': '',
            'mapping.reference_velocity_assist': False,
            'mapping.reference_submap_recovery': False,
            'mapping.reference_lidar_outage_assist': False,
        })
    if reference_assist and not offline_native:
        assisted = _as_bool(reference_assist)
        overrides['mapping.reference_pose_assist'] = assisted
        if not assisted:
            # External-vision input to PX4 must originate only from independent
            # LiDAR/IMU, never via PX4 /ego/odom back into the same estimator.
            overrides.update({
                'mapping.reference_odometry_topic': '',
                'mapping.reference_state_topic': '',
                'mapping.reference_velocity_assist': False,
                'mapping.reference_submap_recovery': False,
                'mapping.reference_lidar_outage_assist': False,
            })
        # PX4-aided simulation establishes one initial reference frame and can
        # use qualified positions immediately. Requiring an unaided 8m+8m fit
        # here prevented assistance exactly when that unaided fit was drifting.
        # Pure LIO retains independent motion calibration; either is explicit.
        overrides['mapping.reference_motion_calibration'] = (
            not assisted if motion_calibration == 'auto' else _as_bool(motion_calibration))
    elif motion_calibration != 'auto' and not offline_native:
        overrides['mapping.reference_motion_calibration'] = _as_bool(motion_calibration)
    params.append(overrides)

    nodes = [
        LogInfo(msg='Starting embedded ROS2 FAST-LIO (patched history-map publisher).'),
        Node(
            package='fast_lio',
            executable='fastlio_mapping',
            name='laser_mapping',
            output='screen',
            emulate_tty=True,
            parameters=params,
        )
    ]
    if _as_bool(LaunchConfiguration('fastlio_global_backend').perform(context)):
        backend_params = {'use_sim_time': use_sim_time, 'auto_save': pcd_save,
                          'wait_for_mapping_startup': True,
                          'reference_body_translation': body_translation,
                          'native_offline_mode': offline_native,
                          'native_base_to_imu_rpy': body_rpy}
        if map_file_path:
            backend_params['map_file_path'] = os.path.expanduser(map_file_path) + '.optimized.pcd'
        nodes.append(Node(package='px4_slam_ego_bridge', executable='fastlio_global_mapper',
                          name='fastlio_global_mapper', output='screen', parameters=[backend_params]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        vehicle_argument(),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('fastlio_global_backend', default_value='false'),
        DeclareLaunchArgument('fastlio_offline_native', default_value='false',
                              description='Offline independent LIO map: level once at first static base pose and never subscribe to PX4 references.'),
        DeclareLaunchArgument('fastlio_start', default_value='false'),
        DeclareLaunchArgument('fastlio_history_accumulate', default_value=''),
        DeclareLaunchArgument('fastlio_history_publish', default_value=''),
        DeclareLaunchArgument('fastlio_path_en', default_value=''),
        DeclareLaunchArgument('fastlio_params_file', default_value=sensor_default('params_file')),
        DeclareLaunchArgument('fastlio_lidar_topic', default_value=sensor_default('lidar_topic')),
        DeclareLaunchArgument('fastlio_imu_topic', default_value=sensor_default('imu_topic')),
        DeclareLaunchArgument('fastlio_imu_reliable', default_value='',
                              description='Empty: YAML. true: reliable IMU publisher. false: best effort compatibility.'),
        DeclareLaunchArgument('fastlio_startup_stable_s', default_value='',
                              description='Empty: YAML; stationary LIO seconds before history mapping starts.'),
        DeclareLaunchArgument('fastlio_startup_min_frames', default_value='',
                              description='Empty: YAML; consecutive accepted scans before history mapping starts.'),
        DeclareLaunchArgument('fastlio_map_file_path', default_value=''),
        DeclareLaunchArgument('fastlio_pcd_save', default_value='true'),
        *[DeclareLaunchArgument('fastlio_body_'+axis, default_value=mount_default(axis,.08 if axis=='z' else 0.)) for axis in AXES],
        DeclareLaunchArgument('fastlio_reference_pose_assist', default_value='',
                              description='Empty: use YAML. true: PX4-aided LIO. false: pure LIO with motion alignment.'),
        DeclareLaunchArgument('fastlio_reference_motion_calibration', default_value='auto',
                              description='auto: initial fixed alignment with PX4 assistance, independent motion alignment for pure LIO; true/false override.'),
        OpaqueFunction(function=_start_fastlio),
    ])
