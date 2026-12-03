"""Map manually once, select/save points, relocalize before repeated inspections."""
import json
import math
import fcntl
import os
import re
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo, RegisterEventHandler, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from px4_slam_cpp_launch import vehicle_argument, camera_default, model_mount, sensor_default, vehicle_default


def check_session():
    # Same key as the native SessionLock. Probe before starting any flight nodes;
    # the scene node holds the actual lock for its complete lifetime.
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    path = Path('/tmp')/f'ego_inspection_scene_{os.getuid()}_domain{domain}.lock'
    with path.open('a+') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            stream.seek(0)
            raise RuntimeError('Another inspection_scene session is running. Close its edit/mapping/inspection '
                               'launch before starting this session. '+stream.read().strip()) from error


def select_mode(directory, requested):
    directory = Path(directory)
    if requested not in ('auto', 'record', 'mapping', 'edit', 'inspection'):
        raise ValueError('scene_mode must be auto, record, edit, inspection (or legacy mapping)')
    metadata = directory / 'scene.json'
    if requested in ('record', 'mapping'):
        if metadata.exists():
            raise ValueError('Existing scene is preserved. Choose a new scene_name to build a new map.')
        return requested
    if not metadata.exists():
        if requested == 'auto':
            if (directory/'latest_recording.json').exists():
                raise ValueError('Raw survey saved. Run inspection_survey rebuild before selecting points or inspecting.')
            return 'record'
        raise ValueError('No reconstructed scene. Record a survey and run inspection_survey rebuild first.')
    if requested != 'auto':
        return requested
    scene = json.loads(metadata.read_text())
    if scene.get('schema') != 1 or scene.get('frame_id') != 'inspection_map':
        raise ValueError('Unsupported scene metadata; no automatic fallback to new mapping.')
    return 'inspection' if scene.get('finalized') and (directory / 'mission.json').is_file() else 'edit'



def validate_inspection_mount(scene_directory, vehicle_model, localization_backend):
    """Reject a map-reuse session using different rigid LiDAR/IMU extrinsics.

    Saved scene files predate explicit mount metadata. Prefer the successful
    offline rebuild's recording and reconstruction manifests, both produced
    before the immutable scene/mission was saved. Never change saved map bytes
    or silently select a different vehicle.
    """
    if localization_backend != 'sc_seeded':
        return None
    root = Path(scene_directory).resolve()
    observed = []
    for report_file in sorted(root.glob('rebuilds/*/result.json')):
        report = json.loads(report_file.read_text())
        if not report.get('success'):
            continue
        path = report.get('recording')
        if not isinstance(path, str) or not path:
            raise ValueError('SC_MOUNT_PROVENANCE_MISSING: successful rebuild lacks recording path')
        recording = Path(path).resolve()
        if (root / 'recordings').resolve() not in recording.parents:
            raise ValueError('SC_MOUNT_PROVENANCE_INVALID: recording is outside the scene')
        source_file = recording / 'recording.json'
        if not source_file.is_file():
            raise ValueError('SC_MOUNT_PROVENANCE_MISSING: ' + str(source_file))
        source = json.loads(source_file.read_text())
        recorded_model = source.get('vehicle_model')
        values = source.get('base_to_fastlio_body')
        rebuilt = report.get('base_to_fastlio_body')
        if (not isinstance(recorded_model, str) or
                not isinstance(values, list) or len(values) != 6 or
                not all(type(v) in (float, int) and math.isfinite(v) for v in values) or
                not isinstance(rebuilt, list) or len(rebuilt) != 6 or
                not all(type(v) in (float, int) and math.isfinite(v) for v in rebuilt)):
            raise ValueError('SC_MOUNT_PROVENANCE_INVALID: missing or malformed saved sensor extrinsics')
        if any(abs(a - b) > 1e-6 for a, b in zip(values, rebuilt)):
            raise ValueError('SC_MOUNT_PROVENANCE_CONFLICT: recording/rebuild sensor extrinsics differ')
        observed.append((recorded_model, tuple(values)))
    if not observed:
        # Legacy imported scenes may have no raw bag. No sensor model is
        # invented; these maps still require independent registration checks.
        return None
    if any(item != observed[0] for item in observed[1:]):
        raise ValueError('SC_MOUNT_PROVENANCE_AMBIGUOUS: successful scene rebuilds disagree')
    recorded_model, recorded_mount = observed[0]
    selected_mount = tuple(model_mount(vehicle_model)['base_to_fastlio_body'])
    if recorded_model != vehicle_model or any(abs(a-b) > 1e-6 for a,b in zip(recorded_mount, selected_mount)):
        raise ValueError(
            'SC_SENSOR_MOUNT_MISMATCH: saved scene uses vehicle_model='
            + recorded_model + ' with base_to_fastlio_body=' + str(list(recorded_mount))
            + ', but launch selected vehicle_model=' + vehicle_model
            + ' with base_to_fastlio_body=' + str(list(selected_mount))
            + '. Restart using vehicle_model:=' + recorded_model
            + '; do not change the sensor mount or rotate the archived scene to bypass this check.')
    return recorded_mount


def validate_external_publishers(px4_namespace, history_enabled=None, require_preview_idle=False):
    """Fail closed before starting a second task stack. Runtime health gates remain active."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType
    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    ns = '/' + px4_namespace.strip('/') if px4_namespace.strip('/') else ''
    topics = ('/Odometry', '/ego/odom', '/odom', '/cloud_registered_body',
              '/lio/px4_ev_bridge_status', ns+'/fmu/in/vehicle_visual_odometry')
    if require_preview_idle:
        topics += (ns+'/fmu/in/obstacle_distance',)
    try:
        node = rclpy.create_node('inspection_external_localization_check', context=context)
        deadline = time.monotonic()+5.0
        while True:
            counts = {topic: node.count_publishers(topic) for topic in topics}
            if all(count == 1 for count in counts.values()):
                break
            if any(count > 1 for count in counts.values()) or time.monotonic() >= deadline:
                raise RuntimeError('External localization requires one publisher per topic: '+str(counts))
            time.sleep(.2)
        if history_enabled is not None:
            # Read the actual startup-only estimator parameters, not merely the
            # requested YAML. Never restart the localization owner from a task.
            client = node.create_client(GetParameters, '/laser_mapping/get_parameters')
            if not client.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('Cannot verify external FAST-LIO history mode')
            request = GetParameters.Request()
            request.names = ['mapping.history_accumulate_en', 'publish.history_map_en']
            future = client.call_async(request)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            executor.spin_until_future_complete(future, timeout_sec=3.0)
            response = future.result() if future.done() else None
            expected = bool(history_enabled)
            if (response is None or len(response.values) != 2 or
                    any(v.type != ParameterType.PARAMETER_BOOL or v.bool_value != expected
                        for v in response.values)):
                raise RuntimeError('External FAST-LIO internal history flags do not match requested entry. '
                                   'Use permanent lightweight localization for independent tasks; '
                                   'never restart LIO or EV in flight.')
        if require_preview_idle:
            # The persistent owner also owns Position-only CP. A task never
            # creates a competing obstacle publisher or disables pilot takeover.
            client = node.create_client(GetParameters, '/manual_collision_assist/get_parameters')
            if not client.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('Persistent Position collision assist is missing')
            request = GetParameters.Request()
            request.names = ['position_mode_only']
            future = client.call_async(request)
            if executor is None:
                executor = SingleThreadedExecutor(context=context)
                executor.add_node(node)
            executor.spin_until_future_complete(future, timeout_sec=3.0)
            response = future.result() if future.done() else None
            if (response is None or len(response.values) != 1 or
                    response.values[0].type != ParameterType.PARAMETER_BOOL or not response.values[0].bool_value):
                raise RuntimeError('Persistent collision assist must use position_mode_only:=true')
        if require_preview_idle and node.count_publishers('/Laser_map') != 0:
            raise RuntimeError('Another /Laser_map owner exists. Stop the independent survey preview '
                               'or legacy mapping session before starting this task.')
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown(context=context)


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    name = value('scene_name')
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', name):
        raise ValueError('scene_name must contain 1..80 letters, digits, underscores or hyphens')
    directory = Path(os.path.expanduser(value('scene_root'))).resolve() / name
    mode = select_mode(directory, value('scene_mode'))
    if mode == 'inspection':
        validate_inspection_mount(directory, value('vehicle_model'), value('localization_backend'))
    check_session()
    pkg = get_package_share_directory('px4_slam_cpp')
    use_sim = value('use_sim_time').lower() == 'true' and mode != 'edit'
    manual_assist = value('manual_assist_position_only').lower() == 'true'
    def position_assist():
        # One scene-owned bridge. Never start another clock/odom/TF publisher.
        # The bridge emits obstacles only with a fresh PX4 Position nav_state.
        assist_pkg = get_package_share_directory('px4_collision_assist')
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(assist_pkg, 'launch', 'manual_collision_assist.launch.py')),
            launch_arguments={
                'vehicle_model': value('vehicle_model'),
                'px4_namespace': value('px4_namespace'),
                'use_sim_time': str(use_sim).lower(),
                'start_sensor_pipeline': 'false',
                'publish_sensor_clock': 'false',
                'use_gazebo_rays': 'false' if value('vehicle_model') == 'MB-01A' else str(use_sim).lower(),
                'cloud_topic': value('perception_lidar_topic'),
                'odometry_topic': '/odom',
                'position_mode_only': 'true',
                'rviz': 'false',
            }.items())
    localization_backend = value('localization_backend')
    external = value('inspection_external_localization').lower() == 'true'
    if external:
        if (mode != 'inspection' or localization_backend != 'sc_seeded' or
                value('vehicle_model') != 'MB-01A' or value('gnssless_lio_ev').lower() != 'true' or
                value('fastlio_reference_pose_assist').lower() != 'false' or manual_assist or
                value('publish_sensor_clock').lower() == 'true'):
            raise ValueError('External inspection requires MB-01A, sc_seeded, pure LIO EV, '
                             'manual_assist_position_only:=false (no second assist) and publish_sensor_clock:=false')
        validate_external_publishers(value('px4_namespace'), history_enabled=False, require_preview_idle=True)
    if localization_backend not in ('local_icp', 'btc_seeded', 'sc_seeded'):
        raise ValueError('localization_backend must be local_icp, btc_seeded or sc_seeded')
    btc_directory = directory/'localization'/'btc'
    if mode == 'inspection' and localization_backend == 'btc_seeded':
        metadata = json.loads((directory/'scene.json').read_text())
        btc_directory /= metadata['map_id']
        manifest_file = btc_directory/'manifest.json'
        if not manifest_file.is_file():
            raise ValueError('Export BTC reference first: ros2 run uav_global_localization btc_export_scene '
                             '--scene-directory '+str(directory))
        manifest = json.loads(manifest_file.read_text())
        if manifest.get('map_id') != metadata['map_id'] or manifest.get('map_digest') != metadata['map_digest']:
            raise ValueError('BTC reference does not match the saved scene map')
    if mode == 'inspection' and localization_backend == 'sc_seeded':
        metadata = json.loads((directory/'scene.json').read_text())
        reference = directory/'localization'/'sc_seeded'/metadata['map_id']/'manifest.json'
        if not reference.is_file():
            raise ValueError('Export SC reference first: ros2 run sc_global_localization prepare_scene_reference '
                             '--scene-directory '+str(directory))
        manifest = json.loads(reference.read_text())
        if manifest.get('map_id') != metadata['map_id'] or manifest.get('map_digest') != metadata['map_digest']:
            raise ValueError('SC reference does not match the saved scene map')
    if mode == 'record':
        external_localization = value('record_external_localization').lower() == 'true'
        live_map = value('record_live_map').lower() == 'true'
        survey_gnssless_ev = value('record_gnssless_lio_ev').lower() == 'true'
        require_live_history = value('record_require_live_history').lower() == 'true'
        external_preview = value('record_external_preview').lower() == 'true'
        if external_preview and (not external_localization or require_live_history):
            raise ValueError('Independent preview requires lightweight external localization, not internal history')
        if require_live_history and not external_localization:
            raise ValueError('record_require_live_history requires external localization')
        if external_localization:
            if live_map or survey_gnssless_ev or manual_assist:
                raise ValueError('record_external_localization requires record_live_map:=false, '
                                 'record_gnssless_lio_ev:=false and manual_assist_position_only:=false; '
                                 'a persistent gnssless_survey_localization.launch.py already owns these nodes')
            if value('fastlio_reference_pose_assist').lower() == 'true':
                raise ValueError('record_external_localization requires fastlio_reference_pose_assist:=false')
            if require_live_history:
                validate_external_publishers(value('px4_namespace'), history_enabled=True)
            if external_preview:
                validate_external_publishers(value('px4_namespace'), history_enabled=False, require_preview_idle=True)
        if survey_gnssless_ev and not live_map:
            raise ValueError('record_gnssless_lio_ev requires record_live_map:=true: the independent LIO preview is the sole EV source')
        # When PX4 has no GPS, its Position-mode manual flight also needs EV.
        # The survey's own FAST-LIO is the sole external position provider;
        # NEVER let PX4-aided LIO feed the same estimator in a feedback loop.
        reference_assist = False if survey_gnssless_ev else value('fastlio_reference_pose_assist').lower() == 'true'
        recorder = ExecuteProcess(cmd=['ros2', 'run', 'px4_slam_cpp', 'inspection_survey', 'record',
            '--scene-directory', str(directory), '--px4-namespace', value('px4_namespace'),
            '--vehicle-model', value('vehicle_model'),
            '--lidar-topic', value('fastlio_lidar_topic'), '--imu-topic', value('fastlio_imu_topic'),
            '--params-file', value('fastlio_params_file'),
            '--use-sim-time' if use_sim else '--no-use-sim-time',
            '--reference-pose-assist' if reference_assist else '--no-reference-pose-assist',
            *(['--require-ev-ready'] if external_localization else [])],
            output='screen')
        actions = [LogInfo(msg=f'Raw survey recording: {directory}. Fly manually, then stop-recording and rebuild offline.'),
            RegisterEventHandler(OnProcessExit(target_action=recorder,
                on_exit=[EmitEvent(event=Shutdown(reason='Survey recorder stopped'))])), recorder]
        if external_localization:
            # Recorder-only ownership: do not create a second FAST-LIO, EV
            # bridge, PX4 odometry TF, clock, or obstacle source.
            actions.append(LogInfo(msg='RECORD-ONLY: waiting for 10s stable independent EV/EKF2. '
                                       'Stopping recorder keeps external localization running.'))
            if external_preview:
                actions.append(Node(package='px4_slam_cpp', executable='survey_preview',
                    name='survey_preview', output='screen', parameters=[{'use_sim_time': use_sim}]))
            if value('rviz').lower() == 'true':
                profile = 'inspection_survey_preview.rviz' if external_preview else 'inspection_survey_live.rviz'
                actions.append(Node(package='rviz2', executable='rviz2', name='survey_rviz',
                    arguments=['-d', os.path.join(pkg, 'config', profile)],
                    parameters=[{'use_sim_time': use_sim}]))
            return actions
        actions.extend([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'CPP_dynamic_tf.launch.py')),
                launch_arguments={'use_sim_time': str(use_sim).lower(), 'px4_namespace': value('px4_namespace'),
                    'vehicle_model': value('vehicle_model'),
                    'publish_sensor_clock': value('publish_sensor_clock'), 'sensor_clock_imu_topic': value('fastlio_imu_topic'),
                    'fastlio_lidar_topic': value('fastlio_lidar_topic'),
                    'perception_lidar_topic': value('perception_lidar_topic'),
                    'start_livox_cloud_bridge': value('start_livox_cloud_bridge'),
                    'use_radar_sensors': 'false', 'publish_radar_mounts': 'false',
                    'use_rgb_camera': value('use_rgb_camera'), 'rgb_camera_config': value('rgb_camera_config')}.items()),
            Node(package='tf2_ros', executable='static_transform_publisher', name='survey_enu_tf',
                arguments=['--yaw', '-1.5707963267948966', '--frame-id', 'map', '--child-frame-id', 'ego_map']),
            Node(package='px4_slam_ego_bridge', executable='ego_odom_bridge', name='survey_odom',
                parameters=[{'use_sim_time': use_sim}]),
            Node(package='px4_slam_ego_bridge', executable='ego_flight_path_node', name='survey_flight_path',
                parameters=[{'use_sim_time': use_sim, 'input_topic': '/ego/odom', 'output_topic': '/ego/flight_path'}])])
        if live_map:
            preview = directory / 'preview' / str(time.time_ns()) / 'live_map.pcd'
            actions.extend([
                LogInfo(msg='Live survey preview: accumulated /Laser_map, current /cloud_registered and /path; raw recording remains the input for offline reconstruction.'),
                IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'fastlio_runtime.launch.py')),
                    launch_arguments={
                        'vehicle_model': value('vehicle_model'), 'use_sim_time': str(use_sim).lower(),
                        'fastlio_start': 'true', 'fastlio_global_backend': 'false',
                        'fastlio_params_file': value('fastlio_params_file'),
                        'fastlio_lidar_topic': value('fastlio_lidar_topic'),
                        'fastlio_imu_topic': value('fastlio_imu_topic'),
                        'fastlio_imu_reliable': value('fastlio_imu_reliable'),
                        'fastlio_reference_pose_assist': str(reference_assist).lower(),
                        'fastlio_reference_motion_calibration': 'false' if survey_gnssless_ev else 'auto',
                        'fastlio_pcd_save': 'false', 'fastlio_map_file_path': str(preview),
                    }.items())])
        if survey_gnssless_ev:
            # Record-only GNSS-denied manual Position flight: no SC, mission,
            # EGO or Offboard command publisher. One EV source, pure LIO.
            actions.append(Node(
                package='px4_slam_ego_bridge', executable='lio_px4_ev_bridge',
                name='lio_px4_ev_bridge', output='screen',
                parameters=[{
                    'use_sim_time': use_sim,
                    'px4_namespace': value('px4_namespace'),
                    'base_to_lio_body': list(model_mount(value('vehicle_model'))['base_to_fastlio_body']),
                    'lio_odom_topic': '/Odometry',
                    'tracking_status_topic': '/fastlio/tracking_status',
                    'pose_frame_mode': value('gnssless_ev_pose_frame'),
                    'gravity_align_mode': 'stationary_imu' if value('gnssless_ev_gravity_align').lower() == 'true' else 'off',
                    'gravity_imu_topic': value('fastlio_imu_topic'),
                }]))
            actions.append(LogInfo(msg='GNSS-DENIED SURVEY: independent FAST-LIO -> PX4 EV for manual Position flight; raw bag records pure-LIO configuration, no autonomous flight commands.'))
        if manual_assist:
            actions.append(position_assist())
            actions.append(LogInfo(msg='Survey: manual obstacle assist only in PX4 Position; set CP_DIST >0 when disarmed.'))
        if value('rviz').lower() == 'true':
            profile = 'inspection_survey_live.rviz' if live_map else 'inspection_survey.rviz'
            actions.append(Node(package='rviz2', executable='rviz2', name='survey_rviz',
                arguments=['-d', os.path.join(pkg, 'config', profile)], parameters=[{'use_sim_time': use_sim}]))
        return actions
    working = directory / 'work' / str(time.time_ns()) / 'global_map.pcd'
    scene = Node(package='px4_slam_cpp', executable='inspection_scene_node', name='inspection_scene', output='screen',
                 parameters=[{'use_sim_time': use_sim, 'scene_directory': str(directory), 'mode': mode,
                              'px4_namespace': value('px4_namespace'),
                              'backend_map_file': str(working)+'.optimized.pcd',
                              'require_global_routes': mode == 'inspection',
                              'global_resolution': float(value('global_resolution')),
                              'global_clearance': float(value('global_clearance')),
                              'global_height_margin': float(value('global_height_margin')),
                              'mission_order_max_points': int(value('mission_order_max_points')),
                              'mission_order_timeout_s': float(value('mission_order_timeout_s')),
                              'waypoint_height': float(value('waypoint_height')),
                              'height_relative_to_click': value('height_relative_to_click').lower() == 'true',
                              'snapshot_interval_s': float(value('snapshot_interval_s')),
                              'localization_backend': localization_backend,
                              'require_lio_ev_health': mode == 'inspection' and localization_backend == 'sc_seeded' and value('gnssless_lio_ev').lower() == 'true',
                              'localization_timeout_s': float(value('localization_timeout_s'))}])
    actions = [LogInfo(msg=f'Inspection scene {name}: {mode}; {directory}'),
               RegisterEventHandler(OnProcessExit(target_action=scene,
                   on_exit=[EmitEvent(event=Shutdown(reason='Inspection scene process exited'))])), scene]
    if mode == 'inspection' and localization_backend == 'btc_seeded':
        btc_share = get_package_share_directory('uav_global_localization')
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(btc_share, 'launch', 'btc_localizer.launch.py')),
            launch_arguments={'map_dir': str(btc_directory), 'use_sim_time': str(use_sim).lower(),
                              'cloud_topic': value('perception_lidar_topic')}.items()))
    if mode == 'inspection' and localization_backend == 'sc_seeded' and value('gnssless_lio_ev').lower() == 'true' and not external:
        # Strict data direction: FAST-LIO (independent) -> PX4 EV -> EKF2 ->
        # /ego/odom -> SC -> saved-map ICP -> global A* -> local EGO.
        # Flight commands remain gated by the existing scene readiness checks.
        actions.append(Node(
            package='px4_slam_ego_bridge', executable='lio_px4_ev_bridge',
            name='lio_px4_ev_bridge', output='screen',
            parameters=[{
                'use_sim_time': use_sim,
                'px4_namespace': value('px4_namespace'),
                'base_to_lio_body': list(model_mount(value('vehicle_model'))['base_to_fastlio_body']),
                'lio_odom_topic': '/Odometry',
                'tracking_status_topic': '/fastlio/tracking_status',
                'pose_frame_mode': value('gnssless_ev_pose_frame'),
                'gravity_align_mode': 'stationary_imu' if value('gnssless_ev_gravity_align').lower() == 'true' else 'off',
                'gravity_imu_topic': value('fastlio_imu_topic'),
            }]))
        actions.append(LogInfo(msg='GNSS-DENIED LIO -> PX4 EV enabled. PX4 EKF2_GPS_CTRL=0 and EKF2_EV_CTRL=11 must be configured before startup; do not enable a GPS or another EV source.'))
    if mode == 'inspection' and localization_backend == 'sc_seeded':
        # Log the physically selected sensor mounting once, before SC starts.
        mount = list(model_mount(value('vehicle_model'))['base_to_fastlio_body'])
        actions.append(LogInfo(msg=f'SC sensor geometry: vehicle_model={value("vehicle_model")}, base_to_fastlio_body={mount}'))
        sc_share = get_package_share_directory('sc_global_localization')
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(sc_share, 'launch', 'scene_localization.launch.py')),
            launch_arguments={'scene_directory':str(directory),'use_sim_time':str(use_sim).lower(),
                              'base_to_slam_body':json.dumps(list(model_mount(value('vehicle_model'))['base_to_fastlio_body'])),
                              'enable_bounded_reacquisition':value('enable_bounded_reacquisition')}.items()))
    if mode != 'edit':
        forwarded = {key: value(key) for key in ('px4_namespace', 'use_sim_time', 'publish_sensor_clock',
                     'ego_max_vel', 'fastlio_lidar_topic', 'fastlio_imu_topic', 'fastlio_imu_reliable',
                     'fastlio_params_file', 'perception_lidar_topic', 'start_livox_cloud_bridge',
                     'fastlio_reference_pose_assist', 'use_rgb_camera', 'rgb_camera_config')}
        forwarded['vehicle_model'] = value('vehicle_model')
        forwarded.update({'rviz': 'false', 'fastlio_start': str(not external and (mode == 'mapping' or (mode == 'inspection' and localization_backend == 'sc_seeded'))).lower(),
                          'external_localization': str(external).lower(),
                          'fastlio_global_backend': str(mode == 'mapping').lower(),
                          'fastlio_map_file_path': str(working),
                          'mission_execution_enabled': str(mode == 'inspection' and value('execute_mission').lower() == 'true').lower(),
                          'use_scene_mission': str(mode == 'inspection').lower()})
        if mode == 'inspection' and localization_backend == 'sc_seeded':
            forwarded['fastlio_pcd_save'] = 'false'
            # Saved scene supplies prior_local; neither online inspection mode
            # needs a new full /Laser_map. External mode owns no estimator.
            forwarded['fastlio_history_accumulate'] = 'false'
            forwarded['fastlio_history_publish'] = 'false'
            forwarded['fastlio_path_en'] = 'false'
            if value('gnssless_lio_ev').lower() == 'true':
                # Force pure LIO; no PX4-aided localization feedback loop.
                forwarded['fastlio_reference_pose_assist'] = 'false'
                forwarded['fastlio_reference_motion_calibration'] = 'false'
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg, 'launch',
                      'bringup_ego_fastlio_hybrid_corridor.launch.py')), launch_arguments=forwarded.items()))
    if external:
        actions.append(LogInfo(msg='EXTERNAL_LOCALIZATION: reuse existing LIO/EV/TF/odom; scene owns filters, SC, A*, EGO only.'))
    if mode == 'inspection' and manual_assist:
        actions.append(position_assist())
        actions.append(LogInfo(msg='Inspection: Position-only manual obstacle assist available for RC takeover; OFFBOARD owned by EGO.'))
    if value('rviz').lower() == 'true':
        profile = 'inspection_navigation.rviz' if mode == 'inspection' else 'inspection_scene.rviz'
        actions.append(Node(package='rviz2', executable='rviz2', name='scene_rviz', output='screen',
                            arguments=['-d', os.path.join(pkg, 'config', profile)],
                            parameters=[{'use_sim_time': use_sim}]))
    return actions


def generate_launch_description():
    defaults = {'scene_name': 'site_01', 'scene_root': str(Path.home()/'ros2_ws/maps/scenes'),
                'scene_mode': 'auto', 'px4_namespace': 'uav_1', 'use_sim_time': 'true',
                'publish_sensor_clock': 'false', 'rviz': 'true', 'ego_max_vel': '10.0',
                'execute_mission': 'false',
                'use_rgb_camera': 'true',
                'rgb_camera_config': camera_default(),
                'fastlio_lidar_topic': sensor_default('lidar_topic'), 'fastlio_imu_topic': sensor_default('imu_topic'),
                'fastlio_params_file': sensor_default('params_file'),
                'perception_lidar_topic': sensor_default('perception_topic'),
                'start_livox_cloud_bridge': vehicle_default(True, False),
                'fastlio_imu_reliable': '', 'fastlio_reference_pose_assist': 'true',
                'waypoint_height': '5.0', 'height_relative_to_click': 'true',
                'global_resolution': '0.5', 'global_clearance': '0.8', 'global_height_margin': '5.0',
                'mission_order_max_points': '50', 'mission_order_timeout_s': '2.0',
                'snapshot_interval_s': '30.0', 'localization_timeout_s': '5.0',
                'localization_backend': 'local_icp',
                 'enable_bounded_reacquisition': 'false'}
    return LaunchDescription([vehicle_argument(),
                              DeclareLaunchArgument('gnssless_ev_gravity_align', default_value='true',
                                  description='Require stationary gravity calibration from the same independent LIO IMU before sending PX4 EV. One fixed world leveling rotation, applied to position and orientation.'),
                              DeclareLaunchArgument('gnssless_ev_pose_frame', default_value='local_ned',
                                  description='Explicit GNSS-free fixed local navigation convention: local_ned (sets EKF2 yaw_align) or legacy frd (PX4 keeps yaw_align=false). Never use local_ned with GNSS or magnetic north input.'),
                              DeclareLaunchArgument('gnssless_lio_ev', default_value='true',
                                  description='For sc_seeded inspection: independent FAST-LIO -> PX4 EV, never PX4-aided LIO. Requires EKF2 GPS disabled.' ),
                              DeclareLaunchArgument('inspection_external_localization', default_value='false',
                                  description='Use an already-running independent LIO/EV/TF/odom stack; do not duplicate it.'),
                              DeclareLaunchArgument('record_external_localization', default_value='false',
                                  description='Recorder only. Independent LIO/EV/TF/clock/assist must already run; '
                                              '10s stable and disarmed EV/EKF gate is required.'),
                              DeclareLaunchArgument('record_external_preview', default_value='false',
                                  description='Start bounded survey preview from external registered scans; no estimator restart.'),
                              DeclareLaunchArgument('record_require_live_history', default_value='false',
                                  description='Require the external LIO survey profile; preview only, never start another LIO.'),
                              DeclareLaunchArgument('record_live_map', default_value='true',
                                  description='Preview accumulated FAST-LIO map while recording; false keeps raw-only recording. No flight-control nodes are started.'),
                              DeclareLaunchArgument('record_gnssless_lio_ev', default_value='false',
                                  description='Record mode only: use independent preview FAST-LIO as the sole PX4 EV input for GNSS-denied manual Position flight; requires record_live_map:=true.'),
                              DeclareLaunchArgument('manual_assist_position_only', default_value='true',
                                  description='Record/inspection: one native PX4 obstacle bridge, output only in fresh Position state; OFFBOARD off.'),
                              *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
                              OpaqueFunction(function=start)])
