#!/usr/bin/env python3
"""Raw survey acquisition and isolated, replayable offline FAST-LIO reconstruction.

Neither subcommand publishes PX4 commands. Original bag data are never modified.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
import uuid


def atomic_json(path, data):
    temporary = path.with_suffix('.json.tmp')
    with temporary.open('w') as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


def lock(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    stream = path.open('a')
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        stream.close()
        raise RuntimeError('Survey/rebuild already open: ' + str(path)) from error
    return stream


def validate_manifest(directory):
    manifest = json.loads((directory/'recording.json').read_text())
    if manifest.get('schema') != 1 or not manifest.get('complete'):
        raise RuntimeError('Recording was not finalized cleanly; recover/inspect the original bag before rebuilding')
    topics = manifest['topics']
    sensor_only = manifest.get('acquisition_mode') == 'sensor_only'
    required = (manifest['lidar_topic'], manifest['imu_topic'])
    if not sensor_only:
        required += ('/ego/odom', '/odom/reference_state', '/tf_static')
    elif manifest.get('reference_pose_assist') is not False:
        raise RuntimeError('Sensor-only acquisition must explicitly disable PX4 reference assistance')
    for topic in required:
        if topics.get(topic, {}).get('count', 0) < (1 if topic == '/tf_static' else 10):
            raise RuntimeError('Required recorded data missing: ' + topic)
    # A reset counter also includes heading realignment; qualify raw telemetry
    # in inspect_bag instead of rejecting a complete survey from this tally.
    if manifest['topics'][manifest['lidar_topic']].get('nonempty', 0) < 20:
        raise RuntimeError('Insufficient nonempty LiDAR scans')
    if not (directory/'bag/metadata.yaml').is_file() or not (directory/'fastlio.yaml').is_file():
        raise RuntimeError('Missing bag metadata or captured FAST-LIO calibration')
    import yaml
    from px4_slam_cpp_launch import fastlio_lidar_type, POINTCLOUD2_TYPE
    captured_type = manifest.get('lidar_type', topics[manifest['lidar_topic']].get('type', POINTCLOUD2_TYPE))
    if fastlio_lidar_type(yaml.safe_load((directory/'fastlio.yaml').read_text())) != captured_type:
        raise RuntimeError('Recorded LiDAR message type does not match captured FAST-LIO preprocess.lidar_type')
    return manifest


def recording_calibration(args):
    """Resolve remapped raw inputs by YAML wire format, preserving caller files."""
    import yaml
    from px4_slam_cpp_launch import sensor_profile, model_mount, recorded_mount, fastlio_lidar_type
    sensor_only = getattr(args, 'sensor_only', False)
    profile = sensor_profile('MB-01A' if sensor_only else args.vehicle_model)
    args.lidar_topic = args.lidar_topic or profile['lidar_topic']
    args.imu_topic = args.imu_topic or profile['imu_topic']
    if sensor_only and not args.params_file:
        from ament_index_python.packages import get_package_share_directory
        args.params_file = Path(get_package_share_directory('px4_slam_cpp'))/'config/fastlio_mid360s_hardware.yaml'
    source = Path(args.params_file or profile['params_file']).expanduser()
    params = yaml.safe_load(source.read_text())
    node = params.get('/**', params.get('laser_mapping', {})).get('ros__parameters')
    if not isinstance(node, dict):
        raise ValueError('FAST-LIO YAML has no supported parameter group')
    common = node.setdefault('common', {})
    for key, value in (('lid_topic', args.lidar_topic), ('imu_topic', args.imu_topic)):
        node.pop('common.'+key, None)
        common[key] = value
    if sensor_only or args.vehicle_model == 'MB-01A':
        mount = [0.0]*6 if sensor_only else model_mount(args.vehicle_model)['base_to_fastlio_body']
        mapping = node.setdefault('mapping', {})
        for key, value in (('reference_body_translation', mount[:3]), ('reference_body_rpy', mount[3:])):
            node.pop('mapping.'+key, None)
            mapping[key] = value
        if sensor_only:
            if node.get('mapping.reference_pose_assist', mapping.get('reference_pose_assist', False)):
                raise ValueError('Sensor-only YAML must use independent LIO, without PX4 reference assistance')
            args.reference_pose_assist = False
    return params, fastlio_lidar_type(params), recorded_mount({}, params)


def serialized_cloud_info(data,kind):
    """Read CDR framing without allocating tens of thousands of Python points."""
    if len(data)<16 or data[:2] not in (b'\x00\x01',b'\x00\x00'):
        raise ValueError('Invalid serialized pointcloud header')
    endian='<' if data[1] else '>'
    length=struct.unpack_from(endian+'I',data,12)[0]
    if not 1<=length<=512 or 16+length>len(data):
        raise ValueError('Invalid serialized pointcloud frame')
    frame=data[16:16+length-1].decode('utf-8')
    offset=16+length
    if kind=='livox_ros_driver2/msg/CustomMsg':
        offset+=(8-(offset-4)%8)%8
        if offset+20>len(data):raise ValueError('Truncated Livox scan')
        count=struct.unpack_from(endian+'I',data,offset+8)[0]
        stored=struct.unpack_from(endian+'I',data,offset+16)[0]
        if count!=stored or len(data)<offset+20+max(0,20*count-1):
            raise ValueError('Invalid Livox point count/payload')
    else:
        offset+=(4-(offset-4)%4)%4
        if offset+8>len(data):raise ValueError('Truncated XYZ cloud')
        height,width=struct.unpack_from(endian+'II',data,offset)
        count=height*width
    return count,frame


def record(args):
    import rclpy
    import rosbag2_py
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.serialization import serialize_message
    from rosidl_runtime_py.utilities import get_message
    from std_srvs.srv import Trigger
    from std_msgs.msg import String

    scene = args.scene_directory.expanduser().resolve()
    scene.mkdir(parents=True, exist_ok=True)
    guard = lock(scene/'.survey.lock')
    if (scene/'scene.json').exists():
        raise RuntimeError('Scene already reconstructed; use a NEW scene name for a new survey')
    if args.sensor_only and args.require_ev_ready:
        raise RuntimeError('Sensor-only recording does not use PX4 EV preflight')
    if args.sensor_only:
        args.px4_namespace = ''
    if args.require_ev_ready:
        # Preflight before creating/writing ANY new recording. Localization
        # belongs to another launch and stays alive after this recorder stops.
        from survey_record_gate import wait_for_stable_ev
        wait_for_stable_ev(args.px4_namespace)
    directory = scene/'recordings'/time.strftime('%Y%m%d_%H%M%S')
    directory = directory.with_name(directory.name+'_'+uuid.uuid4().hex[:8])
    directory.mkdir(parents=True)
    import yaml
    saved_params, lidar_type, mount = recording_calibration(args)
    (directory/'fastlio.yaml').write_text(yaml.safe_dump(saved_params, sort_keys=False))
    manifest = {'schema': 1, 'complete': False, 'scene': scene.name, 'lidar_topic': args.lidar_topic,
                'lidar_type': lidar_type,
                'imu_topic': args.imu_topic, 'px4_namespace': args.px4_namespace, 'topics': {},
                'clock_resets': 0, 'reference_resets': 0, 'reference_reset_events': [], 'timestamp_regressions': [], 'px4_reference': {'valid': False},
                'reference_pose_assist': args.reference_pose_assist, 'created_utc': time.time(),
                'vehicle_model': 'sensor_only' if args.sensor_only else args.vehicle_model,
                'base_to_fastlio_body': mount}
    if args.sensor_only:
        manifest.update(acquisition_mode='sensor_only', sensor_model='Mid360S', sensor_ip=args.sensor_ip,
                        imu_source_topic=args.imu_source_topic, navigation_reference='NONE',
                        imu_units='m/s^2,rad/s', imu_source_acceleration_scale=9.80665)
    atomic_json(directory/'recording.json', manifest)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(directory/'bag'), storage_id='sqlite3', max_bagfile_size=1024**3),
                rosbag2_py.ConverterOptions('', ''))
    rclpy.init()
    node = Node('inspection_survey_recorder', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=args.use_sim_time)])
    qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT)
    status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_pub = node.create_publisher(String, '/inspection_scene/recording_status', status_qos)
    ns = '/'+args.px4_namespace.strip('/') if args.px4_namespace.strip('/') else ''
    types = {args.lidar_topic: lidar_type, args.imu_topic: 'sensor_msgs/msg/Imu',
             '/ego/odom': 'nav_msgs/msg/Odometry', '/odom/reference_state': 'std_msgs/msg/UInt64MultiArray',
             '/tf': 'tf2_msgs/msg/TFMessage', '/tf_static': 'tf2_msgs/msg/TFMessage',
             ns+'/fmu/out/vehicle_local_position_v1': 'px4_msgs/msg/VehicleLocalPosition',
             ns+'/fmu/out/vehicle_status_v1': 'px4_msgs/msg/VehicleStatus'}
    if args.sensor_only:
        types = {args.lidar_topic: lidar_type, args.imu_topic: 'sensor_msgs/msg/Imu',
                 '/Odometry': 'nav_msgs/msg/Odometry',
                 '/fastlio/tracking_status': 'std_msgs/msg/String',
                 '/fastlio/mapping_status': 'std_msgs/msg/String'}
        if args.imu_source_topic:
            types[args.imu_source_topic] = 'sensor_msgs/msg/Imu'
    subscriptions = []
    last_reference_reset = None
    last_reference_stamp = 0
    done = False
    saved = False
    fatal = None

    def receive(topic, message):
        nonlocal last_reference_reset, last_reference_stamp, fatal
        if done or fatal:
            return
        try:
            stat = manifest['topics'][topic]
            stat['received'] = stat.get('received', 0) + 1
            stamp = node.get_clock().now().nanoseconds
            if hasattr(message, 'header'):
                stamp = message.header.stamp.sec*10**9 + message.header.stamp.nanosec
            elif topic == '/odom/reference_state' and message.data:
                stamp = int(message.data[0])
                reset = int(message.data[1])
                if stamp > last_reference_stamp:
                    if last_reference_reset is not None and reset != last_reference_reset:
                        manifest['reference_resets'] += 1
                        if len(manifest['reference_reset_events']) < 1000:
                            manifest['reference_reset_events'].append(dict(stamp_ns=stamp, previous_counter=last_reference_reset, counter=reset))
                    last_reference_reset = reset
                    last_reference_stamp = stamp
            if stamp <= 0:
                stat['zero_time'] = stat.get('zero_time', 0) + 1
                # Static transforms are retained and written when the clock starts.
                if topic == '/tf_static':
                    pending_static.append(message)
                return
            if hasattr(message, 'header'):
                previous = stat.get('last_stamp_ns', 0)
                if previous and stamp < previous:
                    manifest['clock_resets'] += 1
                    if len(manifest['timestamp_regressions']) < 1000:
                        manifest['timestamp_regressions'].append(dict(topic=topic, previous_stamp_ns=previous, stamp_ns=stamp, backstep_s=(previous-stamp)*1e-9))
                if previous and stamp > previous:
                    stat['max_gap_s'] = max(stat.get('max_gap_s', 0.), (stamp-previous)*1e-9)
                stat.setdefault('first_stamp_ns', stamp)
                stat['last_stamp_ns'] = stamp
            if topic == args.lidar_topic:
                if lidar_type == 'livox_ros_driver2/msg/CustomMsg' and message.point_num != len(message.points):
                    raise ValueError('Livox point_num does not match points length')
                count = (message.point_num if lidar_type == 'livox_ros_driver2/msg/CustomMsg'
                         else message.width*message.height)
                stat['nonempty'] = stat.get('nonempty', 0) + int(count > 0)
                stat['frames'] = sorted(set(stat.get('frames', [])) | {message.header.frame_id})
            if topic.endswith('/vehicle_local_position_v1'):
                valid = message.xy_global and message.z_global and message.ref_timestamp > 0
                values = [message.ref_lat, message.ref_lon, message.ref_alt]
                if valid and all(math.isfinite(value) for value in values):
                    manifest['px4_reference'] = dict(valid=True, lat=values[0], lon=values[1], alt=values[2])
            writer.write(topic, serialize_message(message), stamp)
            stat['count'] += 1
            if pending_static:
                for static in pending_static:
                    writer.write('/tf_static', serialize_message(static), stamp)
                    manifest['topics']['/tf_static']['count'] += 1
                pending_static.clear()
        except Exception as error:
            fatal = str(error)

    pending_static = []
    def receive_serialized(topic,data):
        nonlocal fatal
        if done or fatal:return
        try:
            from survey_input_audit import header_stamp
            stamp=header_stamp(data)
            if stamp<=0:raise ValueError('Zero hardware acquisition timestamp')
            stat=manifest['topics'][topic];previous=stat.get('last_stamp_ns',0)
            stat['received']=stat.get('received',0)+1
            if previous and stamp<previous:
                manifest['clock_resets']+=1
                manifest['timestamp_regressions'].append(dict(topic=topic,previous_stamp_ns=previous,stamp_ns=stamp))
            if previous:stat['max_gap_s']=max(stat.get('max_gap_s',0.),(stamp-previous)*1e-9)
            stat.setdefault('first_stamp_ns',stamp);stat['last_stamp_ns']=stamp
            if topic==args.lidar_topic:
                count,frame=serialized_cloud_info(data,lidar_type)
                stat['nonempty']=stat.get('nonempty',0)+int(count>0)
                stat['frames']=sorted(set(stat.get('frames',[]))|{frame})
            writer.write(topic,data,stamp);stat['count']+=1
        except Exception as error:fatal=topic+': '+str(error)
    for topic, type_name in types.items():
        manifest['topics'][topic] = {'type': type_name, 'count': 0}
        # Offered QoS is recorded explicitly: replay must satisfy the reliable
        # Gazebo IMU subscription and retain all static transforms.
        offer = [{'history': 1, 'depth': 200, 'reliability': 1, 'durability': 1 if topic == '/tf_static' else 2,
                  'liveliness': 1, 'liveliness_lease_duration': {'sec': 9223372036, 'nsec': 854775807},
                  'deadline': {'sec': 9223372036, 'nsec': 854775807},
                  'lifespan': {'sec': 9223372036, 'nsec': 854775807}, 'avoid_ros_namespace_conventions': False}]
        import yaml
        writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type=type_name, serialization_format='cdr',
                            offered_qos_profiles=yaml.safe_dump(offer)))
        serialized=args.sensor_only and (topic in (args.lidar_topic,args.imu_topic,args.imu_source_topic))
        if serialized:
            subscriptions.append(node.create_subscription(get_message(type_name),topic,
                lambda data,t=topic:receive_serialized(t,data),qos,raw=True))
        else:
            retained=topic=='/tf_static' or (args.sensor_only and topic.startswith('/fastlio/'))
            subscriptions.append(node.create_subscription(get_message(type_name), topic,
                lambda message, t=topic: receive(t, message), status_qos if retained else qos))

    def stop(request, response):
        nonlocal done
        del request
        done = True
        response.success = True
        response.message = str(directory)
        return response

    service = node.create_service(Trigger, '/inspection_scene/stop_recording', stop)
    print('RECORDING', directory, flush=True)
    last_status = 0.
    recording_started = time.monotonic()
    try:
        while rclpy.ok() and not done and not fatal:
            rclpy.spin_once(node, timeout_sec=.1)
            if args.duration and time.monotonic()-recording_started >= args.duration:
                done = True
            if time.monotonic()-last_status > 2:
                last_status = time.monotonic()
                atomic_json(directory/'recording.json', manifest)
                print('SURVEY_COUNTS', {t: s['count'] for t, s in manifest['topics'].items() if t in (args.lidar_topic, args.imu_topic, '/ego/odom')}, flush=True)
                status_pub.publish(String(data=json.dumps({'state': 'RECORDING', 'directory': str(directory),
                                                           'topics': manifest['topics']})))
        if fatal:
            raise RuntimeError(fatal)
        saved = True
    except (KeyboardInterrupt, ExternalShutdownException):
        saved = True
    finally:
        # Close the SQLite writer before marking the survey complete. A killed
        # or disk-full recording remains explicitly incomplete.
        writer.close()
        manifest['complete'] = saved
        manifest['error'] = fatal
        atomic_json(directory/'recording.json', manifest)
        if saved:
            atomic_json(scene/'latest_recording.json', {'directory': str(directory)})
            print('RECORDING_SAVED', directory, flush=True)
        guard.close()
        # Let the stop-service response leave the DDS writer before teardown.
        deadline = time.monotonic()+.3
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if not saved:
        raise RuntimeError('Recording incomplete')


def terminate(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def refine_archive(archive, work, log=None):
    """Refine saved independent body frames, never the live navigation pose."""
    output = work/'global_map.refined.pcd'
    quality = work/'refinement.json'
    print('REFINING_KEYFRAMES', archive, flush=True)
    subprocess.run(['ros2', 'run', 'px4_slam_cpp', 'inspection_refine_map',
                    str(archive), str(output), str(quality)],
                   stdout=log, stderr=subprocess.STDOUT if log else None, check=True)
    return output, json.loads(quality.read_text())


def keyframe_archive(work):
    journals = sorted(work.glob('global_map.pcd.optimized.pcd.keyframes/*/poses.txt'))
    if len(journals) != 1:
        raise RuntimeError('Expected one complete keyframe pose journal in '+str(work))
    return journals[0].parent


def refine_saved(args):
    """Reprocess an already completed archive into a NEW immutable scene."""
    source = args.source_rebuild.expanduser().resolve()
    source_report = json.loads((source/'result.json').read_text())
    if not source_report.get('success'):
        raise RuntimeError('Only a successfully completed source rebuild can be refined')
    scene = args.scene_directory.expanduser().resolve()
    guard = lock(scene/'.survey.lock')
    if (scene/'scene.json').exists():
        raise RuntimeError('Existing scene preserved; choose a NEW --scene-directory')
    archive = keyframe_archive(source)
    work = scene/'rebuilds'/(time.strftime('%Y%m%d_%H%M%S')+'_refine_'+uuid.uuid4().hex[:8])
    work.mkdir(parents=True)
    reference = json.loads((source/'reference.json').read_text())
    atomic_json(work/'reference.json', reference)
    report = {'schema': 1, 'success': False, 'mode': 'refine_saved_archive',
              'source_rebuild': str(source), 'source_modified': False,
              'recording': source_report.get('recording'), 'source_outputs': source_report.get('outputs')}
    try:
        with (work/'refinement.log').open('w') as log:
            output, quality = refine_archive(archive, work, log)
        report['refinement'] = quality
        streams = source_report.get('input_audit', {}).get('streams', {})
        first_stamps = [stream['first_stamp_ns'] for stream in streams.values() if stream.get('first_stamp_ns')]
        report['quality_warnings'] = []
        if first_stamps:
            report['first_keyframe_gap_s'] = max(0., quality['first_keyframe_stamp_s']-min(first_stamps)*1e-9)
            if report['first_keyframe_gap_s'] > 5:
                report['quality_warnings'].append('First trusted archived keyframe starts %.1fs after acquisition; refinement cannot recover skipped scans' % report['first_keyframe_gap_s'])
        if quality['rejected_by_held_out_validation']:
            report['quality_warnings'].append('Surface refinement failed independent revisit validation; original poses preserved')
        for warning in report['quality_warnings']:
            print('REBUILD_QUALITY_WARNING', warning, flush=True)
        print('REFINEMENT_QUALITY', json.dumps({k: quality[k] for k in
              ('keyframes', 'changed_keyframes', 'before', 'after', 'max_translation_m', 'max_yaw_deg')}), flush=True)
        subprocess.run(['ros2', 'run', 'px4_slam_cpp', 'inspection_scene_import',
                        str(scene), str(output), str(work/'reference.json')], check=True)
        report['success'] = True
        print('REFINEMENT_SAVED', scene, flush=True)
    finally:
        atomic_json(work/'result.json', report)
        guard.close()


def rebuild(args):
    scene = args.scene_directory.expanduser().resolve()
    guard = lock(scene/'.survey.lock')
    if (scene/'scene.json').exists():
        raise RuntimeError('Existing scene preserved; rebuild into a NEW --scene-directory')
    recording = args.recording or Path(json.loads((scene/'latest_recording.json').read_text())['directory'])
    recording = recording.expanduser().resolve()
    manifest = validate_manifest(recording)
    sensor_only = manifest.get('acquisition_mode') == 'sensor_only'
    if sensor_only and args.vehicle_model:
        raise RuntimeError('Sensor-only replay uses its captured IMU frame, not an aircraft mounting override')
    # Select an exclusively locked local replay domain. The flight domain is
    # forbidden, and no live PX4 subscriptions or control nodes are started.
    current_domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    domain_guard = None
    for domain in range(180, 220):
        if domain == current_domain:
            continue
        try:
            domain_guard = lock(Path('/tmp')/('ego_offline_domain_'+str(domain)+'.lock'))
            break
        except RuntimeError:
            continue
    if domain_guard is None:
        raise RuntimeError('No unused offline replay domain')
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1', EGO_INSPECTION_OFFLINE='1')
    env = os.environ.copy()
    work = scene/'rebuilds'/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
    work.mkdir(parents=True)
    from survey_input_audit import inspect_bag
    audit = inspect_bag(recording, manifest)
    atomic_json(work/'input_audit.json', audit)
    if not audit['accepted']:
        raise RuntimeError('; '.join(audit['issues'])+'; inspect '+str(work/'input_audit.json'))
    if audit['reference_events'] or any(s['out_of_order'] for s in audit['streams'].values()):
        print('SURVEY_AUDIT', json.dumps({'reference_events': audit['reference_events'],
              'streams': audit['streams']}), flush=True)
    from survey_replay_calibration import prepare_mount, prepare_replay
    params_file, mount_calibration = prepare_mount(recording, work, manifest, args.vehicle_model)
    atomic_json(work/'mount_calibration.json', mount_calibration)
    replay_bag, calibration = prepare_replay(recording, work, audit, args.heading_calibration == 'auto', mount_calibration)
    atomic_json(work/'replay_calibration.json', calibration)
    if mount_calibration['overridden']:
        print('REPLAY_MOUNT_CALIBRATION', json.dumps(mount_calibration), flush=True)
    if calibration['corrected_reference_samples']:
        print('REPLAY_HEADING_CALIBRATION', json.dumps(calibration), flush=True)
    map_file = work/'global_map.pcd'
    reference_file = work/'reference.json'
    atomic_json(reference_file, manifest['px4_reference'])
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_srvs.srv import Trigger
    from std_msgs.msg import String
    rclpy.init()
    node = Node('inspection_offline_rebuild')
    client = node.create_client(Trigger, '/fastlio/save_global_map')
    counts = {'odometry': 0, 'body_cloud': 0, 'map': 0, 'first_body_stamp_ns': 0, 'last_body_stamp_ns': 0}
    diagnostics = ''
    tracking = 'WAIT_ESTIMATOR_INITIALIZATION'

    def output(kind, message):
        counts[kind] += 1
        if kind == 'body_cloud':
            counts['last_body_stamp_ns'] = message.header.stamp.sec*10**9+message.header.stamp.nanosec
            if not counts['first_body_stamp_ns']:
                counts['first_body_stamp_ns'] = counts['last_body_stamp_ns']

    def detail(message):
        nonlocal diagnostics
        diagnostics = message.data

    def frontend(message):
        nonlocal tracking
        tracking = message.data

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry, '/Odometry', lambda m: output('odometry', m), 100)
    node.create_subscription(PointCloud2, '/cloud_registered_body', lambda m: output('body_cloud', m), 100)
    node.create_subscription(PointCloud2, '/fastlio/global_map', lambda m: output('map', m), qos)
    node.create_subscription(String, '/fastlio/global_diagnostics', detail, qos)
    node.create_subscription(String, '/fastlio/tracking_status', frontend, qos)
    processes = []
    report = {'schema': 1, 'success': False, 'recording': str(recording), 'domain': domain, 'rate': args.rate,
              'acquisition_mode': manifest.get('acquisition_mode','aircraft_survey'),
              'input_audit': audit, 'replay_calibration': calibration, 'mount_calibration': mount_calibration,
              'vehicle_model': mount_calibration['vehicle_model'],
              'base_to_fastlio_body': mount_calibration['base_to_fastlio_body']}
    log = (work/'reconstruction.log').open('w')
    try:
        command = ['ros2', 'launch', 'px4_slam_cpp', 'inspection_rebuild.launch.py',
                   'params_file:='+str(params_file), 'map_file:='+str(map_file),
                   'lidar_topic:='+manifest['lidar_topic'], 'imu_topic:='+manifest['imu_topic'],
                   'reference_pose_assist:='+str(manifest.get('reference_pose_assist', True)).lower()]
        from px4_slam_cpp_launch import AXES
        mount = mount_calibration['base_to_fastlio_body']
        # Internal launch selectors remain aircraft-compatible; explicit six-axis
        # zero mounting below gives sensor-only replay its real IMU-body origin.
        command += ['vehicle_model:='+('iris_mr20_2mmw' if sensor_only else mount_calibration['vehicle_model'])]
        # Only independent LIO archives use the native gravity-level gauge.
        # Assisted archives retain the existing reference-aligned backend.
        native_offline = not bool(manifest.get('reference_pose_assist', True))
        command += ['native_offline_mode:='+str(native_offline).lower()]
        report['map_frame_source'] = ('NATIVE_LIO_INITIAL_LEVEL_LOCAL_ENU' if native_offline
                                      else 'PX4_REFERENCE_ALIGNED_ENU')
        command += ['fastlio_body_'+axis+':='+str(value) for axis, value in zip(AXES, mount)]
        processes.append(subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        deadline = time.monotonic()+30
        while not client.service_is_ready() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if processes[0].poll() is not None:
                raise RuntimeError('Offline mapping exited; inspect '+str(log.name))
        if not client.service_is_ready():
            raise RuntimeError('Offline mapper did not initialize; inspect '+str(log.name))
        print('OFFLINE_REBUILD', work, 'domain='+str(domain), 'rate='+str(args.rate), flush=True)
        # Replay only input data. PX4 control topics are neither recorded nor replayed.
        topics = [manifest['lidar_topic'], manifest['imu_topic']]
        if not sensor_only:
            topics += ['/ego/odom', '/odom/reference_state', '/tf_static']
        player = subprocess.Popen(['ros2', 'bag', 'play', str(replay_bag), '--rate', str(args.rate), '--clock', '100',
                                   '--read-ahead-queue-size', '300', '--disable-keyboard-controls', '--delay', '3',
                                   '--wait-for-all-acked', '3000',
                                   '--topics', *topics], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(player)
        last_print = 0.
        while player.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
            if processes[0].poll() is not None:
                raise RuntimeError('Offline mapping process exited during playback')
            if time.monotonic()-last_print > 10:
                print('REBUILD_PROGRESS', counts, 'tracking='+tracking, diagnostics, flush=True)
                last_print = time.monotonic()
        if player.returncode:
            raise RuntimeError('Bag playback failed; inspect '+str(log.name))
        # Wait for queued scans and the final keyframe to drain, rather than
        # saving immediately when the bag player exits.
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not counts['odometry'] and not counts['body_cloud']:
            raise RuntimeError('No estimator output received: inspect replay log and DDS transport between processes; '+str(log.name))
        if counts['body_cloud'] < 10 or not counts['map']:
            raise RuntimeError('Insufficient reconstructed output: map backend did not publish; '
                               'verify NATIVE_PURE_LIO mode, GLOBAL_MAP_NATIVE_LIO_LOCKED, '
                               'tracking=TRACKING_OK, /fastlio/global_status and replay log')
        last_input = audit['streams'][manifest['lidar_topic']]['last_stamp_ns']
        first_input = audit['streams'][manifest['lidar_topic']]['first_stamp_ns']
        report['head_gap_s'] = max(0., (counts['first_body_stamp_ns']-first_input)*1e-9)
        report['tail_gap_s'] = max(0., (last_input-counts['last_body_stamp_ns'])*1e-9)
        if report['tail_gap_s'] > 3 and not args.allow_gaps:
            raise RuntimeError('Reconstruction stopped over 3s before the final scan; inspect log or explicitly use --allow-gaps')
        print('SAVING_GLOBAL_MAP', work, flush=True)
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic()+120
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done() or not future.result().success:
            raise RuntimeError('Full map save failed: '+(future.result().message if future.done() else 'timeout'))
        # Freeze the journal before batch processing. A pending backend timer
        # must not append a new frame while the archive is being read.
        for process in reversed(processes):
            terminate(process)
        processes.clear()
        refined, quality = refine_archive(keyframe_archive(work), work, log)
        report['refinement'] = quality
        report['quality_warnings'] = []
        if report['head_gap_s'] > 5:
            report['quality_warnings'].append('Initial %.1fs produced no trusted map; check coverage of the takeoff area' % report['head_gap_s'])
        if quality['after']['weak_overlap_frames']:
            report['quality_warnings'].append('%d keyframes have weak cross-frame overlap; unobserved directions and unmatched surfaces were preserved' % quality['after']['weak_overlap_frames'])
        if quality['rejected_by_held_out_validation']:
            report['quality_warnings'].append('Surface refinement failed independent revisit validation; original poses preserved')
        print('REFINEMENT_QUALITY', json.dumps({k: quality[k] for k in ('keyframes', 'changed_keyframes', 'before', 'after')}), flush=True)
        for warning in report['quality_warnings']:
            print('REBUILD_QUALITY_WARNING', warning, flush=True)
        # The scene importer validates bounds, map size/finite points, makes an
        # immutable copy and binds a checksum. A partial run never becomes active.
        subprocess.run(['ros2', 'run', 'px4_slam_cpp', 'inspection_scene_import', str(scene),
                        str(refined), str(reference_file)], env=env, check=True)
        report.update(success=True, outputs=counts, diagnostics=diagnostics)
        print('REBUILD_SAVED', scene, flush=True)
    finally:
        for process in reversed(processes):
            terminate(process)
        report.update(outputs=counts, diagnostics=diagnostics)
        atomic_json(work/'result.json', report)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
        domain_guard.close()
        guard.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    capture = commands.add_parser('record', help='Manual survey: record raw LiDAR, IMU and qualified PX4 reference')
    capture.add_argument('--scene-directory', type=Path, required=True)
    capture.add_argument('--px4-namespace', default='uav_1')
    capture.add_argument('--vehicle-model', choices=['iris_mr20_2mmw', 'MB-01A'], default='iris_mr20_2mmw')
    capture.add_argument('--lidar-topic', help='Raw FAST-LIO topic; defaults to the vehicle sensor profile')
    capture.add_argument('--imu-topic', help='IMU topic; defaults to the vehicle sensor profile')
    capture.add_argument('--params-file', type=Path)
    capture.add_argument('--sensor-only', action='store_true',
                         help='Physical LiDAR/IMU bench acquisition; no PX4 poses or fabricated reset metadata')
    capture.add_argument('--sensor-ip', default='')
    capture.add_argument('--imu-source-topic', default='', help='Optionally archive original native-unit hardware IMU too')
    capture.add_argument('--duration', type=float, default=0., help='Normal recording stop after N wall seconds; zero waits for stop service')
    capture.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    capture.add_argument('--reference-pose-assist', action=argparse.BooleanOptionalAction, default=True)
    capture.add_argument('--require-ev-ready', action='store_true',
                         help='Require stable disarmed GNSSless PX4 EV/LIO for 10s before recording starts')
    audit_parser = commands.add_parser('audit', help='Read-only acquisition clock/PX4 reset qualification')
    audit_parser.add_argument('--recording', type=Path, required=True)
    offline = commands.add_parser('rebuild', help='Replay recorded survey and reconstruct an immutable scene; no flight controller')
    offline.add_argument('--scene-directory', type=Path, required=True)
    offline.add_argument('--recording', type=Path)
    offline.add_argument('--vehicle-model', choices=['iris_mr20_2mmw', 'MB-01A'],
                         help='Explicitly replace stale recorded mounting in derived replay files; default preserves captured calibration')
    offline.add_argument('--heading-calibration', choices=('auto', 'off'), default='auto',
                         help='Reconcile certified heading corrections before fixing the offline map frame; off for comparison')
    offline.add_argument('--rate', type=float, default=.5, help='0.5 gives the estimator twice the processing time')
    offline.add_argument('--allow-gaps', action='store_true', help='Allow an explicitly partial reconstruction after inspecting the report')
    refine = commands.add_parser('refine', help='Refine a completed keyframe archive into a NEW scene, without replaying or changing the original')
    refine.add_argument('--scene-directory', type=Path, required=True)
    refine.add_argument('--source-rebuild', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'record' and (not math.isfinite(args.duration) or args.duration < 0):
        parser.error('Recording duration must be finite and nonnegative')
    if args.command == 'rebuild' and (not math.isfinite(args.rate) or not .05 <= args.rate <= 1):
        parser.error('Offline replay rate must be 0.05..1.0')
    try:
        if args.command == 'audit':
            from survey_input_audit import inspect_bag
            recording = args.recording.expanduser().resolve()
            result = inspect_bag(recording, validate_manifest(recording))
            print(json.dumps(result, indent=2, allow_nan=False))
            if not result['accepted']:
                raise SystemExit(1)
        elif args.command == 'record':
            record(args)
        elif args.command == 'refine':
            refine_saved(args)
        else:
            rebuild(args)
    except (RuntimeError, OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error))


if __name__ == '__main__':
    main()
