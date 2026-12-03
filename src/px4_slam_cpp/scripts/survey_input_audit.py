"""Read-only survey preflight: distinguish EKF heading resets from frame/time breaks.

Inspect acquisition order (SQLite message IDs), not just timestamp-sorted replay.
Raw clouds are never loaded: only their CDR header timestamp is read. Original
bags and recording manifests are neither edited nor repaired in place.
"""
import bisect
import json
import math
from pathlib import Path
import sqlite3
import struct


def header_stamp(data):
    # ROS 2 Humble CDR1: encapsulation, then Header.stamp (int32,uint32).
    # Accept either CDR endianness; refuse a different wire format explicitly.
    if len(data) < 12 or data[:2] not in (b'\x00\x01', b'\x00\x00'):
        raise ValueError('Unsupported/truncated CDR acquisition header')
    seconds, nanos = struct.unpack('<iI' if data[1] else '>iI', data[4:12])
    if seconds < 0 or nanos >= 10**9:
        raise ValueError('Invalid acquisition timestamp')
    return seconds*10**9+nanos


def norm(v):
    return math.sqrt(sum(x*x for x in v))


def difference(a, b):
    return [x-y for x, y in zip(a, b)]


def yaw(q):
    w, x, y, z = q
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def inspect_bag(directory, manifest):
    """Qualify heading-only resets using independent VLP and measured motion.

    Reference reset counters alone do not identify which part of an EKF pose
    changed. A reset is accepted only with unchanged XY/Z reset counters, an
    unchanged geographic origin *or* an explicit GNSS-denied local-only origin,
    continuous position/velocity, and matching heading correction.
    The original counter and quaternion are preserved so FAST-LIO's existing
    reset quarantine remains authoritative.
    """
    if manifest.get('acquisition_mode') == 'sensor_only':
        return inspect_sensor_bag(directory, manifest)
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    directory = Path(directory)
    metadata = yaml.safe_load((directory/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
    files = metadata.get('relative_file_paths', [])
    if not files:
        raise RuntimeError('No SQLite segments listed in bag metadata')
    ns = manifest.get('px4_namespace', '').strip('/')
    vlp_topic = ('/'+ns if ns else '')+'/fmu/out/vehicle_local_position_v1'
    status_topic = ('/'+ns if ns else '')+'/fmu/out/vehicle_status_v1'
    # Older fixtures/archives did not include the namespace in the manifest.
    wanted_types = {'nav_msgs/msg/Odometry', 'std_msgs/msg/UInt64MultiArray',
                    'px4_msgs/msg/VehicleLocalPosition', 'px4_msgs/msg/VehicleStatus'}
    streams = {}
    poses, states, locals_, status = [], [], [], []
    issues = []
    cls_cache = {}
    lidar_type = manifest.get('lidar_type', manifest.get('topics', {}).get(
        manifest['lidar_topic'], {}).get('type', 'sensor_msgs/msg/PointCloud2'))
    if lidar_type not in ('sensor_msgs/msg/PointCloud2', 'livox_ros_driver2/msg/CustomMsg'):
        raise RuntimeError('Unsupported recorded LiDAR type: ' + str(lidar_type))
    expected_types = {manifest['lidar_topic']: lidar_type,
                      manifest['imu_topic']: 'sensor_msgs/msg/Imu',
                      '/ego/odom': 'nav_msgs/msg/Odometry',
                      '/odom/reference_state': 'std_msgs/msg/UInt64MultiArray'}
    for relative in files:
        # Never allow metadata to redirect the read-only scan outside this bag.
        if Path(relative).name != relative or not relative.endswith('.db3'):
            raise RuntimeError('Unsupported SQLite segment name: '+str(relative))
        path = directory/'bag'/relative
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True) as connection:
            topics = list(connection.execute('SELECT id,name,type,serialization_format FROM topics'))
            for tid, name, type_name, serialization in topics:
                if name in expected_types and (type_name != expected_types[name] or serialization != 'cdr'):
                    raise RuntimeError('Unexpected recorded type/serialization on '+name)
                if name in (manifest['lidar_topic'], manifest['imu_topic']):
                    stat = streams.setdefault(name, dict(count=0, first_stamp_ns=None, last_stamp_ns=0,
                                                        out_of_order=0, max_backstep_s=0.))
                    # substr avoids fetching multi-megabyte point fields/data.
                    for _, data in connection.execute(
                            'SELECT id,substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY id', (tid,)):
                        stamp = header_stamp(data)
                        if stamp <= 0:
                            raise RuntimeError('Zero sensor acquisition timestamp on '+name)
                        stat['count'] += 1
                        if stat['first_stamp_ns'] is None:
                            stat['first_stamp_ns'] = stamp
                        backstep = (stat['last_stamp_ns']-stamp)*1e-9
                        if backstep > 0:
                            stat['out_of_order'] += 1
                            stat['max_backstep_s'] = max(stat['max_backstep_s'], backstep)
                        stat['last_stamp_ns'] = max(stat['last_stamp_ns'], stamp)
                    continue
                if name not in ('/ego/odom', '/odom/reference_state', vlp_topic, status_topic):
                    # Namespace-free legacy fixtures may contain one VLP topic.
                    if ns or not name.endswith('/fmu/out/vehicle_local_position_v1'):
                        continue
                if type_name not in wanted_types:
                    raise RuntimeError('Unexpected survey telemetry type on '+name)
                if type_name not in cls_cache:
                    cls_cache[type_name] = get_message(type_name)
                for storage_stamp, data in connection.execute(
                        'SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY id', (tid,)):
                    m = deserialize_message(data, cls_cache[type_name])
                    if name == '/ego/odom':
                        p, v, q = m.pose.pose.position, m.twist.twist.linear, m.pose.pose.orientation
                        stamp = m.header.stamp.sec*10**9+m.header.stamp.nanosec
                        position, velocity, rotation = [p.x, p.y, p.z], [v.x, v.y, v.z], [q.w, q.x, q.y, q.z]
                        if (not all(math.isfinite(x) for x in position+velocity+rotation) or
                                abs(norm(rotation)-1) > .01 or stamp <= 0):
                            raise RuntimeError('Nonfinite/invalid reference odometry')
                        poses.append((stamp, position, velocity, rotation, m.header.frame_id, m.child_frame_id))
                    elif name == '/odom/reference_state':
                        if (len(m.data) != 4 or len(m.layout.dim) != 1 or
                                m.layout.dim[0].label != 'px4_reference_v1' or not m.data[0] or m.data[1] > 255):
                            raise RuntimeError('Malformed PX4 reference reset metadata')
                        states.append((int(m.data[0]), int(m.data[1])))
                    elif type_name == 'px4_msgs/msg/VehicleLocalPosition':
                        reference = (m.ref_lat, m.ref_lon, float(m.ref_alt))
                        valid = bool(m.xy_global and m.z_global and m.ref_timestamp > 0 and
                                     all(math.isfinite(x) for x in reference))
                        # GNSS-denied PX4 never establishes a geographic origin:
                        # ref_timestamp=0, ref_lat/lon/alt=NaN, xy_global=False,
                        # z_global=False. This is a legitimate *local* odometry
                        # frame, not evidence of an origin jump. Require all of
                        # these explicit signals; an invalid/partial global
                        # origin must not be silently treated as a local frame.
                        local_only = bool(
                            not m.xy_global and not m.z_global and m.ref_timestamp == 0
                            and all(math.isnan(x) for x in reference))
                        locals_.append((storage_stamp, int(m.xy_reset_counter), int(m.z_reset_counter),
                                        int(m.heading_reset_counter), float(m.delta_heading), reference,
                                        valid, local_only))
                    else:
                        status.append((storage_stamp, int(m.arming_state)))
    for name in expected_types:
        if name not in streams and name in (manifest['lidar_topic'], manifest['imu_topic']):
            issues.append('Missing acquisition stream: '+name)
    for name, stat in streams.items():
        # Minor transport reordering is replayed by acquisition timestamp. A
        # material reversal must never be sorted across incompatible clock epochs.
        if stat['max_backstep_s'] > .1:
            issues.append(f'CLOCK_REGRESSION {name}: {stat["max_backstep_s"]:.6f}s backward in acquisition order')
    if not poses or not states:
        issues.append('Missing reference poses/reset metadata')
    poses.sort(key=lambda x: x[0]);locals_.sort(key=lambda x: x[0]);status.sort(key=lambda x: x[0])
    if poses and any(p[4:] != poses[0][4:] for p in poses):
        issues.append('REFERENCE_FRAME_CHANGED')
    # Normalize stale/duplicate metadata by its sample stamp, while retaining
    # every actual reset epoch and the original packet contents for replay.
    monotonic = []
    stale_states = 0
    for sample in states:
        if monotonic and sample[0] <= monotonic[-1][0]:
            stale_states += 1
            if sample[0] < monotonic[-1][0]-100000000:
                issues.append('REFERENCE_TIME_REGRESSION larger than 0.1s')
            continue
        monotonic.append(sample)
    pose_times = [x[0] for x in poses]
    local_times = [x[0] for x in locals_]
    status_times = [x[0] for x in status]
    events = []
    for before, after in zip(monotonic, monotonic[1:]):
        if before[1] == after[1]:
            continue
        stamp = after[0]
        event = dict(stamp_ns=stamp, previous_counter=before[1], counter=after[1],
                     classification='UNQUALIFIED_REFERENCE_RESET')
        if monotonic:
            event['offset_s'] = (stamp-monotonic[0][0])*1e-9
        index = bisect.bisect_left(pose_times, stamp)
        lo = bisect.bisect_right(local_times, stamp-250000000)-1
        hi = bisect.bisect_left(local_times, stamp+250000000)
        # Bound evidence to the reset neighborhood; no distant sample may
        # certify a jump merely because the aircraft returned later.
        if (index > 0 and index < len(poses) and lo >= 0 and hi < len(locals_) and
                stamp-poses[index-1][0] <= 250000000 and poses[index][0]-stamp <= 250000000 and
                stamp-locals_[lo][0] <= 500000000 and locals_[hi][0]-stamp <= 500000000):
            a, b = poses[index-1], poses[index]
            dt = (b[0]-a[0])*1e-9
            predicted = [a[1][i]+.5*(a[2][i]+b[2][i])*dt for i in range(3)]
            residual = norm(difference(b[1], predicted))
            speed_jump = norm(difference(b[2], a[2]))
            old, new = locals_[lo], locals_[hi]
            yaw_step = angle(yaw(b[3])-yaw(a[3]))
            event.update(dt_s=dt, position_residual_m=residual, velocity_jump_mps=speed_jump,
                         heading_delta_deg=math.degrees(yaw_step), xy_reset=[old[1], new[1]],
                         z_reset=[old[2], new[2]], heading_reset=[old[3], new[3]],
                         heading_correction_enu_rad=-new[4])
            state_index = bisect.bisect_right(status_times, stamp)-1
            if state_index >= 0 and stamp-status[state_index][0] < 2000000000:
                event['armed'] = status[state_index][1] == 2
            xy_z_counters_unchanged = old[1:3] == new[1:3]
            global_origin_fixed = old[6] and new[6] and old[5] == new[5]
            local_origin_fixed = old[7] and new[7]
            # Under GNSS denial, a geographic origin is intentionally absent.
            # Permit only an explicitly stable local frame as a *candidate*.
            # Every actual XY/Z reset, discontinuity, or yaw mismatch remains
            # unsafe and cannot be waived by the missing geographic origin.
            fixed_origin = xy_z_counters_unchanged and (
                global_origin_fixed or local_origin_fixed)
            heading_only = (new[3]-old[3]) % 256 == 1 and math.isfinite(new[4])
            heading_matches = abs(angle(yaw_step+new[4])) <= math.radians(3)+dt
            continuous = 0 < dt <= .2 and residual <= .15+2*dt*dt and speed_jump <= .5+5*dt
            event.update(
                origin_basis=('GLOBAL_FIXED' if global_origin_fixed else
                              'GNSS_DENIED_LOCAL_FIXED' if local_origin_fixed else 'UNQUALIFIED'),
                xy_z_counters_unchanged=xy_z_counters_unchanged,
                heading_only_counter=heading_only,
                heading_matches=heading_matches,
                continuous_motion=continuous)
            if fixed_origin and heading_only and heading_matches and continuous:
                event['classification'] = 'HEADING_ONLY_CONTINUOUS'
        if event['classification'] != 'HEADING_ONLY_CONTINUOUS':
            issues.append(f'UNSAFE_REFERENCE_RESET at {stamp*1e-9:.6f}s: {before[1]}->{after[1]}; '
                          'position/height/origin continuity or heading-only evidence not qualified')
        events.append(event)
    return dict(schema=1, accepted=not issues, recording=str(directory), streams=streams,
                manifest_reset_counts=dict(clock=manifest.get('clock_resets', 0),
                                           reference=manifest.get('reference_resets', 0)),
                reference_events=events, stale_reference_packets=stale_states, issues=issues,
                policy='Preserve original data/reset counters; qualify heading-only in fixed GLOBAL or explicitly GNSS-denied LOCAL frame; reject XY/Z/heading/time breaks')


def inspect_sensor_bag(directory, manifest):
    """Qualify genuine standalone LiDAR/IMU data without invented PX4 telemetry.

    This mode cannot relabel an aircraft recording: flight-reference topics and
    reference-assisted parameters are rejected, even if a manifest was edited.
    """
    import yaml
    from px4_slam_cpp_launch import fastlio_lidar_type
    directory = Path(directory)
    if manifest.get('reference_pose_assist') is not False:
        raise RuntimeError('Sensor-only acquisition cannot use reference assistance')
    params = yaml.safe_load((directory/'fastlio.yaml').read_text())
    node = params.get('/**', params.get('laser_mapping', {})).get('ros__parameters', {})
    mapping = node.get('mapping', {})
    for key in ('reference_pose_assist', 'reference_velocity_assist', 'reference_submap_recovery'):
        if node.get('mapping.'+key, mapping.get(key, False)):
            raise RuntimeError('Sensor-only FAST-LIO config has external reference assistance')
    for key in ('reference_odometry_topic', 'reference_state_topic'):
        if node.get('mapping.'+key, mapping.get(key, '')):
            raise RuntimeError('Sensor-only FAST-LIO config subscribes to external reference data')
    expected = {manifest['lidar_topic']: fastlio_lidar_type(params),
                manifest['imu_topic']: 'sensor_msgs/msg/Imu'}
    metadata = yaml.safe_load((directory/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
    files = metadata.get('relative_file_paths', [])
    if not files:
        raise RuntimeError('No SQLite segments listed in bag metadata')
    streams, issues = {}, []
    for relative in files:
        if Path(relative).name != relative or not relative.endswith('.db3'):
            raise RuntimeError('Unsupported SQLite segment name: '+str(relative))
        path = directory/'bag'/relative
        with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True) as connection:
            for tid, name, kind, serialization in connection.execute('SELECT id,name,type,serialization_format FROM topics'):
                if name in ('/ego/odom', '/odom/reference_state') or '/fmu/' in name:
                    raise RuntimeError('Sensor-only bag contains aircraft reference telemetry: '+name)
                if name not in expected:
                    continue
                if kind != expected[name] or serialization != 'cdr':
                    raise RuntimeError('Unexpected recorded type/serialization on '+name)
                stat = streams.setdefault(name, dict(count=0, first_stamp_ns=None,last_stamp_ns=0,
                    out_of_order=0,max_backstep_s=0.,max_gap_s=0.))
                for data, in connection.execute('SELECT substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY id',(tid,)):
                    stamp = header_stamp(data)
                    if stamp <= 0:
                        raise RuntimeError('Zero sensor acquisition timestamp on '+name)
                    previous=stat['last_stamp_ns']
                    if previous and stamp<previous:
                        stat['out_of_order']+=1
                        stat['max_backstep_s']=max(stat['max_backstep_s'],(previous-stamp)*1e-9)
                    if previous:
                        stat['max_gap_s']=max(stat['max_gap_s'],(stamp-previous)*1e-9)
                    stat['count']+=1
                    if stat['first_stamp_ns'] is None:stat['first_stamp_ns']=stamp
                    stat['last_stamp_ns']=max(previous,stamp)
    for name in expected:
        if name not in streams or streams[name]['count']<20:
            issues.append('Insufficient acquisition stream: '+name)
        elif streams[name]['max_backstep_s']>.1:
            issues.append('CLOCK_REGRESSION '+name)
    imu=streams.get(manifest['imu_topic'])
    max_gap=node.get('mapping.max_imu_gap_s',mapping.get('max_imu_gap_s',.1))
    if imu and imu['max_gap_s']>max_gap+1e-9:
        issues.append('IMU_GAP %.6fs exceeds captured %.6fs limit'%(imu['max_gap_s'],max_gap))
    return dict(schema=1,accepted=not issues,recording=str(directory),acquisition_mode='sensor_only',
        streams=streams,reference_events=[],stale_reference_packets=0,issues=issues,
        manifest_reset_counts=dict(clock=manifest.get('clock_resets',0),reference=0),
        policy='Standalone LiDAR/IMU acquisition; no PX4 reference used or synthesized; preserve raw samples and reject clock epoch breaks')
