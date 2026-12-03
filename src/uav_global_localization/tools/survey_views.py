"""Offline, map-bound reference views from held-out pre-arm survey windows."""
import bisect
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sqlite3
import subprocess
import tempfile
import numpy as np


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024*1024), b""):
            digest.update(block)
    return digest.hexdigest()


def rotation(q):
    q = np.asarray(q, dtype=float)
    if not np.isfinite(q).all() or abs(np.linalg.norm(q)-1.) > .02:
        raise ValueError('Invalid recorded attitude')
    x, y, z, w = q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def mounting(values):
    if len(values) != 6 or not all(map(math.isfinite, values)):
        raise ValueError('Invalid archived sensor mounting')
    x, y, z, r, p, yaw = values
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(yaw), math.sin(yaw)
    pose = np.eye(4)
    pose[:3, :3] = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    pose[:3, 3] = [x, y, z]
    return pose


def interpolate(samples, stamps, stamp):
    i = bisect.bisect_left(stamps, stamp)
    if i < len(stamps) and stamps[i] == stamp:
        a = b = samples[i]; fraction = 0.
    else:
        if i == 0 or i == len(stamps) or stamps[i]-stamps[i-1] > 200000000:
            raise ValueError('Missing acquisition-time survey odometry bracket')
        a, b = samples[i-1], samples[i]
        fraction = (stamp-a[0])/(b[0]-a[0])
    q1, q2 = np.asarray(a[2]), np.asarray(b[2])
    if q1@q2 < 0:
        q2 = -q2
    pose = np.eye(4)
    pose[:3, :3] = rotation((1-fraction)*q1+fraction*q2)
    pose[:3, 3] = (1-fraction)*np.asarray(a[1])+fraction*np.asarray(b[1])
    return pose


def voxel(points, leaf=.2):
    scaled = points/leaf
    keys = np.where(scaled < 0, scaled-1, scaled).astype(np.int64)
    _, inverse, count = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    return np.column_stack([np.bincount(inverse, weights=points[:, i])/count for i in range(3)])


def points(message):
    # Reference export consumes original bags, which may contain Livox packets
    # rather than PointCloud2. Do not rewrite bags or discard per-point timing.
    if hasattr(message, 'point_num') and hasattr(message, 'points'):
        if message.point_num != len(message.points) or not 300 <= message.point_num <= 300000:
            raise ValueError('Invalid Livox survey scan size')
        xyz = np.asarray([(p.x, p.y, p.z) for p in message.points], dtype=np.float32)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        return xyz[np.linalg.norm(xyz, axis=1) < 32.]
    fields = {f.name: f for f in message.fields}
    if not all(k in fields and fields[k].datatype == 7 for k in ('x', 'y', 'z')):
        raise ValueError('Expected float32 XYZ survey scan')
    if not 300 <= message.width*message.height <= 300000:
        raise ValueError('Invalid survey scan size')
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': [('>' if message.is_bigendian else '<')+'f4']*3,
                      'offsets': [fields[k].offset for k in ('x', 'y', 'z')], 'itemsize': message.point_step})
    raw = np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                     strides=(message.row_step, message.point_step))
    xyz = np.column_stack([raw[k].reshape(-1) for k in ('x', 'y', 'z')])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return xyz[np.linalg.norm(xyz, axis=1) < 32.]


def write_cloud(path, xyz):
    if xyz.shape != (len(xyz), 3) or not np.isfinite(xyz).all() or not 300 <= len(xyz) <= 130000:
        raise ValueError('Reference view is sparse or exceeds the existing patch capacity')
    with path.open('wb') as stream:
        stream.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nPOINTS %d\nDATA binary\n' % (len(xyz), len(xyz))).encode())
        stream.write(xyz.astype('<f4').tobytes())


def messages(directory, topic, first=0, last=2**63-1, with_storage=False):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    files = sorted(Path(directory).glob('*.db3'), key=lambda p: (not p.stem.rsplit('_', 1)[-1].isdigit(), int(p.stem.rsplit('_', 1)[-1]) if p.stem.rsplit('_', 1)[-1].isdigit() else 0, p.name))
    if not files:
        raise ValueError('Survey view export currently requires a SQLite ROS 2 recording')
    for path in files:
        connection = sqlite3.connect('file:'+str(path)+'?mode=ro', uri=True)
        try:
            row = connection.execute('SELECT id,type FROM topics WHERE name=?', [topic]).fetchone()
            if not row:
                continue
            kind = get_message(row[1])
            for storage, blob in connection.execute('SELECT timestamp,data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ? ORDER BY timestamp', [row[0], int(first), int(last)]):
                message = deserialize_message(blob, kind)
                yield (storage, message) if with_storage else message
        finally:
            connection.close()


def stamp(message):
    return message.header.stamp.sec*1000000000+message.header.stamp.nanosec


def prearm_interval(statuses, first_ns, last_ns, disarmed_state, max_gap_ns=2500000000):
    """Trusted disarmed interval, bounded by the FIRST non-disarmed state.

    A GNSS-denied PURE_LIO rebuild may create its first keyframe seconds after
    capture starts. Keyframe time is a geometric anchor, not the end of the
    pre-arm acquisition interval. Do not let a missing armed message imply
    that the entire bag is safe ground data: stale or missing vehicle-status
    telemetry also closes the interval.
    """
    if not statuses or first_ns <= 0 or last_ns <= first_ns:
        raise ValueError('Missing ordered PX4 arming telemetry for pre-arm survey views')
    previous = None
    stop = last_ns
    for stamp_ns, state in statuses:
        if previous is not None and stamp_ns < previous:
            raise ValueError('Unordered vehicle-status acquisition stamps')
        if stamp_ns < first_ns:
            previous = stamp_ns
            continue
        if state != disarmed_state:
            stop = min(stop, stamp_ns)
            break
        if previous is not None and stamp_ns - previous > max_gap_ns:
            stop = min(stop, previous + max_gap_ns)
            break
        previous = stamp_ns
    else:
        if previous is None:
            raise ValueError('No disarmed vehicle-status evidence overlaps the LiDAR acquisition')
        stop = min(stop, previous + max_gap_ns)
    return max(first_ns, statuses[0][0]), stop


def prepare_requests(scene, report, cache, temporary):
    detail = json.loads(report.read_text())
    result = json.loads((report.parent/'result.json').read_text())
    recording = Path(result['recording'])
    source = json.loads((recording/'recording.json').read_text())
    if not source.get('complete') or source.get('clock_resets') or source.get('timestamp_regressions'):
        raise ValueError('Ground views require a complete, clock-continuous survey')
    calibration = report.parent/'replay_calibration.json'
    calibrated = json.loads(calibration.read_text()) if calibration.is_file() else {}
    replay = Path(calibrated.get('replay_bag', recording/'bag'))
    if source.get('reference_resets'):
        events = calibrated.get('events', [])
        if not events or not calibrated.get('corrected_reference_samples') or not all(e.get('classification') == 'HEADING_ONLY_CONTINUOUS' for e in events):
            raise ValueError('Reference resets need the qualified calibrated survey replay')
    mount_file = report.parent/'mount_calibration.json'
    mount = json.loads(mount_file.read_text())['base_to_fastlio_body'] if mount_file.is_file() else source['base_to_fastlio_body']
    sensor = mounting(mount)
    anchor_row = Path(detail['pose_journal']).read_text().splitlines()[0].split()
    anchor_stamp = round(float(anchor_row[1])*1e9)
    anchor = np.eye(4);anchor[:3, 3] = list(map(float, anchor_row[2:5]));anchor[:3, :3] = rotation(list(map(float, [*anchor_row[6:9], anchor_row[5]])))
    first = int(source['topics'][source['lidar_topic']]['first_stamp_ns'])
    last = int(source['topics'][source['lidar_topic']]['last_stamp_ns'])
    status_topic = '/'+source['px4_namespace'].strip('/')+'/fmu/out/vehicle_status_v1'
    statuses = []
    for storage, status in messages(replay, status_topic, last=last, with_storage=True):
        statuses.append((int(storage), int(status.arming_state)))
    # Only windows with fresh, explicitly DISARMED PX4 status can be selected.
    # The first refined keyframe provides the SCENE<->RECORD pose anchor; it
    # must NOT terminate the ground scan period (pure LIO starts mapping early).
    from px4_msgs.msg import VehicleStatus
    disarmed_state = VehicleStatus.ARMING_STATE_DISARMED
    interval_start, stop = prearm_interval(statuses, first, last, disarmed_state)
    status_times = [item[0] for item in statuses]
    def disarmed_at(ns):
        index = bisect.bisect_right(status_times, ns) - 1
        return (index >= 0 and statuses[index][1] == disarmed_state
                and 0 <= ns - status_times[index] <= 2500000000
                and ns < stop)
    odometry = []
    for message in messages(replay, '/ego/odom', last=max(anchor_stamp,stop)+1000000000):
        if message.header.frame_id != 'ego_map':
            raise ValueError('Survey odometry is not in ego_map')
        p, q = message.pose.pose.position, message.pose.pose.orientation
        odometry.append((stamp(message), [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))
    odometry.sort(key=lambda x: x[0]);times = [s[0] for s in odometry]
    if not times or any(a >= b for a, b in zip(times, times[1:])):
        raise ValueError('Unordered or missing survey odometry')
    scene_from_record = anchor @ np.linalg.inv(interpolate(odometry, times, anchor_stamp) @ sensor)
    identity = {'schema': 1, 'map_id': json.loads((cache/'manifest.json').read_text())['map_id'],
                'map_sha256': sha256(scene/json.loads((scene/'scene.json').read_text())['map_file']),
                'pose_sha256': sha256(Path(detail['pose_journal'])), 'recording_sha256': sha256(recording/'recording.json'),
                'calibration_sha256': sha256(calibration) if calibration.exists() else '', 'mount': mount,
                'frames': 10, 'range_m': 32., 'leaf_m': .2, 'reserved_start_seconds': 8., 'stride_seconds': 5.}
    recipe = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    root_manifest = json.loads((cache/'manifest.json').read_text())
    request = {'map_id': root_manifest['map_id'], 'map_digest': root_manifest['map_digest'],
               'map_sha256': root_manifest['map_sha256'], 'recipe': recipe,
               'source': {'recording': str(recording), 'replay': str(replay), 'identity': identity}, 'views': []}
    # Reserve the early windows for held-out validation; never build references
    # from the exact 31..34 s queries used in the previous diagnosis.
    for start in range(first+8000000000, stop-1500000000, 5000000000):
        window = []
        for message in messages(replay, source['lidar_topic'], start, min(start+1600000000, stop)):
            ns = stamp(message)
            if not disarmed_at(ns):
                window.clear()
                continue
            if window and ns-window[-1][2] > 500000000:
                window.clear()
            local = interpolate(odometry, times, ns) @ sensor
            xyz = points(message)
            if len(xyz) < 300:
                continue
            window.append((xyz, local, ns))
            if len(window) == 10:
                break
        if len(window) != 10:
            continue
        last_pose = window[-1][1];clouds = []
        for cloud, pose, _ in window:
            relative = np.linalg.inv(last_pose) @ pose
            clouds.append(cloud@relative[:3, :3].T+relative[:3, 3])
        xyz = voxel(np.vstack(clouds));path = temporary/('raw_%d.pcd'%len(request['views']));write_cloud(path, xyz)
        request['views'].append({'file': str(path), 'first_stamp_ns': window[0][2], 'source_stamp_ns': window[-1][2],
                                 'record_from_sensor': last_pose.tolist(), 'pose': (scene_from_record@last_pose).tolist()})
        if len(request['views']) == 8:
            break
    if len(request['views']) < 3:
        duration = max(0.0, (stop-first)*1e-9)
        anchor_delay = (anchor_stamp-first)*1e-9
        raise ValueError(
            'Need three pre-arm windows after the reserved validation interval; '
            f'found {len(request["views"])}, verified disarmed duration {duration:.2f}s '
            f'(first refined keyframe at +{anchor_delay:.2f}s); '
            'keep the drone disarmed and stationary for at least 35-45s '
            'before first arm in a new survey. No airborne frames are accepted.')
    return request


def build_views(scene, report, cache, builder=None):
    if builder is None:
        from ament_index_python.packages import get_package_prefix
        builder = Path(get_package_prefix('uav_global_localization'))/'lib/uav_global_localization/btc_verify_survey_views'
    temporary = Path(tempfile.mkdtemp(prefix='.survey_views.', dir=cache))
    try:
        request = prepare_requests(scene, report, cache, temporary)
        destination = cache/'reference_views'/request['recipe']
        if (destination/'views.json').exists():
            bank = json.loads((destination/'views.json').read_text())
            if bank['recipe'] == request['recipe'] and len(bank['views']) >= 3 and all(sha256(destination/v['file']) == v['sha256'] for v in bank['views']):
                print('VERIFIED_SURVEY_VIEWS', len(bank['views']), 'cached', flush=True)
                return str((destination/'views.json').relative_to(cache))
            raise ValueError('Existing survey view bank is incomplete or changed')
        requests = temporary/'requests.json';requests.write_text(json.dumps(request, indent=2)+'\n')
        verified = temporary/'verified'
        result = subprocess.run([str(builder), str(requests), str(cache/'manifest.json'), str(verified)])
        if result.returncode:
            if (verified/'views.json').exists():
                shutil.copyfile(verified/'views.json', cache/'survey_views_last_failure.json')
            raise ValueError('Survey views failed bounded map validation; inspect survey_views_last_failure.json')
        destination.parent.mkdir(exist_ok=True)
        os.rename(verified, destination)
        return str((destination/'views.json').relative_to(cache))
    finally:
        shutil.rmtree(temporary)
