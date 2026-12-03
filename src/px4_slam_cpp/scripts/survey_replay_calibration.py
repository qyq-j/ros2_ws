"""Reconcile certified EKF heading corrections before offline frame initialization.

PX4 heading corrections change the attitude estimate, not the ENU position axes.
Initializing the map from the pre-correction heading and subsequently undoing the
reset locks in the wrong relationship between those two measurements. Offline
replay can apply each known correction to earlier reference attitudes instead.
An explicit vehicle selection can also repair stale rigid mounting metadata.
No clouds, IMU samples, times, positions or reset counters are changed. A separate
derived bag and a provenance report leave the original recording intact.
"""
import bisect
import math
from pathlib import Path
import shutil
import sqlite3


def prepare_mount(recording, work, manifest, vehicle_model=None):
    """Use archived calibration by default; overrides only create derived files."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from px4_slam_cpp_launch import model_mount, recorded_mount

    recording, work = Path(recording), Path(work)
    params_file = recording/'fastlio.yaml'
    params = yaml.safe_load(params_file.read_text())
    historical = recorded_mount(manifest, params)
    report = {'overridden': vehicle_model is not None, 'source_modified': False,
              'recorded_vehicle_model': manifest.get('vehicle_model'),
              'recorded_base_to_fastlio_body': historical,
              'vehicle_model': manifest.get('vehicle_model', 'iris_mr20_2mmw'),
              'base_to_fastlio_body': historical, 'static_transforms': []}
    if vehicle_model is not None:
        profile = model_mount(vehicle_model)
        mount = list(profile['base_to_fastlio_body'])
        group = params.get('/**', params.get('laser_mapping', {}))
        node = group.get('ros__parameters')
        if node is None:
            raise ValueError('Recorded FAST-LIO YAML has no supported parameter group')
        mapping = node.setdefault('mapping', {})
        for name, values in (('reference_body_translation', mount[:3]), ('reference_body_rpy', mount[3:])):
            node.pop('mapping.'+name, None)
            mapping[name] = values
        params_file = work/'replay_fastlio.yaml'
        params_file.write_text(yaml.safe_dump(params, sort_keys=False))
        camera_file = Path(get_package_share_directory('px4_slam_cpp'))/'config'/profile['camera_config']
        camera = yaml.safe_load(camera_file.read_text())['camera_extrinsics']['ros__parameters']
        transforms = [{'parent': 'base_link', 'child': child, 'xyz': mount[:3], 'rpy': mount[3:]}
                      for child in ('mid360s', 'mid360s::mid360s', 'unitree_lidar', 'unitree_lidar::unitree_lidar')]
        transforms += [
            {'parent': camera['parent_frame'], 'child': camera['camera_frame'],
             'xyz': camera['mount_xyz'], 'rpy': camera['mount_rpy']},
            {'parent': camera['camera_frame'], 'child': camera['optical_frame'],
             'xyz': camera['lens_xyz'], 'rpy': camera['optical_rpy']}]
        report.update(vehicle_model=vehicle_model, base_to_fastlio_body=mount, static_transforms=transforms)
    report['params_file'] = str(params_file)
    return params_file, report


def correct_static_mount(message, transforms):
    """Replace existing rigid assembly edges only; retain aliases and map frames."""
    lookup = {(t['parent'], t['child']): t for t in transforms}
    corrected = []
    for transform in message.transforms:
        edge = (transform.header.frame_id.lstrip('/'), transform.child_frame_id.lstrip('/'))
        mount = lookup.get(edge)
        if mount is None:
            continue
        t, q = transform.transform.translation, transform.transform.rotation
        t.x, t.y, t.z = map(float, mount['xyz'])
        roll, pitch, yaw = mount['rpy']
        cr, sr = math.cos(roll/2), math.sin(roll/2)
        cp, sp = math.cos(pitch/2), math.sin(pitch/2)
        cy, sy = math.cos(yaw/2), math.sin(yaw/2)
        q.w, q.x = cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy
        q.y, q.z = cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy
        corrected.append('/'.join(edge))
    return corrected


def correct_heading(message, correction):
    """Left-rotate attitude in the unchanged ENU navigation frame."""
    q = message.pose.pose.orientation
    c, s = math.cos(correction*.5), math.sin(correction*.5)
    w, x, y, z = q.w, q.x, q.y, q.z
    q.w, q.x, q.y, q.z = c*w-s*z, c*x-s*y, c*y+s*x, c*z+s*w
    # Position/velocity live in ENU and must NOT be rotated. Attitude covariance
    # and position-attitude cross-covariance follow the attitude basis change.
    c, s = math.cos(correction), math.sin(correction)
    transform = [[float(i == j) for j in range(6)] for i in range(6)]
    transform[3][3], transform[3][4] = c, -s
    transform[4][3], transform[4][4] = s, c
    old = message.pose.covariance
    left = [[sum(transform[i][k]*old[k*6+j] for k in range(6)) for j in range(6)] for i in range(6)]
    message.pose.covariance = [sum(left[i][k]*transform[j][k] for k in range(6)) for i in range(6) for j in range(6)]


def prepare_replay(recording, work, audit, enabled=True, mount_override=None):
    import yaml
    from rclpy.serialization import deserialize_message, serialize_message
    from nav_msgs.msg import Odometry
    from tf2_msgs.msg import TFMessage

    recording, work = Path(recording), Path(work)
    events = audit['reference_events']
    if not audit['accepted']:
        raise RuntimeError('Cannot calibrate an unqualified survey')
    report = {'schema': 1, 'mode': 'offline_heading_reconciliation' if enabled else 'off',
              'original_recording': str(recording), 'source_modified': False,
              'events': events, 'corrected_reference_samples': 0,
              'policy': 'Back-propagate certified ENU heading corrections to earlier reference attitudes only; '
                        'preserve ENU position/velocity, sensor data, timestamps and original reset metadata'}
    transforms = mount_override['static_transforms'] if mount_override and mount_override['overridden'] else []
    if transforms:
        report.update(mode='offline_heading_and_mount_calibration' if enabled else 'offline_mount_calibration',
                      mount_override=mount_override, corrected_static_transforms=0, static_edges=[])
        report['policy'] += '; replace explicitly selected rigid sensor mounts in derived /tf_static only'
    if (not enabled or not events) and not transforms:
        report['replay_bag'] = str(recording/'bag')
        return recording/'bag', report
    events = events if enabled else []
    if any(e['classification'] != 'HEADING_ONLY_CONTINUOUS' or
           not math.isfinite(e['heading_correction_enu_rad']) for e in events):
        raise RuntimeError('Only certified finite heading corrections may be reconciled')
    events = sorted(events, key=lambda e: e['stamp_ns'])
    stamps = [e['stamp_ns'] for e in events]
    # A sample in epoch k receives every correction in the later epochs. This
    # aligns the first map anchor with the final heading estimate, without a
    # discontinuous change to an already accumulated map.
    remaining = [0.]*(len(events)+1)
    for i in reversed(range(len(events))):
        remaining[i] = remaining[i+1]+events[i]['heading_correction_enu_rad']
    destination = work/'calibrated_replay'
    destination.mkdir()
    metadata = yaml.safe_load((recording/'bag/metadata.yaml').read_text())
    for relative in metadata['rosbag2_bagfile_information']['relative_file_paths']:
        if Path(relative).name != relative or not relative.endswith('.db3'):
            raise RuntimeError('Unsupported SQLite segment name: '+str(relative))
        source_path = recording/'bag'/relative
        with sqlite3.connect(source_path.resolve().as_uri()+'?mode=ro&immutable=1', uri=True) as source:
            with sqlite3.connect(destination/relative) as derived:
                source.backup(derived)
                topic = derived.execute("SELECT id FROM topics WHERE name='/ego/odom'").fetchone()
                # Keep a separate cursor for updates. Read the stored acquisition
                # stamp from each actual message rather than assuming row order.
                read = derived.execute('SELECT id,data FROM messages WHERE topic_id=? ORDER BY id', topic) if topic and events else []
                for row_id, data in read:
                    message = deserialize_message(data, Odometry)
                    stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
                    correction = remaining[bisect.bisect_right(stamps, stamp)]
                    if abs(correction) < 1e-12:
                        continue
                    correct_heading(message, correction)
                    derived.execute('UPDATE messages SET data=? WHERE id=?', (serialize_message(message), row_id))
                    report['corrected_reference_samples'] += 1
                if transforms:
                    topic = derived.execute("SELECT id FROM topics WHERE name='/tf_static'").fetchone()
                    read = derived.execute('SELECT id,data FROM messages WHERE topic_id=? ORDER BY id', topic) if topic else []
                    for row_id, data in read:
                        message = deserialize_message(data, TFMessage)
                        edges = correct_static_mount(message, transforms)
                        if edges:
                            derived.execute('UPDATE messages SET data=? WHERE id=?', (serialize_message(message), row_id))
                            report['corrected_static_transforms'] += len(edges)
                            report['static_edges'] = sorted(set(report['static_edges']) | set(edges))
                derived.commit()
    if transforms and not any(edge.startswith('base_link/mid360s') or edge.startswith('base_link/unitree_lidar')
                              for edge in report['static_edges']):
        raise RuntimeError('Mount override found no recorded base_link to LiDAR static transform; inspect sensor frames')
    shutil.copy2(recording/'bag/metadata.yaml', destination/'metadata.yaml')
    report.update(replay_bag=str(destination), initial_heading_correction_deg=math.degrees(remaining[0]))
    return destination, report
