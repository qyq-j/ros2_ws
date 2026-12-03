"""Map-bound scene protocol and rigid transforms; no flight-control interfaces."""
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

BINDING_KEYS = ('session', 'epoch', 'map_id', 'map_digest', 'map_frame', 'local_frame', 'backend')


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def inside(root, name):
    root = Path(root).resolve()
    path = (root / name).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError('Missing or outside reference directory: ' + str(name))
    return path


def rigid(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('Invalid finite rigid matrix')
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
            or abs(np.linalg.det(rotation) - 1) > 1e-4):
        raise ValueError('Invalid rigid rotation')
    return matrix


def pose_matrix(pose):
    p, q = pose.position, pose.orientation
    quaternion = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(quaternion).all() or abs(np.linalg.norm(quaternion) - 1) > .01:
        raise ValueError('Invalid pose quaternion')
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    matrix[:3, 3] = [p.x, p.y, p.z]
    return rigid(matrix)


def mounting(values):
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('Invalid base-to-IMU mounting')
    matrix = np.eye(4)
    matrix[:3, 3] = values[:3]
    matrix[:3, :3] = Rotation.from_euler('xyz', values[3:]).as_matrix()
    return matrix


def interpolate_pose(first, second, fraction):
    a, b = rigid(first), rigid(second)
    if not 0 <= fraction <= 1:
        raise ValueError('Pose extrapolation is forbidden')
    result = np.eye(4)
    result[:3, 3] = a[:3, 3] * (1 - fraction) + b[:3, 3] * fraction
    delta = Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).as_rotvec()
    result[:3, :3] = a[:3, :3] @ Rotation.from_rotvec(delta * fraction).as_matrix()
    return result


def load_reference(scene_directory, verify_files=True):
    scene_directory = Path(scene_directory).expanduser().resolve()
    scene_text = (scene_directory / 'scene.json').read_text()
    scene = json.loads(scene_text)
    if scene.get('schema') != 1 or scene.get('frame_id') != 'inspection_map' or scene.get('coordinates') != 'ENU':
        raise ValueError('Unsupported scene coordinates')
    directory = scene_directory / 'localization' / 'sc_seeded' / scene['map_id']
    manifest = json.loads((directory / 'manifest.json').read_text())
    if (manifest.get('schema') != 1 or manifest.get('map_id') != scene['map_id']
            or manifest.get('map_digest') != scene['map_digest']
            or manifest.get('frame_id') != 'inspection_map'
            or not 3 <= len(manifest.get('references', [])) <= 10000):
        raise ValueError('SC reference does not match saved scene')
    if verify_files:
        actual = sha256(inside(scene_directory, scene['map_file']))
        if actual != manifest['map_sha256'] or sha256(inside(directory, 'map.pcd')) != actual:
            raise ValueError('SC reference map checksum mismatch')
        if sha256(inside(directory, 'poses.txt')) != manifest['poses_sha256']:
            raise ValueError('SC reference pose checksum mismatch')
        for entry in manifest['references']:
            if sha256(inside(directory, entry['file'])) != entry['sha256']:
                raise ValueError('SC reference patch checksum mismatch')
    if (scene_directory / 'scene.json').read_text() != scene_text:
        raise ValueError('Scene changed while loading reference')
    return scene, directory, manifest


def valid_context(context, manifest):
    return (isinstance(context, dict) and context.get('schema') == 1
            and isinstance(context.get('session'), str) and bool(context['session'])
            and type(context.get('epoch')) is int and context['epoch'] >= 0
            and context.get('backend') == 'sc_seeded'
            and context.get('map_frame') == 'inspection_map' and context.get('local_frame') == 'ego_map'
            and type(context.get('eligible')) is bool
            and context.get('map_id') == manifest['map_id']
            and context.get('map_digest') == manifest['map_digest'])


def same_binding(a, b):
    return all(a.get(key) == b.get(key) for key in BINDING_KEYS)


def scene_candidate(result, context, manifest, now_ns):
    if not valid_context(context, manifest) or not context['eligible']:
        raise ValueError('Scene does not permit a global seed')
    if not isinstance(result, dict) or result.get('schema') != 1:
        raise ValueError('Unsupported SC result')
    bound = result.get('context')
    if not isinstance(bound, dict) or not same_binding(bound, context) or not bound.get('eligible'):
        raise ValueError('SC result belongs to another map/session/epoch')
    stamp = result.get('source_stamp_ns', 0)
    if type(stamp) is not int or stamp <= 0 or not -.1 <= (now_ns - stamp) * 1e-9 <= 60:
        raise ValueError('SC result is stale or from the future')
    confirmations = result.get('confirmations')
    if (result.get('ambiguous', True) is not False or type(confirmations) is not int or confirmations < 3
            or type(result.get('query_id')) is not int or result['query_id'] <= 0
            or result.get('odom_frame') != 'ego_map' or result.get('body_frame') != 'body'
            or result.get('map_frame') != 'inspection_map'):
        raise ValueError('Unverified SC result or frame mismatch')
    overlap, mse = result.get('overlap', float('nan')), result.get('mse', float('nan'))
    if not math.isfinite(overlap) or not .65 <= overlap <= 1 or not math.isfinite(mse) or not 0 <= mse <= .1:
        raise ValueError('SC result quality rejected')
    candidate_meta = result.get('candidate', {})
    if not isinstance(candidate_meta, dict):
        raise ValueError('Invalid SC candidate metadata')
    if candidate_meta.get('coverage_mode') == 'OBSERVED_RAYS':
        coverage = candidate_meta.get('coverage_fraction')
        supported = candidate_meta.get('covered_points')
        matched = candidate_meta.get('inlier_points')
        raw = candidate_meta.get('raw_overlap')
        geometry = candidate_meta.get('geometry')
        if (not isinstance(coverage, (int, float)) or not math.isfinite(coverage)
                or not .35 <= coverage <= 1.
                or type(supported) is not int or supported < 300
                or type(matched) is not int or matched < 250
                or not isinstance(raw, (int, float)) or not math.isfinite(raw) or raw < .20
                or not isinstance(geometry, (int, float)) or not math.isfinite(geometry) or geometry < .001):
            raise ValueError('SC_COVERAGE_SUPPORT_REJECTED')
    transform = rigid(result['map_from_odom'])
    if np.linalg.norm(transform[:3, 2] - [0, 0, 1]) > .05236:
        raise ValueError('SC scene transform violates gravity-aligned navigation frames')
    return dict(context, source_stamp_ns=stamp, query_id=result['query_id'],
                confirmations=result['confirmations'], overlap=overlap, mse=mse,
                ambiguous=False, scene_from_ego=transform.tolist(),
                coverage_fraction=candidate_meta.get('coverage_fraction', 1.),
                raw_overlap=candidate_meta.get('raw_overlap', overlap),
                coverage_mode=candidate_meta.get('coverage_mode', 'FULL_SCAN'))
