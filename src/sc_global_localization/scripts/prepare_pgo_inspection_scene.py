#!/usr/bin/env python3
"""Import a saved PGO map and SC reference into a new EGO inspection scene."""
import argparse
import json
import math
import re
import subprocess
import tempfile
from pathlib import Path
from shutil import copyfile

from ament_index_python.packages import get_package_prefix

from scene_support import inside, load_reference, sha256


def copy_verified(source, destination, expected=None):
    checksum = sha256(source) if expected is None else expected
    copyfile(source, destination)
    if sha256(destination) != checksum or sha256(source) != checksum:
        raise ValueError(f'Source changed while copying {source}')
    return checksum


def prepare(source, destination):
    source = source.expanduser().resolve(strict=True)
    destination = destination.expanduser().absolute()
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', destination.name):
        raise ValueError('Use a scene name with 1–80 letters, digits, underscores or hyphens')
    if destination.exists() or destination.is_symlink():
        raise ValueError('Choose a new scene directory')
    if source in destination.resolve().parents:
        raise ValueError('Save the inspection scene outside the original PGO map folder')

    map_source = inside(source, 'map.pcd')
    poses_source = inside(source, 'poses.txt')
    pose_digest = sha256(poses_source)
    map_digest = sha256(map_source)
    rows = [row.split() for row in poses_source.read_text().splitlines() if row.strip()]
    if not 3 <= len(rows) <= 10000:
        raise ValueError('PGO reference must have between 3 and 10000 keyframes')

    importer = Path(get_package_prefix('px4_slam_cpp')) / 'lib/px4_slam_cpp/inspection_scene_import'
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.pgo_scene_', dir=destination.parent) as temp:
        temp = Path(temp)
        staging = temp / destination.name
        parameters = temp / 'px4_reference.json'
        parameters.write_text('{"valid": false}\n')
        result = subprocess.run(
            [str(importer), str(staging), str(map_source), str(parameters)],
            text=True, capture_output=True, check=False,
        )
        if result.returncode != 0:
            raise RuntimeError(result.stderr.strip() or 'EGO scene import failed')

        scene = json.loads((staging / 'scene.json').read_text())
        scene_map = inside(staging, scene['map_file'])
        if sha256(scene_map) != map_digest:
            raise ValueError('Scene map differs from the saved PGO map')

        reference = staging / 'localization' / 'sc_seeded' / scene['map_id']
        (reference / 'patches').mkdir(parents=True)
        copy_verified(map_source, reference / 'map.pcd', map_digest)
        copy_verified(poses_source, reference / 'poses.txt', pose_digest)
        entries = []
        names = set()
        for row in rows:
            if len(row) != 8 or not re.fullmatch(r'[A-Za-z0-9_-]+\.pcd', row[0]):
                raise ValueError(f'Invalid PGO pose row: {row}')
            name = row[0]
            values = list(map(float, row[1:]))
            if name in names or not all(map(math.isfinite, values)) or abs(math.hypot(*values[3:]) - 1) > .01:
                raise ValueError(f'Duplicate patch or invalid pose: {name}')
            names.add(name)
            relative = f'patches/{name}'
            digest = copy_verified(inside(source, relative), reference / relative)
            entries.append(dict(file=relative, sha256=digest))

        rgb_map = source / 'map_rgb.pcd'
        if rgb_map.is_file():
            copy_verified(inside(source, 'map_rgb.pcd'), staging / 'map_rgb.pcd')
        manifest = dict(
            schema=1, map_id=scene['map_id'], map_digest=scene['map_digest'],
            frame_id='inspection_map', map_sha256=map_digest, poses_sha256=pose_digest,
            references=entries, keyframes=len(entries), survey_views=0, source_directory=str(source),
        )
        (reference / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
        load_reference(staging)
        if destination.exists() or destination.is_symlink():
            raise ValueError('Another import already created the scene directory')
        staging.rename(destination)
    return summary(destination)


def summary(directory):
    scene, _, reference = load_reference(directory)
    return dict(
        state='SC_REFERENCE_READY', scene=str(directory),
        map_id=scene['map_id'], keyframes=len(reference['references']),
        rgb=(directory / 'map_rgb.pcd').is_file(),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pgo-directory', type=Path)
    parser.add_argument('--scene-directory', type=Path, required=True)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    if args.check:
        result = summary(args.scene_directory)
    elif args.pgo_directory:
        result = prepare(args.pgo_directory, args.scene_directory)
    else:
        parser.error('--pgo-directory is required when importing')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
