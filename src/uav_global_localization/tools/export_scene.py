#!/usr/bin/env python3
"""Export a map-bound BTC database from final, refined body keyframes."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import tempfile


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def inside(root, relative):
    path = (root/relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError('Map path escapes scene directory')
    return path


def read_poses(path, archive):
    rows = {}
    for line in path.read_text().splitlines():
        fields = line.split()
        if len(fields) != 9:
            raise ValueError('Expected id stamp xyz qw qx qy qz in refined journal')
        index = int(fields[0])
        values = list(map(float, fields[1:]))
        if index in rows or not all(map(math.isfinite, values)) or values[0] <= 0:
            raise ValueError('Duplicate ID or invalid refined pose')
        if abs(sum(v*v for v in values[4:])-1) > .02:
            raise ValueError('Invalid refined quaternion')
        cloud = archive/f'{index}.pcd'
        if not cloud.is_file() or cloud.stat().st_size > 2*1024*1024:
            raise ValueError('Missing or oversized body keyframe')
        rows[index] = values
    if not 2 <= len(rows) <= 10000 or sorted(rows) != list(range(len(rows))):
        raise ValueError('Refined journal must contain 2..10000 consecutive IDs')
    if any(rows[i][0] <= rows[i-1][0] for i in range(1, len(rows))):
        raise ValueError('Unordered keyframe sample times')
    return rows


def atomic_json(path, value):
    temporary = path.with_name('.'+path.name+'.tmp')
    try:
        temporary.write_text(json.dumps(value, indent=2)+'\n')
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def complete_reference(destination, saved, report, include_survey_views, view_builder, scene):
    """Add optional, backwards-compatible assets without modifying old patches."""
    manifest = json.loads((destination/'manifest.json').read_text())
    fixed = destination/'reference_map.pcd'
    if fixed.exists():
        if sha256(fixed) != manifest['map_sha256']:
            raise ValueError('Existing fixed reference map differs from the saved map')
    else:
        temporary = destination/'.reference_map.pcd.tmp'
        try:
            shutil.copyfile(saved, temporary)
            if sha256(temporary) != manifest['map_sha256']:
                raise ValueError('Saved map changed during reference export')
            os.replace(temporary, fixed)
        finally:
            temporary.unlink(missing_ok=True)
    manifest['reference_map_file'] = fixed.name
    atomic_json(destination/'manifest.json', manifest)
    if include_survey_views:
        from survey_views import build_views
        manifest['views_manifest_file'] = build_views(scene, report, destination, view_builder)
        atomic_json(destination/'manifest.json', manifest)
    return destination


def export_scene(directory, source_rebuild=None, include_survey_views=False, view_builder=None):
    scene = Path(directory).expanduser().resolve()
    metadata = json.loads((scene/'scene.json').read_text())
    if metadata.get('schema') != 1 or metadata.get('frame_id') != 'inspection_map':
        raise ValueError('Unsupported scene metadata')
    map_id, digest = metadata['map_id'], metadata['map_digest']
    if not isinstance(map_id, str) or not map_id.isdigit():
        raise ValueError('Invalid map ID')
    saved = inside(scene, metadata['map_file'])
    saved_hash = sha256(saved)
    matching = []
    reports = [Path(source_rebuild).expanduser().resolve()/'refinement.json'] if source_rebuild else sorted(scene.glob('rebuilds/*/refinement.json'))
    for report in reports:
        detail = json.loads(report.read_text())
        output = Path(detail['output_map'])
        if output.is_file() and sha256(output) == saved_hash:
            matching.append((report, detail))
    if not matching:
        raise ValueError('No refined keyframe archive matches the saved map; rebuild/refine first')
    report, detail = matching[-1]
    journal, archive = Path(detail['pose_journal']), Path(detail['archive'])
    rows = read_poses(journal, archive)
    destination = scene/'localization'/'btc'/map_id
    expected = {'schema': 1, 'map_id': map_id, 'map_digest': digest,
                'map_sha256': saved_hash, 'pose_sha256': sha256(journal),
                'frame_id': 'inspection_map', 'keyframes': len(rows),
                'btc_commit': '742af157036144edad9a8350330c0158ea1a40d5'}
    if destination.exists():
        existing = json.loads((destination/'manifest.json').read_text())
        if any(existing.get(k) != v for k, v in expected.items()):
            raise ValueError('Existing BTC export differs from this map or refined poses')
        manifest_rows = (destination/'poses.txt').read_text().splitlines()
        if len(manifest_rows) != len(rows) or any(not (destination/'patches'/f'{i}.pcd').is_file() for i in rows):
            raise ValueError('Incomplete existing BTC export')
        return complete_reference(destination, saved, report, include_survey_views, view_builder, scene)
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=f'.{map_id}.', dir=destination.parent))
    try:
        (temporary/'patches').mkdir()
        with (temporary/'poses.txt').open('w') as output:
            for index, values in sorted(rows.items()):
                filename = f'{index}.pcd'
                shutil.copyfile(archive/filename, temporary/'patches'/filename)
                output.write(filename+' '+' '.join(format(v, '.17g') for v in values[1:])+'\n')
        expected.update({'source_refinement': str(report), 'source_archive': str(archive)})
        (temporary/'manifest.json').write_text(json.dumps(expected, indent=2)+'\n')
        os.rename(temporary, destination)
    finally:
        if temporary.exists():
            shutil.rmtree(temporary)
    return complete_reference(destination, saved, report, include_survey_views, view_builder, scene)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene-directory', type=Path, required=True)
    parser.add_argument('--source-rebuild', type=Path)
    parser.add_argument('--include-survey-views', action='store_true',
                        help='Add independently map-verified pre-arm windows from the archived survey')
    parser.add_argument('--view-builder', type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    print('BTC_REFERENCE_EXPORTED', export_scene(args.scene_directory, args.source_rebuild,
                                                args.include_survey_views, args.view_builder))


if __name__ == '__main__':
    main()
