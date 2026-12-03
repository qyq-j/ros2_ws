import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location('export_scene', Path(__file__).parents[1]/'tools/export_scene.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class ExportTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.scene = Path(self.temporary.name)/'scene'
        self.work = self.scene/'rebuilds'/'one'
        self.archive = self.work/'keyframes'
        self.archive.mkdir(parents=True)
        (self.scene/'versions').mkdir()
        self.map = self.scene/'versions/123.pcd'
        self.map.write_bytes(b'fixture saved map')
        (self.work/'refined.pcd').write_bytes(self.map.read_bytes())
        self.journal = self.work/'refinement.json.poses.txt'
        self.journal.write_text('0 10 1 2 3 1 0 0 0\n1 11 4 5 6 1 0 0 0\n')
        for i in range(2):
            (self.archive/f'{i}.pcd').write_bytes(f'body cloud {i}'.encode())
        (self.scene/'scene.json').write_text(json.dumps({'schema': 1, 'frame_id': 'inspection_map',
            'map_id': '123', 'map_digest': 'fixture_digest', 'map_file': 'versions/123.pcd'}))
        (self.work/'refinement.json').write_text(json.dumps({'archive': str(self.archive),
            'pose_journal': str(self.journal), 'output_map': str(self.work/'refined.pcd')}))

    def tearDown(self):
        self.temporary.cleanup()

    def test_refined_poses_copies_and_idempotence(self):
        before = self.journal.read_bytes()
        output = module.export_scene(self.scene)
        self.assertEqual((output/'poses.txt').read_text(), '0.pcd 1 2 3 1 0 0 0\n1.pcd 4 5 6 1 0 0 0\n')
        self.assertEqual((output/'patches/0.pcd').read_bytes(), b'body cloud 0')
        self.assertFalse((output/'patches/0.pcd').is_symlink())
        self.assertEqual(module.export_scene(self.scene), output)
        self.assertEqual(self.journal.read_bytes(), before)
        self.assertEqual(self.map.read_bytes(), b'fixture saved map')

    def test_saved_map_must_match_refinement(self):
        self.map.write_bytes(b'another map')
        with self.assertRaisesRegex(ValueError, 'matches the saved map'):
            module.export_scene(self.scene)

    def test_duplicate_or_missing_keyframe_rejected(self):
        self.journal.write_text('0 10 1 2 3 1 0 0 0\n0 11 4 5 6 1 0 0 0\n')
        with self.assertRaises(ValueError):
            module.export_scene(self.scene)
        self.journal.write_text('0 10 1 2 3 1 0 0 0\n1 11 4 5 6 1 0 0 0\n')
        (self.archive/'1.pcd').unlink()
        with self.assertRaises(ValueError):
            module.export_scene(self.scene)

    def test_old_cache_or_incomplete_export_rejected(self):
        output = module.export_scene(self.scene)
        (output/'patches/1.pcd').unlink()
        with self.assertRaises(ValueError):
            module.export_scene(self.scene)

    def test_fixed_map_copy_and_legacy_cache_upgrade(self):
        output = module.export_scene(self.scene)
        original_pose = (output/'poses.txt').read_bytes()
        manifest = json.loads((output/'manifest.json').read_text())
        self.assertEqual((output/manifest['reference_map_file']).read_bytes(), self.map.read_bytes())
        del manifest['reference_map_file']
        (output/'manifest.json').write_text(json.dumps(manifest))
        (output/'reference_map.pcd').unlink()
        self.assertEqual(module.export_scene(self.scene), output)
        self.assertEqual((output/'poses.txt').read_bytes(), original_pose)
        self.assertEqual((output/'reference_map.pcd').read_bytes(), self.map.read_bytes())

    def test_changed_fixed_map_is_rejected(self):
        output = module.export_scene(self.scene)
        (output/'reference_map.pcd').write_bytes(b'changed cached map')
        with self.assertRaisesRegex(ValueError, 'differs'):
            module.export_scene(self.scene)

    def test_map_path_traversal_rejected(self):
        p = self.scene/'scene.json'
        data = json.loads(p.read_text())
        data['map_file'] = '../outside.pcd'
        p.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            module.export_scene(self.scene)


if __name__ == '__main__':
    unittest.main()
