"""Small tests of the film builder. No Blender installation needed."""
import argparse
import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import sys

sys.path.insert(0, str(Path(__file__).parent))
import produce as p


class Build(unittest.TestCase):
    def test_exact_assembly_program(self):
        spec, paths = p.contract()
        self.assertEqual(len(paths), 181)
        self.assertEqual(hashlib.sha256(p.assembly_program(spec)).hexdigest(),
                         spec['scripts']['assembly'])
        self.assertNotEqual(spec['scripts']['assembly'], spec['scripts']['picture'])

    def test_lane_patch_and_isolation(self):
        spec, paths = p.contract()
        key = spec['gait']['path']
        self.assertEqual(hashlib.sha256(p.lane_program(spec)).hexdigest(), spec['scripts']['lane'])
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            (root / key).parent.mkdir(parents=True)
            (root / key).symlink_to(p.HERE.parents[1] / 'people.py')
            (root / 'guide.json').symlink_to(p.HERE / 'guide.json')
            files = {k: paths[k] for k in [key, 'guide.json']}
            updated = p.lane_tree(root, root / 'market', spec, files)
            self.assertTrue((root / key).is_symlink())
            self.assertEqual(p.sha(root / key), spec['gait']['original'])
            self.assertEqual(p.sha(updated / key), spec['gait']['revised'])
            self.assertFalse((updated / key).is_symlink())
            self.assertTrue((updated / 'guide.json').samefile(root / 'guide.json'))
            spec['gait']['revised'] = '0' * 64
            with self.assertRaisesRegex(ValueError, 'walk.patch'):
                p.lane_tree(root, root / 'bad', spec, files)
            (root / key).unlink()
            (root / key).write_text('different')
            with self.assertRaisesRegex(ValueError, 'unexpected base gait'):
                p.lane_tree(root, root / 'bad', spec, files)

    def test_market_mesh_witnesses(self):
        spec, paths = p.contract()
        first, revised = [p.HERE / 'observations' / 'lane' / name for name in ('first', 'revised')]
        a, b = [p.deliver.read(folder / 'origin.json') for folder in (first, revised)]
        self.assertEqual({k for k in a if a[k] != b[k]}, {'film_inputs', 'audit', 'program', 'inventory'})
        self.assertEqual({k for k in a['film_inputs'] if a['film_inputs'][k] != b['film_inputs'][k]},
                         {'people.py'})
        self.assertEqual(b['program'], spec['scripts']['lane'])
        self.assertEqual(b['inventory'], spec['gait']['inventory'])
        self.assertEqual(b['sha256'], paths['mk3/demo/rec/follow_leg4.json'])
        self.assertEqual(b['geometry'], paths['robot/robot.glb'])
        old, new = [p.deliver.read(folder / 'verify_lane.json') for folder in (first, revised)]
        self.assertEqual(len(old['violations']), 59)
        self.assertEqual(new['violations'], [])
        self.assertEqual(new['coverage'], old['coverage'])
        self.assertEqual(new['coverage']['lane'], dict(method='meshes', frames=144, shutter=0.3))
        for k in ('tyre_mm', 'body_above_ground_mm', 'body_lowest', 'displaced'):
            self.assertEqual(old['shots']['lane'][k], new['shots']['lane'][k])

    def test_shot_settings(self):
        spec, _ = p.contract()
        for shot in p.deliver.LENGTHS:
            program = Path({'r_assembly': 'assembly.py', 'lane': 'lane.py'}.get(shot, 'reel.py'))
            full = p.render_args(spec, Path('w'), shot, program, 'all')
            self.assertEqual(full[:4], [program, shot, '--root', Path('w')])
            self.assertEqual('--track' in full, shot == 'lane')
            self.assertNotIn('--frames', full)
            self.assertNotIn('--no-mist', full)
            self.assertEqual(full[full.index('--width')+1], '1920')
            test = p.render_args(spec, Path('w'), shot, program, 'test')
            self.assertEqual(test, full + ['--output', 'preflight', '--test'])

    def test_environment(self):
        opts = argparse.Namespace(root=Path('/w'), campus=Path('/c'), studio=Path('/s'),
                                  python='bpy', device='GPU')
        with patch.dict(p.os.environ, {'FILM':'bad', 'LIGHT':'true', 'REC':'bad', 'SEQ':'stale',
                                      'PYTHONPATH':'something', 'FILM_DEVICE':'CPU'}):
            env = p.environment(opts)
            self.assertEqual(env['FILM_DEVICE'], 'GPU')
            self.assertEqual(env['SEQ'], '/w/robot/sequence.json')
            self.assertFalse(set(env) & {'FILM','LIGHT','PYTHONPATH','REC'})

    def test_fail_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp)
            opts = argparse.Namespace(root=src/'dest', checkout=src, robot=src, link=False)
            (src/'parts.json').write_text('expected')
            files = {'robot/parts.json': p.sha(src/'parts.json')}
            with self.assertRaises(ValueError):
                p.stage(opts, {**files, 'robot/extra.json': '1'*64})
            self.assertFalse(opts.root.exists())
            p.stage(opts, files)
            p.check_inputs(opts.root, files, {}, {})
            with self.assertRaises(ValueError):
                p.stage(opts, files)
            (opts.root/'robot/parts.json').write_text('unexpected')
            with self.assertRaises(ValueError):
                p.check_inputs(opts.root, files, {}, {})


if __name__ == '__main__':
    unittest.main()
