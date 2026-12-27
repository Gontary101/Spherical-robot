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

    def test_shot_settings(self):
        spec, _ = p.contract()
        for shot in p.deliver.LENGTHS:
            program = Path('assembly.py' if shot == 'r_assembly' else 'reel.py')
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
