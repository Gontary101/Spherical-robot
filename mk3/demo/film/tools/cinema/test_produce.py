"""Small tests of the film builder. No Blender installation needed."""
import argparse
import copy
import hashlib
import json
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

    def test_isolated_set_changes(self):
        for sid, key, build in [('wide', 'paving', p.paving_program), ('desk', 'library', p.library_program)]:
            with self.subTest(sid=sid):
                spec, _ = p.contract()
                self.assertEqual([s for s in spec['shots'] if p.deliver.pass_name(s) == key], [sid])
                program = build(spec)
                self.assertEqual(hashlib.sha256(program).hexdigest(), spec['scripts'][key])
                self.assertIn(f"if args.shot != '{sid}':".encode(), program)
                self.assertNotEqual(program, p.crowd_program(spec))
                spec[key]['scope'].append('people')
                with self.assertRaisesRegex(ValueError, key + ' change out of scope'):
                    p.deliver.check_crowd(spec)
                spec['scripts'][key] = spec['scripts']['crowd']
                with self.assertRaisesRegex(ValueError, key + '.patch'):
                    build(spec)

    def test_crowd_contract(self):
        spec, paths = p.contract()
        crowd = spec['crowd']
        self.assertEqual(set(crowd['scope']), {'wide', 'people', 'kerb_low', 'sense', 'cafe', 'desk'})
        self.assertEqual(hashlib.sha256(p.crowd_program(spec)).hexdigest(), spec['scripts']['crowd'])
        self.assertEqual(p.inventory(paths, crowd['revisions']), crowd['inventory'])
        for field in ('scope', 'patches', 'revisions', 'inventory'):
            changed = copy.deepcopy(spec)
            entry = changed['crowd'][field]
            if field == 'scope':
                entry[0] = 'lane'
            elif field == 'inventory':
                changed['crowd'][field] = '0' * 64
            else:
                entry[next(iter(entry))] = '0' * 64
            with self.subTest(field=field), patch.object(p.deliver, 'read', return_value=changed):
                with self.assertRaisesRegex(ValueError, 'crowd'):
                    p.contract()
        spec['scripts']['crowd'] = spec['scripts']['picture']
        with self.assertRaisesRegex(ValueError, 'crowd.patch'):
            p.crowd_program(spec)

    def test_isolated_title(self):
        spec, _ = p.contract()
        body = p.people_words(spec).decode()
        addition = "    'Go to: going round a person': 'Contournement d’un piéton',\n"
        self.assertEqual(body.count(addition), 1)
        self.assertEqual(body.replace(addition, ''), (p.HERE / 'words.py').read_text())
        spec['people_titles']['scope'].append('zebra')
        with patch.object(p.deliver, 'read', return_value=spec):
            with self.assertRaisesRegex(ValueError, 'title change'):
                p.contract()

    def test_render_and_edit_trees(self):
        spec, paths = p.contract()
        people, film = 'mk3/demo/film/people.py', 'mk3/demo/film/film.json'
        inputs = {k: paths[k] for k in (people, film, 'guide.json')}
        shots = [*spec['crowd']['scope'], 'lane', 'zebra']
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            (root / people).parent.mkdir(parents=True)
            for k in (people, film):
                (root / k).symlink_to(p.HERE.parents[1] / Path(k).name)
            (root / 'guide.json').symlink_to(p.HERE / 'guide.json')
            world = root / 'guide.json'
            spec['worlds']['campus'] = dict(bytes=world.stat().st_size, sha256=p.sha(world))
            opts = argparse.Namespace(root=root, campus=world, studio=world, python='bpy',
                                      device='CPU', shots=shots, mode='all')
            original_run = p.subprocess.run
            commands = []

            def invoke(args, **kwargs):
                if args[0] == 'patch':
                    return original_run(args, **kwargs)
                program = args[3]
                edit = program.name == 'edit.py'
                sid = args[-1] if edit else args[4]
                stage = args[args.index('--root') + 1]
                commands.append((sid, edit))
                key = {'zebra': 'picture', 'lane': 'lane'}.get(sid, 'crowd')
                expected = {'picture': {}, 'lane': {people: spec['gait']['revised']},
                            'crowd': spec['crowd']['revisions']}[key]
                for k, digest in inputs.items():
                    self.assertEqual(p.sha(stage / k), expected.get(k, digest))
                    self.assertEqual((stage / k).is_symlink(), k not in expected)
                    self.assertEqual(p.sha(root / k), digest)
                self.assertTrue((stage / 'out').samefile(root / 'out'))
                self.assertEqual(kwargs['env']['FILM_OUT'], str(root / 'out'))
                if edit:
                    titles = 'people_typography' if sid == 'people' else 'typography'
                    self.assertEqual(p.sha(program.parent / 'words.py'), spec['scripts'][titles])
                    self.assertEqual(p.sha(program), spec['scripts']['editor'])
                if not edit:
                    program_key = {'wide': 'paving', 'desk': 'library'}.get(sid, key)
                    self.assertEqual(p.sha(program), spec['scripts'][program_key])
                    self.assertEqual('--track' in args, sid == 'lane')
                    meta = stage / 'out/raw/cinema' / sid / 'meta.json'
                    meta.parent.mkdir(parents=True)
                    meta.write_text(json.dumps(dict(pass_script=p.sha(program))))

            (root / 'out').mkdir()
            with patch.object(p.subprocess, 'run', side_effect=invoke):
                p.run(opts, spec, inputs)
                self.assertEqual(commands, [(s, e) for s in shots for e in (False, True)])
                commands.clear()
                opts.mode = 'edit'
                p.run(opts, spec, inputs)
                self.assertEqual(commands, [(s, True) for s in shots])
                opts.shots = ['people']
                meta = root / 'out/raw/cinema/people/meta.json'
                meta.write_text(json.dumps(dict(pass_script=spec['scripts']['picture'])))
                with self.assertRaisesRegex(ValueError, 'people render pass'):
                    p.run(opts, spec, inputs)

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

    def test_set_witnesses(self):
        spec, paths = p.contract()
        for sid, n, errors, name in [('wide', 156, 508, 'paving'), ('desk', 149, 63, 'library')]:
            with self.subTest(shot=sid):
                folders = [p.HERE / 'observations' / sid / k for k in ('first', 'revised')]
                old, new = [p.deliver.read(f / 'origin.json') for f in folders]
                self.assertEqual(new, {**old, 'audit': new['audit'], 'program': new['program']})
                self.assertNotEqual(old['audit'], new['audit'])
                self.assertEqual(old['program'], spec['scripts']['crowd'])
                self.assertEqual(new['program'], spec['scripts'][name])
                self.assertEqual(new['inventory'], spec['crowd']['inventory'])
                self.assertEqual(new['sha256'], paths['mk3/demo/rec/round_' + sid + '.json'])
                self.assertEqual(new['geometry'], paths['robot/robot.glb'])
                self.assertEqual(new['frames'], n)
                a, b = [p.deliver.read(f / ('verify_' + sid + '.json')) for f in folders]
                self.assertEqual(len(a['violations']), errors)
                self.assertEqual(b['violations'], [])
                for k in ('coverage', 'joined', 'at_the_start'):
                    self.assertEqual(a[k], b[k])
                coverage = dict(method='meshes', frames=n, shutter=0.5)
                for f, report in zip(folders, (a, b)):
                    info = p.deliver.read(f / 'verified.json')[sid]
                    self.assertEqual(info['every'], 1)
                    self.assertIs(info['steps'], True)
                    self.assertEqual(info['violations'], len(report['violations']))
                    self.assertEqual(info['world'], report['world'])
                    self.assertEqual(info['coverage'], coverage)
                    self.assertEqual(report['coverage'], {sid: coverage})
                    self.assertEqual(report['shots'][sid]['displaced'], [])
                    for k, v in info['made_of'].items():
                        self.assertEqual(v, new['film_inputs'][k])
                if sid == 'desk':
                    self.assertEqual([x['frame'] for x in a['violations']], list(range(63)))
                    self.assertTrue(all('car of the mission' in x['pair'] for x in a['violations']))
                else:
                    self.assertEqual([x['frame'] for x in a['violations']
                                      if x['pair'] == 'person2 / sedge_01_00'], [125, 127, 128])
                    self.assertEqual(b['shots'][sid]['tyre_mm'], [2.04, 3.64])

    def test_shot_settings(self):
        spec, _ = p.contract()
        for shot in p.deliver.LENGTHS:
            key = p.deliver.pass_name(shot)
            program = Path('reel.py' if key == 'picture' else key + '.py')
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
