"""The collector must not create, repair or count a missing pass."""
import json
from pathlib import Path
import tempfile
import unittest

import freeze_shards as shards

SOURCE = Path(__file__).resolve().parents[2] / 'cad/freeze.py'


class Shards(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.a, self.b, self.dest = [self.root / n for n in ('a', 'b', 'join')]
        for p in (self.a, self.b):
            tree = p / 'tree'
            for d in (p / 'log', tree / 'mk3/cad', tree / 'mk3/out'):
                d.mkdir(parents=True)
            (tree / 'mk3/cad/freeze.py').write_bytes(SOURCE.read_bytes())
            f = shards.module(tree)
            steps = [('build', ['build'], (), 30, None)]
            name = 'sequence' if p == self.b else 'checks --full'
            steps += [s for s in f.STEPS if s[0] == name]
            (p / 'build.pkl').write_bytes(b'build data')
            if p == self.b:
                (p / 'proof.pkl').write_bytes(b'proof data')
            entries = {}
            for step in steps:
                k = step[0]
                (p / 'log' / (k.replace(' ', '_') + '.log')).write_text(k)
                entries[k] = dict(result='passed', s=1, say='synthetic', evidence=f.evidence(p, step))
            ledger = dict(start=1, commit='fb901de', inputs=f.inputs(tree), before={}, steps=entries)
            (p / 'state.json').write_text(json.dumps(ledger))
            out = tree / 'mk3/out'
            (out / (p.name + '.json')).write_text(p.name)
            report = dict(ledger, files={k: v[0] for k, v in f.files(tree).items()})
            (out / 'freeze.json').write_text(json.dumps(report))

    def test_distinct_checks_and_unchanged_sources(self):
        original = (self.a / 'state.json').read_bytes()
        manifest = shards.join(self.dest, [self.a, self.b])
        self.assertEqual(set(manifest['sources']), {'checks --full', 'sequence', 'build'})
        self.assertEqual((self.dest / 'tree/mk3/out/b.json').read_text(), 'b')
        self.assertEqual(original, (self.a / 'state.json').read_bytes())
        self.assertEqual((self.dest / 'proof.pkl').read_bytes(), b'proof data')
        self.assertFalse((self.dest / 'tree/mk3/out/freeze.json').exists())
        self.assertIn('guide', manifest['remaining'])
        self.assertRaises(ValueError, shards.join, self.dest, [self.a, self.b])

    def test_changed_evidence(self):
        for file in ('log/sequence.log', 'proof.pkl', 'build.pkl', 'tree/mk3/out/b.json',
                     'tree/mk3/cad/freeze.py'):
            with self.subTest(file=file):
                path = self.b / file
                original = path.read_bytes()
                path.write_bytes(b'changed')
                self.assertRaises(ValueError, shards.join, self.dest, [self.a, self.b])
                self.assertFalse(self.dest.exists())
                path.write_bytes(original)

    def test_commit_and_status(self):
        state = self.b / 'state.json'
        obj = shards.read(state)
        state.write_text(json.dumps(dict(obj, commit='b7eef11')))
        self.assertRaises(ValueError, shards.join, self.dest, [self.a, self.b])
        obj['steps']['sequence']['result'] = 'failed'
        state.write_text(json.dumps(obj))
        self.assertRaises(ValueError, shards.join, self.dest, [self.a, self.b])

    def test_clashing_files(self):
        tree = self.b / 'tree'
        path = tree / 'mk3/out/freeze.json'
        obj = shards.read(path)
        (tree / 'mk3/out/a.json').write_text('different')
        obj['files'] = {k: v[0] for k, v in shards.module(tree).files(tree).items()}
        path.write_text(json.dumps(obj))
        self.assertRaisesRegex(ValueError, 'conflicting result', shards.join, self.dest, [self.a, self.b])

    def test_duplicate_sources(self):
        self.assertRaises(ValueError, shards.join, self.dest, [self.a, self.a])


if __name__ == '__main__':
    unittest.main()
