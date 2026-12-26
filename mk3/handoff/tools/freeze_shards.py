"""Reassemble completed subsets of one mechanical qualification.

Run on trusted local work directories made by freeze.py. Every subset must
retain its original commit, input files, baseline ledger, build and evidence.
Recheck every byte that the step ledger refers to. The destination is new.
Only freeze.py itself can issue the final verdict and copy a release.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import shutil
import tempfile


def need(test, error):
    if not test:
        raise ValueError(error)


def read(path):
    return json.loads(path.read_text())


def module(tree):
    spec = importlib.util.spec_from_file_location('cad_freeze', tree / 'mk3/cad/freeze.py')
    f = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(f)
    return f


def pick(tree, name):
    rel = Path(name)
    need(not rel.is_absolute() and '..' not in rel.parts and
         rel.parts[:2] in (('mk3', 'out'), ('mk3', 'release')), f'unexpected result path {name}')
    path = tree / rel
    need(path.resolve().is_relative_to(tree.resolve()) and path.is_file() and not path.is_symlink(),
         f'unavailable result {name}')
    return path


def evidence_paths(shard, step):
    for name in step['evidence']:
        need(Path(name).name == name, f'invalid evidence name {name}')
        directory = 'log' if name.endswith('.log') else 'margins' if name.endswith('.json') else ''
        yield shard / directory / name


def snapshot(f, path, base, todo):
    ledger = read(path / 'state.json')
    tree = path / 'tree'
    report = read(tree / 'mk3/out/freeze.json')
    for key in ('commit', 'inputs', 'before'):
        need(ledger[key] == base[key], f'{path}: different {key}')
    need(report['commit'] == base['commit'] and report['inputs'] == base['inputs'] == f.inputs(tree),
         f'{path}: input drift')
    need(ledger['steps'].get('build') == base['steps']['build'], f'{path}: build mismatch')
    recorded = ledger['steps']
    for name, row in recorded.items():
        need(name in todo and row['result'] == 'passed', f'{path}: unproven step {name}')
        need(report['steps'][name] == row, f'{path}: stale entry {name}')
        expected = f.evidence(path, todo[name])
        need(all(expected.values()) and expected == row['evidence'],
             f'{path}: missing or changed evidence for {name}')
        need(set(todo[name][2]) <= recorded.keys(), f'{path}: missing prerequisite of {name}')
    need({k for k, s in report['steps'].items() if s['result'] != 'not run'} == recorded.keys(),
         f'{path}: disagrees with ledger')
    files = report['files']
    actual = f.files(tree)
    for name, short in files.items():
        need(f.checksum(pick(tree, name))[:16] == short, f'{path}: changed output {name}')
    for name, (h, _) in actual.items():
        if name not in files:
            need(name in base['before'] and base['before'][name][0] == h, f'{path}: unrecorded output {name}')
    return recorded, files


def copy(src, dest):
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dest)


def join(dest, paths):
    dest = dest.resolve()
    paths = [p.resolve() for p in paths]
    need(paths and len(set(paths)) == len(paths), 'duplicate or missing directory')
    need(not dest.exists() and all(not dest.is_relative_to(p) for p in paths), 'destination must be new and separate')
    first = paths[0]
    base = read(first / 'state.json')
    need('changes' not in base['commit'], 'only a committed snapshot is allowed')
    f = module(first / 'tree')
    todo = {s[0]: s for s in [('build', ['build'], (), 30, None), *f.STEPS]}
    steps, outputs, sources = {}, {}, {}
    for p in paths:
        recorded, files = snapshot(f, p, base, todo)
        for k, row in recorded.items():
            if k in steps:
                need(steps[k] == row, f'conflicting step {k}')
            else:
                steps[k] = row
                sources[k] = p
        for name in files:
            src = pick(p / 'tree', name)
            digest = f.checksum(src)
            if name in outputs:
                need(outputs[name][1] == digest, f'conflicting result {name}')
            outputs[name] = (src, digest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.joining-', dir=dest.parent) as tmp:
        tmp = Path(tmp)
        stage = tmp / 'work'
        target = stage / 'tree'
        shutil.copytree(first / 'tree', target, symlinks=True, ignore=shutil.ignore_patterns('__pycache__'))
        for name in ('freeze.json', 'freeze.md'):
            (target / 'mk3/out' / name).unlink(missing_ok=True)
        for name, (src, digest) in outputs.items():
            out = target / name
            need(out.resolve().is_relative_to(target.resolve()) and not out.is_symlink(), f'unsafe destination {name}')
            copy(src, out)
            need(f.checksum(out) == digest, f'copy error {name}')
        for k, row in steps.items():
            p = sources[k]
            for src in evidence_paths(p, row):
                copy(src, stage / src.relative_to(p))
        need(f.inputs(target) == base['inputs'], 'joined snapshot changed inputs')
        good, left = f.plan(list(todo.values()), steps, stage, [])
        need(good == steps, 'freeze.py discarded a pass')
        merged = {k: base[k] for k in ('start', 'commit', 'inputs', 'before')}
        merged['steps'] = good
        f.save(merged, str(stage / 'state.json'))
        provenance = {'commit': base['commit'], 'sources': {k: str(v) for k, v in sources.items()},
                      'outputs': {k: v[1] for k, v in outputs.items()},
                      'remaining': [s[0] for s in left]}
        (stage / 'sources.json').write_text(json.dumps(provenance, indent=2) + '\n')
        os.rename(stage, dest)
    return provenance


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    parser.add_argument('sources', type=Path, nargs='+')
    args = parser.parse_args()
    print(json.dumps(join(args.destination, args.sources), indent=2))
