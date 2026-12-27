"""Reproduce the timed-sweep logs under a fixed checkout and single-thread math.

Run from mk3. Pass the historical log for the unmodified odometry comparison.
Use --list to print the acquisition matrix without starting simulations.
"""
import argparse
from pathlib import Path
import os
import shutil
import subprocess
import sys

from audit_sweeps import LONG, RUNS


def matrix(extended):
    def flags(mount, bend, active):
        opts = ['--shared'] if mount is not None else []
        if mount:
            opts.append('--mount-deg=.45,-.30,0')
        if bend:
            opts.append('--bend='+','.join(map(str, bend)))
        if active:
            opts.extend(('--watch-mast', '--edge-watch', '3'))
        return opts

    for name in ('legacy2', 'one', 'raw', 'zero', 'passive'):
        mount = None if name == 'legacy2' else name != 'zero'
        opts = flags(mount, (13, 0, 1, 0) if name == 'passive' else None, False)
        if name == 'raw':
            opts.append('--raw-navigation')
        yield name, 'daily_round', 6, 18., opts
    for name, (seed, *bend) in RUNS.items():
        yield 'edge-'+name, 'daily_round', seed, 18., flags(True, bend, True)
    if extended:
        for name, (mission, seed, end, *bend) in LONG.items():
            yield 'long/'+name, mission, seed, end, flags(True, bend, True)


def commands(directory, extended):
    for name, mission, seed, end, opts in matrix(extended):
        path = directory / (name+'.npz')
        yield path, ['together.py', mission, str(path), '--full', '--filter',
                     '--seed', str(seed), '--until', str(end), *opts]
    for name, opts in [('one', []), ('zero', ['--mount-deg=0,0,0']), ('passive', ['--bend=13,0,1,0'])]:
        path = directory / ('paired-'+name+'.json')
        yield path, ['paired_sweeps.py', str(path), '--check', str(directory/(name+'.npz')), *opts]
    path = directory/'measures.json'
    yield path, ['audit_sweeps.py', str(directory), '--out', str(path)] + (['--extended'] if extended else [])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--original', type=Path, help='archived original.npz from the reference run')
    parser.add_argument('--extended', action='store_true')
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args()
    base = Path(__file__).resolve().parent
    target = args.folder.resolve()
    if not args.list:
        if not args.original or not args.original.is_file():
            parser.error('specify --original for the pre-change comparison')
        target.mkdir(parents=True, exist_ok=False)
        shutil.copyfile(args.original, target/'original.npz')
    environment = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1',
                       NUMBA_NUM_THREADS='1', PYTHONHASHSEED='0', PYTHONDONTWRITEBYTECODE='1')
    for path, cmd in commands(target, args.extended):
        print(' '.join(cmd), flush=True)
        if not args.list:
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.with_suffix('.log').open('xb') as f:
                subprocess.run([sys.executable, '-u', str(base/cmd[0]), *cmd[1:]], cwd=base.parent,
                               check=True, env=environment, stdout=f, stderr=subprocess.STDOUT)


if __name__ == '__main__':
    main()
