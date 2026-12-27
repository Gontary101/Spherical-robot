"""Stage or resume the simulation film in an isolated tree. See README.md."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import deliver

HERE = Path(__file__).resolve().parent
need, sha = deliver.need, deliver.sha


def contract():
    spec = deliver.read(HERE / 'edition.json')
    paths = {}
    for line in (HERE / 'inputs.sha256').read_text().splitlines():
        digest, k = line.split('  ', 1)
        need(k not in paths and not Path(k).is_absolute() and '..' not in Path(k).parts,
             f'unsafe or duplicate entry {k}')
        paths[k] = digest
    need(list(spec['shots']) == list(deliver.LENGTHS), 'different edit')
    need(len(spec['takes']) == 14, 'missing take')
    for key, path in (('picture', 'reel.py'), ('editor', 'edit.py'), ('typography', 'words.py')):
        need(sha(HERE / path) == spec['scripts'][key], path)
    for k, v in spec['sources'].items():
        need(paths['robot/' + k] == v, k)
    for k, v in spec['assets'].items():
        need(paths['mk3/demo/film/assets/' + k] == v, k)
    for k, v in spec['takes'].items():
        need(paths[f'mk3/demo/rec/{k}.json'] == v, k)
    for k, v in spec['assembly'].items():
        if k == 'film.json':
            need(sha(HERE / 'plan.json') == v, 'selected edit')
        else:
            need([h for p, h in paths.items() if Path(p).name == k] == [v], k)
    for key, k in [('camera_guide', 'guide.json'), ('raw', 'mk3/demo/film/film.json'),
                   ('bench', 'mk3/demo/film/tools/film_robot.json')]:
        need(paths[k] == spec['models'][key], k)
    return spec, paths


def assembly_program(spec):
    result = subprocess.run(
        ['patch', '-s', '--fuzz=0', '--batch', '-o', '-', str(HERE / 'reel.py')],
        input=(HERE / 'assembly.patch').read_bytes(), capture_output=True, check=True,
    ).stdout
    need(hashlib.sha256(result).hexdigest() == spec['scripts']['assembly'], 'assembly pass')
    return result


def source_for(opts, name):
    key = Path(name)
    if name == 'guide.json':
        return HERE / name
    if key.parts[0] == 'robot':
        return opts.robot / key.name
    if key.parts[:3] == ('mk3', 'demo', 'rec'):
        return opts.takes / key.name
    if key.parts[:4] == ('mk3', 'demo', 'film', 'assets'):
        return opts.assets / key.name
    return opts.checkout / key


def stage(opts, paths):
    """Treat all source files as data until the complete tree is checked."""
    root = opts.root
    need(not root.exists(), f'{root} already exists')
    root.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root.parent, prefix='film-') as name:
        work = Path(name) / 'stage'
        for key, expected in paths.items():
            src = source_for(opts, key)
            dst = work / key
            dst.parent.mkdir(parents=True, exist_ok=True)
            need(src.is_file() and sha(src) == expected, str(src))
            if opts.link:
                dst.symlink_to(src.resolve())
            else:
                shutil.copyfile(src, dst)
        (work / 'out').mkdir()
        work.rename(root)


def environment(opts):
    env = os.environ.copy()
    # Do not inherit a preview world, old take, different lens file or proxy.
    for name in ('FILM', 'LIGHT', 'SCENE', 'REC', 'PYTHONPATH', 'PYTHONHOME', 'ROBOT_OF'):
        env.pop(name, None)
    root = opts.root
    env.update(ROBOT=str(root / 'robot'), SEQ=str(root / 'robot/sequence.json'),
               CAMPUS=str(opts.campus), WORKSHOP=str(opts.studio), FILM_OUT=str(root / 'out'),
               BPY=str(opts.python), FPY=str(opts.python), FILM_DEVICE=opts.device,
               FILM_STATS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1',
               OMP_NUM_THREADS='1', PYTHONHASHSEED='0', PYTHONDONTWRITEBYTECODE='1')
    return env


def check_inputs(root, paths, worlds, spec):
    for k, h in paths.items():
        p = root / k
        need(p.is_file() and sha(p) == h, f'changed or absent input {p}')
    for name, p in worlds.items():
        rec = spec['worlds'][name]
        need(p.is_file() and p.stat().st_size == rec['bytes'] and sha(p) == rec['sha256'],
             f'world file {p}')


def render_args(spec, root, shot, program, mode):
    settings = spec['shots'][shot]
    args = [program, shot, '--root', root]
    for name in ('width', 'samples', 'noise', 'minimum', 'threads'):
        args.extend(['--' + name, str(settings[name])])
    if settings['track']:
        args.append('--track')
    if mode == 'test':
        args.extend(['--output', 'preflight', '--test'])
    return args


def run(opts, spec, paths):
    shots = opts.shots or list(spec['shots'])
    need(len(set(shots)) == len(shots) and set(shots) <= set(spec['shots']), 'unknown or repeated shot')
    scenes = {spec['shots'][s]['scene'] for s in shots}
    check_inputs(opts.root, paths, {s: getattr(opts, s) for s in scenes}, spec)
    program = assembly_program(spec)
    print(f'Checked {len(paths)} inputs, {len(scenes)} stages and the assembly pass.', flush=True)
    if opts.mode == 'check':
        return
    env = environment(opts)
    with tempfile.TemporaryDirectory() as name:
        assembly = Path(name) / 'assembly.py'
        assembly.write_bytes(program)
        for shot in shots:
            if opts.mode != 'edit':
                path = assembly if shot == 'r_assembly' else HERE / 'reel.py'
                args = render_args(spec, opts.root, shot, path, opts.mode)
                subprocess.run([opts.python, '-B', '-u', *args], env=env, check=True)
            if opts.mode in ('all', 'edit'):
                subprocess.run([opts.python, '-B', '-u', HERE / 'edit.py',
                                '--root', opts.root, shot], env=env, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['stage', 'check', 'test', 'render', 'edit', 'all'])
    parser.add_argument('root', type=Path)
    parser.add_argument('shots', nargs='*', help='default all 22 in order')
    parser.add_argument('--checkout', type=Path, default=HERE.parents[4])
    parser.add_argument('--takes', type=Path)
    parser.add_argument('--robot', type=Path)
    parser.add_argument('--assets', type=Path)
    parser.add_argument('--link', action='store_true', help='use local read-only sources in place')
    parser.add_argument('--campus', type=Path, default=Path('campus.blend'))
    parser.add_argument('--studio', type=Path, default=Path('workshop.blend'))
    parser.add_argument('--python', type=Path, default=Path(sys.executable), help='bpy 5.0.1 Python')
    parser.add_argument('--device', choices=['CPU', 'GPU'], default='GPU')
    opts = parser.parse_args()
    for arg in ('checkout', 'root', 'campus', 'studio'):
        setattr(opts, arg, getattr(opts, arg).resolve())
    # Keep the virtualenv executable path even if it is itself a symlink.
    opts.python = opts.python.absolute()
    spec, paths = contract()
    if opts.mode == 'stage':
        need(not opts.shots and opts.robot and opts.takes, 'stage requires --robot and --takes')
        opts.assets = opts.assets or opts.checkout / 'mk3/demo/film/assets'
        stage(opts, paths)
        print(f'Staged {len(paths)} files under {opts.root}')
    else:
        run(opts, spec, paths)


if __name__ == '__main__':
    main()
