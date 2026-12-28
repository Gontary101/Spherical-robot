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
CROWD_PATCHES = {'mk3/demo/film/people.py': 'stride.patch',
                 'mk3/demo/film/film.json': 'crossing.patch'}


def inventory(paths, changes):
    manifest = ''.join(f'{v}  {k}\n' for k, v in {**paths, **changes}.items())
    return hashlib.sha256(manifest.encode()).hexdigest()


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
    gait = spec['gait']
    need(gait['scope'] == ['lane'] and gait['path'] == 'mk3/demo/film/people.py'
         and paths[gait['path']] == gait['original'], 'market change out of scope')
    need(sha(HERE / 'walk.patch') == gait['patch']
         and sha(HERE / 'lane.patch') == gait['program_patch'], 'market patches')
    need(inventory(paths, {gait['path']: gait['revised']}) == gait['inventory'], 'market inventory')
    deliver.check_crowd(spec)
    crowd = spec['crowd']
    need(crowd['revisions'].keys() == CROWD_PATCHES.keys(), 'crowd inputs')
    need(crowd['patches'] == {k: sha(HERE / k) for k in (*CROWD_PATCHES.values(), 'crowd.patch')},
         'crowd patches')
    need(inventory(paths, crowd['revisions']) == crowd['inventory'], 'crowd inventory')
    need(sha(HERE / 'people_words.patch') == spec['people_titles']['patch'], 'people title patch')
    people_words(spec)
    for key in ('paving', 'library'):
        need(sha(HERE / (key + '.patch')) == spec[key]['patch'], key + ' patch')
    return spec, paths


def patched(src, diff, expected):
    """Apply a zero-fuzz patch to a regular input. Never touch the staged files."""
    result = subprocess.run(
        ['patch', '-s', '--fuzz=0', '--batch', '-o', '-', str(src.resolve())],
        input=(HERE / diff).read_bytes(), capture_output=True, check=True,
    ).stdout
    need(hashlib.sha256(result).hexdigest() == expected, f'{diff} result')
    return result


def people_words(spec):
    return patched(HERE / 'words.py', 'people_words.patch', spec['scripts']['people_typography'])


def people_editor(spec, path):
    # The editor loads words.py from its own directory, before importing the scene.
    path.mkdir()
    editor = path / 'edit.py'
    shutil.copyfile(HERE / 'edit.py', editor)
    need(sha(editor) == spec['scripts']['editor'], 'people editor')
    (path / 'words.py').write_bytes(people_words(spec))
    return editor


def assembly_program(spec):
    return patched(HERE / 'reel.py', 'assembly.patch', spec['scripts']['assembly'])


def lane_program(spec):
    return patched(HERE / 'reel.py', 'lane.patch', spec['scripts']['lane'])


def crowd_program(spec):
    return patched(HERE / 'reel.py', 'crowd.patch', spec['scripts']['crowd'])


def paving_program(spec):
    return patched(HERE / 'reel.py', 'paving.patch', spec['scripts']['paving'])


def library_program(spec):
    return patched(HERE / 'reel.py', 'library.patch', spec['scripts']['library'])


def import_tree(root, stage, spec, paths, changes, patches):
    """Keep pass-specific imports private and share only the persistent output directory."""
    bodies = {key: patched(root / key, diff, changes[key]) for key, diff in patches.items()}
    stage.mkdir()
    for name in paths:
        target = stage / name
        target.parent.mkdir(parents=True, exist_ok=True)
        if name in bodies:
            target.write_bytes(bodies[name])
        else:
            target.symlink_to((root / name).resolve())
    check_inputs(stage, {**paths, **changes}, {}, spec)
    # edit.py reads and writes root/out directly, independently of FILM_OUT.
    (stage / 'out').symlink_to((root / 'out').resolve(), target_is_directory=True)
    return stage


def lane_tree(root, stage, spec, paths):
    """Build a private import tree for the four walkers on the market slope."""
    gait = spec['gait']
    key = gait['path']
    need(sha(root / key) == gait['original'], 'unexpected base gait')
    return import_tree(root, stage, spec, paths, {key: gait['revised']}, {key: 'walk.patch'})


def crowd_tree(root, stage, spec, paths):
    """Apply the crossing edit and pedestrian motion together, independently of lane."""
    for key in CROWD_PATCHES:
        need(sha(root / key) == paths[key], f'unexpected crowd input {key}')
    return import_tree(root, stage, spec, paths, spec['crowd']['revisions'], CROWD_PATCHES)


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
    env = environment(opts)
    with tempfile.TemporaryDirectory() as name:
        temp = Path(name)
        programs = {'picture': HERE / 'reel.py'}
        editors = {}
        if 'people' in shots and opts.mode in ('all', 'edit'):
            editors['people'] = people_editor(spec, temp / 'crossing_titles')
        for key, builder in [('assembly', assembly_program), ('lane', lane_program),
                             ('crowd', crowd_program), ('paving', paving_program),
                             ('library', library_program)]:
            programs[key] = temp / (key + '.py')
            programs[key].write_bytes(builder(spec))
        roots = {'picture': opts.root, 'assembly': opts.root}
        if 'lane' in shots:
            roots['lane'] = lane_tree(opts.root, temp / 'lane', spec, paths)
        if deliver.CROWD.intersection(shots):
            # The set-specific passes use the same walkers and camera definitions.
            tree = crowd_tree(opts.root, temp / 'crowd', spec, paths)
            roots.update(dict.fromkeys(('crowd', 'paving', 'library'), tree))
        print(f'Checked {len(paths)} inputs, {len(scenes)} stages and the selected passes.', flush=True)
        if opts.mode == 'check':
            return
        for shot in shots:
            key = deliver.pass_name(shot)
            root = roots[key]
            if opts.mode != 'edit':
                args = render_args(spec, root, shot, programs[key], opts.mode)
                subprocess.run([opts.python, '-B', '-u', *args], env=env, check=True)
            if opts.mode in ('all', 'edit'):
                meta = deliver.read(root / 'out/raw/cinema' / shot / 'meta.json')
                need(meta['pass_script'] == spec['scripts'][key], f'{shot} render pass')
                subprocess.run([opts.python, '-B', '-u', editors.get(shot, HERE / 'edit.py'),
                                '--root', root, shot], env=env, check=True)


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
