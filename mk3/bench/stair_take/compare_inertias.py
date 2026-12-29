"""Reproduce the seventh-riser handoff with the b30959c CAD mass table.

This study reuses the captured guided surfaces and the 35B driver. It does
not edit an existing tree. Run the study once and retain the output folder.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
# Pin the source tree, independent of commit IDs and tags.
SNAPSHOT = '2c943b21f49bc28cfcfb552dac1d93bced410b3e'
CAD = '15f3c9d0ed51b064f0862a77fa128e7ed0118283b7b313ed6a4f5e91f3116a30'
GUIDED_MODEL = '976d8630e31e06911fccfe7f4522036804fa685550e297dc1772b928aa375459'
CAD_MODEL = 'a683341e212f987e529eb481706e756afd0b1c0e5a29be448ff77d30ae83febd'
REFERENCE = '4ed9cd3b2753835580164f82cadef38fa09c943f5fa74a424df7e7e44c55538f'
EXPERIMENT = '90bb025edbe0d6dfe95f26724066cdc2d41d2ec927922badbf39b5a863c3ddfd'
TAKES = {
    GUIDED_MODEL: 'a8b70ec92c77fd9a46a0db10f2b39e47eea7054cbaae3908e938641090172066',
    CAD_MODEL: '3fad4759ebc6690c004d316971f58ab9807d13200a8ae602db9cef521a1f49bf',
}
INPUTS = [
    'bench', 'sim', 'spec.py', 'autonomy/play.py', 'autonomy/tools/c6', 'stairs/next',
    'control', 'demo/campus.py', 'demo/record.py', 'demo/world/*.py', 'demo/world/*.json',
    'demo/world/setts.npz', 'demo/film/*.py', 'demo/film/*.json',
]


def check(value, why):
    if not value:
        raise ValueError(why)


def digest(body):
    return hashlib.sha256(body).hexdigest()


def sha(path):
    return digest(path.read_bytes())


def patched(text, body):
    check(digest(text.encode()) == GUIDED_MODEL, 'unknown base model')
    check(digest(body) == CAD, 'unknown CAD export')
    table = json.loads(body)
    robot = table.pop('robot')
    check(abs(sum(v['mass'] for v in table.values()) - robot['mass']) < 1e-10, 'mass balance')
    label = 'MASSES = "CAD b30959c 35.686142 kg, independent inertia sensitivity only"'
    change = label + '\nMASS = ' + json.dumps(table, indent=2, allow_nan=False)
    result = text[:text.index('MASSES =')] + change + text[text.index('\n}', text.index('MASS ='))+2:]
    check(digest(result.encode()) == CAD_MODEL, 'inertia replacement')
    return result


def verify(work, model):
    path = work / 'manifest.json'
    checksum = EXPERIMENT if model == CAD_MODEL else REFERENCE
    check(sha(path) == checksum, 'unexpected driver, model, scene or estimator')
    record = json.loads(path.read_text())
    check(record['sources']['mk3/sim/model.py'] == model, 'model differs')
    for key, h in record['sources'].items():
        if key.startswith('driver/'):
            check(sha(work / key) == h, key)
    return record


def compare(guided, cad):
    a, b = verify(guided, GUIDED_MODEL), verify(cad, CAD_MODEL)
    a['sources']['mk3/sim/model.py'] = CAD_MODEL
    check(a == b, 'other changes in the sensitivity trial')


def stage(dest, masses):
    body = masses.read_bytes() if masses else None
    if masses:
        check(digest(body) == CAD, 'use the CAD export from b30959c')
    dest.mkdir(parents=True, exist_ok=False)
    files = ['mk3/' + p for p in INPUTS]
    # Extract a trusted, fixed Git tree. No working copy or existing take is modified.
    with tempfile.TemporaryFile() as temp:
        subprocess.run(['git', '-C', REPO, 'archive', SNAPSHOT, *files], stdout=temp, check=True)
        temp.seek(0)
        subprocess.run(['tar', 'xf', '-'], cwd=dest, stdin=temp, check=True)
    spec = dest / 'mk3/sim/model.py'
    check(sha(spec) == GUIDED_MODEL, 'base model')
    if masses:
        spec.write_text(patched(spec.read_text(), body))
        (dest / 'mass_properties.json').write_bytes(body)
    shutil.copyfile(HERE / 'refine.py', dest / 'mk3/bench/stair_take/refine.py')


def simulate(dest, masses, stage_only):
    stage(dest, masses)
    if stage_only:
        return
    model = CAD_MODEL if masses else GUIDED_MODEL
    env = dict(os.environ, NUMBA_CACHE_DIR=str(dest / 'cache'),
               NUMBA_NUM_THREADS='1', MKL_NUM_THREADS='1', OMP_NUM_THREADS='1',
               OPENBLAS_NUM_THREADS='1', PYTHONHASHSEED='0')
    env.pop('PYTHONPATH', None)

    def invoke(log, *args):
        with (dest / log).open('x') as out:
            subprocess.run([sys.executable, '-B', '-u', *args], cwd=dest,
                           env=env, stdout=out, check=True)

    travel = Path('mk3/bench/stair_crest/travel')
    take = Path('mk3/bench/stair_take')
    invoke('driver.log', travel / 'build_travel.py', 'rev35', '--revision', '35')
    invoke('prepare.log', take / 'prepare.py', 'work', '33001',
           '--ctl', 'rev35/ctl.py', '--ctlb', 'rev35/ctlb.py', '--mem', '114')
    verify(dest / 'work', model)
    invoke('capture.log', take / 'capture.py', 'work', '33001', 'take')
    invoke('audit.log', take / 'audit.py', 'work', 'take')
    check(not json.loads((dest/'take/audit.json').read_text())['issues'], 'audit failed')
    invoke('support.json', travel / 'take_support.py', 'work', 'take')
    if masses:
        invoke('refine.log', take / 'refine.py', '.', 'fine')
    print('model', model, 'take', sha(dest / 'take/stairs.json'))
    check(sha(dest / 'take/stairs.json') == TAKES[model], 'take differs from reference')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dest', type=Path)
    parser.add_argument('--masses', type=Path, help='b30959c mass_properties.json, else film reference')
    parser.add_argument('--stage-only', action='store_true')
    args = parser.parse_args()
    simulate(args.dest.resolve(), args.masses, args.stage_only)
