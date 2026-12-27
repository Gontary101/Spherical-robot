"""Export time-aligned poses and loads for the offline seven-step viewer."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import zlib

import numpy as np

from compare_inertias import GUIDED_MODEL, CAD_MODEL, TAKES, sha, verify, check
from prepare import activate

DT = .002
ACTORS = (('wheelL', 'wheelR'), ('tipF', 'tipFi'), ('tipR', 'tipRi'))
# Kinematics of the reference and the CAD inertia experiment are identical.
BODIES = ('base', 'armF', 'tipF', 'armR', 'tipR')
KEYS = ['x', 'z', 'pivot_front_x', 'pivot_front_z', 'tip_front_x', 'tip_front_z',
        'pivot_back_x', 'pivot_back_z', 'tip_back_x', 'tip_back_z', 'y',
        'roll_deg', 'vx', 'vz', 'up_wheels', 'up_front', 'up_back']


def trace(home, model, mj, robot):
    verify(home / 'work', model)
    meta = json.loads((home / 'support.json').read_text())
    source = home / 'take'
    check(sha(source / 'stairs.json') == meta['source']['stairs.json'] == TAKES[model], 'take')
    check(sha(source / 'raw.npz') == meta['source']['raw.npz'], 'forces')
    rec = json.loads((source / 'stairs.json').read_text())
    audit = json.loads((source / 'audit.json').read_text())
    check(not audit['issues'] and audit['source'] == meta['source'], 'audit')
    m, d = robot.m, robot.d
    ids = [m.body(name).id for name in BODIES]
    with np.load(source / 'raw.npz') as data:
        q, vel, contacts = data['qpos'], data['qvel'], data['contact']
        names = data['names'][contacts[:, 1].astype(int)]
        check(data['dt'] == DT and len(q) == audit['replay']['commands'], 'clock')
    check(set(names) <= set(sum(ACTORS, ())), 'active geoms')
    tracks = np.zeros((len(q), len(KEYS)))
    for i, qp in enumerate(q):
        d.qpos[:] = qp
        mj.mj_kinematics(m, d)
        tracks[i, :10] = d.xpos[ids][:, (0, 2)].ravel()
        mat = d.xmat[ids[0]].reshape((3, 3))
        tracks[i, 11] = np.degrees(np.arctan2(mat[2, 1], mat[2, 2]))
    tracks[:, 10] = q[:, 1]
    tracks[:, 12:14] = vel[:, [0, 2]]
    for j, pair in enumerate(ACTORS):
        rows = np.isin(names, pair)
        np.add.at(tracks[:, 14 + j], contacts[rows, 0].astype(int), contacts[rows, 12])
    # Recorded poses are at ~60 Hz, rounded to the closest 500 Hz tick.
    ticks = np.rint(np.asarray(rec['t']) / DT).astype(int)
    for j, name in enumerate(BODIES):
        pos = np.reshape(rec['bodies'][name], (-1, 7))[:, [0, 2]]
        err = np.abs(pos - tracks[ticks, j*2:j*2+2]).max()
        check(err < 5.01e-6, f'different {name} attachment ({err} m)')
    s, v = meta['final'], rec['info']['survey']
    check(np.isclose(tracks[round(s['release_s']/DT), 14], s['wheel_force_N']), 'handoff')
    check(np.isfinite(tracks).all(), 'non-finite sample')
    meta.update({
        'commands': len(tracks), 'energy': audit['energy_J'], 'mass': rec['info']['mass_kg'],
        'dt': DT, 'friction': rec['info']['friction'], 'rise': v['rise_m'], 'run': v['run_m'],
        'ground': v['origin_m'][2], 'tread_x': v['probes'][0][1], 'lane': v['origin_m'][1],
        'maxRoll': float(np.abs(tracks[:, 11]).max()), 'maxVy': float(np.abs(vel[:, 1]).max()),
    })
    return meta, tracks.astype('<f4')


def pack(x):
    return base64.b64encode(zlib.compress(x, 6)).decode('ascii')


def main(reference, trial, fine, output):
    import mujoco as mj
    activate(trial / 'work')
    import campus

    params = json.loads((trial / 'work/screen-33001.json').read_text())['params']
    robot = campus.robot(campus.geoms(), mu=params['mu'])
    a, left = trace(reference, GUIDED_MODEL, mj, robot)
    b, right = trace(trial, CAD_MODEL, mj, robot)
    detail = json.loads((fine / 'report.json').read_text())
    check(detail['model_sha256'] == CAD_MODEL and detail['raw_sha256'] == b['source']['raw.npz']
          and detail['trace_sha256'] == sha(fine / 'trace.npz'), 'refined sources')
    selected = detail['windows']
    with np.load(fine / 'trace.npz') as z:
        curves = {k: z[k][:, 2:5].astype('<f4') for k in z.files}
    for key, row in selected.items():
        for t in row['trials']:
            split = round(DT * 1000 / t['h_ms'])
            vals = curves[f'{key}_{split}']
            i, j = (round(v / DT) for v in row['seconds'])
            if split == 1:
                check(np.array_equal(vals, right[i:j, -3:]), 'native branch differs')
            t['series'] = pack(vals.tobytes())
    result = {'labels': KEYS, 'takes': [a, b], 'windows': selected,
              'data': [pack(x.tobytes()) for x in (left, right)]}
    payload = json.dumps(result, allow_nan=False, ensure_ascii=False, separators=(',', ':'))
    source = Path(__file__).with_name('observer.html').read_text()
    check(source.count('/*RECORDINGS*/') == 1, 'template')
    output.write_text(source.replace('/*RECORDINGS*/', payload))
    print(output, output.stat().st_size, hashlib.sha256(output.read_bytes()).hexdigest())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('reference', 'trial', 'fine', 'output'):
        parser.add_argument(key, type=Path)
    opt = parser.parse_args()
    main(*(path.resolve() for path in vars(opt).values()))
