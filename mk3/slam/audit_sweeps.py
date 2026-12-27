"""Recompute the timed-sweep ablations and trip decisions from numeric logs only.

This lightweight check uses NumPy. It never imports the simulation or controller.
Packet checks in paired_sweeps.py must be made while rerunning the acquisitions.
"""
import argparse
from hashlib import sha256
import json
import math
import re
from pathlib import Path

import numpy as np


FAULTS = {
    # scenario, seed, event time in seconds and change about body axes in degrees
    'watched': (6, 13., 0., 1., 0.), 'xneg': (5, 13., -1., 0., 0.),
    'yneg': (4, 13., 0., -1., 0.), 'yhalf': (5, 13., 0., .5, 0.),
    'oblique': (0, 13.05, .70710678, -.70710678, 0.),
    'diag2': (3, 14.025, -.53, .53, 0.), 'ylate': (1, 14.5, 0., -.5, 0.),
    'xsmall': (2, 13.03, -.35, 0., 0.), 'yaw': (2, 13., 0., 0., 1.)
}
RUNS = {f'nominal{i}': (i,) for i in range(7)} | FAULTS
LONG = {'passage': ('daily_round', 6, 125.), 'market': ('no_stairs', 1, 125.),
        'night': ('night_watch', 2, 125.), 'turn': ('daily_round', 6, 38., 4.7, 1., 0., 0.)}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def checksum(f):
    return sha256(f.read_bytes()).hexdigest()


def read(path):
    with np.load(path, allow_pickle=False) as data:
        info = json.loads(str(data['out']))
        arrays = {k: data[k] for k in data.files if k != 'out'}
    require(info['physics'] == 'full' and info['pose'] == 'filter', str(path))
    n = len(arrays['rows'])
    require(n > 0 and arrays['rows'].shape == (n, 15), 'bad pose record')
    np.testing.assert_allclose(arrays['rows'][:, 0], np.arange(n)/10., atol=1e-8, rtol=0.)
    require(np.isfinite(arrays['rows'][:, 3:]).all(), 'non-finite motion')
    if info.get('timed_sweep'):
        scans = arrays['scans']
        require(scans.shape == (n-1, 7) and np.isfinite(scans).all(), 'scan log')
        np.testing.assert_allclose(scans[:, 0], arrays['rows'][1:, 0], atol=1e-8, rtol=0.)
        require(np.logical_and(0 <= scans[:, 2], scans[:, 2] <= 6000).all() and
                np.logical_and(scans[:, 2] <= scans[:, 1], scans[:, 1] <= 20000).all()
                and np.isin(scans[:, 3], (0., 1.)).all()
                and (scans[:, 1:3] == np.floor(scans[:, 1:3])).all(), 'echo counts or application gate')
    return info, arrays


def same(x, y, keys):
    for k in keys:
        a, b = x[k], y[k]
        require(a.shape == b.shape and a.dtype == b.dtype and a.tobytes() == b.tobytes(), k+' differs')
    return sorted(keys)


def common(d, e):
    """Independent distance formula, testing both end points before the line."""
    def vec(xy):
        tilt = np.radians(xy)
        return tilt * np.sinc(np.linalg.norm(tilt)/math.pi)
    a, b = vec(d), vec(e)
    u = b - a
    if a @ u >= 0.:
        return np.linalg.norm(a)
    if b @ u <= 0.:
        return np.linalg.norm(b)
    return abs(a[0]*b[1] - a[1]*b[0])/np.linalg.norm(u)


def measure(path, mission, seed, duration, *bend):
    info, z = read(path)
    require(info['mission'] == mission and info['seed'] == seed and
            info['simulated_bend'] == (list(bend) or None) and
            info['simulated_mount_deg'] == [.45, -.30, 0.] and
            info['use_mount'] and info['watch_mast'] and info['edge_range_m'] == 3. and
            info['edge_budget_m'] == .015 and
            (info['seconds'] == duration or (info.get('finished') is True and 0 < info['seconds'] < duration
             and re.fullmatch(r'([1-9][0-9]*)/\1', info['steps']) is not None)), str(path)+' configuration')
    data, scans, h, v = (z[k] for k in ('rows', 'scans', 'height', 'innovations'))
    require(len(data) == round(info['seconds']*10.) and len(v) > 0 and h.shape == (len(v), 4)
            and v.shape[1] == 10 and np.isfinite(h).all() and np.isfinite(v).all(), 'short or invalid log')
    require(np.all(np.diff(v[:, 0]) > 0.) and np.isin(v[:, 2], [0., 1.]).all() and
            np.all((v[:, 5] > 0.) & (v[:, 6] >= v[:, 5])) and
            np.all((v[:, 7] >= 0.) & (v[:, 7] <= v[:, 8]+1e-6)), 'invalid innovation')
    np.testing.assert_allclose(v[:, 0]*10., np.rint(v[:, 0]*10.), atol=1e-8, rtol=0.)
    require(v[0, 0] > 0. and v[-1, 0] <= scans[-1, 0]+1e-8, 'innovation clock')
    i = np.rint(v[:, 0]*10.).astype(int)-1
    gate = v[:, 2] == 1
    require(not np.any(gate & (v[:, 1] < .30)), 'eligible at low overlap')
    resolved = gate & (3./v[:, 5] <= .015)
    pair = resolved & np.r_[False, resolved[:-1] & (np.diff(i) == 1)]
    delta = np.zeros(len(v))
    for j in np.flatnonzero(pair):
        delta[j] = 3.*common(v[j-1, 3:5], v[j, 3:5])
    np.testing.assert_allclose(h, np.column_stack((v[:, 0], resolved, pair, delta)), rtol=0., atol=1e-10)
    high = gate & (v[:, 7] >= -2.*math.log(1.e-4))
    trips = high | (delta >= .015)
    latch = np.maximum.accumulate(trips)
    np.testing.assert_array_equal(latch, v[:, 9])
    np.testing.assert_array_equal(gate[~latch], (scans[i, 3].astype(bool) & (v[:, 1] >= .30))[~latch])
    t = reason = latency = distance = path_length = end = None
    if latch.any():
        j = int(np.argmax(latch))
        t, reason = float(v[j, 0]), 'innovation' if high[j] else 'height'
        r = i[j]+1
        require(r+1 < len(data) and not scans[r-1:, 3].any(), 'alarm never observed or correction still active')
        # Commands are those active before processing each scan.
        require(not data[r+1:, 7:9].any(), 'nonzero command after alarm')
        xy = data[r:, 3:5]
        distance = float(np.linalg.norm(xy - xy[:1], axis=1).max())
        path_length = float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum())
        end = float(data[-1, 5])
        if bend:
            latency = round(1000.*(t - bend[0]), 5)
    require(t == info['tilt_alarm_s'] and reason == info['tilt_alarm_reason'], 'decision mismatch')
    applied = scans[:, 3] == 1
    located = np.isfinite(data[:, 1:3]).all(axis=1)
    errors = np.linalg.norm(data[located, 1:3]-data[located, 3:5], axis=1)
    return dict(sha256=checksum(path), mission=mission, seed=seed, seconds=info['seconds'],
                requested_limit_s=duration, change=list(bend) or None,
                alarm_s=t, cause=reason, delay_ms=latency, samples=len(scans), observations=len(v),
                eligible=int(gate.sum()), resolved_pairs=int(pair.sum()), eligible_chi2_max=float(v[gate, 7].max(initial=0.)),
                common_mm_max=float(delta.max()*1000.), first_calibrated_s=float(scans[applied, 0][0]) if applied.any() else None,
                excursion_after_m=distance, sampled_path_after_m=path_length, last_v_m_s=end,
                driven_m=info['driven'], achieved=info['steps'], falls=info['falls'], contacts=info['touches'],
                last_map_error_m=info['end_off'], located_rows=int(located.sum()),
                max_horizontal_error_m=float(errors.max()) if len(errors) else None,
                last_estimate_deg=scans[-1, 4:].tolist())


def evaluate(folder, extended=False):
    first, a = read(folder/'original.npz')
    last, b = read(folder/'legacy2.npz')
    for k in ('wall', 'filter_ms', 'map_ms'):
        first.pop(k)
        last.pop(k)
    require(first == last and a.keys() == b.keys(), 'historical results')
    legacy = same(a, b, a.keys())
    info, one = read(folder/'one.npz')
    _, nominal = read(folder/'edge-nominal6.npz')
    control = same(one, nominal, one.keys())
    raw, uncorrected = read(folder/'raw.npz')
    require(raw['simulated_mount_deg'] == info['simulated_mount_deg'] and not raw['use_mount']
            and not uncorrected['scans'][:, 3].any(), 'raw navigation control')
    paired = {}
    for name in ('one', 'zero', 'passive'):
        src = folder/f'paired-{name}.json'
        row = json.loads(src.read_text())
        desc, z = read(folder/f'{name}.npz')
        scans = z['scans'][z['scans'][:, 3] == 1.]
        require(row['rechecked'] == name+'.npz' and row['seed'] == desc['seed'] and
                row['bend'] == desc['simulated_bend'] and
                row['mount_deg'] == (desc['simulated_mount_deg'] or [0., 0., 0.]) and
                row['applied_count'] == len(scans) and row['total_issued'] == int(scans[:, 2].sum()) and
                abs(row['first_applied'] - scans[0, 0]) < 1.e-8 and row['near_m'] == 3., 'pair coverage')
        groups = row['groups']
        near, far = groups['after_gate']['near'], groups['after_gate']['far']
        require(near['rays'] + far['rays'] == row['total_issued'], 'paired echoes')
        if row['bend']:
            for k in ('near', 'far'):
                require(sum(groups[a][k]['rays'] for a in ('before_bend', 'after_bend')) ==
                        groups['after_gate'][k]['rays'], 'bend partition')
        paired[name] = dict(sha256=checksum(src), **row)
    short = {n: measure(folder/f'edge-{n}.npz', 'daily_round', spec[0], 18., *spec[1:])
             for n, spec in RUNS.items()}
    active = [r for n, r in short.items() if n in FAULTS and n not in ('xsmall', 'yaw')]
    alarms = [r for r in active if r['alarm_s'] is not None and r['delay_ms'] >= 0.]
    long = {n: measure(folder/'long'/f'{n}.npz', *cfg) for n, cfg in LONG.items()} if extended else {}
    return dict(legacy_unchanged=legacy, nominal_unchanged=control, near_static_controls=paired,
                return_count=int(one['scans'][:, 1].sum()), navigation_count=int(one['scans'][:, 2].sum()),
                short=short, extended=long, nominal_short_alarms=sum(
                    r['alarm_s'] is not None for n, r in short.items() if n not in FAULTS),
                post_gate_tilt_05_to_10_deg=dict(tests=len(active), detected=len(alarms),
                    max_excursion_m=max((v['excursion_after_m'] for v in alarms), default=None),
                    max_delay_ms=max((v['delay_ms'] for v in alarms), default=None)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--extended', action='store_true', help='also score four longer scenarios')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    report = evaluate(args.folder, args.extended)
    document = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.write_text(document+'\n')
        print(report['post_gate_tilt_05_to_10_deg'], 'nominal alarms', report['nominal_short_alarms'])
    else:
        print(document)
