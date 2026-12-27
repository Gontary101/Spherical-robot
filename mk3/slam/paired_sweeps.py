"""Paired *extrinsic-only* height errors on one simulated stream.

Uses the estimator's inertial trajectory, its final orientation and the very
same noisy ranges for both projections. The reference differs solely by the
sensor mounting supplied to the simulator. No true pose or reference point
is passed to registration, the mapper or the planner. Accumulated errors
at these interfaces require other experiments.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from together import Together, exp3, play


def compare(sensor, packet, mount, bend):
    """Do the extra reduction after creation of the packet, without modifying it."""
    f = sensor.f
    eye = f.at + f.l
    x, stamps = (a[sensor.view] for a in sensor.returns)

    def project(R, mask=slice(None)):
        return f.sweep_motion.project(x[mask], stamps[mask], f.at, eye, R)

    raw = project(np.eye(3))
    calibrated = project(f.C)
    truth = project(mount)
    if bend is not None:
        change = stamps >= bend[0]
        if change.any():
            truth[change] = project(exp3(np.radians(bend[1:])) @ mount, change)
    issued = packet["lidar"]
    expected = calibrated if packet["mount_applied"] else raw
    if issued.shape != expected.shape or not np.allclose(issued, expected, rtol=0., atol=1e-11):
        raise AssertionError('paired comparison differs from the issued points')
    # The vertical is the estimated vertical at the timestamp of this packet.
    z = f.R[2, :]
    return np.column_stack((np.linalg.norm(x-eye, axis=1), stamps, (raw-truth) @ z, (calibrated-truth) @ z))


def describe(data):
    if not len(data):
        return None
    h = np.abs(data[:, 2:4]) * 1000.
    return dict(rays=len(data), raw_then_estimate_mm=dict(
        median=np.median(h, axis=0).tolist(), p95=np.percentile(h, 95., axis=0).tolist(),
        rms=np.sqrt(np.mean(h*h, axis=0)).tolist(), maximum=np.max(h, axis=0).tolist(),
        over_15_mm=(h > 15.).sum(axis=0).tolist()))


def run(seed, mount_deg, bend, until):
    P = play.Play('daily_round', True, seed)
    W = Together(P, True, seed, shared=True, mount=mount_deg, bend=bend)
    mount = exp3(np.radians(mount_deg))
    read = P.sim.sense
    rays, issued = [], []

    def inspect():
        p = read()
        if p['mount_applied']:
            paired = compare(W.S, p, mount, bend)
            rays.append(paired)
            issued.append([p['t'], len(paired)])
        return p

    P.sim.sense = inspect
    while P.sim.t < until - 1.e-6 and P.i < len(P.steps):
        P.run(min(P.sim.t + 10., until))
        if sum(not e["ok"] for e in P.done) >= 2:
            break
    if not rays:
        raise ValueError('no eligible scan')
    data = np.concatenate(rays)
    groups = {}
    masks = {'after_gate': np.ones(len(data), bool)}
    if bend:
        masks.update(before_bend=data[:, 1] < bend[0], after_bend=data[:, 1] >= bend[0])
    for key, keep in masks.items():
        local = data[:, 0] <= 3.
        groups[key] = dict(near=describe(data[keep & local]), far=describe(data[keep & ~local]))
    return dict(seed=seed, mount_deg=mount_deg, bend=bend, until=until, end=P.sim.t,
                first_applied=issued[0][0], applied_count=len(issued), total_issued=len(data),
                near_m=3., groups=groups), np.asarray(W.rows), np.asarray(W.S.stats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seed', type=int, default=6)
    parser.add_argument('--until', type=float, default=18.)
    parser.add_argument('--mount-deg', type=lambda x: list(map(float, x.split(','))), default=[.45, -.30, 0.])
    parser.add_argument('--bend', type=lambda x: list(map(float, x.split(','))))
    parser.add_argument('--check', type=Path, help='require identical rows and scan log to this passive shared run')
    args = parser.parse_args()
    report, rows, scans = run(args.seed, args.mount_deg, args.bend, args.until)
    if args.check is not None:
        with np.load(args.check, allow_pickle=False) as baseline:
            np.testing.assert_array_equal(rows, baseline['rows'])
            np.testing.assert_array_equal(scans, baseline['scans'])
        report['rechecked'] = args.check.name
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(report['groups']['after_gate']['near'])


if __name__ == '__main__':
    main()
