"""Frame check driven by the simultaneous cold contact fields, SI forces, mm geometry.

The wheel model places the axial rim reactions at R_EDGE. The metal model
uses the centre of each radial strip. Test that mapping and the equal and
opposite wrench at the actual station. This second check holds the station
forces fixed. It is not a new wheel contact calculation.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np

import calc_drop as D
import calc_room as B
import calc_ring as R


def radial(r, theta):
    return r * np.array([math.cos(theta), 0., math.sin(theta)])


def station_moments(stations):
    # The moment on the plate and the force on the wheel have opposite signs.
    return np.array([np.cross(radial(.5*(a+b)-B.R_EDGE, t), [0.,1.,0.])
                     for a,b,t,_ in stations])


def combinations(stations, row, balanced):
    n = np.asarray(row["N"], dtype=float)
    q = np.asarray(row["q"], dtype=float)
    if n.shape != (len(stations),) or q.shape != (5,) or not np.isfinite(np.r_[n,q]).all():
        raise ValueError("invalid contact field")
    if n.min() < -1e-6 or not math.isfinite(row["F"]) or abs(n.sum()-row["F"]) > 1e-7:
        raise ValueError("inconsistent unilateral contact")
    moment = np.array([q[3], 0., q[4]])
    if balanced:
        moment += n @ station_moments(stations)
    # calc_room stores N and N mm, calc_drop uses N and N m.
    values = np.r_[q[:3], moment*1e-3]
    return ({f"hub L{i}": value for i, value in enumerate(values)} |
            {f"station {i}": value for i, value in enumerate(n)})


def basis(frame, stations):
    X = frame.X
    for i, v in enumerate(np.eye(6)):
        patch = frame.seat['L']
        frame.add(f"hub L{i}", patch, D.spread(X[patch], np.ones(len(patch)),
                  v[:3], 1e3*v[3:], D.O['L']))
    plate = np.unique(frame.el["plate_L"])
    end = plate[(frame.r[plate] > R.R_PLATE - 18.) & (frame.r[plate] < R.R_PLATE+.5)
                & (X[plate,1] > 59.9)]
    for i, (a,b,t,_) in enumerate(stations):
        patch = end[np.abs((frame.a[end] - math.degrees(t) + 180.) % 360. - 180.) <= 6.]
        p = D.O["L"] + radial((a+b)/2, t)
        if len(patch) < 3:
            raise ValueError(f"station {i}: incomplete support")
        f = D.spread(X[patch], np.ones(len(patch)), np.array([0.,-1.,0.]), np.zeros(3), p)
        np.testing.assert_allclose(f.sum(0), [0.,-1.,0.], atol=1e-10)
        np.testing.assert_allclose(np.cross(X[patch]-p,f).sum(0), 0., atol=1e-8)
        frame.add(f"station {i}", patch, f)
    for k, contact in enumerate(D.pads()):
        frame.pad(k, *contact)
    assert len(frame.pads)==len(D.pads())


def export(file):
    """Produce the complete load panel for this checkout, no selected entries."""
    ring, cases = B.cold_cases(B.Frame().flex(B.STN), B.wheels())
    data = dict(st=ring.st, FIT=R.FIT, E=R.E_COLD, nodes=len(ring.X),
                mesh=hashlib.sha256(ring.X.tobytes()+ring.T.tobytes()).hexdigest(),
                loads=[dict(row, N=row['N'].tolist(), q=row['q'].tolist()) for row in cases])
    validate(data)
    Path(file).write_text(json.dumps(data, allow_nan=False))


def validate(data):
    expected = {(t, y, shell, m, h)
                for t in range(0, 360, 15) for y in (142.,155.,107.5,130.,190.)
                for shell in ("nominal", "softest shell")
                for m, h in ((B.I.M_ROBOT, B.C.DROP), (B.C.M_FULL, B.C.DROP_FULL))}
    actual = {(q["turn"], q["y"], q["shell"], q["M"], q["h"]) for q in data["loads"]}
    if (actual != expected or len(expected) != len(data["loads"])
            or data["FIT"] != R.FIT or data["E"] != R.E_COLD):
        raise ValueError("incomplete or inconsistent cold panel")
    for row in data["loads"]:
        combinations(data['st'], row, False)


def panel(inp):
    data = json.loads(Path(inp).read_text())
    # Ring.places clips each patch to the actual mesh and drops empty ones.
    # This is deliberately separate from the 93 *nominal* bins.
    ring = R.Ring(R.segments(), E=R.E_COLD).places(B.STN)
    if data['mesh'] != hashlib.sha256(ring.X.tobytes()+ring.T.tobytes()).hexdigest():
        raise ValueError("cold loads from another mesh")
    np.testing.assert_equal(data['st'], np.asarray(ring.st))
    del ring
    validate(data)
    start=time.monotonic()
    f = D.Frame()
    print("frame",len(f.X),len(f.el),flush=True)
    station = data['st']
    N = np.array([x['N']for x in data['loads']])
    print("maximum residual couple, N mm",np.linalg.norm(N @ station_moments(station),axis=1).max(),flush=True)
    basis(f, station)
    print("basis",len(f.key),len(f.pads),time.monotonic()-start,flush=True)
    f.solve()
    print("solved",f.U.shape,time.monotonic()-start,flush=True)
    report = D.Report(f)
    results = {}
    for paired in (False,True):
        code = "station" if paired else "wheel"
        cases = [(f"{i} {r['shell']} {r['turn']} deg y {r['y']} M {r['M']}",combinations(station,r,paired))
                 for i,r in enumerate(data['loads'])]
        before = report.bad
        W = report.judge(code, cases, D.NEED)
        report.screws(W, cases, D.NEED)
        report.axle(W, cases, D.NEED)
        report.feet(W, cases, D.NEED)
        report.tower(W, "mast and bays move at most")
        results[code] = dict(count=len(cases), failures=int(report.bad-before),
            factors={n:v for (k,n),v in report.top.items() if k==code})
        print(code,results[code],time.monotonic()-start, flush=True)
        Path('frame-results.json').write_text(json.dumps(results,indent=2,allow_nan=False))
    return int(bool(report.bad))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", type=Path, help="cold station vectors from this CAD")
    parser.add_argument("--export", action="store_true", help="compute vectors and stop before the frame solve")
    args = parser.parse_args()
    if args.export:
        export(args.file)
    else:
        raise SystemExit(panel(args.file))
