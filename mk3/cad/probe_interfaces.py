"""Diagnose three reported wheel contacts. Does not change the acceptance tests.

--baseline DIR uses archived f92753b forces for the two hot cases that
have printed matching hub loads. This omits the hub seat and frame motion.
--coupled solves three nominal cases and traces the actual wheel sample.
Allow about 40 GB for the frame. Unrounded point distances remain unsigned.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial import cKDTree

import body as B
import calc_room as C


def static():
    limit = math.degrees(math.asin(B.S.BELLY_Z/B.R_PLATE))
    print(f"At r={B.R_PLATE} the plate ends at {limit:.5f} deg, "
          f"the -48 deg bin centre lies at z={B.R_PLATE*math.sin(math.radians(-48)):.3f}.")
    return limit


def archived(H, data, turn, y, force):
    """Infer P from the axial component of the logged frame load in stop().
    The y component is −Fa + sum(N), reported to the nearest newton.
    """
    case, = (r for r in data["cases"] if r["turn"] == turn and r["y"] == y
             and r["M"] == 35.7 and r["shell"] == "nominal")
    N = np.asarray(case["N"])
    ph = np.asarray(data["stations"])[:, 2]
    F = C.C.normal(y)
    P = (force + N.sum()) / -F[1]
    pc = math.radians(turn) - math.pi / 2
    o = H.load(y, tuple(1500 * f for f in F), 0.)
    c = C.Case(H, y, F, 0., P, o=dict(o, U=H.m.U.copy(), pk=H.m.pk.copy()))
    c.bend(o["rim"] * (P/1500), False)  # shell and ring only, no strap samples
    up = -C.e_(pc)
    w = (c.Fr*y - c.rc*c.Fa - c.Fr*C.yb[0])*up - C.R_EDGE*sum(k*C.e_(t) for k, t in zip(N, ph))
    L = C.lean(SimpleNamespace(H=np.zeros((6, 1))), c.Fr*up, w, np.zeros(1))
    print(f"Approximate P {P:.2f} +/- {.5/-F[1]:.2f} N, no seat movement")
    return dict(case, H=H, pc=pc, c=c, L=L, ph=ph, N=N)


def samples(r, angle, X):
    nodes = r["H"].tree.query(X)[1]
    return X + C.Landed(r).moved(math.radians(angle), nodes, np.zeros(len(X), int), X)


def landmarks(r, angle):
    pts = np.array([[C.W.RI, C.W.Y_S0], [C.W.R_E, C.W.Y_E],
                    [C.W.R_E+.5, C.S.WHEEL_IN]], float)
    result = samples(r, angle, pts)
    print(f"pitch {r['turn']:.1f} deg, body {angle:.5f} deg")
    for label, src, dst in zip(["PA11", "metal", "strip"], pts, result):
        print(f"  {label} {src} -> {dst.round(4)}")


def displacements(pl, r, angle, radii):
    """Reproduce landed_room's plate and web assumptions. Report clamping."""
    a = np.array([s[2] for s in pl.st])
    t = math.radians(angle if angle > -90 else angle+360)
    groups = [np.array(sorted(np.flatnonzero((pl.rr >= p) & (pl.rr < q)), key=lambda i: a[i]))
              for p, q in ((250, 262), (262, 275), (275, 290))]
    if any(t < a[i[0]] or t > a[i[-1]] for i in groups):
        print("  WARNING angle lies beyond the active stations, motion held at nearest end")
    radii_row = [pl.rr[i].mean() for i in groups]
    def field(key):
        return np.array([np.interp(t, a[i], np.maximum(r[key][i], 0)) for i in groups])
    m = field("metal")
    plate = np.interp(radii, [150, *radii_row], [0, *m])
    web = plate + np.interp(radii, [C.calc_ring.R_ROOT, *radii_row], [0, *(field("bend")-m)])
    return plate, web


def nearest(label, points, X, moved, names):
    dist, j = cKDTree(moved).query(points)
    i = dist.argmin()
    k = j[i]
    print(f"  {label} raw {dist[i]:.5f} mm, corrected {math.sqrt(max(0., dist[i]**2-.16)):.5f}, "
          f"target {points[i].round(4)}, source {names[k]} {X[k].round(4)} -> {moved[k].round(4)}")


def trace(pl, r, angle, target, sol, wheel_names):
    labels, S, X, K, soft = sol
    A = (np.round(S[:, 1]/3)*3 + 180) % 360 - 180
    q = S[(A == angle) & (S[:, 0] == labels.index(target)), 2:4]
    nodes = r["H"].tree.query(X[:, :2])[1]
    moved = X[:, :2] + C.Landed(r).moved(math.radians(angle), nodes, K, X[:, :2])
    if not len(q) or not np.isfinite(moved).all():
        raise ValueError("missing samples or invalid displacement")
    plate, web = displacements(pl, r, angle, q[:, 0])
    if target.startswith("plate_"):
        nearest(target, q - np.c_[0*plate, plate], X[~soft, :2], moved[~soft], wheel_names[~soft])
        return
    nearest("stationary "+target, q, X[:, :2], moved, wheel_names)
    # Sensitivity only, wire movement does not remove any rubber obstacle.
    support = np.array([246.2, 249.5, 272., 282.95])
    p, w = displacements(pl, r, angle, support)
    d = np.r_[p[0], w[1:]]
    drift = np.where(q[:, 0] < support[0], plate, np.interp(q[:, 0], support, d))
    nearest("chord between clips", q - np.c_[0*drift, drift], X[:, :2], moved, wheel_names)
    nearest("following web", q - np.c_[0*web, web], X[:, :2], moved, wheel_names)
    length = np.hypot(np.diff(support), np.diff(d))
    print("  extra chord length mm per span assuming no slip and fixed radii",
          (length-np.diff(support)).round(5))


def plate_nodes(pl, r):
    """Use actual FE node radii and angles with radial AND axial motion.
    Compare with the local PA11 inner corner. Not a signed surface check.
    """
    X, U = pl.edge_nodes
    if not X.size:
        raise ValueError("no plate nodes")
    M = X + U @ r["q"]
    hot = []
    for x, m in zip(X, M):
        angle = math.degrees(math.atan2(m[2], m[0]))
        v = np.array([math.hypot(m[0], m[2]), m[1]])
        corner = samples(r, angle, np.array([[C.W.RI, C.W.Y_S0]]))[0]
        hot.append((float(np.linalg.norm(v-corner)), angle, x.tolist(), v.tolist(), corner.tolist()))
    print("  nearest left plate node to PA11 corner, raw mm, angle, reference xyz, loaded ry, PA11 ry", min(hot))


def run(directory, pl=None):
    limit = static()
    if directory:
        for f, h in {"torus-loads.json": "0f4131cbf639812b6b77c7c686788cb1787623f72b550cf426c567d28ec3f667",
                     "torus-contact.log": "ec8b81a6057eeb0df4039403f4fde108a6e079657cf887e6b6b47c744768902a"}.items():
            if hashlib.sha256((directory/f).read_bytes()).hexdigest() != h:
                raise ValueError(f"{f} differs from f92753b")
        data = json.loads((directory / "torus-loads.json").read_text())
        H, = C.wheels(nominal_only=True)
        a = archived(H, data, 45, 155, 6270)
        for t in (-48, limit, -46.5):
            landmarks(a, t)
        landmarks(archived(H, data, 30, 155, 6282), -24)
        print("Right lead skipped. The printed frame force at 255 deg is for a different load case.")
        return
    import calc_body
    if pl is None:
        pl = C.Frame().flex(C.STN, capture_edge=True)
    labels = []
    sol = C.solids(list(calc_body.built(("wheel", "arm", "body"))[0].values()), wheel_names=labels)
    labels = np.array(labels)
    H, = C.wheels(nominal_only=True)
    H.G = C.rim(H, pl)
    for turn, y, angle, target in [(45, 155, -48, "plate_L"), (30, 155, -24, "led_lead_L"),
                                   (255, 142, -162, "led_lead_R")]:
        o = H.load(y, tuple(1500*f for f in C.C.normal(y)), 0.)
        r = C.stop(H, pl, y, C.I.M_ROBOT, C.C.DROP, math.radians(turn),
                   dict(o, U=H.m.U.copy(), pk=H.m.pk.copy()))
        r["c"].bend(r["ways"])
        landmarks(r, angle)
        trace(pl, r, angle, target, sol, labels)
        if target == "plate_L":
            plate_nodes(pl, r)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--baseline", type=Path)
    mode.add_argument("--coupled", action="store_true")
    run(parser.parse_args().baseline)
