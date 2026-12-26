"""
Moving clearance: proof, not sampling, that nothing comes closer than NEED = 1 mm to anything it moves against.

    python mk3/cad/sweep.py [module ...]        # default: every module that exists; exits non-zero on a violation; mk3/out/clearance.json

 1. each arm with its tip against every stationary part (bodies base, mast: LiDAR down) and against the wheels, over the whole
    travel including the over-travel into the rubber stops
 2. arm against arm along the unfolding path, with a tracking error of +-BAND deg on each arm; and which joint positions need no rule:
    with the rear arm stowed the front one may go anywhere below its lead, and both may go anywhere below SAFE_DEG
 3. the turning wheels against everything stationary (turned parts that share a bearing: table FIT)
 4. the mast over its stroke against the body, and against both arms anywhere below SAFE_DEG

Method: at the middle of an interval the distance d between the two surfaces is computed; no point of the moving part goes further than
rho * half width inside the interval (rho: its largest distance from the pivot; 1 for a slide), so d - rho * h is a lower bound for all of it.
Intervals (boxes for two motions) are split until that bound is at least NEED everywhere. Pairs whose (radius about the axis, y)
regions are already apart need no angles. Every distance given here is a lower bound: the measured errors of both triangulated surfaces (tri.py)
are already subtracted from it, and printed beside it. What turns freely (tip wheels,
robot wheels) is replaced by its envelope of revolution, so its own angle does not matter. The mast must be down while an arm passes above it.
"""
import json
import re
import sys
import time

import fcl
import numpy as np

import arm as A
import iface as I
from assemble import MODULES, build
from base import *
from checks import allowed
from sequence import bvh
from stamp import commit
from tri import surface, tri

NEED, TOL = 1.0, 0.03                                   # TOL: what the triangulation aims at; the error it really has is measured and subtracted
CLEAR = 3.0                                              # pairs further apart than this are not listed
OVER = {1: 0.35, -1: 1.3}                               # deg into the rubber at 120 N m: calc_arm.py gives 0.1 and 1.0; the rest is the structure (the tube bends 1.3 mm above its rest)
LEAD, BAND, SAFE_DEG = 32.0, 2.0, 90.0
DEG = math.pi / 180
STAND = {1: -math.degrees(math.asin((S.R - S.TIP_R) / S.ARM_L)), -1: -math.degrees(math.asin((S.R - A.OMNI["R"]) / S.ARM_L))}       # tips on level ground
LO, HI = A.STOP_Q[-1] - OVER[-1], A.STOP_Q[1] + OVER[1]


def unfold(u, end=(STAND[1], STAND[-1])):
    """(front, rear) arm angles, deg, for u = 0 (stowed) ... 1. The front arm leads by LEAD: alone at first, then both at the same speed; the rear one ends
    alone. Fold with unfold(1 - u)."""
    n = (S.STOW_DEG - min(end)) + LEAD
    s = max(0.0, min(1.0, u)) * n
    return max(end[0], S.STOW_DEG - s), max(end[1], S.STOW_DEG - max(0.0, s - LEAD))


# ------------------------------------------------------------------------------------------------ surfaces
def rings(V_, F, c, dy=0.5, solid_core=False):
    """Envelope of revolution about the axis parallel to y through c: closed rings, stacked in y, that contain the surface."""
    r = np.hypot(V_[:, 0] - c[0], V_[:, 2] - c[2])
    k0 = np.floor(V_[:, 1][F].min(1) / dy + 1e-3).astype(int)
    k1 = np.maximum(k0, np.floor(V_[:, 1][F].max(1) / dy - 1e-3).astype(int))
    r0, r1 = tri_rmin(V_, F, c), r[F].max(1)
    o = np.argsort(r0)
    k0, k1, r0, r1 = k0[o], k1[o], r0[o], r1[o]
    R, last = [], []                                                          # [y0, y1, r0, r1]
    for k in range(k0.min(), k1.max() + 1):
        m = (k0 <= k) & (k1 >= k)
        lo, top = r0[m], np.maximum.accumulate(r1[m])
        if not len(lo):
            continue
        cut = np.nonzero(lo[1:] > top[:-1] + 2.0)[0] + 1 if not solid_core else np.array([], int)      # gaps between rings
        now = []
        for a, b in zip(np.r_[0, cut], np.r_[cut, len(lo)]):
            u, v = 0.05 if solid_core else max(lo[a], 0.05), top[b - 1]
            q = next((q for q in last if q[1] == k and abs(q[2] - u) < 0.05 and abs(q[3] - v) < 0.05), None)      # the same ring goes on
            if q:
                q[1], q[2], q[3] = k + 1, min(q[2], u), max(q[3], v)
            else:
                q = [k, k + 1, u, v]
                R.append(q)
            now.append(q)
        last = now
    vs, fs, n = [], [], 0
    for y0, y1, lo, hi in R:
        N = 96 if hi < 60 else 180
        t = np.arange(N) * 2 * math.pi / N
        hi /= math.cos(math.pi / N)                                           # the polygon encloses the circle
        vs.append(np.concatenate([np.stack([c[0] + q * np.cos(t), np.full(N, y * dy), c[2] + q * np.sin(t)], 1) for q, y in ((lo, y0), (hi, y0), (hi, y1), (lo, y1))]))
        i = np.arange(N)
        j = (i + 1) % N
        for e in range(4):
            a, b = e * N + n, ((e + 1) % 4) * N + n
            fs += [np.stack([a + i, a + j, b + j], 1), np.stack([a + i, b + j, b + i], 1)]
        n += 4 * N
    return np.concatenate(vs), np.concatenate(fs)


def merged(ms):
    n = np.cumsum([0] + [len(m[0]) for m in ms])
    return np.concatenate([m[0] for m in ms]), np.concatenate([m[1] + i for m, i in zip(ms, n)]), max(m[2] for m in ms)


def tri_rmin(V_, F, c):
    """Smallest distance of each triangle from the axis (x-z projection)."""
    P = V_[:, [0, 2]] - np.array([c[0], c[2]])
    T = P[F]
    d = np.full(len(F), np.inf)
    s = []
    for k in range(3):
        a, b = T[:, k], T[:, (k + 1) % 3]
        ab = b - a
        t = np.clip(-(a * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
        d = np.minimum(d, np.hypot(*(a + ab * t[:, None]).T))
        s.append(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
    s = np.array(s)
    inside = ((s > 1e-9).all(0)) | ((s < -1e-9).all(0))
    d[inside] = 0.0
    return d


ERR = {}                                                                      # name -> error of its triangles, for the report


class Body:
    """Surface of one part (or group), with its (r, y) region about a pivot."""
    def __init__(self, name, V_, F, err, *, shape=None):
        self.name = name
        self.shape = shape if err > TOL else None
        self.set_mesh(V_, F, err)
        ERR[name] = max(err, ERR.get(name, 0.0))

    def set_mesh(self, vertices, faces, error):
        tree = bvh(vertices, faces)
        self.y = (vertices[:, 1].min(), vertices[:, 1].max())
        self.V, self.F, self.err, self.m = vertices, faces, error, tree

    def region(self, c):
        """(y from, y to) of the surface for every mm of radius about the axis through c, its largest radius, its error."""
        r = np.hypot(self.V[:, 0] - c[0], self.V[:, 2] - c[2])
        a, b = np.floor(tri_rmin(self.V, self.F, c)).astype(int), np.floor(r[self.F].max(1)).astype(int)
        y0, y1 = self.V[:, 1][self.F].min(1), self.V[:, 1][self.F].max(1)
        lo, hi = np.full(b.max() + 1, np.inf), np.full(b.max() + 1, -np.inf)
        for k in range((b - a).max() + 1):
            m = a + k <= b
            np.minimum.at(lo, a[m] + k, y0[m])
            np.maximum.at(hi, a[m] + k, y1[m])
        i = np.nonzero(np.isfinite(lo))[0]
        return i, lo[i], hi[i], r.max() + self.err, self.err


def gap(p, q):
    """Lower bound of the distance between two bodies that turn about the same axis, whatever their angles."""
    dr = np.maximum(0, np.abs(p[0][:, None] - q[0][None]) - 1)
    dy = np.maximum(0, np.maximum(p[1][:, None] - q[2][None], q[1][None] - p[2][:, None]))
    return np.hypot(dr, dy).min() - p[4] - q[4]


def spin(side, q):
    """Placement of an arm (surface in the CAD pose, stowed) at angle q (deg)."""
    d = math.radians(q - S.STOW_DEG) * side
    c, s = math.cos(d), math.sin(d)
    p = np.array([side * S.PIVOT_X, 0, S.PIVOT_Z])
    Rm = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    return fcl.Transform(Rm, p - Rm @ p)


def dist(a, Ta, b, Tb=None):
    r = fcl.DistanceResult()
    d = fcl.distance(fcl.CollisionObject(a.m, Ta), fcl.CollisionObject(b.m, Tb or fcl.Transform()), fcl.DistanceRequest(), r)
    return max(d, 0.0) - a.err - b.err


# Pairs that one bearing or guide holds in line: they may run closer than NEED, but not closer than this (mm; None: sliding surfaces)
FIT = {("shaft", "snout"): 0.3, ("shaft", "drive"): 0.4, ("hub", "snout"): 0.4, ("bearing", "circlip"): 0.4,
       ("rod", "bushing"): None, ("rod", "guide_block"): 0.3, ("rack", "guide_block"): 0.4, ("rack", "bushing"): 0.4}
FREE = ("skate_", "omni_", "tip_end_screw")                         # turns on the tip axle


def refine(b):
    """Only for an unresolved pair. The original allowance stays valid until
    tri has independently checked a finer tessellation of the exact solid."""
    if b.shape is None:
        return
    v, f = tri(b.shape, TOL)
    # The stationary group can be a temporary concatenation of base + mast.
    # Retain this object in every group, also for the subsequent wheel test.
    b.set_mesh(v, f, TOL)
    b.shape = None
    ERR[b.name] = b.err


def bodies(mods):
    """-> arms {side: [Body]}, stationary parts, wheel parts as envelopes (those that reach |y| < 75, where the arms end), {side: [(name, V, F)] of the whole wheels},
    mast, links."""
    parts, joints, links = build(mods, verbose=False)
    rotor = {}                                                     # rings of bought parts that move with the other side: not an obstacle
    for sd in (1, -1):
        x, y = sd * S.PIVOT_X, sd * I.ARM_O
        rotor[f"arm_act_{A.TAG[sd]}"] = cyl(25.95, (x, y + sd * 15, 0), (x, y + sd * 40, 0))
        rotor["drive_L" if sd > 0 else "drive_R"] = cyl(25.95, (0, sd * (I.DRIVE_O + 15), 0), (0, sd * (I.DRIVE_O + 40), 0))
    for p in parts:
        if p.name.startswith("bearing") and p.body in ("wheelL", "wheelR"):                    # its inner ring stands still
            rotor[p.name] = cyl(28.25, (0, -300, 0), (0, 300, 0))
    shapes = {p.name: p.shape.cut(rotor[p.name]) if p.name in rotor else p.shape for p in parts}
    M = {k: surface(v, TOL) for k, v in shapes.items()}
    arm, base, near_w, wheel, mast = {1: [], -1: []}, [], [], {1: [], -1: []}, []
    for sd, t in A.TAG.items():
        c = A.pt(A.at(sd), (S.ARM_L, 0, 0)).toTuple()
        W = {"outer": [], "inner": []}
        for p in parts:
            if p.body in (f"arm{t}", f"tip{t}"):
                m = M[p.name]
                if p.name.startswith(FREE):
                    W["outer" if sd * m[0][:, 1].mean() > A.YM else "inner"].append(m)
                else:
                    arm[sd].append(Body(p.name, *m, shape=shapes[p.name]))
        arm[sd] += [Body(f"{k} tip wheel {t}", *rings(*merged(m)[:2], c, 0.125, solid_core=True), merged(m)[2]) for k, m in W.items() if m]
    for p in parts:
        V_, F, err = M[p.name]
        if p.body in ("base", "mast"):
            (mast if p.body == "mast" else base).append(Body(p.name, V_, F, err, shape=shapes[p.name]))
        elif p.body in ("wheelL", "wheelR"):
            wheel[1 if p.body == "wheelL" else -1].append((p.name, V_, F, err))
            F = F[np.abs(V_[:, 1][F]).min(1) < 75]
            if len(F):
                near_w.append(Body(p.name, *rings(V_, F, (0, 0, 0)), err))
    return arm, base, near_w, wheel, mast, allowed(joints, links) | {frozenset((j.name, m)) for j in joints for m in j.info["members"]}


def by_design(ok):
    """Pairs that touch on purpose: joints, declared links, the tube on its rubber stops, the detent balls behind their pins."""
    for t in "FR":
        for k in (0, 1):
            ok |= {frozenset((f"arm_{p}_{t}", f"arm_stop_cup_{t}{k}")) for p in ("tube", "hub", "tip")}       # hub, tip: their plugs, inside the tube
            ok |= {frozenset((f"arm_detent_plunger_{t}{k}", f"arm_detent_pin_{t}{m}")) for m in (0, 1)}
    return ok


# ------------------------------------------------------------------------------------------------ branch and bound
def minimum(f, box_, rho, budget=20000):
    """Distance f(*x) over a box of motions x (deg, mm); it changes by at most rho_i per unit of x_i.
    Proves f >= NEED -> (smallest value met, where, evaluations, True), or stops at a violation (or at the budget) -> (..., False)."""
    best, at_, n, st = 1e9, None, 0, [box_]
    while st:
        b = st.pop()
        q = [(l + h) / 2 for l, h in b]
        d = f(*q)
        n += 1
        if d < best:
            best, at_ = d, q
        if best < NEED or n > budget:
            return best, at_, n, False
        w = [r * (h - l) / 2 for r, (l, h) in zip(rho, b)]
        if d - sum(w) >= NEED:
            continue
        i = int(np.argmax(w))
        m = (b[i][0] + b[i][1]) / 2
        st += [b[:i] + [(b[i][0], m)] + b[i + 1:], b[:i] + [(m, b[i][1])] + b[i + 1:]]
    return best, at_, n, True


def against_body(arm, base, ok):
    """Resolve the complete sweep with measured per-part errors. An inconclusive
    bound warrants a second mesh only for solids involved in that bound.
    Repeat the *whole* search including the radial prune and angular slope
    with the new vertices, faces and error. Revolved envelopes are not solids
    that can be replaced by a single mesh of the original part.
    """
    rows, apart = _against_body(arm, base, ok)
    uncertain = {name for row in rows if not row[4] for name in row[1:3]}
    changed = False
    for group in (*arm.values(), base):
        for b in group:
            if b.name in uncertain and b.shape is not None:
                print(f"refining {b.name}: measured {b.err:.5f} mm, target {TOL} mm", flush=True)
                refine(b)
                changed = True
    if changed:
        return _against_body(arm, base, ok)
    return rows, apart


def _against_body(arm, base, ok):
    out, apart = [], [9e9, ""]
    for sd in (1, -1):
        c = (sd * S.PIVOT_X, 0, S.PIVOT_Z)
        R = {id(b): b.region(c) for b in base}
        for a in arm[sd]:
            ra = a.region(c)
            for b in base:
                if frozenset((a.name, b.name)) in ok:
                    continue
                g = gap(ra, R[id(b)])
                if g >= NEED:
                    apart = min(apart, [g, f"{a.name} / {b.name}"])
                    continue
                f = lambda q, a=a, b=b, sd=sd: dist(a, spin(sd, q), b)
                r = minimum(f, [(LO, HI)], [ra[3] * DEG])
                out.append((r[0], a.name, b.name, r[1], r[3], f, ra[3]))
    out.sort(key=lambda r: r[0])
    for k, r in enumerate(out[:8]):                                          # proven already; how close do the closest really come?
        if r[4]:
            q = min((r[3][0], *np.linspace(LO, HI, 120)), key=r[5])
            q = min(np.linspace(max(LO, q - 2), min(HI, q + 2), 41), key=r[5])
            out[k] = (min(r[0], r[5](q)), r[1], r[2], [q], True)
    return sorted(out, key=lambda r: r[0]), apart


def path(s, end):
    """The unfolding path over s = 0 ... LEAD + travel, deg: no arm turns faster than s."""
    return unfold(s / (S.STOW_DEG - min(end) + LEAD), end)


def near(a, other):
    """The part of a surface that lies within NEED of a range of y: the rest can not come that close to a body in this range."""
    y = a.V[:, 1][a.F]
    ys, margin = other.y, NEED + a.err + other.err
    F = a.F[(y.max(1) >= ys[0] - margin) & (y.min(1) <= ys[1] + margin)]
    return Body(a.name, a.V[np.unique(F)], np.searchsorted(np.unique(F), F), a.err) if len(F) else None


def arm_arm(arm, where, box_, slope):
    """`where` maps the parameters in box_ to the two arm angles; slope: |d angle / d parameter|, a row per arm. Each arm is three bodies: the
    two tip wheels and the rest."""
    out, G_ = [], {}
    for sd in (1, -1):
        rest = [a for a in arm[sd] if "tip wheel" not in a.name]
        G_[sd] = [Body(f"arm {A.TAG[sd]}", *merged([(a.V, a.F, a.err) for a in rest]))] + [a for a in arm[sd] if "tip wheel" in a.name]
    for a0 in G_[1]:
        for b0 in G_[-1]:
            a, b = near(a0, b0), near(b0, a0)
            if not a or not b:
                out.append((max(a0.y[0] - b0.y[1], b0.y[0] - a0.y[1]) - a0.err - b0.err, a0.name, b0.name, [], True))
                continue
            ra, rb = a.region((S.PIVOT_X, 0, 0))[3], b.region((-S.PIVOT_X, 0, 0))[3]
            d, at_, _, good = minimum(lambda *x: dist(a, spin(1, where(*x)[0]), b, spin(-1, where(*x)[1])), box_, [(ra * u + rb * v) * DEG for u, v in zip(*slope)])
            out.append((d, a.name, b.name, where(*at_), good))
    return sorted(out, key=lambda r: r[0])


def wheels(wheel, base, ok):
    """Whole wheels, as envelopes of revolution about the axle, against the stationary parts: one distance per pair settles every angle."""
    out, O = [], (0, 0, 0)
    R, names = [(b, b.region(O)) for b in base], {b.name for b in base}
    for sd in (1, -1):
        G_ = {}                                                    # equal parts around the axle sweep the same space: one envelope for all of them
        for q in wheel[sd]:
            mates = frozenset(next(iter(p - {q[0]})) for p in ok if q[0] in p and len(p) == 2) & names
            G_.setdefault((re.sub(r"\d+(?=_[LR]$)|(?<=_[LR])\d+", "*", q[0]), mates), []).append(q)
        for (name, mates), qs in G_.items():
            V_, F, err = merged([q[1:] for q in qs])
            w = Body(name, V_, F, err)
            rw = w.region(O)
            env = None
            for b, rb in R:
                if b.name in mates or rw[0][0] - rb[0][-1] > CLEAR or rb[0][0] - rw[0][-1] > CLEAR or w.y[0] - b.y[1] > CLEAR or b.y[0] - w.y[1] > CLEAR:
                    continue
                d = gap(rw, rb)
                if d < CLEAR:
                    env = env or Body(name, *rings(V_, F, O), err)
                    d = dist(env, fcl.Transform(), b)
                    if d < NEED:
                        d = dist(Body(name, *rings(V_, F, O, 0.05), err), fcl.Transform(), b)
                out.append((d, name, b.name, [], d >= NEED))
    return sorted(out, key=lambda r: r[0])


def fits(rows):
    """Takes the pairs of FIT out of a result -> (the rest, [(d, a, b, x, good, need)])."""
    rest, fit = [], []
    for r in rows:
        k = next((k for k in FIT if r[1].startswith(k[0]) and r[2].startswith(k[1])), None)
        if k is None or r[0] >= NEED:
            rest.append(r)
        else:
            fit.append((*r[:4], FIT[k] is None or r[0] >= FIT[k]))
    return rest, fit


def lift(h):
    return fcl.Transform(np.array([0.0, 0.0, h]))


def mast_body(mast, base, ok):
    out = []
    for a in mast:
        for b in base:
            if frozenset((a.name, b.name)) in ok or (np.r_[a.V.min(0) - b.V.max(0), b.V.min(0)[:2] - a.V.max(0)[:2]] > CLEAR).any() or b.V[:, 2].min() - a.V[:, 2].max() - S.MAST_TRAVEL > CLEAR:
                continue
            d, h, _, good = minimum(lambda h: dist(a, lift(h), b), [(0.0, S.MAST_TRAVEL)], [1.0])
            out.append((d, a.name, b.name, h, good))
    return sorted(out, key=lambda r: r[0])


def mast_arms(mast, arm):
    m, out = Body("mast", *merged([(a.V, a.F, a.err) for a in mast])), []
    for sd in (1, -1):
        a = Body(f"arm {A.TAG[sd]} with its tip", *merged([(q.V, q.F, q.err) for q in arm[sd]]))
        d, x, _, good = minimum(lambda h, q: dist(m, lift(h), a, spin(sd, q)), [(0.0, S.MAST_TRAVEL), (LO, SAFE_DEG)], [1.0, a.region((sd * S.PIVOT_X, 0, 0))[3] * DEG])
        out.append((d, m.name, a.name, x, good))
    return sorted(out, key=lambda r: r[0])


def show(rows, n=8, u="deg"):
    for r in rows[:n]:
        print(f"   {r[0]:6.2f} mm (error {ERR.get(r[1], 0) + ERR.get(r[2], 0):.2f}) {r[1]:24s} {r[2]:24s}" + (" at " + ", ".join(f"{q:.1f}" for q in r[3]) + f" {u}" if r[3] else " at any angle"))


def main(mods):
    t = time.time()
    arm, base, near_w, wheel, mast, ok = bodies(mods)
    ok = by_design(ok)
    print(f"arms {len(arm[1])} + {len(arm[-1])} parts, wheels {len(wheel[1])} + {len(wheel[-1])}, mast {len(mast)}, stationary {len(base)} ({time.time() - t:.0f} s)", flush=True)
    table, bad = [], 0

    def report(what, r, n=6, u="deg"):
        nonlocal bad
        v = [x for x in r if not x[4]]
        bad += len(v)
        print(f"{what}: {len(r)} pairs searched, {len(v)} not proven ({time.time() - t:.0f} s)", flush=True)
        show(r, max(n, len(v)), u)
        table.append(dict(motion=what, pairs=len(r), violations=len(v), min_mm=round(r[0][0], 2) if r else None, between=list(r[0][1:3]) if r else None,
                          mesh_error_mm=round(ERR.get(r[0][1], 0) + ERR.get(r[0][2], 0), 3) if r else None))

    if arm[1]:
        for what, st in ((f"arms {LO:.1f} ... {HI:.1f} deg against the body, mast down", base + mast), (f"arms {LO:.1f} ... {HI:.1f} deg against the wheels", near_w)):
            r, apart = against_body(arm, st, ok)
            report(what, r)
            print(f"   all other pairs are apart in (radius, y) by at least {apart[0]:.2f} mm" + (f": {apart[1]}" if apart[1] else ""))
        low, both = (S.MIN_DEG, S.MIN_DEG), ((1, 0), (0, 1))
        lim = lambda v: max(LO, min(HI, v))
        report(f"arm against arm, unfolding path down to {S.MIN_DEG:.0f} deg, each arm +-{BAND:g} deg off it",
               arm_arm(arm, lambda s, e, g: tuple(lim(q + d) for q, d in zip(path(s, low), (e, g))), [(0.0, S.STOW_DEG - S.MIN_DEG + LEAD), (-BAND, BAND), (-BAND, BAND)], ((1, 1, 0), (1, 0, 1))), 2)
        report(f"arm against arm, front anywhere below {S.STOW_DEG - LEAD + BAND:.1f} deg, rear stowed", arm_arm(arm, lambda *q: q, [(LO, S.STOW_DEG - LEAD + BAND), (S.STOW_DEG - BAND, HI)], both), 2)
        report(f"arm against arm, both anywhere below {SAFE_DEG:.0f} deg", arm_arm(arm, lambda *q: q, [(LO, SAFE_DEG)] * 2, both), 2)
    tight = []
    if wheel[1]:
        r, f = fits(wheels(wheel, base, ok))
        tight += f
        report("turning wheels against everything stationary", r, 12)
    if mast:
        r, f = fits(mast_body(mast, base, ok))
        tight += f
        report(f"mast 0 ... {S.MAST_TRAVEL:.0f} mm against the body", r, u="mm")
        if arm[1]:
            report(f"mast 0 ... {S.MAST_TRAVEL:.0f} mm against both arms anywhere below {SAFE_DEG:.0f} deg", mast_arms(mast, arm), u="mm, deg")
    if tight:
        report("running fits at the hub and the mast guide, against the smaller gaps of FIT", sorted(tight, key=lambda r: r[0]), 30, "mm")
    T = [(round(k / 20, 3), *(round(q, 2) for q in unfold(k / 20))) for k in range(21)]
    print("unfold(u): " + "  ".join(f"{u:g}: {a:.0f}/{b:.0f}" for u, a, b in T[::2]))
    os.makedirs(OUT, exist_ok=True)
    json.dump(dict(commit=commit(), lead_deg=LEAD, band_deg=BAND, stand_deg=[STAND[1], STAND[-1]], columns=["u", "front_deg", "rear_deg"], table=T), open(os.path.join(OUT, "unfold.json"), "w"), indent=1)
    json.dump(dict(commit=commit(), modules=list(mods), need_mm=NEED, rows=table), open(os.path.join(OUT, "clearance.json"), "w"), indent=1)
    print(f"{'PROVEN CLEAR' if not bad else f'{bad} VIOLATIONS'}, {time.time() - t:.0f} s")
    return bad


if __name__ == "__main__":
    have = [m for m in MODULES if os.path.exists(os.path.join(HERE, m + ".py"))]
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or have) else 0)
