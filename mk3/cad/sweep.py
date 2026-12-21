"""
Moving clearance of the arms: proof, not sampling, that nothing comes closer than NEED = 1 mm anywhere in the motion.

    python mk3/cad/sweep.py [module ...]        # default: every module that exists; exits non-zero on a violation

 1. each arm with its tip against every stationary part (bodies base, mast: LiDAR down) and against the wheels, over the whole
    travel including the over-travel into the rubber stops
 2. arm against arm along the unfolding path, with a tracking error of +-BAND deg on each arm
 3. which joint positions are safe at all: with the rear arm stowed the front one may go anywhere; with both below SAFE_DEG no rule is needed

Method: at the middle of an angle interval the distance d between the two surfaces is computed; no point of the arm part moves further
than rho * half width inside the interval (rho: its largest distance from the pivot), so d - rho * h is a lower bound for all of it.
Intervals (boxes for two arms) are split until that bound is at least NEED everywhere. Pairs whose (radius about the pivot, y)
regions are already apart need no angles. Surfaces are triangulated to TOL; twice that is subtracted. What turns freely (tip wheels,
robot wheels) is replaced by its envelope of revolution, so its own angle does not matter. The mast must be down while an arm passes above it.
"""
import json
import sys
import time

import fcl
import numpy as np

import arm as A
import iface as I
from assemble import MODULES, build
from base import *
from sequence import bvh, mesh

NEED, TOL = 1.0, 0.03
OVER = {1: 0.7, -1: 1.3}                                # deg into the rubber at 120 N m: calc_arm.py gives 0.5 and 1.0; the rest is the structure
LEAD, BAND, SAFE_DEG = 32.0, 2.0, 90.0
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
    k0 = np.floor(V_[:, 1][F].min(1) / dy + 1e-6).astype(int)
    k1 = np.maximum(k0, np.floor(V_[:, 1][F].max(1) / dy - 1e-6).astype(int))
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
    n = np.cumsum([0] + [len(v) for v, _ in ms])
    return np.concatenate([v for v, _ in ms]), np.concatenate([f + i for (_, f), i in zip(ms, n)])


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


class Body:
    """Surface of one part (or group), with its (r, y) region about a pivot."""
    def __init__(self, name, V_, F):
        self.name, self.V, self.F = name, V_, F
        self.m = bvh(V_, F)
        self.y = (V_[:, 1].min(), V_[:, 1].max())

    def region(self, c):
        """(y from, y to) of the surface for every mm of radius about the axis through c, and its largest radius."""
        r = np.hypot(self.V[:, 0] - c[0], self.V[:, 2] - c[2])
        a, b = np.floor(tri_rmin(self.V, self.F, c)).astype(int), np.floor(r[self.F].max(1)).astype(int)
        y0, y1 = self.V[:, 1][self.F].min(1), self.V[:, 1][self.F].max(1)
        lo, hi = np.full(b.max() + 1, np.inf), np.full(b.max() + 1, -np.inf)
        for k in range((b - a).max() + 1):
            m = a + k <= b
            np.minimum.at(lo, a[m] + k, y0[m])
            np.maximum.at(hi, a[m] + k, y1[m])
        i = np.nonzero(np.isfinite(lo))[0]
        return i, lo[i], hi[i], r.max()


def gap(p, q):
    """Lower bound of the distance between two bodies that turn about the same axis, whatever their angles."""
    dr = np.maximum(0, np.abs(p[0][:, None] - q[0][None]) - 1)
    dy = np.maximum(0, np.maximum(p[1][:, None] - q[2][None], q[1][None] - p[2][:, None]))
    return np.hypot(dr, dy).min() - 2 * TOL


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
    return max(d, 0.0) - 2 * TOL


FREE = ("skate_", "omni_", "tip_end_screw")                         # turns on the tip axle


def bodies(mods):
    parts, joints, links = build(mods, verbose=False)
    arm, base = {1: [], -1: []}, []
    for sd, t in A.TAG.items():
        c = A.pt(A.at(sd), (S.ARM_L, 0, 0)).toTuple()
        W = {"outer": [], "inner": []}
        for p in parts:
            if p.body in (f"arm{t}", f"tip{t}"):
                m = mesh(p.shape, TOL, 0.3)
                if p.name.startswith(FREE):
                    W["outer" if sd * m[0][:, 1].mean() > A.YM else "inner"].append(m)
                else:
                    arm[sd].append(Body(p.name, *m))
        arm[sd] += [Body(f"{k} tip wheel {t}", *rings(*merged(m), c, solid_core=True)) for k, m in W.items()]
    for p in parts:
        if p.body in ("base", "mast"):
            sh = p.shape
            for sd, t in A.TAG.items():
                if p.name == f"arm_act_{t}":                       # its output disc turns with the arm: not an obstacle
                    y0 = sd * (I.ARM_O + 15)
                    sh = sh.cut(cyl(25.95, (sd * S.PIVOT_X, y0, 0), (sd * S.PIVOT_X, sd * 40, 0)))
            base.append(Body(p.name, *mesh(sh, TOL, 0.3)))
        elif p.body in ("wheelL", "wheelR"):
            b = p.shape.BoundingBox()
            if min(abs(b.ymin), abs(b.ymax)) < 75 or b.ymin * b.ymax < 0:
                s_ = p.shape.intersect(box(-400, 400, -75, 75, -400, 400))           # the arms end at |y| 70
                if s_.Volume() > 1e-3:
                    base.append(Body(p.name, *rings(*mesh(s_, TOL, 0.3), (0, 0, 0))))
    return arm, base, links


def by_design(links):
    """Pairs that touch on purpose: declared links, the tube on its rubber stops, the detent balls behind their pins."""
    ok = {frozenset(l[:2]) for l in links}
    for t in "FR":
        for k in (0, 1):
            ok |= {frozenset((f"arm_{p}_{t}", f"arm_stop_cup_{t}{k}")) for p in ("tube", "hub")}              # hub: its plug, inside the tube
            ok |= {frozenset((f"arm_detent_plunger_{t}{k}", f"arm_detent_pin_{t}{m}")) for m in (0, 1)}
    return ok


# ------------------------------------------------------------------------------------------------ branch and bound
def minimum(f, box_, rho, budget=20000):
    """Distance f(*angles) over a box of joint angles (deg); it changes by at most rho_i per rad of angle i.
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
        w = [r * math.radians(h - l) / 2 for r, (l, h) in zip(rho, b)]
        if d - sum(w) >= NEED:
            continue
        i = int(np.argmax(w))
        m = (b[i][0] + b[i][1]) / 2
        st += [b[:i] + [(b[i][0], m)] + b[i + 1:], b[:i] + [(m, b[i][1])] + b[i + 1:]]
    return best, at_, n, True


def against_body(arm, base, ok):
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
                r = minimum(f, [(LO, HI)], [ra[3]])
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


def near(a, ys):
    """The part of a surface that lies within NEED of a range of y: the rest can not come that close to a body in this range."""
    y = a.V[:, 1][a.F]
    F = a.F[(y.max(1) > ys[0] - NEED - 2 * TOL) & (y.min(1) < ys[1] + NEED + 2 * TOL)]
    return Body(a.name, a.V[np.unique(F)], np.searchsorted(np.unique(F), F)) if len(F) else None


def arm_arm(arm, where, box_, slope):
    """`where` maps the parameters in box_ to the two arm angles; slope: |d angle / d parameter|, a row per arm. Each arm is three bodies: the
    two tip wheels and the rest."""
    out, G_ = [], {}
    for sd in (1, -1):
        rest = [a for a in arm[sd] if "tip wheel" not in a.name]
        G_[sd] = [Body(f"arm {A.TAG[sd]}", *merged([(a.V, a.F) for a in rest]))] + [a for a in arm[sd] if "tip wheel" in a.name]
    for a0 in G_[1]:
        for b0 in G_[-1]:
            a, b = near(a0, b0.y), near(b0, a0.y)
            if not a or not b:
                out.append((max(a0.y[0] - b0.y[1], b0.y[0] - a0.y[1]) - 2 * TOL, a0.name, b0.name, [], True))
                continue
            ra, rb = a.region((S.PIVOT_X, 0, 0))[3], b.region((-S.PIVOT_X, 0, 0))[3]
            d, at_, _, good = minimum(lambda *x: dist(a, spin(1, where(*x)[0]), b, spin(-1, where(*x)[1])), box_, [ra * u + rb * v for u, v in zip(*slope)])
            out.append((d, a.name, b.name, where(*at_), good))
    return sorted(out, key=lambda r: r[0])


def show(rows, n=8):
    for r in rows[:n]:
        print(f"   {r[0]:6.2f} mm {r[1]:24s} {r[2]:24s}" + (" at " + ", ".join(f"{q:.1f}" for q in r[3]) + " deg" if r[3] else " in y, at any angle"))


def main(mods):
    t = time.time()
    arm, base, links = bodies(mods)
    ok = by_design(links)
    print(f"{len(arm[1])} + {len(arm[-1])} moving parts, {len(base)} stationary parts and wheel envelopes ({time.time() - t:.0f} s)", flush=True)
    bad = 0
    r, apart = against_body(arm, base, ok)
    v = [x for x in r if not x[4]]
    bad += len(v)
    print(f"arms against body and wheels, {LO:.1f} ... {HI:.1f} deg: {len(r)} pairs, {len(v)} not proven >= {NEED} mm; pairs apart in (radius, y): >= {apart[0]:.2f} mm ({apart[1]}) ({time.time() - t:.0f} s)")
    show(r, max(8, len(v)))
    low, both = (S.MIN_DEG, S.MIN_DEG), ((1, 0), (0, 1))
    lim = lambda v: max(LO, min(HI, v))
    for what, where, bx, slope in ((f"unfolding path down to {S.MIN_DEG:.0f} deg, each arm +-{BAND:g} deg off it", lambda s, e, g: tuple(lim(q + d) for q, d in zip(path(s, low), (e, g))),
                                    [(0.0, S.STOW_DEG - S.MIN_DEG + LEAD), (-BAND, BAND), (-BAND, BAND)], ((1, 1, 0), (1, 0, 1))),
                                   (f"front arm anywhere below {S.STOW_DEG - LEAD + BAND:.1f} deg, rear arm stowed", lambda *q: q, [(LO, S.STOW_DEG - LEAD + BAND), (S.STOW_DEG - BAND, HI)], both),
                                   (f"both arms anywhere below {SAFE_DEG:.0f} deg", lambda *q: q, [(LO, SAFE_DEG)] * 2, both)):
        r = arm_arm(arm, where, bx, slope)
        v = [x for x in r if not x[4]]
        bad += len(v)
        print(f"arm against arm, {what}: {len(r)} pairs, {len(v)} not proven >= {NEED} mm ({time.time() - t:.0f} s)", flush=True)
        show(r, max(4, len(v)))
    T = [(round(k / 20, 3), *(round(q, 2) for q in unfold(k / 20))) for k in range(21)]
    print("unfold(u): " + "  ".join(f"{u:g}: {a:.0f}/{b:.0f}" for u, a, b in T[::2]))
    json.dump(dict(lead_deg=LEAD, band_deg=BAND, stand_deg=[STAND[1], STAND[-1]], columns=["u", "front_deg", "rear_deg"], table=T), open(os.path.join(OUT, "unfold.json"), "w"), indent=1)
    print(f"{'PROVEN CLEAR' if not bad else f'{bad} VIOLATIONS'}, {time.time() - t:.0f} s")
    return bad


if __name__ == "__main__":
    have = [m for m in MODULES if os.path.exists(os.path.join(HERE, m + ".py"))]
    sys.exit(1 if main([a for a in sys.argv[1:] if not a.startswith("-")] or have) else 0)
