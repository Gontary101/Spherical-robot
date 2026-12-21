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

NEED, EPS, TOL = 1.0, 0.1, 0.05
OVER = {1: 1.0, -1: 1.6}                                # deg into the rubber at 120 N m (calc_arm.py)
LEAD, BAND, SAFE_DEG = 25.0, 2.0, 90.0
STAND = {1: -math.degrees(math.asin((S.R - S.TIP_R) / S.ARM_L)), -1: -math.degrees(math.asin((S.R - A.OMNI["R"]) / S.ARM_L))}       # tips on level ground
LO, HI = S.MIN_DEG - OVER[-1], S.STOW_DEG + OVER[1]


def unfold(u, end=(STAND[1], STAND[-1])):
    """(front, rear) arm angles, deg, for u = 0 (stowed) ... 1. The front arm leads by LEAD: alone at first, then both at the same speed; the rear one ends
    alone. Fold with unfold(1 - u)."""
    n = (S.STOW_DEG - min(end)) + LEAD
    s = max(0.0, min(1.0, u)) * n
    return max(end[0], S.STOW_DEG - s), max(end[1], S.STOW_DEG - max(0.0, s - LEAD))


# ------------------------------------------------------------------------------------------------ surfaces
def rings(V_, F, c, dy=0.5, solid_core=False):
    """Envelope of revolution about the axis parallel to y through c: closed rings, one per slab of y, that contain the surface."""
    r = np.hypot(V_[:, 0] - c[0], V_[:, 2] - c[2])
    k0 = np.floor(V_[:, 1][F].min(1) / dy).astype(int)
    k1 = np.floor(V_[:, 1][F].max(1) / dy - 1e-6).astype(int)
    rmin, rmax = tri_rmin(V_, F, c), r[F].max(1)
    B = {}
    for a, b, lo, hi in zip(k0, np.maximum(k0, k1), rmin, rmax):
        for k in range(a, b + 1):
            B.setdefault(k, []).append((lo, hi))
    vs, fs, n = [], [], 0
    for k, iv in B.items():
        iv.sort()
        m = [list(iv[0])]
        for lo, hi in iv[1:]:
            if lo <= m[-1][1] + 2.0:
                m[-1][1] = max(m[-1][1], hi)
            else:
                m.append([lo, hi])
        for lo, hi in ([[0.0, m[-1][1]]] if solid_core else m):
            N = 48 if hi < 60 else 180
            t = np.arange(N) * 2 * math.pi / N
            R = [(max(lo, 0.05) * 1.0, k * dy), (hi / math.cos(math.pi / N), k * dy), (hi / math.cos(math.pi / N), (k + 1) * dy), (max(lo, 0.05), (k + 1) * dy)]
            vs.append(np.concatenate([np.stack([c[0] + q * np.cos(t), np.full(N, y), c[2] + q * np.sin(t)], 1) for q, y in R]))
            i = np.arange(N)
            j = (i + 1) % N
            for e in range(4):
                a, b = e * N + n, ((e + 1) % 4) * N + n
                fs += [np.stack([a + i, a + j, b + j], 1), np.stack([a + i, b + j, b + i], 1)]
            n += 4 * N
    return np.concatenate(vs), np.concatenate(fs)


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
        return tri_rmin(self.V, self.F, c).min(), np.hypot(self.V[:, 0] - c[0], self.V[:, 2] - c[2]).max()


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


FREE = ("skate_", "omni_", "tip_shaft", "tip_end_screw")            # turns on the tip axle


def bodies(mods):
    parts, joints, links = build(mods, verbose=False)
    arm, base = {1: [], -1: []}, []
    for sd, t in A.TAG.items():
        c = A.pt(A.at(sd), (S.ARM_L, 0, 0))
        for p in parts:
            if p.body in (f"arm{t}", f"tip{t}"):
                V_, F = mesh(p.shape, TOL, 0.1)
                arm[sd].append(Body(p.name, *(rings(V_, F, c.toTuple(), solid_core=True) if p.name.startswith(FREE) else (V_, F))))
    for p in parts:
        if p.body in ("base", "mast"):
            sh = p.shape
            for sd, t in A.TAG.items():
                if p.name == f"arm_act_{t}":                       # its output disc turns with the arm: not an obstacle
                    y0 = sd * (I.ARM_O + 15)
                    sh = sh.cut(cyl(25.0, (sd * S.PIVOT_X, y0, 0), (sd * S.PIVOT_X, sd * 40, 0)))
            base.append(Body(p.name, *mesh(sh, TOL, 0.1)))
        elif p.body in ("wheelL", "wheelR"):
            b = p.shape.BoundingBox()
            if min(abs(b.ymin), abs(b.ymax)) < 75 or b.ymin * b.ymax < 0:
                s_ = p.shape.intersect(box(-400, 400, -75, 75, -400, 400))           # the arms end at |y| 70
                if s_.Volume() > 1e-3:
                    base.append(Body(p.name, *rings(*mesh(s_, TOL, 0.1), (0, 0, 0))))
    return arm, base, links


def by_design(links):
    """Pairs that touch on purpose: declared links, the tube on its rubber stops, the detent balls behind their pins."""
    ok = {frozenset(l[:2]) for l in links}
    for t in "FR":
        for k in (0, 1):
            ok |= {frozenset((f"arm_tube_{t}", f"arm_stop_cup_{t}{k}")), *(frozenset((f"arm_detent_plunger_{t}{k}", f"arm_detent_pin_{t}{m}")) for m in (0, 1))}
            ok |= {frozenset((f"arm_tube_{t}", f"arm_stop_cup_{t}{k}"))}
        n = A.NEAR[1 if t == "F" else -1]
        ok |= {frozenset((f"arm_{p}_{t}", n)) for p in ("trunnion", "journal")}
    return ok


# ------------------------------------------------------------------------------------------------ branch and bound
def minimum(f, box_, rho, exact=False, budget=40000):
    """Distance f(*angles) over a box of joint angles (deg); it changes by at most rho_i per rad of angle i.
    Proves f >= NEED -> (smallest value met, where, evaluations, True), or stops at a violation (or at the budget) -> (..., False).
    exact: goes on until the smallest value is known to EPS."""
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
        if d - sum(w) >= (best - EPS if exact else NEED):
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
                rb = R[id(b)]
                g = math.hypot(max(0.0, a.y[0] - b.y[1], b.y[0] - a.y[1]), max(0.0, ra[0] - rb[1], rb[0] - ra[1])) - 2 * TOL
                if g >= NEED:
                    apart = min(apart, [g, f"{a.name} / {b.name}"])
                    continue
                f = lambda q, a=a, b=b, sd=sd: dist(a, spin(sd, q), b)
                r = minimum(f, [(LO, HI)], [ra[1]])
                out.append((r[0], a.name, b.name, r[1], r[3], f, ra[1]))
    out.sort(key=lambda r: r[0])
    for k, r in enumerate(out[:8]):                                          # how close do the closest really come
        if r[4]:
            m = minimum(r[5], [(LO, HI)], [r[6]], exact=True)
            out[k] = (m[0], r[1], r[2], m[1], m[3])
    return sorted(out, key=lambda r: r[0]), apart


def path_boxes(end, band=BAND, step=4.0):
    """Boxes of (qF, qR) that cover the unfolding path with +-band on each arm."""
    n = (S.STOW_DEG - min(end)) + LEAD
    m = int(math.ceil(n / step))
    P = [unfold(k / m, end) for k in range(m + 1)]
    lim = lambda v: max(LO, min(HI, v))
    return [[(lim(min(a[i], b[i]) - band), lim(max(a[i], b[i]) + band)) for i in (0, 1)] for a, b in zip(P, P[1:])]


def arm_arm(arm, boxes):
    out = []
    cF, cR = (S.PIVOT_X, 0, 0), (-S.PIVOT_X, 0, 0)
    for a in arm[1]:
        ra = a.region(cF)[1]
        for b in arm[-1]:
            if max(a.y[0] - b.y[1], b.y[0] - a.y[1]) - 2 * TOL >= NEED:
                continue
            rb = b.region(cR)[1]
            res = []
            for bx in boxes:
                res.append(minimum(lambda p, q: dist(a, spin(1, p), b, spin(-1, q)), bx, [ra, rb]))
                if not res[-1][3]:
                    break
            m = min(res, key=lambda r: r[0])
            out.append((m[0], a.name, b.name, m[1], res[-1][3]))
    return sorted(out, key=lambda r: r[0])


def show(rows, n=8):
    for r in rows[:n]:
        print(f"   {r[0]:6.2f} mm {r[1]:24s} {r[2]:24s} at " + ", ".join(f"{q:.1f}" for q in r[3]) + " deg")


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
    for what, bx in (("unfolding path to the lowest position, +-%g deg" % BAND, path_boxes((S.MIN_DEG, S.MIN_DEG))),
                     (f"front arm anywhere below {S.STOW_DEG - LEAD + BAND:.1f} deg, rear arm stowed", [[(LO, S.STOW_DEG - LEAD + BAND), (S.STOW_DEG - BAND, HI)]]),
                     (f"both arms anywhere below {SAFE_DEG:.0f} deg", [[(LO, SAFE_DEG)] * 2])):
        r = arm_arm(arm, bx)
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
