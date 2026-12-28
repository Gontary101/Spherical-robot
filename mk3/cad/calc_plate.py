"""
The far side plate (it carries the arm's actuator) under the arm's loads at EVERY arm angle, and the clearances of the robot bent by them.
    python3 mk3/cad/calc_plate.py [--stress]                    # exits non-zero below a safety factor of iface.py's cases, or when something touches

Six unit loads on the actuator's ring are solved once (CalculiX); every state is a sum of them: LC5, LC7, LC7b, both wheels of the tip, both senses of the side
force, arm from stop to stop, motor from full torque one way to full torque the other way; LC8, a tip that lands on a stair (land.json), as a load that rests, at every angle.
 stress      plate alone, as if the arm had no trunnion in the near plate (in fact that one takes most of the bending). Its screws hold it rigidly here, so the stress beside the deck's last screw
             comes out too high: for information only, calc_drop.py judges the same cases on the whole frame, where pan and deck give. Then with the trunnion:
             the actuator holds its output in one deep-groove bearing 61810 (vendor's STEP), counted as a pin that tilts freely by 3 mrad and then with K_TILT.
             Both numbers are assumptions, no data sheet gives them; the lower stiffness, which the bench test would not pass, shows how much depends on them. Without any
             moment in that bearing the plate would carry MORE than "alone": pass_mark() says how far it may tilt, to be measured on the first actuator
 clearance   both arms, each with the plate it is bolted to. On the ground (up to 45 deg above the horizontal): the full cases. Folding or unfolding: 5 g on the arm's own mass,
             although the robot stands still then. Stowed: the same 5 g, and the tongue of the rest holds the arm sideways. The plate and what is screwed to it move with the plate's
             own displacements, the arm with its hub and with the bending of its tube; then the distances are measured again
"""
import json
import multiprocessing
import os
import subprocess
import sys
import tempfile

import fcl
import gmsh
import numpy as np
from scipy.spatial import cKDTree

import arm as A
import body as B
import calc_body as C
import iface as I
import mesher
from assemble import MODULES
import sweep as W
from base import *

C0 = np.array((-S.PIVOT_X, 45.0, 0.0))                              # ring's face; the rear arm is the one on the left plate
YB, YT = -27.0, -62.0                                               # output bearing, trunnion's bearing
YW = [-y for y in S.TIP_Y]
K_TILT, K_LOW, PLAY, C_TRUNNION = 1e7, 3e6, 3e-3, 2.7e-5            # N mm/rad, rad, mm/N (near plate in its plane)
GAP = 0.058                                                         # mm, most that the trunnion gives before it carries, all on one side: journal h6 in the hub H7 29 um, bearing on the journal 11, clearance in a 61902 (CN) 18; outside it is glued
K_REST = 200.0                                                      # N/mm, tongue of the rest, sideways: calc_arm.py
SIDE = max(C.LC7["F_lateral"], 90.0)                                # N sideways on a tip that the control may cause
CASES = {"LC5": (300.0, 120.0, 1.5), "LC7": (C.LC7["F"], SIDE, 1.5), "LC7b": (515.0, SIDE, 1.2),      # force in the arm's plane, sideways, factor
         "slab A": (145.0, 110.0, 1.5), "slab B": (356.0, 64.0, 1.5), "slab C": (140.0, 127.0, 1.5)}      # pairs of one instant in simulated climbs over 20 mm slabs (15 Hz), front tip against
#                                                                     an edge while the robot turns, arm 39 ... 40 deg below the horizontal; C without the mast. Here at every angle and in every direction
LANDS = {n: q for n, q in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "land.json"))).items() if max(q["wheels"]) < 1500}      # the harder ones the arm itself does not stand (calc_arm.py): limits for the controller
CASES["LC8"] = (max(q["along"] for q in LANDS.values()), max(abs(i["root"][1]) for q in LANDS.values() for i in q["states"]), 1.2)      # along the arm, out of its plane
STOWED, MOVING = "stowed on its rest, 5 g on the arm itself", "folding or unfolding, 5 g on the arm itself"
ROOM = {STOWED: 0.9, MOVING: 0.5}                                   # mm that must be left with the bearing at its pass mark, front and rear arm; in the climbing cases nothing may touch
M_TEST, M_PLAY = 80.0, 4.0                                          # N m, bench test of the actuator's bearing: above what the arm asks of it; light load that shows the play
TUBE = (69e3, (30 * 20 ** 3 - 24 * 14 ** 3) / 12, (20 * 30 ** 3 - 14 * 24 ** 3) / 12)      # E, I sideways, I in the arm's plane


# ------------------------------------------------------------------------------------------------ unit loads
class Plate:
    def __init__(self, h=7.0):
        P, J, _ = C.built(MODULES)   # same assembly and cut order as the frame release
        sh = solid(P["plate_L"].shape.intersect(box(-400, 30, 0, 100, -400, 400)).fuse(tube(44.0, 59.0, (C0[0], 45, 0), (C0[0], 60, 0))))      # nothing is stressed beyond the clamped hub
        at = [(j.seat[0], j.seat[2]) for j in J.values() if j.name.startswith(("pan_screw_L", "deck_screw_L")) and j.seat[1] > 0 and j.seat[0] < 30]
        near = lambda r: np.min([np.hypot(x - a, z - b) for a, b in at], axis=0) < r
        with tempfile.TemporaryDirectory(prefix="plate_") as tmp:
            ids, T = self.mesh(sh, h, tmp)
            x, y, z = self.P.T
            self.top = (y < 45.01) & (np.hypot(x - C0[0], z) < 60)
            self.ok = ~(near(9.0) | (np.hypot(x, z) < 62) | ((np.hypot(x - C0[0], z) < 60) & (y <= B.YO)))      # not judged: under the screw heads and the two rings
            fit, loads = ring_modes(self.P[self.top] - C0)
            self.run(ids, T, ids[(near(5.5) | (np.hypot(x, z) < 58)) & (y < 60.01)], tmp, loads)
        self.inv = {}
        self.C = fit @ self.U[:, self.top].reshape(6, -1).T  # motion of the ring (mm, rad) per unit load

    def mesh(self, sh, h, tmp):
        cq.exporters.export(cq.Workplane(obj=sh), f"{tmp}/p.step")
        # Match calc_drop: straight-sided quadratic tetrahedra on thin walls.
        # Retry failed surface triangulations on the unchanged solid.
        try:
            volumes, way = mesher.fill(lambda: gmsh.model.occ.importShapes(f"{tmp}/p.step"), h, h / 5, 12)
            if len(volumes) != 1 or volumes[0][0] != 3:
                raise ValueError(f"expected a single plate solid, got {volumes}")
            gmsh.model.mesh.setOrder(2)
            tags, X, _ = gmsh.model.mesh.getNodes()
            et, elements, en = gmsh.model.mesh.getElements(3)
            if list(et) != [11] or not len(elements[0]):
                raise ValueError(f"expected quadratic tetrahedra, got types {et}")
            jac = gmsh.model.mesh.getElementQualities(elements[0], "minDetJac")
            if not np.isfinite(jac).all() or jac.min() <= 0:
                raise ValueError("invalid plate element Jacobian")
            # With straight edges the derivative is constant and volume = det(J)/6.
            print(f"plate mesh {way}: {len(jac)} elements, minimum det(J) {jac.min():.6g}, "
                  f"volume {jac.sum()/6:.2f} mm3 (CAD {sh.Volume():.2f})", flush=True)
            T = en[0].reshape(-1, 10).astype(int)[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
        finally:
            if gmsh.isInitialized():
                gmsh.finalize()
        ids, pos = np.unique(T), np.full(int(tags.max()) + 1, -1)
        pos[tags.astype(int)] = np.arange(len(tags))
        self.P = X.reshape(-1, 3)[pos[ids]]
        return ids, T

    def run(self, ids, T, hold, tmp, loads):
        n = ids[self.top]
        with open(f"{tmp}/p.inp", "w") as o:
            o.write("*NODE,NSET=ALL\n" + "".join(f"{i},{q[0]:.6f},{q[1]:.6f},{q[2]:.6f}\n" for i, q in zip(ids, self.P)))
            o.write("*ELEMENT,TYPE=C3D10,ELSET=E\n" + "".join(f"{k + 1}," + ",".join(map(str, t)) + "\n" for k, t in enumerate(T)))
            o.write("*MATERIAL,NAME=M\n*ELASTIC\n71700,0.33\n*SOLID SECTION,ELSET=E,MATERIAL=M\n*BOUNDARY\n" + "".join(f"{i},1,3\n" for i in hold))
            for f in loads:                                         # times 100: more digits in the result file
                o.write("*STEP\n*STATIC\n*CLOAD,OP=NEW\n" + "".join(f"{i},{k + 1},{100 * v[k]:.9g}\n" for i, v in zip(n, f) for k in range(3) if abs(v[k]) > 1e-15) + "*EL FILE\nS\n*NODE FILE\nU\n*END STEP\n")
        q = subprocess.run(["ccx", "p"], cwd=tmp, capture_output=True, text=True, env={**os.environ, "OMP_NUM_THREADS": "1"})
        if q.returncode or "*ERROR" in q.stdout:
            raise RuntimeError(f"ccx {q.returncode}: " + q.stdout[-400:])
        R, block, ix = {"DISP": [], "STRESS": []}, None, {int(i): k for k, i in enumerate(ids)}
        for line in open(f"{tmp}/p.frd"):
            if line.startswith(" -4"):
                block = line.split()[1]
                w = {"DISP": 3, "STRESS": 6}.get(block)
                if w:
                    R[block].append(np.zeros((len(ids), w)))
            elif line.startswith(" -3"):
                block = None
            elif line.startswith(" -1") and block in R:
                R[block][-1][ix[int(line[3:13])]] = [float(line[13 + 12 * m:25 + 12 * m]) for m in range(w)]
        assert len(R["DISP"]) == len(R["STRESS"]) == 6, "six load steps"
        self.U, self.S = np.array(R["DISP"]) / 100, np.array(R["STRESS"]) / 100

    def mises(self, v, sub):
        s = np.tensordot(v, self.S[:, sub], 1)
        return np.sqrt(.5 * ((s[:, 0] - s[:, 1]) ** 2 + (s[:, 1] - s[:, 2]) ** 2 + (s[:, 2] - s[:, 0]) ** 2) + 3 * (s[:, 3:] ** 2).sum(1))


def workers(procs=None):
    """Honour the cores reserved by freeze.py, also on a large shared host."""
    default = max(1, (os.cpu_count() or 2) // 2)
    if procs is None:
        procs = int(os.environ.get("JOBS", default))
    if not isinstance(procs, int) or procs < 1:
        raise ValueError("the worker count must be a positive integer")
    return procs


def spread(f, keys, procs=None):
    """f(key) for every key in forked processes, results in order."""
    global _f
    _f = f
    with multiprocessing.get_context("fork").Pool(min(workers(procs), len(keys))) as p:
        yield from p.imap(_call, keys)


def _call(key):
    return _f(key)


def rigid(r):
    """Matrix that takes (ux, uy, uz, turn about x, y, z) to the displacements of points r."""
    A = np.zeros((3 * len(r), 6))
    for k in range(3):
        A[k::3, k] = 1
    A[0::3, 4], A[0::3, 5], A[1::3, 3], A[1::3, 5], A[2::3, 3], A[2::3, 4] = r[:, 2], -r[:, 1], -r[:, 2], r[:, 0], r[:, 1], -r[:, 0]
    return A


def ring_modes(r):
    """Least-squares rigid motion and the six work-conjugate nodal loads.

    If B maps nodal displacement to ring translation and rotation, virtual
    work gives nodal loads B.T @ wrench. B @ rigid(r) = I ensures the exact
    resultant even on an asymmetric mesh. Moments are specified in N m.
    """
    A = rigid(r)
    if np.linalg.matrix_rank(A) != 6:
        raise ValueError("the actuator nodes do not constrain all six rigid modes")
    fit = np.linalg.pinv(A)
    return fit, (np.array([1., 1., 1., 1000., 1000., 1000.])[:, None] * fit).reshape(6, -1, 3)


# ------------------------------------------------------------------------------------------------ statics of the arm
def on_ring(F, at):
    """Force at a point (or a row of them) -> force (N) and moment (N m) on the ring's face."""
    return np.r_[np.atleast_2d(F).sum(0), np.atleast_2d(np.cross(at - C0, F)).sum(0) / 1000]


def axes(q):
    a = math.radians(180 - q)                                       # the rear arm points to -x
    return np.array((math.cos(a), 0, math.sin(a))), np.array((-math.sin(a), 0, math.cos(a)))


def landed(qs, arms):
    """LC8: what the arm puts on its actuator in every instant of land.json, as if its moments came from forces at the tip (that bends the tube most). -> as states(), three forces each"""
    out, Pv, L = np.array((0, -1.0, 0)), C0 * (1, 0, 1) - (0, sum(S.ARM_Y) / 2, 0), S.ARM_L
    for q in qs:
        e = axes(q)[0]
        E = np.array((e, out, np.cross(e, out)))
        for n, k, r in [(n, k, i["root"]) for n, p in LANDS.items() if n.split("_")[1] in arms for k, i in enumerate(p["states"])]:
            f, m = -np.array(r[:3]), -1e3 * np.array(r[3:])         # the file has what the body gives to the arm
            t = np.array((0, m[2], -m[1])) / L
            yield np.array((f - t - (0, 0, m[0] / 1e3), t, (0, 0, m[0] / 1e3))) @ E, Pv + np.array((0 * e, L * e, 1e3 * out)), (q, n, k), np.array((0.0, L, 0.0))


def say(t):
    return f"arm {t[0]:.0f} deg, " + (f"motor {t[1]:+.1f}, wheel y {t[2]:.0f}, side {t[3]:+d}" if len(t) > 3 else f"landing {t[1]}, instant {t[2]}")


def states(name, qs, shares=(-1.0, -.5, 0.0, .5, 1.0), arms="FR"):
    """-> force, point, (arm angle, share of the motor's torque, y of the wheel, sense of the side force), its distance along the arm."""
    if name == "LC8":
        yield from landed(qs, arms)
        return
    W_, H = BEARING[name]
    T = min(W_, I.LOADS["LC5 arm at peak torque"]["T"] * 1000 / S.ARM_L)
    for q in qs:
        e, n = axes(q)
        for t in shares if name[:3] != "LC5" else (-1.0, 1.0):          # LC5 is by its definition across the arm
            f = (T * t * n - math.sqrt(max(0, W_ ** 2 - (T * t) ** 2)) * e) / W_      # what the motor can not hold across the arm goes along it, toward the pivot
            for y in YW:
                for s in (1, -1):
                    yield W_ * f + np.array((0, s * H, 0)), C0 * (1, 0, 1) + S.ARM_L * e + (0, y, 0) - S.TIP_R * f, (q, t, y, s), S.ARM_L


def two_supports(pl, F, at, k=K_TILT, play=PLAY, gap=0.0):
    """gap: mm that the trunnion gives before it carries. -> loads on the ring, motion of the hub at its bearing, its tilt, force of the trunnion, moment in the actuator's bearing (N m)."""
    B_, Q, soft = C0 * (1, 0, 1) + (0, YB, 0), C0 * (1, 0, 1) + (0, YT, 0), getattr(pl, "soft", C_TRUNNION)

    def res(w, F, at, off):                                         # w: force of the trunnion (x, z), tilt of the hub (about x, z)
        R, th = np.array((w[0], 0, w[1])), np.array((w[2], 0, w[3]))
        v = on_ring(F, at) + on_ring(R, Q)
        m = pl.C @ v
        d = th - (m[3], 0, m[5])
        u = m[:3] + np.cross(m[3:], B_ - C0) + np.cross(th, Q - B_)
        M = np.atleast_2d(np.cross(at - B_, F)).sum(0) + np.cross(Q - B_, R) - k * (d - off)
        return np.array((u[0] + soft * R[0], u[2] + soft * R[2], M[0] / 1e4, M[2] / 1e4)), v, m, d, R
    o, by = np.zeros(3), np.zeros(4)
    if k not in pl.inv:
        pl.inv[k] = np.linalg.inv(np.array([res(e, o, C0, o)[0] for e in np.eye(4)]).T)
    off = o
    for _ in range(80):
        w = -pl.inv[k] @ (res(np.zeros(4), F, at, off)[0] + by)
        _, v, m, d, R = res(w, F, at, off)
        new, to = d / max(np.linalg.norm(d), 1e-12) * play, np.r_[R[[0, 2]] / max(np.linalg.norm(R), 1e-12) * gap, 0, 0]
        if np.linalg.norm(new - off) <= 1e-3 * play and np.linalg.norm(to - by) <= 1e-3 * gap:
            break
        off, by = (off + new) / 2, (by + to) / 2 if by.any() else to
    return v, m[:3] + np.cross(m[3:], B_ - C0), np.array((w[2], m[4], w[3])), np.linalg.norm(R), k * np.linalg.norm(d - off) / 1000, R


BEARING = {"LC5 at 90 N": (300.0, SIDE)} | {n: q[:2] for n, q in CASES.items()}      # LC5's 120 N sideways were a guess before any simulation: calc_arm.py shows that line, but does not judge it


def bearing_errors(table):
    """Check that the plate-to-arm transfer covers every current load case."""
    errors = []
    for name in sorted(set(BEARING) | set(table)):
        row = table.get(name)
        if name not in BEARING or not isinstance(row, list) or len(row) != 6:
            errors.append(name)
            continue
        if (tuple(row[:2]) != BEARING[name] or
                not all(type(v) in (float, int) and math.isfinite(v) and v >= 0 for v in row)
                or row[2] <= 0):
            errors.append(name)
            continue
        # The input file prints N and N m to the nearest 0.1. Propagate
        # independent rounding through the same equivalent-load formula.
        _, _, eq, r, a, moment = row
        slope = .874 * 1e3 / (57.5 * math.sin(math.radians(23)))
        if abs(eq - (max(r, .6*r + .5*a) + slope*moment)) > .05*(1 + 1.1 + slope) + 1e-9:
            errors.append(name)
    return errors


def on_bearing(pl, F, at, k, play, gap=0.0):
    """Static load (N) on the actuator's output bearing in one state -> (equivalent, across, along, moment): what the trunnion leaves of the force, and the moment, both of the same state.
    A moment loads the balls like 0.874 M / (Dm sin a), a 23 ... 37 deg by Hertz contacts."""
    _, _, _, _, M, R = two_supports(pl, F, at, k, play, gap)
    r, a = np.hypot(*(np.atleast_2d(F).sum(0) + R)[[0, 2]]), abs(np.atleast_2d(F).sum(0)[1])
    return max(r, .6 * r + .5 * a) + .874 * M * 1e3 / (57.5 * math.sin(math.radians(23))), r, a, M


def closes(pl, F, at, gap=None):
    """Moment (N m) on the ring that the actuator's bearing, taken as rigid, passes on alone until the trunnion's play is used up; at most that of the whole load."""
    v = on_ring(F, at)
    m, r = pl.C @ v, C0 * (1, 0, 1) + (0, YT, 0) - C0
    u = np.linalg.norm((m[:3] + np.cross(m[3:], r))[[0, 2]])
    return math.hypot(v[3], v[5]) * min(1.0, (gap or GAP) / max(u, 1e-12))


def stress(pl):
    """-> cases below their factor."""
    lim = np.array([600, 130, 600, 60, 120, 90.0])[:, None]
    sub = np.flatnonzero(pl.ok)
    sub = sub[(np.abs(pl.S[:, sub]).max(2) * lim).sum(0) > 40]      # the others can not come near the worst

    def one(key):
        name, k = key
        best, top = (0,), 0.0
        for F, at, tag, _ in states(name, np.arange(-90, 155.1, 5.0)):
            v, _, _, R, M = two_supports(pl, F, at, k)[:5] if k else (on_ring(F, at), 0, 0, 0.0, 0.0)
            q = pl.mises(v, sub)
            i, top = int(q.argmax()), max(top, M)
            if q[i] > best[0]:
                best = (q[i], pl.P[sub[i]].round(0).tolist(), tag, R)
        return name, k, best, top
    bad = most = 0
    for name, k, best, top in spread(one, [(n, k) for n in CASES for k in (0, K_TILT, K_LOW)]):
        sf, need = C.SY["plate7075"] / best[0], CASES[name][2]
        bad, most = bad + (k > 0 and sf < need), max(most, top)
        print(f"{name:6s} {f'with trunnion, {k:.0e} N mm/rad' if k else 'plate alone':34s} {best[0]:6.1f} MPa at {str(best[1]):24s} SF {sf:5.2f} ({f'needs {need}' if k else 'judged in calc_drop.py'}){' LOW' if k and sf < need else ''}   {say(best[2])}" + (f"; trunnion {best[3]:.0f} N; bearing 61810 at most {top:.0f} N m in any state" if k else ""), flush=True)
    q = {n: [on_bearing(pl, F, at, k, p, g) for F, at, _, _ in states(n, np.arange(-90, 155.1, 5.0)) for k, p, g in ((1e10, 0.0, 0.0), (1e10, 0.0, GAP), (K_TILT, PLAY, 0.0), (K_TILT, 0.0, 0.0))] for n in BEARING}
    tilt, most = {n: max(q[n]) for n in q}, max(most, *(b[3] for v in q.values() for b in v))
    fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tilt.json")
    old = json.load(open(fn)) if os.path.exists(fn) else {}
    stale = bearing_errors(old)
    stale.extend(n for n, t in tilt.items() if n not in stale and old[n][2] < t[0] - 20)
    if stale:                                                       # calc_arm.py loads the RS04's bearing with these
        json.dump({n: [*BEARING[n], *(round(float(v), 1) for v in t)] for n, t in tilt.items()}, open(fn, "w"))
        print(f"tilt.json was out of date for {', '.join(stale)} and is written anew: run calc_arm.py again")
        bad += 1
    print(f"most that the actuator's bearing has to take, were it rigid: {most:.1f} N m{'' if most < M_TEST else ', MORE than the bench test'}")
    return bad + (most >= M_TEST)


def tilt_61810(M, Z, clearance, groove, D=3.75, dm=57.5):
    """Tilt (rad) of the bearing under M (N m), of that free: Hertz contacts between stiff rings; ball and pitch circle from the vendor's STEP, groove = radius / D."""
    A, g, soft = (2 * groove - 1) * D, D * .95 / dm, 0.0
    for c in (2 * g / (1 - g), -2 * g / (1 + g)):                   # inner, outer ring: sum of curvatures, difference -> approach (Harris)
        q = 4 - 1 / groove + c
        ds = np.interp((1 / groove + c) / q, (.8350, .8737, .9100, .9366, .9574, .9729), (.7602, .7169, .6636, .6112, .5551, .4960))
        soft += (2.15e5 * (q / D) ** -.5 * ds ** -1.5) ** (-2 / 3)
    ph = np.arange(Z) * 2 * np.pi / Z

    def moment(t):
        z = t * dm / 2 * np.cos(ph)
        L = np.hypot(A - clearance / 2, z)
        return ((np.maximum(L - A, 0) / soft) ** 1.5 * z / L * dm / 2 * np.cos(ph)).sum() / 1000
    a, b = 0.0, 0.05
    for _ in range(50):
        a, b = ((a + b) / 2, b) if moment((a + b) / 2) < M else (a, (a + b) / 2)
    return a, math.sqrt(A ** 2 - (A - clearance / 2) ** 2) / (dm / 2)


def pass_mark(pl, M=M_TEST):
    """How soft may the actuator's bearing be? -> the tilt of its output against its housing at M (N m) with which the plate just keeps its factors, for the test."""
    lim = np.array([1500, 130, 1500, 60, 120, 130.0])[:, None]
    sub = np.flatnonzero(pl.ok)
    sub = sub[np.argsort((np.abs(pl.S[:, sub]).max(2) * lim).max(0))[-600:]]      # the worst places are among these
    L = [(CASES[n][2], F, at) for n in CASES for F, at, _, _ in states(n, np.arange(-90, 155.1, 15.0))]
    use = lambda k, play: max(pl.mises(two_supports(pl, F, at, k, play)[0], sub).max() * need for need, F, at in L) / C.SY["plate7075"]

    def edge(f, a, b):                                              # f(a) < 1 holds; b: far beyond any bearing
        if f(b) < 1:
            return b
        for _ in range(9):
            c = math.sqrt(a * b)
            a, b = (c, b) if f(c) < 1 else (a, c)
        return a
    soft = edge(lambda t: use(M * 1000 / t, 0.0), 1e-3, 0.2)        # all of it springs
    loose = edge(lambda t: use(K_TILT, max(t - M * 1000 / K_TILT, 0.0)), 5e-3, 0.2)      # all of it is play, but for K_TILT
    h = [tilt_61810(M, Z, c, g)[0] * 1e3 for Z in (24, 30) for c in (.006, .023) for g in (.515, .535)]      # balls: assumed; clearance class CN; usual grooves
    print(f"\nthe plate alone is the proof, and that is only safe because the RS04's bearing takes moment; its maker states no stiffness. Test on the first actuator before it is"
          f"\nbuilt in: {M:.0f} N m of tilt on its output, a bar across it, {M / .4:.0f} N along its axis 400 mm out, one way and the other."
          f"\n   the plate keeps its factors up to {soft * 1e3:.1f} mrad if all of that is spring, {loose * 1e3:.1f} mrad if it is play"
          f"\n   counted with here: {(PLAY + M * 1000 / K_TILT) * 1e3:.1f} mrad; calculated for a 61810 (Hertz): {min(h):.1f} ... {max(h):.1f} mrad", flush=True)
    light = max(tilt_61810(M_PLAY, Z, c, g)[0] for Z in (24, 30) for c in (.006, .023) for g in (.515, .535))
    print(f"   pass marks, dial gauge on the bar 200 mm out, difference between the two readings (the bar's own bending taken off): at most {gauge(M):.1f} mm at {M:.0f} N m, and at most {gauge(M_PLAY):.1f} mm"
          f"\n   at {M_PLAY:.0f} N m ({M_PLAY / .4:.0f} N), which limits the play (a 61810 at the loose end of its class: {400 * light:.1f})", flush=True)


def gauge(M, tilt=None):
    return 400 * (tilt or PLAY + M * 1000 / K_TILT)                 # 200 mm out, both ways


# ------------------------------------------------------------------------------------------------ clearances of the bent robot
def field(pl, V_):
    """Displacements of points beside the plate for the six unit loads: rigid motion of the plate around each of them."""
    g, inv = np.unique(np.round(V_[:, [0, 2]] / 8) * 8, axis=0, return_inverse=True)
    out, tree = np.zeros((6, len(V_), 3)), cKDTree(pl.P[:, [0, 2]])
    for i, c in enumerate(g):
        m = tree.query_ball_point(c, 12.0)
        m = m if len(m) > 30 else tree.query(c, 60)[1]
        o = pl.P[m].mean(0)
        s = np.linalg.lstsq(rigid(pl.P[m] - o), pl.U[:, m].reshape(6, -1).T, rcond=None)[0]
        w = np.flatnonzero(inv.ravel() == i)
        out[:, w] = (rigid(V_[w] - o) @ s).T.reshape(6, -1, 3)
    return out


class _BentGeometry:
    """Lazy FCL bodies for one solution of Scene.bend, never for a whole arm angle.

    Only the unloaded distances in Scene.worst depend on the angle alone.
    A new force, bearing stiffness or play requires a new instance. Keep the
    two roles separate: the arm moves rigidly first, the supports do not.
    """
    def __init__(self, scene, v, R0, t0, move):
        self.scene, self.v = scene, v
        self.R0, self.t0, self.move = R0, t0, move
        self._motions, self._supports, self._arms = {}, {}, {}

    def moves(self, name):
        if name not in self._motions:
            self._motions[name] = self.scene.moves(name, self.v)
        return self._motions[name]

    def support(self, b):
        if b not in self._supports:
            self._supports[b] = self.scene.bent(b, self.v)
        return self._supports[b]

    def gap(self, a, b):
        if a not in self._arms:
            X = a.V @ self.R0.T + self.t0
            self._arms[a] = W.Body(a.name, X + self.move(X), a.F, a.err)
        return W.dist(self._arms[a], fcl.Transform(), self.support(b))


class Scene:
    """One arm (sd 1: front, -1: rear) with everything near it. The front one is turned half a turn about z: it then stands where the rear one is, on a plate like plate_L."""
    def __init__(self, pl, sd, all_, P, m):
        arm, base, _, wheel, mast, ok = all_
        self.pl, self.sd, h = pl, sd, np.array((-sd, -sd, 1.0))
        turned = lambda b: b if sd < 0 else W.Body(b.name, b.V * h, b.F, b.err)
        t, far, near = A.TAG[sd], A.FAR[sd], A.NEAR[sd]
        if sum(b.name == near for b in base + mast) != 1:
            raise RuntimeError(f"expected exactly one near plate {near}")

        def obstacle(b):
            # The near plate is stationary. Refine before turning the front
            # scene (which loses the solid) and before the radial prune.
            # Leave the original mesh and OCC cache for the other arm's solve.
            if b.name != near:
                return turned(b)
            if not math.isfinite(b.err) or b.err < 0:
                raise RuntimeError(f"invalid mesh allowance for {near}")
            if b.err <= W.TOL:
                return turned(b)
            if b.shape is None:
                raise RuntimeError(f"missing solid for plate refinement: {near}")
            vertices, faces = W.tri(b.shape.copy(), W.TOL)
            print(f"refined {near} (near): {b.err:.5f} mm to {W.TOL:.5f} mm", flush=True)
            return W.Body(near, vertices * h if sd > 0 else vertices, faces, W.TOL)

        base, self.arm = [obstacle(b) for b in base + mast], [turned(b) for b in arm[sd]]
        has = lambda n: {next(iter(p - {n})) for p in ok if n in p and len(p) == 2}
        self.N = {b.name: b for b in base}
        self.rides = ({far} | has(far) | {x for n in has(far) if n.startswith((f"arm_act_{t}", f"arm_ring_{t}")) for x in has(n)}) & set(self.N) - (has(near) - {far})
        if near in self.rides:
            raise RuntimeError(f"near plate {near} moves in this load model")
        self.U = {n: field(pl, self.N[n].V) for n in self.rides}
        self.few = {n: u[:, ::max(1, u.shape[1] // 400)] for n, u in self.U.items()}
        self.far, c = far, (C0[0], 0, 0)
        reg = {b.name: b.region(c) for b in base}
        self.pairs = [(a, b) for a in self.arm for ra in [a.region(c)] for b in base if frozenset((a.name, b.name)) not in ok and W.gap(ra, reg[b.name]) < 9.0]
        env = [turned(W.Body(n, *W.rings(V_, F, (0, 0, 0), 0.25), e)) for s in (1, -1) for n, V_, F, e in wheel[s] if np.abs(V_[:, 1]).min() < 110]
        self.wheels = [(d, w, self.N[n]) for w in env for n in self.rides if frozenset((w.name, n)) not in ok for d in [W.dist(w, fcl.Transform(), self.N[n])] if d < 9.0]
        q = [(m[n], h * P[n].shape.Center().toTuple()) for n in m if P[n].body in (f"arm{t}", f"tip{t}")]
        self.m = sum(a for a, _ in q)
        self.c = sum(a * p for a, p in q) / self.m
        self.l = math.hypot(self.c[0] - C0[0], self.c[2])
        self.title = "front arm" if sd > 0 else "rear arm"
        print(f"\n{self.title}: {len(self.rides)} parts ride on its plate; {len(self.pairs)} pairs with the arm, {len(self.wheels)} with the wheels; {self.m:.2f} kg, centre of mass {self.l:.0f} mm out", flush=True)

    def moves(self, n, v):
        return 1.1 * np.linalg.norm(np.tensordot(v, self.few[n], 1), axis=1).max() if n in self.few else 0.0

    def bent(self, b, v):
        return W.Body(b.name, b.V + np.tensordot(v, self.U[b.name], 1), b.F, b.err) if self.moves(b.name, v) > .01 else b

    def loads(self, name):
        """-> force, point, tag of the state, distance along the arm."""
        if name in CASES:
            yield from states(name, np.arange(-90, 45.1, 5.0), (-1.0, 0.0, 1.0), "F" if self.sd > 0 else "R")
            return
        for a in np.r_[np.arange(45, 153.1, 4.0), S.STOW_DEG - 1] if name == MOVING else [S.STOW_DEG]:
            e, n = axes(a)
            for d in [np.array((0, s, 0)) for s in (1.0, -1.0)] + [n, -n] + [(s * n + np.array((0, t, 0))) / 2 ** .5 for s in (1, -1) for t in (1, -1)]:
                yield 5 * 9.81 * self.m * d, C0 * (1, 0, 1) + self.l * e + (0, self.c[1], 0), (a, 0.0, self.c[1], int(np.sign(d[1]))), self.l

    def bend(self, F, at, q, l0, k, play=PLAY):
        """-> loads on the ring, motion of the hub, placement of the unloaded arm, displacement of points of the arm, force on the rest."""
        (e, n), T0 = axes(q), W.spin(-1, q)

        def state(Fr):
            L = list(zip(np.atleast_2d(F), np.atleast_2d(at), np.atleast_1d(l0))) + ([(np.array((0, Fr, 0)), C0 * (1, 0, 1) + A.STOP_S[1] * e + (0, -46.0, 0), A.STOP_S[1])] if Fr else [])
            v, uB, th, _, _, _ = two_supports(self.pl, np.array([x[0] for x in L]), np.array([x[1] for x in L]), k, play)

            def move(X):
                s = np.clip((X - C0) @ e - 25.0, 0, None)           # the tube starts 25 mm from the pivot
                u = uB + np.cross(th, X - C0 * (1, 0, 1) - (0, YB, 0))
                for f, _, l in [x for x in L if x[2] > 25]:
                    t = np.minimum(s, l - 25.0)
                    u = u + np.outer(t * t * (3 * (l - 25.0) - t) / 6 + np.maximum(s - l + 25.0, 0) * (l - 25.0) ** 2 / 2, np.array((0, f[1], 0)) / TUBE[0] / TUBE[1] + (f @ n) * n / TUBE[0] / TUBE[2])
                return u
            return v, uB, move
        v, uB, move, Fr = *state(0.0), 0.0
        if q == S.STOW_DEG:                                         # the tongue of the rest is in the tube's slot: it goes along only this far
            p = (C0 * (1, 0, 1) + A.STOP_S[1] * e + (0, -46.0, 0))[None]
            over = lambda mv, f: abs(mv(p)[0, 1]) - A.REST_GAP - abs(f) / K_REST
            if over(move, 0) > 0:
                lo, hi = 0.0, -2 * F[1]
                for _ in range(10):
                    Fr = (lo + hi) / 2
                    lo, hi = (Fr, hi) if over(state(Fr)[2], Fr) > 0 else (lo, Fr)
                v, uB, move = state(Fr)
        return v, uB, np.array(T0.getRotation()), np.array(T0.getTranslation()), move, Fr

    def gap(self, a, b, v, R0, t0, move):
        # A bench trial in touch() solves a fresh load for each pair.
        return _BentGeometry(self, v, R0, t0, move).gap(a, b)

    def worst(self, name, k):
        """-> largest motions of plate, hub, arm's end (mm), largest force on the rest (N), smallest distance of every pair."""
        free, best, big = {}, {}, np.zeros(4)
        for F, at, tag, l0 in self.loads(name):
            v, uB, R0, t0, move, Fr = self.bend(F, at, tag[0], l0, k)
            state = _BentGeometry(self, v, R0, t0, move)
            if tag[0] not in free:
                T0 = fcl.Transform(R0, t0)
                free[tag[0]] = [r for r in ((W.dist(a, T0, b), a, b) for a, b in self.pairs) if r[0] < 14]
            big = np.maximum(big, (state.moves(self.far), np.linalg.norm(uB), np.linalg.norm(move((C0 * (1, 0, 1) + S.ARM_L * axes(tag[0])[0])[None])), abs(Fr)))
            reach = {}
            for d0, a, b in free[tag[0]]:
                if a.name not in reach:
                    reach[a.name] = 1.03 * np.linalg.norm(move(a.V[::max(1, len(a.V) // 300)] @ R0.T + t0), axis=1).max()
                if d0 - reach[a.name] - state.moves(b.name) <= min(3.0, best.get((a.name, b.name), (9,))[0]):
                    best[a.name, b.name] = min(best.get((a.name, b.name), (9,)), (state.gap(a, b), d0, tag))
            for d0, w, b in self.wheels:
                motion = state.moves(b.name)
                if motion > .05 and d0 - motion < min(3.0, best.get((w.name, b.name), (9,))[0]):
                    best[w.name, b.name] = min(best.get((w.name, b.name), (9,)), (W.dist(w, fcl.Transform(), state.support(b)), d0, tag))
        return big, sorted((*x, *n) for n, x in best.items())

    def touch(self, name, tag, a, b):
        """The bench test's readings (rad) at which this pair would touch in this state: a softer bearing, one with more play."""
        a, b = (next(p for p in q if p.name == n) for q, n in ((self.arm, a), (self.N.values(), b)))
        L, out = [x for x in self.loads(name) if x[2][0] == tag[0]], {}
        for what, kp in (("softer", lambda t: (M_TEST * 1000 / (t - PLAY), PLAY)), ("more play", lambda t: (K_TILT, t - M_TEST * 1000 / K_TILT))):
            lo, hi = PLAY + M_TEST * 1000 / K_TILT, .06
            for _ in range(8):
                c = (lo + hi) / 2
                g = min(self.gap(a, b, v, R0, t0, move) for F, at, q, l0 in L for v, _, R0, t0, move, _ in [self.bend(F, at, q[0], l0, *kp(c))])
                lo, hi = (c, hi) if g > 0 else (lo, c)
            out[what] = lo
        return out


def clearances(pl, names=(*CASES, MOVING, STOWED)):
    """-> pairs that touch or have less than ROOM with the bearing that is allowed; for the soft one it is only printed."""
    all_ = list(W.bodies(["wheel", "body", "arm"]))
    all_[5] = W.by_design(all_[5])
    P, _, m = C.built(("arm",))
    sc = {sd: Scene(pl, sd, all_, P, m) for sd in (-1, 1)}
    keys = [(n, k, sd) for n in names for k in (K_TILT, K_LOW) for sd in sc]
    R, bad = dict(spread(lambda key: (key, sc[key[2]].worst(*key[:2])), keys)), 0
    for (name, k, sd), (big, r) in R.items():
        print(f"\n{name}, {sc[sd].title}, bearing {k:.0e} N mm/rad{'' if k == K_TILT else ' (would fail the bench test: for information)'}: plate moves up to {big[0]:.2f} mm, hub {big[1]:.2f},"
              f" end of the arm {big[2]:.2f}{f'; {big[3]:.0f} N on the rest' if big[3] else ''}")
        for d, d0, tag, a, b in r[:6]:
            print(f"   {d:5.2f} mm left of {d0:5.2f}  {a:24s} {b:24s} {say(tag)}{'   TOUCHES' if d <= 0 else f'   < {ROOM[name]}' if d < ROOM.get(name, 0.0) else ''}", flush=True)
        bad += sum(x[0] <= 0 or x[0] < ROOM.get(name, 0.0) for x in r) if k == K_TILT else 0
    # the closest place of each case with a worse bearing: at which reading of the bench test would it touch?
    near = [(next(x for x in r if x[3] in {a.name for a in sc[sd].arm}), n, sd) for (n, k, sd), (_, r) in R.items() if k == K_TILT]
    d, name, sd = min(near)
    print(f"\nsmallest gap under load: {d[0]:.2f} mm, {d[3]} / {d[4]}, {name}, {sc[sd].title} at {d[2][0]:.0f} deg\nbench test: assumed and allowed {gauge(M_TEST):.1f} mm on the gauge; they would touch at")
    for (d, name, sd), t in spread(lambda x: (x, sc[x[2]].touch(x[1], *x[0][2:])), near):
        print(f"   {gauge(0, t['softer']):5.1f} mm (softer), {gauge(0, t['more play']):5.1f} mm (more play)   {d[3]} / {d[4]}, {name}")
    return bad


if __name__ == "__main__":
    pl = Plate()
    print(f"plate: {len(pl.P)} nodes; ring turns {pl.C[3, 3] * 1e3:.3f} mrad per N m about x, {pl.C[5, 5] * 1e3:.3f} about z")
    bad = stress(pl)
    pass_mark(pl)
    if "--stress" not in sys.argv:
        q = A.pt(A.at(1), (A.STOP_S[1], 0, A.HW + A.STOP_R))
        assert math.hypot(q.x - B.REST[0], q.z - B.REST[1]) < 0.1    # the plate has its pad where the rest stands
        bad += clearances(pl)
    print("\nPLATE HOLDS, NOTHING TOUCHES" if not bad else f"\n{bad} BELOW")
    sys.exit(1 if bad else 0)
