"""
The far side plate (it carries the arm's actuator) under the arm's loads at EVERY arm angle, and the clearances of the robot bent by them.
    python3 mk3/cad/calc_plate.py [--stress]                    # exits non-zero below a safety factor of iface.py's cases, or when something touches

Six unit loads on the actuator's ring are solved once (CalculiX); every state is a sum of them: LC5, LC7, LC7b, both wheels of the tip, both senses of the side
force, arm from stop to stop, motor from full torque one way to full torque the other way.
 stress      plate alone, as if the arm had no trunnion in the near plate (in fact that one takes most of the bending). Then, for information, with the trunnion:
             the actuator holds its output in one deep-groove bearing 61810 (vendor's STEP), counted as a pin that tilts freely by 3 mrad and then with K_TILT.
             Both numbers are assumptions, no data sheet gives them; the lower stiffness, which the bench test would not pass, shows how much depends on them. Without any
             moment in that bearing the plate would carry MORE than "alone": pass_mark() says how far it may tilt, to be measured on the first actuator
 clearance   arm on the ground (up to 45 deg above the horizontal): the full cases. Folded: 5 g on the arm's own mass. The plate and what is screwed to it move with the
             plate's own displacements, the arm with its hub and with the bending of its tube; then the distances are measured again
"""
import multiprocessing
import subprocess
import sys
import tempfile

import fcl
import gmsh
import numpy as np
from scipy.spatial import cKDTree

import body as B
import calc_body as C
import iface as I
import sweep as W
from base import *

C0 = np.array((-S.PIVOT_X, 45.0, 0.0))                              # ring's face; the rear arm is the one on the left plate
YB, YT = -27.0, -62.0                                               # output bearing, trunnion's bearing
YW = [-y for y in S.TIP_Y]
K_TILT, K_LOW, PLAY, C_TRUNNION = 1e7, 3e6, 3e-3, 2.7e-5            # N mm/rad, rad, mm/N (near plate in its plane)
CASES = {"LC5": (300.0, 120.0, 1.5), "LC7": (C.LC7["F"], C.LC7["F_lateral"], 1.5), "LC7b": (515.0, 80.0, 1.2)}      # force in the arm's plane, sideways, factor
FOLDED = "folded, 5 g on the arm itself"
M_TEST, M_PLAY = 60.0, 4.0                                          # N m, bench test of the actuator's bearing: above what the arm asks of it; light load that shows the play
TUBE = (69e3, (30 * 20 ** 3 - 24 * 14 ** 3) / 12, (20 * 30 ** 3 - 14 * 24 ** 3) / 12)      # E, I sideways, I in the arm's plane


# ------------------------------------------------------------------------------------------------ unit loads
class Plate:
    def __init__(self, h=7.0):
        P, J, _ = C.built(("wheel", "arm", "body"))
        sh = solid(P["plate_L"].shape.intersect(box(-400, 30, 0, 100, -400, 400)).fuse(tube(44.0, 59.0, (C0[0], 45, 0), (C0[0], 60, 0))))      # nothing is stressed beyond the clamped hub
        at = [(j.seat[0], j.seat[2]) for j in J.values() if j.name.startswith(("pan_screw_L", "deck_screw_L", "bulkhead_screw")) and j.seat[1] > 0 and j.seat[0] < 30]
        near = lambda r: np.min([np.hypot(x - a, z - b) for a, b in at], axis=0) < r
        with tempfile.TemporaryDirectory(prefix="plate_") as tmp:
            ids, T = self.mesh(sh, h, tmp)
            x, y, z = self.P.T
            self.top = (y < 45.01) & (np.hypot(x - C0[0], z) < 60)
            self.ok = ~(near(9.0) | (np.hypot(x, z) < 62) | (np.hypot(x - C0[0], z) < 60))      # not judged: under the screw heads and the two rings
            self.run(ids, T, ids[(near(5.5) | (np.hypot(x, z) < 58)) & (y < 60.01)], tmp)
        self.inv, A = {}, rigid(self.P[self.top] - C0)
        self.C = np.array([np.linalg.lstsq(A, u[self.top].reshape(-1), rcond=None)[0] for u in self.U]).T      # motion of the ring (mm, rad) per unit load

    def mesh(self, sh, h, tmp):
        cq.exporters.export(cq.Workplane(obj=sh), f"{tmp}/p.step")
        gmsh.initialize(["-nt", "1"], interruptible=False)
        for k, v in (("General.Terminal", 0), ("Mesh.MeshSizeMax", h), ("Mesh.MeshSizeMin", h / 5), ("Mesh.MeshSizeFromCurvature", 12), ("Mesh.HighOrderOptimize", 1)):
            gmsh.option.setNumber(k, v)
        gmsh.model.occ.importShapes(f"{tmp}/p.step")
        gmsh.model.occ.synchronize()
        gmsh.model.mesh.generate(3)
        gmsh.model.mesh.setOrder(2)
        tags, X, _ = gmsh.model.mesh.getNodes()
        et, _, en = gmsh.model.mesh.getElements(3)
        T = en[list(et).index(11)].reshape(-1, 10).astype(int)[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
        gmsh.finalize()
        ids, pos = np.unique(T), np.full(int(tags.max()) + 1, -1)
        pos[tags.astype(int)] = np.arange(len(tags))
        self.P = X.reshape(-1, 3)[pos[ids]]
        return ids, T

    def run(self, ids, T, hold, tmp):
        n, r = ids[self.top], self.P[self.top] - C0
        L = [np.tile(np.eye(3)[k] / len(n), (len(n), 1)) for k in range(3)]
        for a in np.eye(3):                                         # 1 N m about a: tangential, growing with the radius
            q = r - np.outer(r @ a, a)
            L.append(np.cross(a, q) * 1000 / (q * q).sum())
        with open(f"{tmp}/p.inp", "w") as o:
            o.write("*NODE,NSET=ALL\n" + "".join(f"{i},{q[0]:.6f},{q[1]:.6f},{q[2]:.6f}\n" for i, q in zip(ids, self.P)))
            o.write("*ELEMENT,TYPE=C3D10,ELSET=E\n" + "".join(f"{k + 1}," + ",".join(map(str, t)) + "\n" for k, t in enumerate(T)))
            o.write("*MATERIAL,NAME=M\n*ELASTIC\n69000,0.33\n*SOLID SECTION,ELSET=E,MATERIAL=M\n*BOUNDARY\n" + "".join(f"{i},1,3\n" for i in hold))
            for f in L:                                             # times 100: more digits in the result file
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


def spread(f, keys, procs=max(1, (os.cpu_count() or 2) // 2)):
    """f(key) for every key in forked processes, results in order."""
    global _f
    _f = f
    with multiprocessing.get_context("fork").Pool(min(procs, len(keys))) as p:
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


# ------------------------------------------------------------------------------------------------ statics of the arm
def on_ring(F, at):
    """Force at a point -> force (N) and moment (N m) on the ring's face."""
    return np.r_[F, np.cross(at - C0, F) / 1000]


def axes(q):
    a = math.radians(180 - q)                                       # the rear arm points to -x
    return np.array((math.cos(a), 0, math.sin(a))), np.array((-math.sin(a), 0, math.cos(a)))


def states(name, qs, shares=(-1.0, -.5, 0.0, .5, 1.0)):
    """-> force, point, (arm angle, share of the motor's torque, y of the wheel, sense of the side force), its distance along the arm."""
    W_, H, _ = CASES[name]
    T = I.LOADS["LC5 arm at peak torque"]["T"] * 1000 / S.ARM_L
    for q in qs:
        e, n = axes(q)
        for t in shares if W_ > T + 1 else (-1.0, 1.0):
            f = (T * t * n - math.sqrt(max(0, W_ ** 2 - (T * t) ** 2)) * e) / W_      # what the motor can not hold across the arm goes along it, toward the pivot
            for y in YW:
                for s in (1, -1):
                    yield W_ * f + np.array((0, s * H, 0)), C0 * (1, 0, 1) + S.ARM_L * e + (0, y, 0) - S.TIP_R * f, (q, t, y, s), S.ARM_L


def two_supports(pl, F, at, k=K_TILT, play=PLAY):
    """-> loads on the ring, motion of the hub at its bearing, its tilt, force of the trunnion, moment in the actuator's bearing (N m)."""
    B_, Q = C0 * (1, 0, 1) + (0, YB, 0), C0 * (1, 0, 1) + (0, YT, 0)

    def res(w, F, at, off):                                         # w: force of the trunnion (x, z), tilt of the hub (about x, z)
        R, th = np.array((w[0], 0, w[1])), np.array((w[2], 0, w[3]))
        v = on_ring(F, at) + on_ring(R, Q)
        m = pl.C @ v
        d = th - (m[3], 0, m[5])
        u = m[:3] + np.cross(m[3:], B_ - C0) + np.cross(th, Q - B_)
        M = np.cross(at - B_, F) + np.cross(Q - B_, R) - k * (d - off)
        return np.array((u[0] + C_TRUNNION * R[0], u[2] + C_TRUNNION * R[2], M[0] / 1e4, M[2] / 1e4)), v, m, d, R
    o = np.zeros(3)
    if k not in pl.inv:
        pl.inv[k] = np.linalg.inv(np.array([res(e, o, C0, o)[0] for e in np.eye(4)]).T)
    off = o
    for _ in range(80):
        w = -pl.inv[k] @ res(np.zeros(4), F, at, off)[0]
        _, v, m, d, R = res(w, F, at, off)
        new = d / max(np.linalg.norm(d), 1e-12) * play
        if np.linalg.norm(new - off) <= 1e-3 * play:
            break
        off = (off + new) / 2
    return v, m[:3] + np.cross(m[3:], B_ - C0), np.array((w[2], m[4], w[3])), np.linalg.norm(R), k * np.linalg.norm(d - off) / 1000


def stress(pl):
    """-> cases below their factor."""
    lim = np.array([600, 130, 600, 60, 120, 90.0])[:, None]
    sub = np.flatnonzero(pl.ok)
    sub = sub[(np.abs(pl.S[:, sub]).max(2) * lim).sum(0) > 40]      # the others can not come near the worst

    def one(key):
        name, k = key
        best, top = (0,), 0.0
        for F, at, tag, _ in states(name, np.arange(-90, 155.1, 5.0)):
            v, _, _, R, M = two_supports(pl, F, at, k) if k else (on_ring(F, at), 0, 0, 0.0, 0.0)
            q = pl.mises(v, sub)
            i, top = int(q.argmax()), max(top, M)
            if q[i] > best[0]:
                best = (q[i], pl.P[sub[i]].round(0).tolist(), tag, R)
        return name, k, best, top
    bad = most = 0
    for name, k, best, top in spread(one, [(n, k) for n in CASES for k in (0, K_TILT, K_LOW)]):
        sf, need = C.SY["al"] / best[0], CASES[name][2]
        bad, most = bad + (sf < need), max(most, top)
        print(f"{name:5s} {f'with trunnion, {k:.0e} N mm/rad' if k else 'plate alone':34s} {best[0]:6.1f} MPa at {str(best[1]):24s} SF {sf:5.2f} (needs {need}){' LOW' if sf < need else ''}   arm {best[2][0]:.0f} deg, "
              f"motor {best[2][1]:+.1f}, wheel y {best[2][2]:.0f}, side {best[2][3]:+d}" + (f"; trunnion {best[3]:.0f} N; bearing 61810 at most {top:.0f} N m in any state" if k else ""), flush=True)
    most = max([most] + [two_supports(pl, F, at, 1e10, 0.0)[4] for n in CASES for F, at, _, _ in states(n, np.arange(-90, 155.1, 5.0))])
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
    use = lambda k, play: max(pl.mises(two_supports(pl, F, at, k, play)[0], sub).max() * need for need, F, at in L) / C.SY["al"]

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


def clearances(pl):
    arm, base, _, wheel, mast, ok = W.bodies(["wheel", "body", "arm"])
    ok, base, arm = W.by_design(ok), base + mast, arm[-1]
    has = lambda n: {next(iter(p - {n})) for p in ok if n in p and len(p) == 2}
    N = {b.name: b for b in base}
    rides = ({"plate_L"} | has("plate_L") | {x for n in has("plate_L") if n.startswith(("arm_act_R", "arm_ring_R")) for x in has(n)}) & set(N) - (has("plate_R") - {"plate_L"})
    U = {n: field(pl, N[n].V) for n in rides}
    few = {n: u[:, ::max(1, u.shape[1] // 400)] for n, u in U.items()}
    moves = lambda n, v: 1.1 * np.linalg.norm(np.tensordot(v, few[n], 1), axis=1).max() if n in few else 0.0
    bent = lambda b, v: W.Body(b.name, b.V + np.tensordot(v, U[b.name], 1), b.F, b.err)
    c = (C0[0], 0, 0)
    reg = {b.name: b.region(c) for b in base}
    pairs = [(a, b) for a in arm for ra in [a.region(c)] for b in base if frozenset((a.name, b.name)) not in ok and W.gap(ra, reg[b.name]) < 9.0]
    env = [W.Body(n, *W.rings(V_, F, (0, 0, 0), 0.25), e) for sd in (1, -1) for n, V_, F, e in wheel[sd] if np.abs(V_[:, 1]).min() < 110]
    wp = [(d, w, N[n]) for w in env for n in rides if frozenset((w.name, n)) not in ok for d in [W.dist(w, fcl.Transform(), N[n])] if d < 9.0]
    P, _, m = C.built(("arm",))
    q = [(m[n], P[n].shape.Center().toTuple()) for n in m if P[n].body in ("armR", "tipR")]
    ma = sum(a for a, _ in q)
    cm = sum(a * np.array(p) for a, p in q) / ma
    sa = math.hypot(cm[0] - C0[0], cm[2])
    print(f"\n{len(rides)} parts ride on the plate; {len(pairs)} pairs with the arm, {len(wp)} with the wheels; arm {ma:.2f} kg, {sa:.0f} mm out")

    def folded():
        for a in np.arange(45, 155.1, 5.0):
            e, n = axes(a)
            for d in [np.array((0, s, 0)) for s in (1.0, -1.0)] + [n, -n] + [(s * n + np.array((0, t, 0))) / 2 ** .5 for s in (1, -1) for t in (1, -1)]:
                yield 5 * 9.81 * ma * d, C0 * (1, 0, 1) + sa * e + (0, cm[1], 0), (a, 0.0, cm[1], int(np.sign(d[1]))), sa

    def bend(F, at, q, l0, k, play=PLAY):
        """-> loads on the ring, motion of the hub, placement of the unloaded arm, displacement of points of the arm."""
        v, uB, th, _, _ = two_supports(pl, F, at, k, play)
        (e, n), T0, l_ = axes(q), W.spin(-1, q), l0 - 25.0

        def move(X):
            s = np.clip((X - C0) @ e - 25.0, 0, None)               # the tube starts 25 mm from the pivot
            t = np.minimum(s, l_)
            f = t * t * (3 * l_ - t) / 6 + np.maximum(s - l_, 0) * l_ ** 2 / 2
            return uB + np.cross(th, X - C0 * (1, 0, 1) - (0, YB, 0)) + np.outer(f, np.array((0, F[1], 0)) / TUBE[0] / TUBE[1] + (F @ n) * n / TUBE[0] / TUBE[2])
        return v, uB, T0, np.array(T0.getRotation()), np.array(T0.getTranslation()), move

    def gap(a, b, v, R0, t0, move):
        X = a.V @ R0.T + t0
        return W.dist(W.Body(a.name, X + move(X), a.F, a.err), fcl.Transform(), bent(b, v) if moves(b.name, v) > .01 else b)

    def one(key):
        name, k = key
        unbent, best, big = {}, {}, [0.0, 0.0, 0.0]
        for F, at, tag, l0 in folded() if name == FOLDED else states(name, np.arange(-90, 45.1, 5.0), (-1.0, 0.0, 1.0)):
            v, uB, T0, R0, t0, move = bend(F, at, tag[0], l0, k)
            if tag[0] not in unbent:
                unbent[tag[0]] = [r for r in ((W.dist(a, T0, b), a, b) for a, b in pairs) if r[0] < 14]
            big = [max(p, q) for p, q in zip(big, (moves("plate_L", v), np.linalg.norm(uB), np.linalg.norm(move((C0 * (1, 0, 1) + S.ARM_L * axes(tag[0])[0])[None]))))]
            far = {}
            for d0, a, b in unbent[tag[0]]:
                if a.name not in far:
                    far[a.name] = 1.03 * np.linalg.norm(move(a.V[::max(1, len(a.V) // 300)] @ R0.T + t0), axis=1).max()
                if d0 - far[a.name] - moves(b.name, v) > min(3.0, best.get((a.name, b.name), (9,))[0]):
                    continue
                best[a.name, b.name] = min(best.get((a.name, b.name), (9,)), (gap(a, b, v, R0, t0, move), d0, tag))
            for d0, w, b in wp:
                if moves(b.name, v) > .05 and d0 - moves(b.name, v) < min(3.0, best.get((w.name, b.name), (9,))[0]):
                    best[w.name, b.name] = min(best.get((w.name, b.name), (9,)), (W.dist(w, fcl.Transform(), bent(b, v)), d0, tag))
        return name, k, big, sorted((*x, *n) for n, x in best.items())
    bad, least = 0, (9e9,)
    for name, k, big, r in spread(one, [(n, k) for k in (K_TILT, K_LOW) for n in (*CASES, FOLDED)]):
        print(f"\n{name}, bearing {k:.0e} N mm/rad{'' if k == K_TILT else ' (would fail the bench test: for information)'}: plate moves up to {big[0]:.2f} mm, hub {big[1]:.2f}, end of the arm {big[2]:.2f}")
        for d, d0, tag, a, b in r[:6]:
            print(f"   {d:5.2f} mm left of {d0:5.2f}  {a:24s} {b:24s} arm {tag[0]:.0f} deg, motor {tag[1]:+.0f}, side {tag[3]:+d}{'   TOUCHES' if d <= 0 else ''}", flush=True)
        if k == K_TILT:
            bad, least = bad + sum(x[0] <= 0 for x in r), min(least, (*r[0], name))
    print(f"\nsmallest gap under load: {least[0]:.2f} mm, {least[3]} / {least[4]}, {least[5]}, arm {least[2][0]:.0f} deg")
    # the same place with a worse bearing: at which reading of the bench test would it touch?
    a, b = (next(p for p in q if p.name == n) for q, n in ((arm, least[3]), (base, least[4])))
    L = [x for x in (folded() if least[5] == FOLDED else states(least[5], [least[2][0]], (-1.0, 0.0, 1.0)))]
    touch = {}
    for what, kp in (("softer", lambda t: (M_TEST * 1000 / (t - PLAY), PLAY)), ("more play", lambda t: (K_TILT, t - M_TEST * 1000 / K_TILT))):
        lo, hi = PLAY + M_TEST * 1000 / K_TILT, .06
        for _ in range(9):
            c_ = (lo + hi) / 2
            g = min(gap(a, b, v, R0, t0, move) for F, at, tag, l0 in L if tag[0] == least[2][0] for v, _, _, R0, t0, move in [bend(F, at, tag[0], l0, *kp(c_))])
            lo, hi = (c_, hi) if g > 0 else (lo, c_)
        touch[what] = lo
    print(f"bench test: assumed and allowed {gauge(M_TEST):.1f} mm on the gauge; they would touch at " + ", ".join(f"{gauge(0, t):.1f} mm ({w} than assumed)" for w, t in touch.items()))
    return bad


if __name__ == "__main__":
    pl = Plate()
    print(f"plate: {len(pl.P)} nodes; ring turns {pl.C[3, 3] * 1e3:.3f} mrad per N m about x, {pl.C[5, 5] * 1e3:.3f} about z")
    bad = stress(pl)
    pass_mark(pl)
    if "--stress" not in sys.argv:
        bad += clearances(pl)
    print("\nPLATE HOLDS, NOTHING TOUCHES" if not bad else f"\n{bad} BELOW")
    sys.exit(1 if bad else 0)
