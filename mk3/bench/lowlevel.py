"""
Benchmark of the low-level control (mk3/control/lowlevel.py) in MuJoCo. Every row is one manoeuvre with a limit, its measured
value, the deepest penetration of tyres / tips / body into the ground, and pass or fail.

    python mk3/bench/lowlevel.py                    # everything (about a quarter of an hour on two processes)
    python mk3/bench/lowlevel.py stops kerbs        # some parts, see PARTS
    python mk3/bench/lowlevel.py --mass 35 kerbs    # the same with a robot of that mass; --cg 17: and its centre of mass 17 mm higher;
                                                    # --cargo drawers | bay: full to the limit of use; --procs 1
    python mk3/bench/lowlevel.py --cases DIR kerbs  # keeps a file per case in DIR and does not run again what is there (one DIR per state of
                                                    # the code and per robot); needs only mk3/, and sim/ beside it for the uneven ground
    GYRA_MK3_SNAPSHOT=mk3/autonomy/tools/c7 python mk3/bench/lowlevel.py modes      # with a released controller; without it mk3/control
    python mk3/bench/lowlevel.py --dry kerbs        # print only; --only "a|b": only rows with a or b in their name, print only
Writes mk3/out/bench_lowlevel.json (rows, replaced part by part) and mk3/out/score_lowlevel.json (single numbers).
"""
import functools
import json
import math
import multiprocessing as mp
import os
import sys
import time

import mujoco
import numpy as np

H = os.path.dirname(os.path.abspath(__file__))
MK = os.path.abspath(os.environ.get("GYRA_MK3_SNAPSHOT", os.path.join(H, "..")))         # or a released controller: mk3/autonomy/tools/c7
sys.path[:0] = [MK, os.path.join(MK, "sim"), os.path.join(MK, "control")]
import arms as A  # noqa: E402
import estimator as E  # noqa: E402
import lowlevel as LL  # noqa: E402
import model as M  # noqa: E402
import worlds as WD  # noqa: E402

PARTS = ("stops", "turn", "slopes", "speed", "uneven", "kerbs", "stairs", "modes", "robust", "maps", "energy", "kerbs10", "stairs10", "ramble", "street")
DT, OUT = 0.002, os.path.join(H, "..", "out")
MODES = ("getup", "ball", "unfold", "drive", "climb", "fold", "weigh")
PEN = (3.0, 6.0)                               # mm a tyre may be deeper than its load compresses it: at rest, in impacts
PEN_TIP, PEN_BODY = 0.15, 0.0                  # mm: a tip wheel deeper than a real one is compressed by its force and its landing (above 0
                                               # only if half the time step does not make it more); the body with its arms
FALL, FALL4 = 0.22, 0.20                       # m the lowest point falls, empty and with 4 kg: what the wheels are made for (wheel calculation, 22 Dec; 0.29 before)
EDGE, FLAT = M.EDGE_LIMIT, (1440.0, 2180.0)  # N of a main wheel on an edge and upright on flat ground: 20,000 times, once
TILT = 15.0                                    # deg: leaning more than this a wheel stands on the edge of its tread
LOADS = (FLAT[0], 515.0, 383.0, 90.0)           # N below 15 Hz that the parts have been designed for: a main wheel, front tip, rear tip, a tip sideways
NOT_POSSIBLE = ["stand on 20°, heading 90° (across it): past its tip-over line, it stands across 16° and tips over from 17°"]
# N below 100 Hz on one arm's tip, (again and again, never): sideways; across the arm in its plane while its motor holds with more, less than 60 N m;
# in the arm's plane on the inner wheel, together with side (share + share < 1). Wheel calculation, 22 Dec: bearing of the trunnion, tube, flange
BLOW = dict(side=(250.0, 500.0), hard=(350.0, 420.0), soft=(480.0, 570.0), inner=570.0, along=(600.0, 570.0))      # along: front, rear, never above (cad/README.md)
NARROW = 10.0                                  # mm a tip would still have to go on its way before the arms could touch (beside each other they have 6.7 mm, by the CAD)
MAST = float(os.environ.get("MAST", 1))        # 0: the mast stays down, for comparison only
P_COMP = 38.0                                  # W: computer, LiDAR, cameras, drives idling
SEEDS = 20
STEP10, FLIGHTS = (45, 80, 120, 160, 200), ((130, 320), (150, 300), (170, 290))
C = {k: i for i, k in enumerate("t x y z v w pitch roll yaw vz speed tl tr tf tb qF qR mode pw pt pb gap lim ms fw ff fr fy tx to tf1 tn vl ml fe eL eR gL gR lean fa fs fc ra rs rc ia is ic ja js jc air meet".split())}
_b = M.load_masses()["base"]["mass"]
BASE, TOTAL = _b, M.Robot(M.build_xml()).mass
CARGO = dict(drawers=((2.0, (0.09, 0, -0.1395)), (2.0, (-0.09, 0, -0.1395))), bay=((2.0, (-0.08, 0, 0.068)),))       # limits of use; kg, m
deg, rad = math.degrees, math.radians


class Log:
    """One run: a row per control step."""

    def __init__(self, rows, robot, ll):
        self.a, self.r, self.ll = np.array(rows), robot, ll

    def __getitem__(self, k):
        return self.a[:, C[k]]

    def depth(self):
        """mm: deepest of tyres, tips, body; and at rest (95th percentile while the robot hardly moves)."""
        d = self.a[:, C["pw"]:C["pb"] + 1] * 1e3
        still = self["speed"] < 0.03
        return d.max(0), float(np.percentile(d[still].max(1), 95)) if still.sum() > 50 else 0.0

    def tip(self):
        """Of the moment when a tip wheel is deepest beyond what its force explains: excess, overlap (mm), force (N); the largest excess
        with landings judged as such; the fastest landing (m/s) and the mass behind it (kg)."""
        x, o, f = self.a[150:][int(np.argmax(self["tx"][150:]))][C["tx"]:C["tf1"] + 1]               # (0.3 s: it settles after being set down)
        k = int(np.argmax(self["vl"][150:])) + 150
        return [round(max(float(x), 0.0) * 1e3, 1), round(float(o) * 1e3, 1), round(float(f)), round(max(float(self["tn"][150:].max()), 0.0) * 1e3, 2),
                round(float(self["vl"][k]), 2), round(float(self["ml"][k]), 2)]

    def loads(self):
        """N: largest values of LOADS after a 15 Hz low-pass."""
        f, y, top = self.a[:, C["fw"]:C["fy"] + 1], np.zeros(4), np.zeros(4)
        a = 1 - math.exp(-2 * math.pi * 15 * DT)
        for x in f:
            y += a * (x - y)
            np.maximum(top, y, out=top)
        return [round(float(v)) for v in top]

    def arm_series(self, hz=100):
        """N below `hz`, (step, front or rear, along or side or across): load of an arm's two tip wheels in the arm's axes: along it
        (+ pulls), sideways (along the tip's axle, + left), across it in its plane; then the same (front, rear) of the inner wheel alone."""
        a, y, o = 1 - math.exp(-2 * math.pi * hz * DT), np.zeros(12), []
        for x in self.a[:, C["fa"]:C["jc"] + 1]:
            y = y + a * (x - y)
            o.append(y)
        return np.array(o).reshape(-1, 4, 3)

    def arm(self, hz=100):
        """{front, rear: {along, side, across: the three loads when that one is largest}}."""
        o = self.arm_series(hz)
        return {n: {q: [round(float(v)) for v in o[int(np.abs(o[:, i, j]).argmax()), i]] for j, q in enumerate(("along", "side", "across"))}
                for i, n in enumerate(("front", "rear"))}

    def blows(self):
        """Short blows on a tip (below 100 Hz) against BLOW. side, across, inner: largest share of what the arm takes again and again (inner: both at
        once on the inner wheel); again: blows above that; never: largest share of what it must never get; N: (sideways, across), lasting: N below
        15 Hz across the arm in its plane."""
        o = self.arm_series(100)
        hard = np.abs(np.stack([self["tf"], self["tb"]], 1)) > 60.0                  # N m of the arm's motor
        u, s, c = np.abs(o[:, :2]).transpose(2, 0, 1)
        i = np.abs(o[:, 2:, 1]) / BLOW["side"][0] + np.hypot(o[:, 2:, 0], o[:, 2:, 2]) / BLOW["inner"]
        lim = lambda k: np.where(hard, BLOW["hard"][k], BLOW["soft"][k])  # noqa: E731
        q = np.stack([s / BLOW["side"][0], c / lim(0), i])
        return dict(zip(("side", "across", "inner"), map(float, q.max((1, 2)))), again=sum(often(q[:, :, k].max(0), 1.0) for k in (0, 1)),
                    never=float(max((s / BLOW["side"][1]).max(), (c / lim(1)).max(), (u / BLOW["along"]).max())), N=[round(float(s.max())), round(float(c.max()))],
                    lasting=round(float(np.abs(self.arm_series(15)[:, :2, 2]).max())))

    def edge(self):
        """N: largest load of one main wheel on an edge, low-passed likewise."""
        y = top = 0.0
        a = 1 - math.exp(-2 * math.pi * 15 * DT)
        for x in self["fe"]:
            y += a * (x - y)
            top = max(top, y)
        return round(top)

    def wheel(self):
        return wheel(self.a[:, C["eL"]:C["gR"] + 1], self["v"], self["lean"])


def often(f, lim):
    """How often a load goes above `lim` (and once back below 0.8 of it in between)."""
    n, on = 0, False
    for q in f:
        n, on = n + (q > lim and not on), q > (0.8 if on else 1.0) * lim
    return n


def wheel(x, v, lean):
    """Main wheels, each value as (contact force, the same below 15 Hz): largest load on an edge and on flat ground (N), how often above the
    limit for 20,000 times on km of way; and the largest load of one wheel while the robot leans more than TILT, with the lean (deg).
    x: rows of wheels()[1:], v: m/s, lean: rad."""
    x, a, y, lp = np.maximum(x, 0.0), 1 - math.exp(-2 * math.pi * 15 * DT), np.zeros(4), []
    for f in x:
        y = y + a * (f - y)
        lp.append(y)
    lp = np.array(lp)
    o = {}
    for name, i, lim in (("edge", 0, EDGE[0]), ("flat", 2, FLAT[0])):
        o[name] = [round(float(z[:, i:i + 2].max())) for z in (x, lp)]
        o[name + "_n"] = [sum(often(z[:, i + k], lim) for k in (0, 1)) for z in (x, lp)]
    lean = np.degrees(np.abs(lean))
    t = [np.where(lean > TILT, (z[:, :2] + z[:, 2:]).max(1), 0.0) for z in (x, lp)]
    k = int(np.argmax(t[0]))
    return dict(o, km=round(float(np.abs(v).sum()) * DT / 1e3, 5), tilt=[round(float(t[0][k])), round(float(t[1].max())), round(float(lean[k]), 1) if t[0][k] else 0.0])


def worst(W):
    """Several Log.wheel() in one: largest loads, all exceedances, all of the way."""
    W = W or [dict(edge=[0, 0], flat=[0, 0], edge_n=[0, 0], flat_n=[0, 0], km=0.0, tilt=[0, 0, 0.0])]
    o = {k: [f(w[k][i] for w in W) for i in (0, 1)] for k, f in (("edge", max), ("flat", max), ("edge_n", sum), ("flat_n", sum))}
    return dict(o, km=round(sum(w["km"] for w in W), 5), tilt=max((w["tilt"] for w in W)))


def arms(r):
    """N now on the front arm's tip (both wheels) along the arm, sideways, across it; the same for the rear arm; both again for the inner wheel alone."""
    F, f, d, inner = np.zeros((4, 3)), np.zeros(6), r.d, (r.gid["tipFi"], r.gid["tipRi"])
    k = r.carrier[d.contact.geom].max(1) if d.ncon else ()
    for i in np.flatnonzero(np.asarray(k) >= 2):
        M.mujoco.mj_contactForce(r.m, d, i, f)
        g = d.contact.frame[i].reshape(3, 3).T @ f[:3] * (1.0 if r.carrier[d.contact.geom[i, 1]] >= 0 else -1.0)
        F[k[i] - 2] += g
        if inner[k[i] - 2] in d.contact.geom[i]:
            F[k[i]] += g
    for i, (n, s) in enumerate((("armF", 1), ("armR", -1))):
        R, a = d.xmat[r.bid[n]].reshape(3, 3), rad(M.S.STOW_DEG)
        u = R @ (s * math.cos(a), 0.0, math.sin(a))
        for j in (i, i + 2):
            F[j] = F[j] @ u, F[j] @ R[:, 1], F[j] @ np.cross(u, R[:, 1])
    return F.ravel()


def wheels(r):
    """N now: the larger edge load of the two main wheels, then left and right on an edge, left and right on flat ground (or behind an edge), with their hard parts."""
    e, f, g = r.edge_loads(), np.zeros(6), np.zeros(2)
    for i in range(r.d.ncon):
        for k, w in enumerate(("wheelL", "wheelR")):
            if (r.gid[w] in r.d.contact.geom[i] or r.gid["cap" + w[5:]] in r.d.contact.geom[i]) and r.tread.kind[i] >= 0:
                M.mujoco.mj_contactForce(r.m, r.d, i, f)
                g[k] += f[0]
    return max(e), *e, *np.maximum(g - e, 0.0)


replay = []                                    # [t]: run() repeats a run to 60 ms before t, goes on from there with half the time step


class Replayed(Exception):
    """The same landing with half the time step: what the tip wheel is deeper than allowed (m)."""


@functools.lru_cache(None)
def weighed(mass, scale, payload, com, cg):
    """What the robot finds out about its centre of mass by shaking itself (m higher than it believes), noisy sensors."""
    xml, h = WD.flat()
    r = M.Robot(M.build_xml(xml, scale=scale, payload=payload, com_shift=(com, 0, cg * TOTAL / BASE)))
    WD.place(r, h, standing=False)
    ll, est, sen = LL.LowLevel(mass), E.Estimator(), M.Sensors(r, 7)
    for k in range(3000):
        r.apply(ll.step(est.update(sen.read(), 0.0), 0, 0, DT, h, request="weigh" if k == 0 else None))
        r.step()
        if k and ll.mode == "ball":
            break
    return ll.wbc.b.M, ll.up


SEEN = False                               # every run with the map as the robot makes it in the town, 20 mm off


def run(prog, world=None, x=0.0, y=0.0, yaw=0.0, mu=0.9, noise=False, seed=0, mass=None, scale=1.0, payload=0.0, com=0.0, hmap=None,
        push=None, until=None, standing=True, drop=None, cg=0.0, on=False, blind=False, cargo=None, doubt=None, room=((9.0, 9.0), True), climb=None, late=None, seen=None, smooth=0.0, lie=None):
    """prog: list of (seconds, v, w[, hold[, request]]). mass: kg, known to the controller; scale, payload, com (body's centre of
    mass, m): not known. noise: the estimator on noisy, late sensors instead of the true state; hmap: the height map the controller
    sees; push: (t, seconds, Fx, Fy); drop: seed of a fall from FALL in any attitude;
    cg: centre of mass of the whole robot higher than in the controller's tables (m), it weighs itself before unless blind;
    doubt: fix -> fix, what the localisation makes of the true pose (t, position, yaw), with noise;
    on: go on after a fall. cargo: key of CARGO, the robot weighs itself too. seen: (m, seed), the map is one as
    the robot makes it in the town, shifted by that. smooth: m/s, the given map says "smooth floor, known" (above 2.0: what it can, not what it may). late: ("armF" or "armR", rad/s it can do at most[, rad where it sticks, seconds])."""
    payload = CARGO[cargo] if cargo else payload
    xml, h = world or WD.flat()
    if mass:
        scale = mass / M.Robot(M.build_xml()).mass
    if SEEN and not seen and hmap is None:
        seen = (-0.02, 0.02)[seed % 2], seed
    if seen:
        hmap = WD.as_seen(h, (seen[0], 0.0), seen[1])
    r = M.Robot(M.build_xml(xml, mu=mu, scale=scale, payload=payload, com_shift=(com, 0, cg * TOTAL / BASE)))
    if lie is not None:                                        # on its side, at rest: 35 to 88 deg, any swing and heading
        rng = np.random.default_rng(lie)
        q = np.zeros(4)
        mujoco.mju_euler2Quat(q, np.array([rng.uniform(-math.pi, math.pi), rad(rng.uniform(35, 88)) * rng.choice((-1, 1)), rng.uniform(-1, 1)]), "zxy")
        r.d.qpos[2], r.d.qpos[3:7] = 0.7, q
        r.set_mast(0.0)
        mujoco.mj_forward(r.m, r.d)
        while r.d.ncon == 0 and r.d.qpos[2] > 0.1:
            r.d.qpos[2] -= 0.001
            mujoco.mj_forward(r.m, r.d)
        drop = lie
    elif drop is None:
        WD.place(r, h, x, y, yaw, standing)
    else:
        rng = np.random.default_rng(drop)
        q = rng.normal(size=4)
        r.d.qpos[2], r.d.qpos[3:7], r.d.qvel[:2] = LL.W.R + (FALL4 if cargo else FALL), q / np.linalg.norm(q), rng.uniform(-1, 1, 2)
        r.set_mast(0.0)
    if not MAST:
        r.set_mast(0.0)
    ll = LL.LowLevel(*weighed(mass, scale, payload, com, cg)) if (cg or cargo) and not blind else LL.LowLevel(mass)
    est, sen = (E.Estimator(), M.Sensors(r, seed)) if noise else (None, None)
    if noise and (drop is not None or lie is not None):
        est.reset(r.d.qpos[:3] + np.random.default_rng(seed).normal(0, 0.006, 3))      # (it knew where it was before it fell)
    rows, base, tau, sub, stuck = [], r.bid["base"], r.tau, 1, late[3] if late and len(late) > 2 else 0.0
    for p in prog:
        T, v, w, hold, req = (*p, *(False, None)[len(p) - 3:]) if len(p) < 5 else p
        for k in range(int(T / DT)):
            q = r.state()
            if noise:
                z = sen.read()
                s = est.update(dict(z, fix=doubt(z["fix"])) if doubt and z["fix"] is not None else z, ll.alpha, *([not ll.aloft.free] if hasattr(ll, "aloft") else []))        # (c6 has none)
            else:
                s = q
            if smooth:
                ll.smooth, ll.V_KNOWN = True, smooth
            a = time.thread_time()
            if climb:
                ll.climb_to = climb
            ll.free, ll.arms_free, ll.around = *room, 9.0 * room[1]                       # nobody is there
            tau = ll.step(s, v, w, DT, hmap or h, hold=hold, request=req if k == 0 else None)
            ms = 1e3 * (time.thread_time() - a)
            r.apply(tau, ll.mast * MAST)
            r.d.xfrc_applied[base, :2] = push[2:] if push and push[0] <= q["t"] < push[0] + push[1] else 0.0
            if replay and sub == 1 and q["t"] > replay[0] - 0.06:
                sub, r.m.opt.timestep, start = 2, DT / 2, len(rows)
            touch = []
            if late:
                i, can = r.jv[late[0]], late[1]
                if len(late) > 2 and stuck > 0 and abs(r.d.qpos[r.jq[late[0]]] - late[2]) < 0.04:
                    can, stuck = 0.0, stuck - DT
                r.d.qfrc_applied[i] = -min(max(abs(r.d.qvel[i]) - can, 0.0) * 200.0, 60.0) * math.copysign(1, r.d.qvel[i])
            for _ in range(sub):
                r.step()
                touch.append(r.tip_sink())
            rows.append([q["t"], *q["pos"], q["v"], q["w"], q["pitch"], q["roll"], q["yaw"], q["vz"], float(np.linalg.norm(r.d.qvel[:3])), *r.tau,
                         q["qF"], q["qR"], MODES.index(ll.mode), *r.depth(), r.tip_gap(), ll.limits()[1], ms, *r.loads(), *max(touch)[:3], *np.max(touch, 0)[3:], *wheels(r), q["lean"], *arms(r), float(A.air(q["qF"], q["qR"])), r.arms_meet()])
            if replay and q["t"] > replay[0] + 0.03:
                raise Replayed(max(x[C["tn"]] for x in rows[start:]))
            if until and until(q) or abs(q["lean"]) > 1.2 and drop is None and not on:
                return Log(rows, r, ll)
    return Log(rows, r, ll)


def row(part, name, ok, value, L, limit="", drop=False, **num):
    """One line of the table. drop: a fall, in which the body may touch the ground."""
    (d, rest), tip, F, wh = L.depth(), L.tip(), L.loads(), L.wheel()
    tq = L.a[:, C["tl"]:C["tb"] + 1]
    return dict(part=part, name=name, tyre=M.tread_name(), ok=bool(ok), value=value, limit=limit, pen_mm=[round(float(v), 1) for v in d], pen_rest_mm=round(rest, 1),
                meet_mm=round(1e3 * float(L["meet"].max()), 1), pen_ok=bool(L["meet"].max() <= 0 and d[0] <= PEN[1] and rest <= PEN[0] and tip[3] <= PEN_TIP and (d[2] <= PEN_BODY or drop)), tip=tip, tip_t=L.a[150 + int(np.argmax(L["tn"][150:])), 0], loads=F, edge=L.edge(), wheel=wh, half=None, load_ok=all(x <= y for x, y in zip(F, LOADS)) and wh["edge"][0] <= EDGE[0] and wh["flat"][0] <= FLAT[0], tau_rms=[round(float(v)) for v in np.sqrt((tq ** 2).mean(0))],
                tau_peak=round(float(np.abs(tq).max())), ms=round(float(L["ms"].mean()), 2), ms99=round(float(np.percentile(L["ms"], 99)), 2),
                cap_mm=round(1e3 * float(L.r.cap_max.max()), 2), num={k: None if v is None else round(float(v), 4) for k, v in num.items()})


# ---------------------------------------------------------------- the manoeuvres
def stop(part, name, v0, lim, **kw):
    T = 4.5 if v0 > 3 else 3.0
    L = run([(0.5, 0, 0), (T, v0, 0), (4.0, 0, 0)], **kw)
    i = min(int((T + 0.5) / DT), len(L.a) - 1)
    c, s, v = math.cos(L["yaw"][i]), math.sin(L["yaw"][i]), L["v"][i:]
    d = ((L["x"] - L["x"][i]) * c + (L["y"] - L["y"][i]) * s)[i:]
    k = int(np.argmax(np.abs(v) < 0.02))                       # the wrong way: faster ahead after the command, or backwards after the stop
    surge, creep = float(max((v[:400] - v[0]).max(), (-v).max(), 0.0)), float(np.abs(d[k:] - d[k]).max())
    dyaw, pitch = deg(np.abs(np.unwrap(L["yaw"][i:]) - L["yaw"][i]).max()), deg(np.abs(L["pitch"][i:]).max())
    ok = abs(v[0]) > 0.95 * v0 and 0 < d[k] < lim and pitch < 12 and dyaw < 8
    return row(part, name, ok, f"{d[k]:.2f} m in {k * DT:.2f} s, creep {creep * 1e3:.0f} mm, surge {surge:.2f} m/s, pitch {pitch:.1f}°, yaw {dyaw:.1f}°", L,
               f"< {lim:.2f} m", dist=d[k], surge=surge, creep=creep)


def cruise(part, name, a, v, T=16.0, **kw):
    """How much of the speed asked, or of the most it may by its own map, does it go on smooth ground? From v / 1.5 s after the start."""
    asked, v = v, v if kw.get("smooth") else math.copysign(min(abs(v), LL.LowLevel.V_OWN), v)
    L = run([(0.5, 0, 0), (T, asked, 0), (2.0, 0, 0)], WD.slope(a) if a else None, **kw)
    k = (L["t"] > 0.5 + abs(v) / 1.5) & (L["t"] < 0.5 + T)
    vm, lim = float(np.abs(L["v"][k]).mean()), L["lim"][k]
    return row(part, name, vm > 0.8 * abs(v) and len(L.a) > (T + 2) / DT, f"{vm:.2f} m/s, slowest {np.abs(L['v'][k]).min():.2f}", L, f"> {0.8 * abs(v):.2f} m/s", v=vm, slow=float((lim < 0.95 * abs(v)).mean()))


def spin(part, name, v, w, wmin, **kw):
    t = 2.0 if v < 3 else 3.5
    L = run([(0.5, 0, 0), (t, v, 0), (3.5, v, w), (1.5, 0, 0)], **kw)
    i, j = int((t + 1.0) / DT), int((t + 3.5) / DT)
    wm, vm, roll = float(np.abs(L["w"][i:j]).mean()), float(L["v"][i:j].mean()), deg(np.abs(L["roll"]).max())
    return row(part, name, wm > wmin and abs(vm - v) < 0.05 + 0.2 * v and roll < 4.0 and len(L.a) > j, f"{deg(wm):.0f}°/s at {vm:.2f} m/s, roll {roll:.1f}°", L, f"> {deg(wmin):.0f}°/s", yaw_dps=deg(wm),
               v=vm, roll=roll)


def slope(part, name, a, w, lim, **kw):
    L = run([(2.0, 0, 0), (5.0, 0, w)], WD.slope(a), **kw)
    i = int(2 / DT)
    if len(L["t"]) < int(6.9 / DT):                            # (a run ends when the robot lies)
        return row(part, name, False, f"tips over after {L['t'][-1]:.1f} s, roll {deg(np.abs(L['roll']).max()):.0f}°", L, f"< {lim} mm", drift=9.0)
    d = np.hypot(L["x"] - L["x"][i], L["y"] - L["y"][i])[i:] * 1e3
    turned = deg(np.unwrap(L["yaw"])[-1] - L["yaw"][i])
    return row(part, name, d.max() < lim and (w == 0 or abs(turned) > 0.6 * abs(deg(w)) * 5), f"drift {d.max():.0f} mm" + (f", turned {turned:.0f}°" if w else ""), L,
               f"< {lim} mm", drift=d.max() * 1e-3)


def still(part, name, where, jump, seed, T=20.0, lim=60.0, **kw):
    """Told to stand for T seconds while the localisation creeps away by 0.16 m in 10 s and jumps once by `jump` (m, rad): how far does the robot
    really move? where: "flat", "slope" (5 deg, any heading) or "edge" (set down on an edge of 20 mm)."""
    g = np.random.default_rng(900 + seed)
    a, b, tj, yaw = *g.uniform(-math.pi, math.pi, 2), g.uniform(3, 12), g.uniform(-math.pi, math.pi)
    creep, off = 0.016 * np.array([math.cos(a), math.sin(a), 0.0]), jump[0] * np.array([math.cos(b), math.sin(b), 0.0])
    fix = lambda f: (f[0], np.array(f[1]) + creep * f[0] + (off if f[0] > tj else 0.0), f[2] + math.copysign(jump[1], b) * (f[0] > tj))  # noqa: E731
    world, x = {"flat": (None, 0.0), "slope": (WD.slope(5), 0.0), "edge": (WD.kerb(0.020), 1.0 + g.uniform(-0.08, 0.08))}[where]
    L = run([(T, 0, 0)], world, x=x, yaw=yaw, noise=True, seed=seed, doubt=fix, **kw)
    i = int(0.3 / DT)                                          # (after it has settled from being set down)
    d, y = 1e3 * np.hypot(L["x"] - L["x"][i], L["y"] - L["y"][i])[i:], deg(np.abs(np.unwrap(L["yaw"])[i:] - np.unwrap(L["yaw"])[i]).max())
    return row(part, name, len(L.a) >= int(T / DT) and d.max() <= lim, f"moves {d.max():.0f} mm, ends {d[-1]:.0f} mm away, turns {y:.1f}°, fastest {np.abs(L['v'][i:]).max():.2f} m/s", L,
               f"< {lim:.0f} mm", moved=d.max() * 1e-3)


def grade(part, name, a, v, **kw):
    """Climb a slope from standing, stop on it and stay."""
    L = run([(1.5, 0, 0), (4.0, v, 0), (3.0, 0, 0)], WD.slope(a), **kw)
    i, j, x = int(3.5 / DT), int(5.5 / DT), L["x"][int(7.0 / DT):]
    u, held = (L["x"][j] - L["x"][i]) / 2.0 / math.cos(rad(a)), float(np.abs(x - x[0]).max())
    ok = abs(u) > 0.8 * abs(v) and held < 0.02 and np.abs(L["roll"]).max() < 0.2
    return row(part, name, ok, f"{u:.2f} m/s along it, then drifts {held * 1e3:.0f} mm", L, f"{v} m/s", deg=a)


def top(part, name, **kw):
    L = run([(0.5, 0, 0), (6.0, 9.0, 0), (4.5, 0, 0)], **kw)
    i = int(6.5 / DT)
    v, k = float(np.percentile(L["v"], 98)), int(np.argmax(np.abs(L["v"][i:]) < 0.02))
    return row(part, name, v > 4.5 and k > 0, f"{v:.2f} m/s, stops in {L['x'][i + k] - L['x'][i]:.2f} m", L, "> 4.5 m/s", v=v)


def wander(part, name, seed, family="mixed", **kw):
    """Uneven ground: drive, turn both ways on the spot, drive a curve, stop. The robot chooses a lower speed where it has to."""
    at = 6.0 * np.array([math.cos(seed), math.sin(seed)]) * (1 + 0.3 * (seed % 3))
    prog = [(1.0, 0, 0), (3.5, 1.0, 0), (0.7, 0, 0), (2.0, 0, 1.0), (2.0, 0, -1.0), (3.0, 1.0, 0.6), (2.5, 0, 0)]
    W = WD.uneven(seed, family, centre=at, half=9.0)
    L = run(prog, W, x=WD.spot(W[1]), seed=seed, on=True, **kw)
    f = lambda k, a, b: float(L[k][int(a / DT):int(b / DT)].mean())
    v, w = 0.5 * (f("v", 2.0, 4.5) + f("v", 9.7, 12.2)), min(f("w", 5.7, 7.2), -f("w", 7.7, 9.2))
    x, y = L["x"][-900:], L["y"][-900:]
    creep, tilt = float(np.hypot(x - x[0], y - y[0]).max()), deg(max(np.abs(L["pitch"]).max(), np.abs(L["roll"]).max()))
    over, lost = fell(L)
    ok = not over and not lost and v > 0.15 and w > 0.7 and creep < 0.02
    return row(part, name, ok, f"v {v:.2f} of 1 m/s, turns {w:.2f} of 1 rad/s, creep {creep * 1e3:.0f} mm, tilt {tilt:.0f}°", L, "tilt < 25°", v=v, w=w, creep=creep, tilt=tilt,
               over=over, lost=lost)


def fell(L):
    """Leaned over 25 deg (the ball comes back from that by itself); needed to get up or lost more than 3 s."""
    m = L["mode"]
    return float(max(np.abs(L["pitch"]).max(), np.abs(L["roll"]).max()) > rad(25)), float((m == MODES.index("getup")).any() or ((m != MODES.index("drive")) & (m != MODES.index("climb"))).sum() * DT > 3)


def ramble(part, name, seed, family, T=60.0, **kw):
    """A minute of random commands on uneven ground: a new one every 1.5 to 4 s, up to 1 m/s and 1.5 rad/s, now and then a stop."""
    at, rng, prog = 6.0 * np.array([math.cos(seed), math.sin(seed)]) * (1 + 0.3 * (seed % 3)), np.random.default_rng(1000 + seed), [(1.0, 0, 0)]
    back = 1
    while sum(p[0] for p in prog) < T:                         # to and fro, so that it stays on the map
        back = -back
        v, w = ((0, 0), (1, 0), (1, 1.5), (0.5, -1.5), (0, 1.5))[rng.integers(5)]
        prog.append((float(rng.uniform(1.5, 4)) * (2 if v * back < -0.6 else 1), v * back, w * float(rng.uniform(0.4, 1)) * (1 if rng.random() < 0.5 else -1)))
    W = WD.uneven(seed, family, centre=at, half=9.0)
    L = run(prog, W, x=WD.spot(W[1]), seed=seed, mu=0.7, on=True, **kw)
    (over, lost), dist = fell(L), float(np.abs(L["v"]).sum() * DT)
    return row(part, name, not over and not lost, f"tilt {deg(max(np.abs(L['pitch']).max(), np.abs(L['roll']).max())):.0f}°", L, "tilt < 25°", v=np.abs(L["v"]).mean(), over=over, lost=lost,
               wh=(L.r.energy + P_COMP * len(L.a) * DT) / 3600 / max(dist * 1e-3, 1e-6))


def street(part, name, seed, kind, v=1.5, n=3, mapped=None, least=0.8, **kw):
    """Paving, cobbles, asphalt with edges at walking pace and above: n stretches forwards in gentle curves with a stop after each, then 1.2 m
    back. The speed counts from a second after each start."""
    rng, w = np.random.default_rng(2000 + seed), 0.0
    prog = [(1.0, 0, 0)]
    for k in range(n):                                         # to one side, then to the other
        w = -math.copysign(1, w) * abs(0.12 * rng.uniform(-1, 1)) if k % 2 else 0.12 * float(rng.uniform(-1, 1))
        prog += [(6.75 / v, v, w), (1.5, 0, 0)]
    prog += [(2.4, -0.5, 0), (1.0, 0, 0)]
    W = WD.street(kind, seed, half=(12.0, 6.0))
    if mapped:
        kw["hmap"] = WD.as_mapped(W[1], mapped[0], (mapped[1], 0.0), *mapped[2:], seed=seed)
    L = run(prog, W, x=-11.0, seed=seed, mu=0.7, on=True, **kw)
    go = np.concatenate([np.full(int(p[0] / DT), p[1]) for p in prog])[:len(L.a)]
    go = np.concatenate([go, np.zeros(len(L.a) - len(go))]) > 0
    late = np.convolve(go, np.ones(500), "full")[:len(go)] > 499                                # moving for a second already
    (over, lost), dist = fell(L), float(np.abs(L["v"]).sum() * DT)
    vm, lim = float(np.abs(L["v"][go & late]).mean()), L["lim"][go]
    wh = (L.r.energy + P_COMP * len(L.a) * DT) / 3600 / max(dist * 1e-3, 1e-6)
    return row(part, name, not over and not lost and vm > least * v, f"cruises at {vm:.2f} m/s, tilt {deg(max(np.abs(L['pitch']).max(), np.abs(L['roll']).max())):.0f}°", L, f"{v} m/s", v=vm,
               lim=np.median(lim), lim10=np.percentile(lim, 10), over=over, lost=lost, wh=wh)


def edge(part, name, world, v, x0, goal, T, vmax=1.0, **kw):
    """Drive over a terrain from x0 to goal (along x)."""
    d = 1 if goal > x0 else -1
    L = run([(0.5, 0, 0), (T, v, 0)], world, x=x0, until=lambda q: (q["pos"][0] - goal) * d > 0, yaw=0.0, **kw)
    done, pitch, sp = (L["x"][-1] - goal) * d > -0.01, deg(np.abs(L["pitch"]).max()), float(L["speed"].max())
    ok = done and pitch < 62 and sp < vmax and np.abs(L["roll"]).max() < 0.35
    say = f"{L['t'][-1]:.0f} s" if done else f"stopped at x {L['x'][-1]:.2f}"
    lies = fell(L)[1]                                          # (else, not over it: it stands before the edge, a failed task and no danger)
    return row(part, name, ok, f"{say}, {'fell, ' if lies else ''}pitch {pitch:.0f}°, fastest {sp:.2f} m/s" + (f" ({L.ll.blocked})" if not done and L.ll.blocked else ""), L, f"< {vmax} m/s",
               x=L["x"][-1], z=L["z"][-1], pitch=pitch, vmax=sp, fell=lies, done=done)


def kerb(part, name, h, up=True, rev=False, turn=0.0, v=0.35, T=14, mapped=None, **kw):
    """turn: heading of the kerb (deg). mapped: (noise, shift, seed) of the height map the controller sees instead of the terrain."""
    d, a = -1 if rev else 1, rad(turn)
    if up:
        w, goal = WD.kerb(h, x0=1.0 if d > 0 else -5.0, depth=4.0, yaw=a), d * 1.8
    else:
        w, goal = WD.kerb(h, x0=-4.0 if d > 0 else -1.0, depth=5.0, yaw=a, far=d > 0), d * 1.9
    if mapped:
        kw["hmap"] = WD.as_mapped(w[1], mapped[0], (mapped[1], 0.0), seed=mapped[2])
    return edge(part, name, w, d * v, 0.0, goal, T, climb=h, **kw)                # (the planner wants it over this kerb)


def bridge(part, name, turn=0.0, v=0.4, mapped=None, **kw):
    """Across the cable bridge (45 mm, flanks of 17 deg), turn: how far askew (deg)."""
    w = WD.cable_bridge(yaw=rad(turn))
    if mapped:
        kw["hmap"] = WD.as_mapped(w[1], mapped[0], (mapped[1], 0.0), seed=mapped[2])
    return edge(part, name, w, v, 0.0, 2.6, 20, **kw)


def back(part, name, h, up=True, v=0.35, **kw):
    """Backwards towards a kerb: it climbs front first only, so it has to stop before the edge and say why."""
    w = WD.kerb(h, x0=-5.0 if up else -1.0, depth=4.0 if up else 5.0)
    L = run([(0.5, 0, 0), (6.0, -v, 0)], w, yaw=0.0, **kw)
    ok = -0.95 < L["x"].min() < -0.2 and L["speed"][-500:].max() < 0.03 and bool(L.ll.blocked) and np.abs(L["roll"]).max() < 0.1
    return row(part, name, ok, f"stops {1 + L['x'][-1]:.2f} m before it ({L.ll.blocked})", L, "stops", x=L["x"][-1])


def flight(part, name, rise, tread, n=6, up=True, rev=False, turn=0.0, v=0.35, jitter=0.0, js=0, mapped=None, **kw):
    """Stairs of n risers (mm). Down starts on the landing."""
    rise, tread = rise * 1e-3, tread * 1e-3
    ln = (n - 1) * tread
    w = WD.stairs(rise, tread, n, landing=2.4, yaw=rad(turn), jitter=jitter, seed=js)
    x0, goal = (0.0, 1 + ln + 0.7) if up else (2.2 + ln, 0.0) if rev else (2.2 + ln, 4.3 + 2 * ln)
    if mapped:
        kw["hmap"] = WD.as_mapped(w[1], mapped[0], (mapped[1], 0.0), seed=mapped[2])
    r = edge(part, name, w, v if goal > x0 else -v, x0, goal, 6 + 5.0 * n, vmax=1.3, climb=rise, **kw)
    if up:
        r["num"]["steps"] = max(0, round((r["num"]["z"] - 0.297) / rise))
        if not r["ok"]:
            r["value"] += f", {r['num']['steps']} of {n} steps"
    return r


def passing(a):
    """How far (mm) one tip would have to go on its way, the other one standing, or both, before the arms touch: the least over the run."""
    i = np.argwhere(A.AIR <= 0)
    t = np.stack([A.Q[i[:, 0]], A.Q[i[:, 1]]], 1)
    return min(float(np.abs(a[k:k + 500, None, C["qF"]:C["qR"] + 1] - t).max(2).min()) for k in range(0, len(a), 500)) * LL.W.L * 1e3


def modes(part, name, prog, **kw):
    """Folding, unfolding, driving, getting up after a fall."""
    L = run(prog, standing=False, **kw)
    m = L["mode"].astype(int)
    seq = [MODES[m[0]]] + [MODES[b] for a, b in zip(m, m[1:]) if a != b]
    free = L.a[np.isin(m, [MODES.index(k) for k in ("unfold", "fold", "ball", "getup")])]
    air, way, drive = float(free[:, C["air"]].min()) * 1e3, passing(free), np.flatnonzero(m == MODES.index("drive"))
    ok = seq[-1] in ("drive", "ball") and abs(L["roll"][-1]) < 0.1 and L["speed"][-1] < 0.05 and way > NARROW
    return row(part, name, ok, f"{' > '.join(seq)}; stands after {L['t'][drive[0]] if len(drive) else math.nan:.1f} s, arms {air:.1f} mm beside each other, {way:.0f} mm of way before they could touch", L, f"way > {NARROW:.0f} mm", drop="drop" in kw, air=air, way=way)


def away(part, name, a, yaw, **kw):
    """Lies folded on a slope, as after a fall: it must not roll away. It is told to stand."""
    L = run([(8, 0, 0, False, "unfold")], WD.slope(a), standing=False, yaw=rad(yaw), **kw)
    d, up = float(np.hypot(L["x"] - L["x"][0], L["y"] - L["y"][0]).max()), np.flatnonzero(L["mode"] == MODES.index("drive"))
    ok = len(up) > 0 and int(L["mode"][-1]) == MODES.index("drive") and L["speed"][-1] < 0.05 and d < 5.0
    return row(part, name, ok, f"rolls {d:.2f} m, fastest {L['speed'].max():.2f} m/s, " + (f"on its arms after {L['t'][up[0]]:.1f} s" if ok else "does not stop"), L, "< 5 m", d=d)


def ball(part, name, v, **kw):
    """Arms folded: speed up, stop."""
    L = run([(1.0, 0, 0, False, "fold"), (8.0, v, 0), (6.0, 0, 0)], standing=False, **kw)
    i, c = int(9.0 / DT), L["v"]
    u, sw = float(c[int(5.0 / DT):int(6.0 / DT)].mean()), deg(np.abs(L["pitch"]).max())
    d, rise = float(np.hypot(L["x"][-1] - L["x"][i], L["y"][-1] - L["y"][i])), float(np.argmax(c > 0.8 * v)) * DT - 1.0
    return row(part, name, u > 0.9 * v and sw < 60 and abs(c[-1]) < 0.05, f"{u:.2f} m/s, 80 % after {rise:.1f} s, body swings {sw:.0f}°, stops in {d:.2f} m", L, "", v=u, swing=sw)


def shove(part, name, F, side=False, v=0.0, **kw):
    """A push of F newtons for half a second."""
    L = run([(2.0, v, 0), (4.0, v, 0)], push=(2.0, 0.5, 0 if side else F, F if side else 0), **kw)
    i = int(2 / DT)
    dev = float((np.abs(L["y"][i:] - L["y"][i]) if v else np.hypot(L["x"][i:] - L["x"][i], L["y"][i:] - L["y"][i])).max())
    return row(part, name, dev < 0.10 and np.abs(L["roll"]).max() < 0.15 and abs(L["v"][-1] - v) < 0.1, f"moves {dev * 1e3:.0f} mm, pitch {deg(np.abs(L['pitch']).max()):.1f}°", L, "< 100 mm", dev=dev)


def rough(part, name, h, seed, **kw):
    L = run([(0.5, 0, 0), (18.0, 0.35, 0)], WD.rubble(h * 1e-3, seed, x0=.8, length=2.0), until=lambda q: q["pos"][0] > 3.6, **kw)
    tilt = [deg(np.abs(L[k]).max()) for k in ("pitch", "roll")]
    return row(part, name, L["x"][-1] > 3.6, f"x {L['x'][-1]:.2f} of 3.60 m in {L['t'][-1]:.0f} s, pitch {tilt[0]:.0f}°, roll {tilt[1]:.0f}°", L)


def walk(part, name, v, **kw):
    """Energy per distance on the level, computer and sensors included."""
    a, L = (run([(1.0, 0, 0), (T, v, 0)], **kw) for T in (2.0, 12.0))
    e, x = L.r.energy - a.r.energy, L["x"][-1] - a["x"][-1]
    wh = (e + P_COMP * 10.0) / 3600 / x * 1000
    return row(part, name, True, f"{wh:.1f} Wh/km: {e / 10:.0f} W in the motors and {P_COMP:.0f} W beside", L, "", wh=wh, motors=e / 10, v=x / 10)


# ---------------------------------------------------------------- what is run
def jobs(part, mass=None, cg=0.0, cargo=None):
    m, J = {k: v for k, v in dict(mass=mass, cg=cg, cargo=cargo).items() if v}, []
    n = dict(noise=True, **m)
    say = lambda k: ", noisy sensors" if k is n else ""
    add = lambda f, name, *a, **k: J.append((f, (part, name, *a), k))
    if part == "stops":
        for v, mu, k in ((1, .9, m), (2, .9, m), (4, .9, m), (5, .9, m), (2, .6, m), (2, .3, m), (2, .9, n), (4, .6, n), (2, .3, n)):
            u = .85 * min(mu, .72)                             # friction, a margin for it, 0.12 s to build it up
            add(stop, f"stop {v} m/s, mu {mu}{say(k)}", v, 1.35 * v * v / (2 * 9.81 * u / (1 + .6 * u)) + .12 * v + .03, mu=mu, seed=int(v * 10), **k)
    elif part == "turn":
        for v, w, g, mu, k in ((0, 9, 1.8, .9, m), (0, 9, 1.2, .3, m), (1, 3, 1.6, .9, m), (2, 9, .8, .9, m), (4, 9, .3, .9, m), (2, 9, .6, .4, m), (0, 9, 1.7, .9, n), (2, -9, .8, .9, n)):
            add(spin, f"turn {w} rad/s at {v} m/s, mu {mu}{say(k)}", v, w, g, mu=mu, **k)
    elif part == "slopes":
        for d, mu, k in ((8, .9, m), (12, .9, m), (15, .9, m), (15, .6, m), (15, .9, n)):
            add(slope, f"turn on {d}°, mu {mu}{say(k)}", d, .8, 20, mu=mu, **k)
        for a, y, k in ((20, 0, m), (20, 45, m), (16, 90, m), (20, 30, n)):        # see NOT_POSSIBLE
            add(slope, f"stand on {a}°, heading {y}°{say(k)}", a, 0.0, 20, yaw=rad(y), **k)
        for d, y, mu in ((5, 0, .9), (8, 45, .9), (12, 0, .9), (12, 90, .9), (12, 180, .5), (16, 0, .9), (16, 90, .9), (16, 180, .9)):
            add(away, f"folded on {d}°, heading {y}°, mu {mu}", d, y, mu=mu, **m)
        for d, v, mu in ((20, .8, .9), (25, .8, .9), (28, .5, .9), (30, .5, .9), (25, -.5, .9), (12, .8, .4)):
            add(grade, f"climb {d}° at {v} m/s, mu {mu}", d, v, mu=mu, **m)
    elif part == "speed":
        add(top, "top speed", **m)
        add(top, "top speed, noisy sensors", **n)
    elif part == "uneven":
        for f, mu, k in (("mixed", .9, m), ("mixed", .6, m), ("rough", .9, m), ("rough", .6, m), ("hills", .6, m), ("curbs", .9, m), ("mixed", .6, n), ("rough", .9, n)):
            for s in range(SEEDS):
                add(wander, f"uneven ground, {f}, mu {mu}{say(k)} #{s}", s, f, mu=mu, **k)
    elif part == "street":
        for f in ("slabs", "slabs20", "cobbles", "asphalt"):
            for s in range(300, 300 + SEEDS):
                add(street, f"{f} at {1.0 if f == 'slabs20' else 1.5} m/s #{s}", s, f, 1.0 if f == "slabs20" else 1.5, **m)
    elif part == "ramble":
        for f in ("mixed", "rough", "hills", "curbs"):
            for s in range(100, 100 + SEEDS):                  # seeds nothing has been tuned on
                add(ramble, f"a minute at random, {f} #{s}", s, f, **m)
    elif part == "kerbs":
        for u in (True, False):
            for h in (50, 100, 150, 200):
                add(kerb, f"kerb {'up' if u else 'down'} {h} mm", h / 1e3, u, **m)
        for u, h in ((True, 50), (True, 100), (False, 100), (False, 150)):
            add(back, f"kerb {'up' if u else 'down'} {h} mm, backwards", h / 1e3, u, **m)
        for u, h, a in ((True, 100, 15), (True, 150, 15), (True, 150, -15), (False, 150, 15)):
            add(kerb, f"kerb {'up' if u else 'down'} {h} mm at {a}°", h / 1e3, u, False, a, **m)
        for u in (True, False):
            for h in (50, 100, 150, 200):
                add(kerb, f"kerb {'up' if u else 'down'} {h} mm at 30°", h / 1e3, u, False, 30, **m)
        for u, mu in ((True, .7), (False, .7), (False, .5)):
            add(kerb, f"kerb {'up' if u else 'down'} 150 mm, mu {mu}", .15, u, mu=mu, **m)
    elif part == "stairs":
        for a, b, mu in ((130, 320, .9), (150, 300, .9), (150, 300, .7), (170, 290, .9), (170, 280, .9)):
            add(flight, f"stairs up {a} x {b}, mu {mu}", a, b, mu=mu, **m)
        for a, b, mu in ((130, 320, .9), (150, 300, .9), (150, 300, .7), (170, 280, .9)):
            add(flight, f"stairs down {a} x {b}, mu {mu}", a, b, up=False, mu=mu, **m)
        add(flight, "stairs down 150 x 300, backwards", 150, 300, up=False, rev=True, **m)
        add(flight, "stairs up 130 x 320, irregular by 10 mm", 130, 320, jitter=.01, js=3, **m)
        add(flight, "stairs up 130 x 320 at 10°", 130, 320, turn=10, **m)
    elif part == "modes":
        seq = [(3, 0, 0, False, "unfold"), (2, 1, 0), (2, 1, .8), (1.5, 0, 0), (4, 0, 0, False, "fold"), (4, 0, 0, False, "unfold")]
        add(modes, "ball, stand, drive, fold, ball, stand", seq, **m)
        add(modes, "the same, noisy sensors", seq, **n)
        add(ball, "driving as a ball, 0.5 m/s", 0.5, **m)
        add(ball, "driving as a ball, 0.3 m/s, noisy sensors", 0.3, **n)
        for k in range(int(os.environ.get("DROPS", 10))):
            add(modes, f"dropped by {FALL} m, attitude {k}, mu {.4 if k > 7 else .9}", [(16, 0, 0, False, "unfold")], drop=k, mu=.4 if k > 7 else .9, noise=k % 2 == 1, **m)
            if "cargo" not in m:
                add(modes, f"dropped by {FALL4} m with 4 kg, attitude {k}, mu {.4 if k > 7 else .9}", [(16, 0, 0, False, "unfold")], drop=k, mu=.4 if k > 7 else .9, noise=k % 2 == 1, cargo="drawers", **m)
    elif part == "robust":
        off = {"10 % heavier than believed": dict(scale=1.1), "10 % lighter": dict(scale=.9), "5 kg payload": dict(payload=5.0), "centre of mass 15 mm ahead": dict(com=.015), "centre of mass 15 mm back": dict(com=-.015)}
        for t, k in off.items():
            add(stop, f"stop 2 m/s, {t}", 2, .95, noise=True, **k)
        for t in ("5 kg payload", "centre of mass 15 mm back"):
            add(slope, f"turn on 12°, {t}", 12, .8, 40, noise=True, **off[t])
        for a in (("50 N push ahead, standing", 50), ("50 N push sideways, standing", 50, True), ("50 N push sideways at 1.5 m/s", 50, True, 1.5)):
            add(shove, *a, noise=True)
        for h, t, k in ((100, "noisy sensors", {}), (150, "noisy sensors", {}), (150, "5 kg payload", off["5 kg payload"]), (150, "10 % heavier than believed", off["10 % heavier than believed"])):
            add(kerb, f"kerb up {h} mm, {t}", h / 1e3, noise=True, **k)
        add(kerb, "kerb down 150 mm, noisy sensors", .15, False, noise=True)
        for h, s in ((40, 1), (80, 1), (80, 2)):
            add(rough, f"rubble up to {h} mm, seed {s}", h, s, noise=True)
    elif part == "maps":                                       # what the robot's own elevation maps look like
        add(stop, "flat floor, map noise 5 mm", 2, .95, noise=True, hmap=WD.as_mapped(WD.flat()[1], .005), **m)
        add(stop, "flat floor, map noise 10 mm", 1, .5, noise=True, hmap=WD.as_mapped(WD.flat()[1], .010, seed=2), **m)
        for h, u, e, s in ((100, True, 10, 0.004), (150, True, 20, 0.004), (150, True, -20, 0.004), (150, True, 20, .010), (150, False, 20, .005), (150, False, -20, .005)):
            add(kerb, f"kerb {'up' if u else 'down'} {h} mm, map {s * 1e3:.0f} mm noise, edge {e:+d} mm", h / 1e3, u, mapped=(s, e / 1e3, h + e), noise=True, **m)
    elif part == "energy":
        for v in (1.2, 2.5):
            add(walk, f"{v} m/s", v, **m)
    elif part in ("kerbs10", "stairs10"):                       # ten tries each: heading, speed, friction, sensor noise at random
        rng = np.random.default_rng(5)
        for h in STEP10 if part == "kerbs10" else FLIGHTS:
            for k in range(int(os.environ.get("STARTS", 10))):
                a = dict(turn=float(rng.uniform(-5, 5)), v=float(rng.uniform(.3, .5)), mu=float(rng.uniform(.7, .95)), seed=k, **n)
                if part == "kerbs10":
                    for u, t in ((True, 0), (True, 30), (False, 0), (False, 30), (True, 10), (True, 20), (False, 10), (False, 20)):
                        if t % 30 == 0 or k < 5:
                            add(kerb, f"kerb {'up' if u else 'down'} {h} mm at {t}° +-5° #{k}", h / 1e3, u, **dict(a, turn=t + a["turn"]))
                else:
                    add(flight, f"stairs up {h[0]} x {h[1]} #{k}", *h, **a)
    else:
        raise SystemExit(f"no part called {part}")
    return J


def one(j):
    f, a, kw = j
    try:
        r = f(*a, **kw)
        if r["ok"] and 0 < r["tip"][3] <= PEN_TIP:
            replay[:] = [r["tip_t"]]
            try:
                f(*a, **kw)
            except Replayed as x:
                r["half"] = round(max(x.args[0], 0.0) * 1e3, 2)
            finally:
                replay.clear()
            r["pen_ok"] = r["pen_ok"] and r["half"] is not None and r["half"] <= r["tip"][3]
    except Exception as e:                                     # one crash must not hide the other rows
        r = dict(part=a[0], name=a[1], ok=False, value="crashed: " + repr(e), limit="", pen_mm=[0, 0, 0], pen_rest_mm=0, pen_ok=False, tip=[0] * 6, tip_t=0, loads=[0, 0, 0, 0], edge=0, wheel=worst([]), half=None, load_ok=False, tau_rms=[], tau_peak=0, ms=0, ms99=0, num={})
    show(r)
    return r


def case(folder, j):
    """one(), kept as a file of its own; a case whose file is there already is not run again."""
    if not folder:
        return one(j)
    f = os.path.join(folder, "".join(c if c.isalnum() or c in "+-.#" else "_" for c in f"{j[1][0]}_{j[1][1]}") + ".json")
    if os.path.exists(f):
        return json.load(open(f))
    os.makedirs(folder, exist_ok=True)
    r = one(j)
    if not r["value"].startswith("crashed"):
        json.dump(r, open(f + "~", "w"), ensure_ascii=False, default=lambda x: x.item())
        os.replace(f + "~", f)
    return r


def show(r):
    print(f"{'pass' if r['ok'] and r['pen_ok'] else 'DEEP' if r['ok'] else 'FAIL'} {r['name']:46s} {r['value']:84s} {r['limit']:11s} depth {'/'.join(map(str, r['pen_mm']))}, rest {r['pen_rest_mm']} mm, tip +{r['tip'][0]} ({r['tip'][1]} mm at {r['tip'][2]} N; as a landing +{r['tip'][3]}{'' if r['half'] is None else ', half the time step +%s' % r['half']}), landed at {r['tip'][4]} m/s  load {'/'.join(map(str, r['loads']))} N{'' if r['load_ok'] else ' OVER'}, edge {r['wheel']['edge'][0]} flat {r['wheel']['flat'][0]} N{'' if not r['wheel']['tilt'][0] else ', %d N leaning %.0f°' % (r['wheel']['tilt'][0], r['wheel']['tilt'][2])}  "
          f"tau {r['tau_rms']} peak {r['tau_peak']}  {r['ms']}/{r['ms99']} ms", flush=True)


def together(rows):
    """Rows of the same manoeuvre with different seeds (name #seed) as one: the worst of everything, the mean speed."""
    out, G = [], {}
    for r in rows:
        name, _, s = r["name"].partition(" #")
        if not s:
            out.append(r)
            continue
        if name not in G:
            G[name] = []
            out.append(G[name])
        G[name].append((int(s), r))
    for i, g in enumerate(out):
        if isinstance(g, dict):
            continue
        R, bad = [r for _, r in g], [s for s, r in g if not r["ok"]]
        num = {k: [r["num"][k] for r in R if r["num"].get(k) is not None] for k in R[0]["num"]}
        low = {k: round(min(v) if k in ("v", "w", "x", "z", "steps", "lim", "lim10") else max(v), 4) for k, v in num.items() if v}
        for k in ("over", "lost"):                             # shares of the runs, not the worst one
            if k in low:
                low[k] = round(float(np.mean(num[k])), 3)
        say = ", ".join(f"{k} {v:.2f}" for k, v in low.items() if k not in ("x", "z", "v")) + (f", mean v {np.mean(num['v']):.2f}" if num.get("v") else "")
        out[i] = dict(R[0], name=R[0]["name"].partition(" #")[0], ok=not bad, value=f"{len(R) - len(bad)} of {len(R)}; worst: {say}" + (f"; failed: {bad}" if bad else ""), num=low,
                      passed=len(R) - len(bad), tries=len(R), pen_mm=[max(r["pen_mm"][k] for r in R) for k in (0, 1, 2)], pen_rest_mm=max(r["pen_rest_mm"] for r in R),
                      pen_ok=all(r["pen_ok"] for r in R), tip=[*max(r["tip"] for r in R)[:3], *(max(r["tip"][k] for r in R) for k in (3, 4, 5))], loads=[max(r["loads"][k] for r in R) for k in range(4)], edge=max(r["edge"] for r in R), wheel=worst([r["wheel"] for r in R]), half=max((r["half"] for r in R if r["half"] is not None), default=None), load_ok=all(r["load_ok"] for r in R), tau_rms=[max(r["tau_rms"][k] for r in R) for k in range(4)] if all(r["tau_rms"] for r in R) else [],
                      tau_peak=max(r["tau_peak"] for r in R), ms=round(float(np.mean([r["ms"] for r in R])), 2), ms99=max(r["ms99"] for r in R))
    return out


def score(rows):
    """Single numbers, only from what has been measured on the nominal robot."""
    K, N, by = {}, {r["name"]: r for r in rows}, lambda p: [r for r in rows if r["part"] == p]
    num = lambda name, k: N[name]["num"].get(k) if name in N else None
    K["stop2_m"] = num("stop 2 m/s, mu 0.9", "dist")
    if by("stops"):
        K["surge_mps"], K["creep_m"] = (round(float(np.percentile([r["num"][k] for r in by("stops")], 95)), 4) for k in ("surge", "creep"))
    K["turn_drift8_m"] = num("turn on 8°, mu 0.9", "drift")
    g = [r["num"]["deg"] for r in by("slopes") if r["ok"] and "deg" in r["num"] and "mu 0.9" in r["name"] and " -" not in r["name"]]
    K["grade_deg"] = max(g) if g else None
    if by("kerbs10"):
        K["step_mm"] = max([h for h in STEP10 if all(r["passed"] == r["tries"] for r in by("kerbs10") if f"up {h} mm at" in r["name"])], default=0)
        K["step_tip_overlap_ok"] = all(r["pen_ok"] for r in by("kerbs10"))         # climbed is not the same as within the contact rules
    if by("stairs10"):
        n = {f: sum(r["passed"] for r in by("stairs10") if r["name"].endswith(f"up {f[0]} x {f[1]}")) for f in FLIGHTS}
        best = max([f for f in FLIGHTS if n[f] >= 9], default=(0, 0))
        K["stairs_riser_mm"], K["stairs_tread_mm"] = best
    k = "stairs up 170 x 290, mu 0.9"
    if k in N:
        K["stairs"] = 6 if N[k]["ok"] else 0
    K["top_speed_mps"], K["wh_per_km"] = num("top speed", "v"), num("1.2 m/s", "wh")
    k = "turn 9 rad/s at 0 m/s, mu 0.9"
    if k in N and N[k]["ok"]:
        K["yaw_dps"] = N[k]["num"]["yaw_dps"]
    K["deepest_contact_mm"] = max(max(r["pen_mm"]) for r in rows)
    return {k: v for k, v in K.items() if v is not None}


def main():
    a, opt = sys.argv[1:], {"--mass": None, "--cg": None, "--cargo": None, "--procs": 2, "--cases": None, "--only": None}
    for k in opt:
        if k in a:
            i = a.index(k)
            opt[k] = a[i + 1] if k in ("--cargo", "--cases", "--only") else float(a[i + 1])
            del a[i:i + 2]
    mass, cg, dry = opt["--mass"], (opt["--cg"] or 0.0) * 1e-3, "--dry" in a or bool(opt["--only"])
    only = (opt["--only"] or "").split("|")
    a = [x for x in a if x != "--dry"]
    with mp.Pool(int(opt["--procs"])) as pool:
        rows = pool.map(functools.partial(case, opt["--cases"]), [j for p in a or PARTS for j in jobs(p, mass, cg, opt["--cargo"]) if any(x in j[1][1] for x in only)], chunksize=1)
    rows = together(rows)
    print()
    for r in rows:
        show(r)
    f = os.path.join(OUT, "bench_lowlevel.json")
    key = ", ".join([f"{mass or 0:g} kg"] * bool(mass) + [f"centre of mass {cg * 1e3:g} mm higher"] * bool(cg) + [f"cargo: {opt['--cargo']}"] * bool(opt["--cargo"])) or "nominal"
    old = json.load(open(f)) if os.path.exists(f) and os.path.getsize(f) else {}
    old[key] = [r for r in old.get(key, []) if r["part"] not in {r["part"] for r in rows}] + rows
    old["not possible"] = NOT_POSSIBLE
    print("not possible:", *NOT_POSSIBLE, sep="\n  ")
    if not dry:
        os.makedirs(OUT, exist_ok=True)
        json.dump(old, open(f, "w"), indent=1, ensure_ascii=False, default=lambda x: x.item())
    print(f"{M.tread_name()}: {sum(r['ok'] and r['pen_ok'] for r in rows)}/{len(rows)} pass; deepest contact of tyres, tips, body {np.max([r['pen_mm'] for r in rows], axis=0)} mm, at rest {max(r['pen_rest_mm'] for r in rows)} mm")
    if key == "nominal" and not dry:
        s = score(old[key])
        json.dump(s, open(os.path.join(OUT, "score_lowlevel.json"), "w"), indent=1)
        print(s)


if __name__ == "__main__":
    main()
