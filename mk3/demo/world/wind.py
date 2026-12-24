"""The breeze of the demo world: one field for everything that moves by it, a function of place and time alone (same t, same picture, in any
order, no state). Film side:  wind.pose(scene, t)  with t = film time in seconds, before every render.

    field       mean wind U at 4 m height towards DIR plus turbulence as a sum of plane waves that travel with the wind (Taylor). Spectrum: Kaimal
                (EN 1991-1-4 annex B), intensity as between houses. The slow part (gusts) also scales the fast one.
    wood        each branch is a damped oscillator under drag (rho/2 v^2 Cd A of the leaves it carries): stiffness from beam theory (green wood,
                tapered), frequency from stiffness, wood and leaf mass. For waves the answer of an oscillator is exact: no time steps.
    leaves      flutter about their stalks, stronger with the local speed: poses of the shoot library (green.shoots).
The rig of a plant is stored in its object (`rig`), so the scene file is all that a render needs."""
import io
import math

import numpy as np

KP, KA = 8, 3                                                # poses of a flutter cycle, strengths of the flutter (and one pose at rest)
U = 2.7                                                     # m/s at 4 m: light breeze, gusts to 5
DIR = math.radians(28)                                      # blows towards (from +x, counter-clockwise)
RHO = 1.2
D = np.array([math.cos(DIR), math.sin(DIR), 0.0])
S_ = np.array([-math.sin(DIR), math.cos(DIR), 0.0])


def _modes(n=44, lx=22.0, seed=4711):
    r = np.random.default_rng(seed)
    e = np.linspace(math.log(0.035), math.log(7.0), n + 1)
    f = np.exp((e[:-1] + e[1:]) / 2 + r.uniform(-0.3, 0.3, n) * (e[1] - e[0]))
    x = f * lx / U
    a = np.sqrt(2 * 6.8 * x / (1 + 10.2 * x) ** (5 / 3) * (e[1] - e[0]))              # shares of sigma
    k = 2 * math.pi * f / U
    K = k[:, None] * (D + 0.75 * r.normal(0, 1, (n, 1)) * S_ + 0.6 * r.normal(0, 1, (n, 1)) * np.array([0, 0, 1.0]))
    return f, a, K, r.uniform(0, 2 * math.pi, (n, 3))


F, A, K, PH = _modes()
SIG = np.array([0.36, 0.27, 0.18])                          # sigma / U along, across, up
SLOW = F < 0.33


def profile(z):
    """Speed at height z, share of that at 4 m."""
    return np.clip((np.maximum(z, 0.02) / 4.0) ** 0.27, 0.25, 1.25)


def _t(t):
    return t if np.ndim(t) == 0 else np.asarray(t, float)[:, None]


def gust(x, t):
    """Slow factor of the wind speed at places x (n, 3)."""
    p = (x @ K[SLOW].T).astype(np.float32) - 2 * math.pi * F[SLOW] * _t(t) + PH[SLOW, 0]
    return np.clip(1 + SIG[0] * (np.cos(p) * A[SLOW]).sum(-1), 0.12, 2.4)


def swing(x, t):
    """Integral of (gust - 1) over time, s: by this much the flutter runs ahead."""
    p = (x @ K[SLOW].T) - 2 * math.pi * F[SLOW] * _t(t) + PH[SLOW, 0]
    return SIG[0] * (np.sin(-p) * A[SLOW] / (2 * math.pi * F[SLOW])).sum(-1)


def velocity(x, t):
    """Wind vector (m/s) at places x (n, 3)."""
    x = np.atleast_2d(x)
    g = gust(x, t)
    q = (x @ K[~SLOW].T) - 2 * math.pi * F[~SLOW] * _t(t)
    v = [SIG[i] * (np.cos(q + PH[~SLOW, i]) * A[~SLOW]).sum(-1) for i in range(3)]
    s = (U * profile(x[:, 2]) * g)[:, None]
    return s * ((1 + v[0])[:, None] * D + v[1][:, None] * S_ + v[2][:, None] * np.array([0, 0, 1.0]))


_KF, _FF = K[~SLOW].astype(np.float32), F[~SLOW]
_CP = [(SIG[i] * 2 * np.cos(PH[~SLOW, i]) * A[~SLOW]).astype(np.float32) for i in range(3)], [(SIG[i] * 2 * np.sin(PH[~SLOW, i]) * A[~SLOW]).astype(np.float32) for i in range(3)]


def load(x, t, f0, zeta, phase=None):
    """What an oscillator (natural frequency f0, damping zeta) at x feels of the drag, relative to rho/2 U^2: vector (n, 3)."""
    g2 = (gust(x, t) * profile(x[:, 2])) ** 2
    w = _FF[None] / f0[:, None]
    H = 1 / ((1 - w * w) + 2j * zeta[:, None] * w)
    q = x.astype(np.float32) @ _KF.T - (2 * math.pi * _FF * t).astype(np.float32) - np.angle(H).astype(np.float32)
    if phase is not None:
        q = q + (phase[:, None] * np.arange(1, q.shape[1] + 1) ** 0.7).astype(np.float32)
    m = np.abs(H).astype(np.float32)
    c, s = np.cos(q) * m, np.sin(q) * m
    v = [c @ _CP[0][i] - s @ _CP[1][i] for i in range(3)]
    return g2[:, None] * ((1 + v[0])[:, None] * D + v[1][:, None] * S_ + v[2][:, None] * np.array([0, 0, 1.0]))


class Probe:
    """The wind at fixed places x: phases are worked out once, after that every moment is a small matrix product."""

    def __init__(self, x, f0=None, zeta=None, phase=None):
        x = np.asarray(x, float)
        p = x @ K[SLOW].T + PH[SLOW, 0]
        self.gc, self.gs = (np.cos(p) * A[SLOW]).astype(np.float32), (np.sin(p) * A[SLOW]).astype(np.float32)
        self.pr = profile(x[:, 2]).astype(np.float32)
        if f0 is not None:
            w = _FF[None] / np.asarray(f0, float)[:, None]
            H = 1 / ((1 - w * w) + 2j * np.asarray(zeta, float)[:, None] * w)
            q = x @ K[~SLOW].T - np.angle(H)
            if phase is not None:
                q = q + phase[:, None] * np.arange(1, q.shape[1] + 1) ** 0.7
            m = np.abs(H)
            self.c, self.s = (np.cos(q) * m).astype(np.float32), (np.sin(q) * m).astype(np.float32)

    def gust(self, t):
        w = 2 * math.pi * F[SLOW] * t
        return np.clip(1 + SIG[0] * (self.gc @ np.cos(w).astype(np.float32) + self.gs @ np.sin(w).astype(np.float32)), 0.12, 2.4)

    def swing(self, t):
        k = 2 * math.pi * F[SLOW]
        return SIG[0] * (self.gc @ (np.sin(k * t) / k).astype(np.float32) - self.gs @ (np.cos(k * t) / k).astype(np.float32))

    def load(self, t, g=None):
        """What load() gives, faster: the drag an oscillator feels, relative to rho/2 U^2."""
        w = 2 * math.pi * _FF * t
        cw, sw = np.cos(w).astype(np.float32)[:, None], np.sin(w).astype(np.float32)[:, None]
        C, S = np.stack(_CP[0], 1), np.stack(_CP[1], 1)
        v = self.c @ (cw * C + sw * S) + self.s @ (sw * C - cw * S)                          # cos(q - w) C - sin(q - w) S
        v[:, 0] += 1
        g2 = ((self.gust(t) if g is None else g) * self.pr) ** 2
        return g2[:, None] * (v @ np.stack([D, S_, np.array([0, 0, 1.0])]).astype(np.float32))


# ------------------------------------------------------------------ rigs
def rig(W, Fo, lib_poses, loc, yaw, scale, leaf_area, seed, move_wood=True):
    """Mechanics of a tree from its wood W (green.Wood) and its shoots Fo: numbers per chain, in world axes."""
    E, rw = 7.0e9, 850.0
    n = len(W.P)
    c, s = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    P = np.concatenate(W.P) @ Rz.T * scale + loc
    first, cnt = np.array(W.first), np.array([len(p) for p in W.P])
    ch = np.repeat(np.arange(n), cnt)
    par = np.array(W.par)
    area = np.bincount(Fo["node"], minlength=len(P)) * leaf_area * scale ** 2
    own = np.bincount(ch, area, minlength=n)
    ln = np.array([np.linalg.norm(np.diff(p, axis=0), axis=1).sum() for p in W.P]) * scale
    r0 = np.array([r[(len(r) - 1) // 4] for r in W.R]) * scale              # beyond the root flare
    vol = math.pi * r0 ** 2 * ln * 0.45
    tot, vt = own.copy(), vol.copy()
    for i in range(n - 1, 0, -1):                            # children stand after their parents
        q = ch[par[i]]
        tot[q] += tot[i]
        vt[q] += vt[i]
    I = math.pi * r0 ** 4 / 4
    slope = 2.4 * RHO / 2 * U ** 2 * 0.45 * 0.45 * tot * ln ** 2 / (6 * E * I)           # Cd 0.45 for leaves that turn with the wind, 0.45 for shelter behind one another
    f0 = 1.9 * 0.56 * (r0 / 2) * math.sqrt(E / rw) / ln ** 2 / np.sqrt(1 + 3.0 * (0.14 * tot + rw * (vt - vol)) / (rw * vol))
    slope = np.minimum(slope, np.where(np.array(W.lvl) < 2, 0.045, 0.060))               # thin wood turns out of the wind
    slope = np.minimum(slope, 0.06 / np.maximum(ln, 0.3))                                # and long limbs rest on air and neighbours: 5 cm at the tip under the mean wind
    f0[0] *= 0.7                                             # the ground gives
    slope[0] *= 1.5
    f0 = np.clip(f0, 0.35, 8.0)
    s_ = np.concatenate([np.linspace(0, 1, k) for k in cnt])
    r = np.random.default_rng(seed)
    q0 = _quat_mul(np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])[None], _mat_quat(Fo["R"]))
    ax = Fo["R"][:, :, 0] @ Rz.T
    m = len(Fo["P"])
    return dict(P=P.astype(np.float32), first=first, cnt=cnt, par=par, lvl=np.array(W.lvl), slope=slope.astype(np.float32), f0=f0.astype(np.float32), zeta=np.full(n, 0.13, np.float32),
                h=(1 - (1 - s_) ** 3).astype(np.float32), w=np.where(s_ > 0, (s_ - (1 - (1 - s_) ** 4) / 4) / np.maximum(s_, 1e-6), 0).astype(np.float32), ch=ch,
                SP=(Fo["P"] @ Rz.T * scale + loc).astype(np.float32), Sq=q0.astype(np.float32), Sn=Fo["node"], Si=Fo["idx"], ax=ax.astype(np.float32), Sf=np.clip(r.normal(3.6, 0.6, m), 2.2, 5.5).astype(np.float32),
                Sp=r.uniform(0, 6.28, m).astype(np.float32), Fl=r.uniform(1.7, 3.3, m).astype(np.float32), Du=r.uniform(0, 1, m).astype(np.float32), place=np.array([*loc, yaw, scale]), wood=np.array(move_wood))


def small(Fo, stiff, seed):
    """Low plants: shoots that stand by themselves (world places), without wood."""
    n, r = len(Fo["P"]), np.random.default_rng(seed)
    return dict(P=np.zeros((0, 3), np.float32), SP=Fo["P"].astype(np.float32), Sq=_mat_quat(Fo["R"]).astype(np.float32), Si=Fo["idx"], ax=Fo["R"][:, :, 0].astype(np.float32), Sf=r.uniform(2.5, 4.5, n).astype(np.float32),
                Sp=r.uniform(0, 6.28, n).astype(np.float32), Fl=r.uniform(1.4, 2.6, n).astype(np.float32), Du=r.uniform(0, 1, n).astype(np.float32), place=np.array([0, 0, 0, 0, 1.0]), wood=np.array(False), stiff=np.array(stiff))


def _mat_quat(R):
    import green
    return green.quat(R)


def _quat_mul(a, b):
    w, x, y, z = a.T
    p, q, r, s = b.T
    return np.stack([w * p - x * q - y * r - z * s, w * q + x * p + y * s - z * r, w * r - x * s + y * p + z * q, w * s + x * r - y * q + z * p], 1)


def store(o, R):
    f = io.BytesIO()
    np.savez_compressed(f, **R)
    o["rig"] = f.getvalue()


_R = {}


def _rig(o):
    k = o.name, len(o["rig"])
    if k not in _R:
        with np.load(io.BytesIO(bytes(o["rig"])), allow_pickle=False) as z:
            _R[k] = {n: z[n] for n in z.files}
    return _R[k]


def wood(R, t):
    """Displacement and small rotation of every node of the wood (world axes)."""
    P, first, cnt, par, lvl, ch = R["P"], R["first"], R["cnt"], R["par"], R["lvl"], R["ch"]
    if "_w" not in R:
        base, tip = P[first], P[first + cnt - 1]
        ax = tip - base
        R["_ax"] = ax / np.linalg.norm(ax, axis=1, keepdims=True)
        R["_w"] = Probe((base + tip) / 2, R["f0"], R["zeta"])
        R["_l"] = []
        for l in range(int(lvl.max()) + 1):
            m = np.flatnonzero(lvl[ch] == l)
            c = ch[m]
            b = P[first][c]
            R["_l"].append((m, c, P[m] - b, b - P[par[c]], par[c], R["h"][m, None], R["w"][m, None]))
    om = np.cross(R["_ax"], R["_w"].load(t)) * R["slope"][:, None]
    u, th = np.zeros((len(P), 3), np.float32), np.zeros((len(P), 3), np.float32)
    for l, (m, c, d, d0, pc, h, w) in enumerate(R["_l"]):
        U0 = T0 = 0.0
        if l:
            T0 = th[pc]
            U0 = u[pc] + np.cross(T0, d0 + d)
        th[m] = T0 + om[c] * h
        u[m] = U0 + np.cross(om[c], d) * w
    return u, th


def _turn(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])


def shoots_at(R, t, KP, KA):
    """Places and quaternions (axes of the object) and library poses of the shoots of one plant at time t, and the shifts of its wood."""
    P = R["SP"]
    free = len(R["P"]) == 0
    x, y, z, yaw, sc = R["place"]
    T = _turn(yaw)
    if "_s" not in R:
        R["_s"] = Probe(P, R["Sf"], np.full(len(P), 0.28), R["Sp"])
        R["_q"] = _quat_mul(np.array([[math.cos(yaw / 2), 0, 0, -math.sin(yaw / 2)]]), R["Sq"]).astype(np.float32)
        if not free:
            R["_d"] = P - R["P"][R["Sn"]]
    Q = R["_s"]
    u = th = None
    up = th_ = 0.0
    if not free:
        u, th = wood(R, t)
        th_ = th[R["Sn"]]
        up = u[R["Sn"]] + np.cross(th_, R["_d"])
    g = Q.gust(t)
    v = U * Q.pr * g
    own = np.cross(R["ax"], Q.load(t, g)) * (0.035 if not free else 0.03 * (1 - float(R["stiff"])))          # a leafy shoot bends 2 deg under U, 7 in a gust
    tw = 0.05 * (v / U) * np.sin(2 * math.pi * 0.37 * R["Fl"] * t + 3 * R["Sp"])
    w = ((th_ + own + R["ax"] * tw[:, None]) @ T.T).astype(np.float32)
    p = ((P + up - (x, y, z)) @ T.T) / sc
    a = np.linalg.norm(w, axis=1) + 1e-9
    e = np.empty((len(w), 4), np.float32)
    e[:, 0], e[:, 1:] = np.cos(a / 2), (np.sin(a / 2) / a)[:, None] * w
    lev = np.floor(np.clip((v - 0.7) / 3.6, 0, 1) * KA + 0.999 * R["Du"]).astype(np.int32).clip(0, KA)
    ph = np.floor((R["Fl"] * (t + 0.5 * Q.swing(t)) + R["Du"]) % 1.0 * KP).astype(np.int32) % KP
    return p.astype(np.float32), _quat_mul(e, R["_q"]).astype(np.float32), np.where(lev > 0, 1 + (lev - 1) * KP + ph, 0), u, th


def pose_tree(o, t, KP, KA, frame=0.0, dt=1 / 24):
    """Shoots (and wood) of one plant round time t: their state half a frame earlier and half a frame later is stored in the points, and the
    node tree goes from one to the other with the scene's time, so an open shutter sees them move."""
    R = _rig(o)
    last = R.get("_last")
    a = last[1] if last is not None and abs(last[0] - (t - dt / 2)) < 1e-5 else shoots_at(R, t - dt / 2, KP, KA)
    b = shoots_at(R, t + dt / 2, KP, KA)
    R["_last"] = t + dt / 2, b
    me = o.data
    me.vertices.foreach_set("co", a[0].ravel())
    at = me.attributes
    at["co1"].data.foreach_set("vector", b[0].ravel())
    at["rot"].data.foreach_set("value", a[1].ravel())
    at["rot1"].data.foreach_set("value", b[1].ravel())
    at["idx"].data.foreach_set("value", (R["Si"] + a[2]).astype(np.int32))
    at["f0"].data.foreach_set("value", np.full(len(me.vertices), frame - 0.5, np.float32))
    me.update_tag()
    if a[3] is None or not bool(R["wood"]):
        return
    import bpy
    k = bpy.data.objects.get(o.get("wood", ""))
    if k is not None:
        w = k.data
        n = len(w.vertices)
        x, y, z, yaw, sc = R["place"]
        T = _turn(yaw)
        if "co0" not in R:
            c = np.empty(3 * n, np.float32)
            w.vertices.foreach_get("co", c)
            i = np.empty(n, np.int32)
            w.attributes["node"].data.foreach_get("value", i)
            R["co0"], R["ni"] = c.reshape(-1, 3), i
            R["_v"] = (R["co0"] @ T * sc + (x, y, z) - R["P"][i]).astype(np.float32)
        i = R["ni"]
        u, th = (a[3] + b[3]) / 2, (a[4] + b[4]) / 2
        w.vertices.foreach_set("co", (R["co0"] + (((u[i] + np.cross(th[i], R["_v"])) @ T.T) / sc)).astype(np.float32).ravel())
        w.update_tag()


OUT = "fall_out.json"
_out = {}


def left_out(key):
    """Names of the loose leaves that touch the robot or somebody in the recorded film (written by  python wind.py check)."""
    if key not in _out:
        import json
        import os
        p = os.path.join(os.path.dirname(os.path.abspath(__file__)), OUT)
        d = json.load(open(p)) if os.path.exists(p) else {}
        if d and d["key"] != key:
            print("wind:", OUT, "belongs to other leaves; run  python wind.py check  again")
            d = {}
        _out[key] = set(d.get("names", []))
    return _out[key]


def pose(scene, t):
    """Everything as the wind has it at film time t. Returns the leaves that are in the air."""
    air = []
    for o in scene.objects:
        if "rig" in o and not o.hide_render:
            pose_tree(o, float(t), KP, KA, scene.frame_current_final)
        elif "cloth" in o:
            pose_cloth(o, float(t))
        elif "fly" in o:
            o.hide_render = o.name in left_out(o["key"])
            if not o.hide_render and pose_fly(o, float(t), scene.frame_current_final):
                air.append(o)
    return air


# ------------------------------------------------------------------ falling and sliding leaves
Z0 = 0.002                                                  # m, roughness of paving
MU = 0.45                                                   # leaf on dry stone


def fly(x0, t0, T, ground, seed=1, size=None, gram=None, bow=None, q0=None, dt=5e-4, keep=1 / 48):
    """Leaves let go at places x0 (n, 3) and times t0, for T seconds, as thin rigid plates in the wind. Measured laws: force on a plate across its
    face with C = 2 sin a / (0.56 + 0.44 sin a) (Rayleigh, Hoerner), skin friction 0.08; its point of attack lies 0.3 (1 - sin a) of the
    length ahead of the middle (Joessel), that makes the leaf rock and tumble; carried air pi/4 rho c. Ground: stiff contact at ten points
    of the rim, dry friction. Returns times (k,), places (k, n, 3), quaternions (k, n, 4)."""
    r = np.random.default_rng(seed)
    n = len(x0)
    c = np.clip(r.normal(0.062, 0.010, n), 0.04, 0.09) if size is None else size          # length
    w = 0.66 * c
    ms = np.clip(r.normal(0.095, 0.018, n), 0.05, 0.14) if gram is None else gram          # kg/m2: half dry
    S = 0.74 * c * w
    m = ms * S
    ma = 0.25 * math.pi * RHO * w * S
    I = np.stack([m * w ** 2 / 14, m * c ** 2 / 14, m * (w ** 2 + c ** 2) / 14], 1)           # x along the leaf, z across its face; Ix: turn about its length
    Ia = I + np.stack([ma * w ** 2 / 40, ma * c ** 2 / 40, 0 * m], 1)
    a = np.linspace(0, 2 * math.pi, 10, endpoint=False)
    bow = r.uniform(0.04, 0.16, n) if bow is None else bow     # the blade is curved: it rests on its ends
    B = np.stack([np.cos(a)[None] * c[:, None] / 2, np.sin(a)[None] * w[:, None] / 2, (bow * c)[:, None] * (np.cos(a)[None] ** 2 - 0.5)], 2)
    x = np.array(x0, float)
    v = velocity(x, np.asarray(t0, float)) * 0.2
    q = r.normal(0, 1, (n, 4))
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    om = r.normal(0, 3, (n, 3))                            # body axes
    if q0 is not None:
        q, v, om = q0.copy(), v * 0, om * 0
    K_ = int(round(T / dt))
    every = int(round(keep / dt))
    out, still = [], np.zeros(n)
    wv = None
    tm = np.array(t0, float)
    k_n = m * 9.81 / 3 / 2.0e-4                             # sinks 0.2 mm under its weight on three points
    c_n = 0.9 * np.sqrt(k_n * m)
    for i in range(K_ + 1):
        w_, x_, y_, z_ = q.T
        R = np.stack([np.stack([1 - 2 * (y_ * y_ + z_ * z_), 2 * (x_ * y_ - w_ * z_), 2 * (x_ * z_ + w_ * y_)], 1), np.stack([2 * (x_ * y_ + w_ * z_), 1 - 2 * (x_ * x_ + z_ * z_), 2 * (y_ * z_ - w_ * x_)], 1),
                      np.stack([2 * (x_ * z_ - w_ * y_), 2 * (y_ * z_ + w_ * x_), 1 - 2 * (x_ * x_ + y_ * y_)], 1)], 1)
        if i % every == 0:
            out.append(np.concatenate([x, q], 1))
        if i % 20 == 0:                                      # wind changes slowly against dt; near the ground it is nearly still
            h = np.maximum(x[:, 2] - ground(x[:, 0], x[:, 1]), 0.004)
            y_ = x.copy()
            y_[:, 2] = 1.0
            wv = velocity(y_, tm + i * dt) / profile(1.0) * (np.log1p(h / Z0) / math.log1p(4 / Z0))[:, None]          # logarithmic near the ground
        rel = np.einsum("nij,ni->nj", R, v - wv)              # body axes
        sp = np.linalg.norm(rel, axis=1) + 1e-6
        sa = np.abs(rel[:, 2]) / sp
        Cn = 2.0 * sa / (0.56 + 0.44 * sa)
        Fz = -0.5 * RHO * S * sp ** 2 * Cn * np.sign(rel[:, 2])
        tx = rel[:, :2] / (np.linalg.norm(rel[:, :2], axis=1, keepdims=True) + 1e-6)
        Ft = -0.5 * RHO * (S * (sp * 0.08 + 0.02))[:, None] * rel[:, :2]
        Ft[:, 0] -= 0.5 * RHO * 1.1 * bow * c * w * np.abs(rel[:, 0]) * rel[:, 0]          # a curled blade stands in the wind with its bow
        cp = 0.3 * (1 - sa)[:, None] * np.stack([c, w], 1) * tx
        M = np.stack([cp[:, 1] * Fz, -cp[:, 0] * Fz, 0 * Fz], 1)
        dm = 0.5 * RHO * S[:, None] * np.stack([w ** 3, c ** 3, 0.3 * c ** 3], 1) * (0.35 * np.abs(om) + 0.9 * (sp / c)[:, None])
        M = M - dm * om
        Fb = np.column_stack([Ft, Fz])
        F_ = np.einsum("nij,nj->ni", R, Fb)
        # contact
        Pw = np.einsum("nij,nkj->nki", R, B)
        pz = x[:, None, 2] + Pw[..., 2]
        low = x[:, 2] - c / 2 - ground(x[:, 0], x[:, 1]) < 0.02
        if low.any():
            j = np.flatnonzero(low)
            gz = ground(x[j, None, 0] + Pw[j, :, 0], x[j, None, 1] + Pw[j, :, 1])
            d = np.minimum(gz - pz[j], 0.02)
            hit = d > 0
            if hit.any():
                ow = np.einsum("nij,nj->ni", R[j], om[j])
                pv = v[j, None] + np.cross(ow[:, None], Pw[j])
                fn = np.maximum(np.where(hit, k_n[j, None] * d - c_n[j, None] * pv[..., 2], 0), 0)
                vt = pv[..., :2]
                vs = np.linalg.norm(vt, axis=2) + 1e-9
                ft = -(MU * fn * np.minimum(vs / 0.02, 1) / vs)[..., None] * vt
                fc = np.concatenate([ft, fn[..., None]], 2)
                F_[j] += fc.sum(1)
                M[j] += np.einsum("nij,ni->nj", R[j], np.cross(Pw[j], fc).sum(1))
        # carried air weighs across the face only
        ab = np.einsum("nij,ni->nj", R, F_ + np.array([0, 0, -9.81]) * m[:, None])
        ab = ab / np.stack([m, m, m + ma], 1)
        v = v + np.einsum("nij,nj->ni", R, ab) * dt
        om = om + (M - np.cross(om, I * om)) / Ia * dt
        om = np.clip(om, -60, 60)
        x = x + v * dt
        dq = 0.5 * dt * _quat_mul(q, np.column_stack([np.zeros(n), om]))
        q = q + dq
        q /= np.linalg.norm(q, axis=1, keepdims=True)
    O = np.array(out)
    return np.arange(len(O)) * keep, O[..., :3], O[..., 3:], c, bow


FILE = "fall.npz"
END = 66.0                                                  # s of film that have falling leaves
CLEAR = 0.95, 0.60, 2.2                                      # m: from the robot's way, from the ways of the people, up to this height


def bows(n):
    """Bow of the n leaf forms as a share of their length: three quarters nearly flat, the last quarter dry and curled."""
    k = np.arange(n)
    return np.where(k < 3 * n // 4, 0.05 + 0.13 * ((k * 7) % n) / n, 0.30 + 0.16 * ((k * 5) % 7) / 7)


def _near(P, line):
    """Distance in plan of places (.., 2) to a polyline."""
    a, b = np.array(line[:-1], float), np.array(line[1:], float)
    d = b - a
    t = np.clip(((P[..., None, :] - a) * d).sum(-1) / (d * d).sum(-1), 0, 1)
    return np.linalg.norm(P[..., None, :] - a - t[..., None] * d, axis=-1).min(-1)


def _free(P, h, F):
    """Which tracks P (k, n, 2) with heights h over the ground keep away from robot and people, and end clear of everything that stands there."""
    import layout as L
    low = h < CLEAR[2]
    ok = np.ones(P.shape[1], bool)
    for W in L.WAYS:
        ok &= ~((_near(P, W) < CLEAR[0]) & low).any(0)
    for p in L.PEOPLE:
        ok &= ~((_near(P, p["path"]) < CLEAR[1]) & low).any(0)
    for k, a, b, hx, hy, yaw in F:                            # solid things up to 1 m
        d = P - (a, b)
        if k == "disc":
            inn = np.hypot(d[..., 0], d[..., 1]) < hx + 0.05
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            inn = (np.abs(c * d[..., 0] + s * d[..., 1]) < hx + 0.05) & (np.abs(-s * d[..., 0] + c * d[..., 1]) < hy + 0.05)
        ok &= ~(inn & (h < 1.1)).any(0)
    return ok


def fallers(rigs, shapes):
    """Tracks of all moving leaves over the film: falling ones from the crowns `rigs` (list of rig, share) and a few restless ones on the ground.
    Kept in fall.npz; computed again (a minute) when trees, ground or laws change. shapes: number of leaf forms."""
    import hashlib
    import os

    import layout as L
    r = np.random.default_rng(66)
    T = np.arange(-8.0, END, 0.25)
    x0, t0 = [], []
    for R, n in rigs:
        P = R["SP"]
        g = gust(P.mean(0)[None].repeat(len(T), 0), T) ** 3        # leaves come off in gusts
        t = r.choice(T, n, p=g / g.sum()) + r.uniform(0, 0.25, n)
        i = r.choice(len(P), n, p=(q := np.exp(-1.2 * (P[:, 2] - P[:, 2].min()) / np.ptp(P[:, 2]))) / q.sum())
        x0.append(P[i] - [0, 0, 0.10])
        t0.append(t)
    x0, t0 = np.concatenate(x0).astype(float), np.concatenate(t0)
    F = L.footprint(1.0)
    gx, gy = np.meshgrid(np.arange(-12, 20, 0.37), np.arange(-12, 13, 0.37))
    key = hashlib.sha1(repr((x0.round(4).tolist(), t0.round(4).tolist(), U, DIR, MU, L.WAYS, L.PEOPLE, F, shapes, 7)).encode() + L.ground(gx, gy).astype(np.float32).tobytes()).hexdigest()[:12]
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), FILE)
    if os.path.exists(path):
        with np.load(path, allow_pickle=False) as z:
            if str(z["key"]) == key:
                return {k: z[k] for k in z.files}
    out = []
    n = len(x0)
    form = r.integers(0, 3 * shapes // 4, n)
    bow = bows(shapes)[form]
    tt, P, Q, c, _ = fly(x0, t0, 14.0, L.ground, 5, bow=bow)
    out.append((t0, P, Q, c, form))
    # restless ones: dry, curled, on dry ground, where the strongest gusts are
    n = 90
    xy = np.column_stack([r.uniform(3.2, 19.2, n), r.uniform(-12, 12.6, n)])
    ts = T[(T > 1) & (T < END - 12)]
    s = np.array([gust(np.array([[x, y, 1.0]]).repeat(len(ts), 0), ts + 3.0) for x, y in xy])
    t1 = ts[s.argmax(1)]
    form2 = r.integers(3 * shapes // 4, shapes, n)
    bow2 = bows(shapes)[form2]
    size2 = np.clip(r.normal(0.052, 0.008, n), 0.035, 0.07)
    start = np.column_stack([xy, L.ground(*xy.T) + 0.55 * bow2 * size2])
    a = r.uniform(0, 6.28, n)
    q0 = np.column_stack([np.cos(a / 2), 0 * a, 0 * a, np.sin(a / 2)])
    tt2, P2, Q2, c2, _ = fly(start, t1, 14.0, L.ground, 6, size=size2, bow=bow2, gram=np.clip(r.normal(0.060, 0.012, n), 0.035, 0.09), q0=q0)
    go = np.linalg.norm(P2[-1] - P2[24], axis=1) > 0.03
    print("  wind: %d of %d dry leaves on the ground move in a gust, by %.2f m (median)" % (go.sum(), n, np.median(np.linalg.norm(P2[-1] - P2[24], axis=1)[go]) if go.any() else 0))
    k = np.flatnonzero(go)[:24]
    out.append((t1[k], P2[:, k], Q2[:, k], c2[k], form2[k]))
    t0, P, Q, c, form = [np.concatenate([o[i] for o in out], 1 if i in (1, 2) else 0) for i in range(5)]
    h = P[..., 2] - L.ground(P[..., 0], P[..., 1])
    ok = _free(P[..., :2], h, F) & (h[-1] < 0.035) & (np.linalg.norm(P[-1] - P[-24], axis=1) < 0.01)
    print("  wind: %d of %d falling leaves kept" % (ok.sum(), len(ok)))
    d = dict(key=np.array(key), hz=np.array(48.0), t0=t0[ok], P=P[:, ok].astype(np.float32), Q=np.round(Q[:, ok] * 32767).astype(np.int16), c=c[ok].astype(np.float32), form=form[ok], rest=h[-1, ok])
    np.savez_compressed(path, **d)
    return d


def _blockers(coll, d, skip):
    """Which tracks run through something in the scene: rays along the tracks against every mesh they come near."""
    import layout as L
    import mathutils
    P = d["P"][::3].astype(float)
    h = P[..., 2] - L.ground(P[..., 0], P[..., 1])
    a, b = P[:-1], P[1:]
    hit = np.zeros(P.shape[1], bool)
    use = (np.minimum(h[:-1], h[1:]) > 0.05) & (np.linalg.norm(b - a, axis=2) > 1e-4)
    for o in coll.all_objects:
        if o.type != "MESH" or len(o.data.polygons) == 0 or o.name.startswith(skip):
            continue
        M = o.matrix_world
        B = np.array([M @ mathutils.Vector(q) for q in o.bound_box])
        m = use & ~hit[None] & (np.maximum(a, b) > B.min(0) - 0.02).all(2) & (np.minimum(a, b) < B.max(0) + 0.02).all(2)
        if not m.any():
            continue
        Mi = M.inverted()
        for i, j in zip(*np.nonzero(m)):
            if hit[j]:
                continue
            p, q = Mi @ mathutils.Vector(a[i, j]), Mi @ mathutils.Vector(b[i, j])
            e = q - p
            if o.ray_cast(p, e.normalized(), distance=e.length)[0]:
                hit[j] = True
    return hit


def build(coll):
    """Everything of the wind that is not a plant: leaves in the air and on the ground, cloth on the shop fronts."""
    import bpy

    import green
    bpy.context.view_layer.update()                           # places of everything that was only just put in
    rigs = []
    for o in coll.all_objects:
        if "rig" in o and o.name.startswith("tree"):
            rigs.append((_rig(o), 7))
        elif "rig" in o and o.name.startswith("park_tree"):
            rigs.append((_rig(o), 11))
    lib = green.loose_leaves()
    d = fallers(rigs, len(lib))
    bad = _blockers(coll, d, ("tree", "park_tree", "plant", "fly_"))
    print("  wind: %d tracks run into things and are left out" % bad.sum())
    for i in np.flatnonzero(~bad):
        o = bpy.data.objects.new(f"fly_{i:03d}", lib[int(d["form"][i])])
        o.scale = (float(d["c"][i]),) * 3
        o.rotation_mode = "QUATERNION"
        o["fly"] = np.concatenate([[float(d["t0"][i]), float(d["hz"])], np.zeros(0)]).tolist()
        k = _cut(d["P"][:, i], d["Q"][:, i])
        o["fly_p"] = d["P"][:k, i].astype(np.float32).tobytes()
        o["fly_q"] = d["Q"][:k, i].tobytes()
        o["key"] = str(d["key"])
        coll.objects.link(o)
        pose_fly(o, 0.0, None)
    clear_sprays(coll)
    valances(coll)
    # plants stay at rest in the saved scene: the stems are collision shapes, and pose() takes the wood it finds first for the calm state


def clear_sprays(coll, d=0.05):
    """Shoots of the trees that stand inside or closer than d to something built are taken away (size nought). Returns their number. Of the ones between the
    sun and the library's glass front most go as well: the gardener has cut the crown there, and the panes' bars stand on the floor of the lobby."""
    import mathutils

    import layout as L
    a, e = math.radians(L.SUN["az"]), math.radians(L.SUN["el"])
    sun = np.array([math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), math.sin(e)])
    r = np.random.default_rng(77)
    things = []
    for o in coll.all_objects:
        if o.type == "MESH" and len(o.data.polygons) and "rig" not in o and not o.name.startswith(("tree", "park_tree", "plant", "ivy", "fly_", "far", "lawn")):
            B = np.array([o.matrix_world @ mathutils.Vector(q) for q in o.bound_box])
            things.append((o, B.min(0) - d, B.max(0) + d))
    n = 0
    for t in coll.all_objects:
        if "rig" not in t or not t.name.startswith(("tree", "park_tree")):
            continue
        P = _rig(t)["SP"].astype(float)
        bad = np.zeros(len(P), bool)
        for o, lo, hi in things:
            k = np.flatnonzero((P > lo).all(1) & (P < hi).all(1) & ~bad)
            if len(k) == 0:
                continue
            Mi, M = o.matrix_world.inverted(), o.matrix_world
            for i in k:
                ok, c, nn, _ = o.closest_point_on_mesh(Mi @ mathutils.Vector(P[i]))
                if ok:
                    e = mathutils.Vector(P[i]) - M @ c
                    bad[i] = e.length < d or (e.length < 0.6 and e.dot(M.to_3x3() @ nn) < 0)
        if t.name.startswith("tree"):
            w = P - sun * ((P[:, 0] - L.X_WALL) / sun[0])[:, None]                       # where the way of the light goes through the front
            cut = (P[:, 0] < L.X_WALL) & (w[:, 1] > L.PORTAL["y0"] - 0.1) & (w[:, 1] < L.PORTAL["y1"] + 0.1) & (w[:, 2] > L.Z2 + 0.1) & (w[:, 2] < L.Z2 + L.PORTAL["h"] + 0.1)
            cut &= (r.random(len(P)) < 0.80) & ~bad
            if cut.any():
                print("  wind: %s: %d of %d shoots cut out of the light of the entrance" % (t.name, cut.sum(), len(P)))
            bad |= cut
        if bad.any():
            a = t.data.attributes["size"].data
            s = np.empty(len(P), np.float32)
            a.foreach_get("value", s)
            s[bad] = 1e-4
            a.foreach_set("value", s)
            print("  wind: %s has %d of %d shoots in walls or lamps, taken away" % (t.name, bad.sum(), len(P)))
            n += int(bad.sum())
    print("  wind: %d shoots stood in something" % n)
    return n


def _cut(P, Q):
    """Samples up to where the leaf has come to rest."""
    m = np.flatnonzero(np.linalg.norm(P - P[-1], axis=1) > 5e-4)
    return min(len(P), (m[-1] + 3) if len(m) else 2)


def _track(o, t):
    k = o.name, len(o["fly_p"])
    if k not in _R:
        _R[k] = np.frombuffer(bytes(o["fly_p"]), np.float32).reshape(-1, 3), np.frombuffer(bytes(o["fly_q"]), np.int16).reshape(-1, 4) / 32767.0
    P, Q = _R[k]
    t0, hz = o["fly"]
    s = float(np.clip((t - t0) * hz, 0, len(P) - 1))
    i = min(int(s), len(P) - 2)
    f = s - i
    a, b = Q[i], Q[i + 1]
    q = a * (1 - f) + b * f * (1 if a @ b >= 0 else -1)
    return P[i] * (1 - f) + P[i + 1] * f, q / np.linalg.norm(q), 0 < (t - t0) * hz < len(P) - 1


def pose_fly(o, t, frame, step=0.5):
    """Place of a loose leaf; while it flies, three keys round the frame give the renderer its motion (blur)."""
    p, q, moving = _track(o, t)
    o.animation_data_clear()
    o.location, o.rotation_quaternion = p, q
    if moving and frame is not None:
        last = None
        for k in (-1, 0, 1):
            p, q, _ = _track(o, t + k * step / 24)
            if last is not None and q @ last < 0:
                q = -q
            last = q
            o.location, o.rotation_quaternion = p, q
            o.keyframe_insert("location", frame=frame + k * step)
            o.keyframe_insert("rotation_quaternion", frame=frame + k * step)
    return moving


# ------------------------------------------------------------------ cloth that hangs from a bar: the valance of an awning
def valances(coll, mat="awning", drop=(0.10, 0.40), sigma=0.32):
    """Takes the hanging strips of the awnings (upright faces of a material `awning*` below a sloping one) out of the house meshes and makes them
    swing: every width of cloth is a pendulum of canvas (sigma kg/m2) in the wind across it, damped by the air; the lower edge lags and ripples."""
    import bpy
    out = []
    for o in list(coll.all_objects):
        if o.type != "MESH" or "rig" in o or o.name.startswith("valance"):
            continue
        me = o.data
        ids = [i for i, m in enumerate(me.materials) if m and m.name.startswith(mat)]
        if not ids or me.users > 1:
            continue
        n = len(me.polygons)
        mi = np.empty(n, np.int32)
        me.polygons.foreach_get("material_index", mi)
        k = np.flatnonzero(np.isin(mi, ids))
        co = np.empty(3 * len(me.vertices), np.float32)
        me.vertices.foreach_get("co", co)
        co = co.reshape(-1, 3)
        hang = [i for i in k if np.ptp((V := co[list(me.polygons[i].vertices)])[:, 2]) > 0.02 and abs(me.polygons[i].normal[2]) < 0.35 and np.ptp(V[:, 2]) < drop[1]]
        if len(hang) < 6:
            continue
        # strips along one front share one normal and one height
        W = np.array(o.matrix_world)
        groups = {}
        for i in hang:
            c, nn = me.polygons[i].center, me.polygons[i].normal
            nn = np.array(nn) * (1 if abs(nn[0]) + abs(nn[1]) > 0 else 1)
            key = round(float(np.array(c) @ nn) * 4), round(nn[0], 1), round(nn[1], 1)
            groups.setdefault(key, []).append(i)
        gone, made = [], []
        for key, F_ in groups.items():
            V = np.concatenate([co[list(me.polygons[i].vertices)] for i in F_])
            top = V[:, 2].max()
            if len(F_) < 6 or not drop[0] < np.ptp(V[:, 2]) < drop[1]:
                continue
            nn = np.array(me.polygons[F_[0]].normal)
            nn = nn * [1, 1, 0] / np.hypot(nn[0], nn[1])
            u = np.array([-nn[1], nn[0], 0.0])
            a = V @ u
            v, f, ms = [], [], []
            for i in F_:                                      # finer: each face cut into strips for the ripple
                P = co[list(me.polygons[i].vertices)]
                b = len(v)
                v += list(P)
                f.append(tuple(range(b, b + len(P))))
                ms.append(int(mi[i]))
            m2 = bpy.data.meshes.new(f"valance_{len(out)}")
            m2.from_pydata([tuple(p) for p in v], [], f)
            m2.polygons.foreach_set("material_index", ms)
            for m in me.materials:
                m2.materials.append(m)
            import bmesh
            bm = bmesh.new()
            bm.from_mesh(m2)
            bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=3, use_grid_fill=True)
            bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=2e-4)
            for q in bm.faces:
                q.smooth = True
            bm.to_mesh(m2)
            bm.free()
            q = bpy.data.objects.new(m2.name, m2)
            q.matrix_world = o.matrix_world
            coll.objects.link(q)
            C = np.empty(3 * len(m2.vertices), np.float32)
            m2.vertices.foreach_get("co", C)
            q["cloth"] = [float(top), *map(float, nn), float(np.ptp(V[:, 2])), sigma]
            q["cloth0"] = C.tobytes()
            out.append(q)
            made.append(q)
            gone += F_
        if gone:
            import bmesh
            bm = bmesh.new()
            bm.from_mesh(me)
            bm.faces.ensure_lookup_table()
            bmesh.ops.delete(bm, geom=[bm.faces[i] for i in gone], context="FACES")
            bm.to_mesh(me)
            bm.free()
        for q in made:
            _air(q, me)
    print("  wind: %d valances" % len(out))
    return out


def _air(q, me):
    """The strip hangs from the rail with a little air: let down (and forward) by the least way that keeps it clear of the house."""
    from mathutils.bvhtree import BVHTree
    V = np.frombuffer(bytes(q["cloth0"]), np.float32).reshape(-1, 3)
    c = np.empty(3 * len(me.vertices), np.float32)
    me.vertices.foreach_get("co", c)
    c = c.reshape(-1, 3)
    lo, hi = V.min(0) - 0.1, V.max(0) + 0.1
    F_ = [f for f in (tuple(p.vertices) for p in me.polygons) if (c[list(f)].max(0) > lo).all() and (c[list(f)].min(0) < hi).all()]
    if not F_:
        return
    use = np.unique(np.concatenate([np.array(f) for f in F_]))
    lut = {int(a): i for i, a in enumerate(use)}
    house = BVHTree.FromPolygons([tuple(map(float, c[a])) for a in use], [tuple(lut[a] for a in f) for f in F_])
    f = [tuple(p.vertices) for p in q.data.polygons]
    n = np.array([q["cloth"][1], q["cloth"][2], 0.0])
    way = sorted((dz + 1.5 * abs(dn), dz, dn) for dz in (0.0005, 0.001, 0.0015, 0.003, 0.006, 0.010, 0.014, 0.018, 0.022, 0.028) for dn in (-0.0024, -0.0018, -0.0012, -0.0006, 0.0, 0.0015, 0.003, 0.006, 0.010, 0.015))
    best = None
    for _, dz, dn in way:                                     # clear of it, and less than 0.9 mm away from it
        P = V + n * dn - np.array([0, 0, dz])
        if house.overlap(BVHTree.FromPolygons([tuple(map(float, p)) for p in P], f)):
            continue
        gap = min(house.find_nearest(tuple(map(float, p)))[3] for p in P[V[:, 2] > V[:, 2].max() - 0.02])
        if best is None or gap < best[0]:
            best = gap, dz, dn, P
        if gap < 0.9e-3:
            break
    if best is None:
        print("  wind:", q.name, "finds no free place, left where it was")
        return
    gap, dz, dn, P = best
    print("  wind: %s let down %.1f mm, %.1f mm forward, %.1f mm of air" % (q.name, 1e3 * dz, 1e3 * dn, 1e3 * gap))
    P = P.astype(np.float32)
    del q["cloth0"]                                           # setting bytes over bytes would cut them at the first zero
    q["cloth0"] = P.tobytes()
    q["cloth"] = [q["cloth"][0] - dz, *list(q["cloth"])[1:]]
    q.data.vertices.foreach_set("co", P.ravel())
    q.data.update()


def pose_cloth(o, t):
    top, a, b, _, h, sigma = o["cloth"]
    n = np.array([a, b, 0.0])
    V = np.frombuffer(bytes(o["cloth0"]), np.float32).reshape(-1, 3).astype(float)
    M = np.array(o.matrix_world)
    X = V @ M[:3, :3].T + M[:3, 3]
    s = np.clip((top - V[:, 2]) / h, 0, 1.1)
    X[:, 2] = M[2, 3] + top
    f0 = np.full(len(V), math.sqrt(1.5 * 9.81 / h) / (2 * math.pi))
    F_ = 0.5 * RHO * U * U * 1.1 * 0.55 / (sigma * 9.81) * load(X - 0.35 * np.outer(s, D), t, f0, np.full(len(V), 0.22))     # 0.55: the house front shelters it; the lower edge answers a little later
    th = np.arctan(F_ @ n)
    th = np.clip(th, -0.35, 0.9) + 0.10 * s * np.sin(2 * math.pi * 2.3 * (t + 0.6 * swing(X, t)) - 9.0 * (X @ np.array([-b, a, 0.0]))) * np.clip(np.linalg.norm(F_, axis=1) * 2.5, 0, 1.5)
    r = s * h
    P = V + n * (r * np.sin(th))[:, None]
    P[:, 2] += r * (1 - np.cos(th))
    o.data.vertices.foreach_set("co", P.astype(np.float32).ravel())
    o.data.update()


# ------------------------------------------------------------------ the loose leaves against the recorded film
def check(film=None, fall=None):
    """Every loose leaf against the recorded ways of robot, people and moved things, at every frame and half frame of every shot, flying or
    lying. A leaf that comes closer than its own size and the reach of the other is written to fall_out.json; pose() leaves it out.
        python3 wind.py check [film.json]          (numpy only)"""
    import json
    import os
    import sys
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, os.path.join(here, "..", "film"))
    import filmspec as FS
    with np.load(fall or os.path.join(here, FILE), allow_pickle=False) as z:
        d = {k: z[k] for k in z.files}
    n, hz = len(d["t0"]), float(d["hz"])
    names = d["names"].tolist() if "names" in d else [f"fly_{i:03d}" for i in range(n)]
    if not n or len(names) != n or len(set(names)) != n:
        raise ValueError("missing or duplicate loose leaf paths")
    film_ = FS.film(film)
    out, shots = {}, 0
    for s in film_["shots"]:
        if s["scene"] != "campus":
            continue
        shots += 1
        r = FS.shot_rec(s)
        moved = {b: P for b, P in r["D"].items() if np.abs(P[:, :3] - P[0, :3]).max() > 5e-3}
        for k in np.arange(0, s["n"], 0.5):
            t = (s["start"] + k) / film_["fps"]
            f = np.clip((t - d["t0"]) * hz, 0, len(d["P"]) - 1.001)
            i = f.astype(int)
            a = np.arange(n)
            X = d["P"][i, a] + (d["P"][i + 1, a] - d["P"][i, a]) * (f - i)[:, None]
            T = float(FS.rec_time(film_, s, k))
            j = min(int(round(T * r["hz"])), len(r["people"]) - 1)
            solid = []                                        # x, y, radius, from, to, who
            p = FS.pose(r["B"]["base"], r["hz"], T)[0]
            mast = float(r["mast"][min(j, len(r["mast"]) - 1)]) if len(r["mast"]) else 0.0
            solid.append((p[0], p[1], 0.48, p[2] - 0.6, p[2] + 0.75 + mast, "robot"))
            for b, P in r["B"].items():
                q = FS.pose(P, r["hz"], T)[0]
                solid.append((q[0], q[1], 0.22, q[2] - 0.3, q[2] + 0.3, "robot " + b))
            for b, P in moved.items():
                q = FS.pose(P, r["hz"], T)[0]
                solid.append((q[0], q[1], 0.45, q[2] - 0.6, q[2] + 0.9, b))
            for m, w in enumerate(r["people"][j] if r["people"] else []):
                solid.append((w[0], w[1], 0.45, w[2] - 0.05, w[2] + 2.0, f"person {m}"))
            for x, y, R, z0, z1, who in solid:
                near = (np.hypot(X[:, 0] - x, X[:, 1] - y) < R + d["c"] / 2) & (X[:, 2] > z0) & (X[:, 2] < z1)
                for q in np.flatnonzero(near):
                    out.setdefault(names[q], f"{who} in {s['id']} at {t:.2f} s")
    json.dump(dict(key=str(d["key"]), names=sorted(out), why=out, shots=shots, missing=film_["missing"]), open(os.path.join(here, OUT), "w"), indent=0)
    print(f"{n} loose leaves, {shots} shots checked, {len(film_['missing'])} shots without a recording {list(film_['missing'])}; left out: {len(out)}")
    for k, w in out.items():
        print("  ", k, w)
    return out


if __name__ == "__main__":
    import sys
    if sys.argv[1:2] == ["check"]:
        check(*sys.argv[2:3])
    else:
        print(__doc__)
