"""
The hardest landings followed in time: the frame with its own modes, each battery, drawer and bay on its own spring, the wheel on its tread.
    python3 mk3/cad/calc_landing.py [mm]      # 10 GB, needs pypardiso; size of the elements (8); exits non-zero if something is below its factor or landing.npz was out of date
calc_drop.py balances the largest force by rigid inertia. A blow of 10 to 20 ms against modes of 50 and 60 Hz can give half as much again: this file gives the frame's stresses then, and
writes landing.npz (how the frame gives between the things it carries), from which calc_modules.py takes the loads of every module at the module's own frequency.
Damping: 2 % for the frame, 3 % for modules in bolted aluminium, 5 % where rubber, foam or glue carries them. A module's frequency may be 15 % off either way: the worst counts.
"""
import math
import os
import sys

import numpy as np

import body as B
import iface as I
import wheel as W
from base import *

FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "landing.npz")
G, M_RIM, K_HUB = 9.81, 3.9e-3, 35e3                                # m/s2; t, rim of the wheel; N/mm: both as in calc_wheel.impact()
ZETA, BOLTED, SOFT, OFF = .02, .03, .05, 1.15
# The tread is not without loss: without any, rim and tread go on chattering at 170 Hz. How much of a blow's energy the 85A filament of the pads gives back is not known: BASF states 63 ... 65 % for two printed
# TPU of 88 ... 90A. JUDGED with 80 %, which the builder checks before the wheels are printed (PRINTING.md: steel ball from 1.0 m onto a pad, back to 0.80 m at most); none and 64 % are for comparison
JUDGED, OTHERS, W_TREAD = .80, (1.0, .64), 2 * math.pi * 170        # viscous, right at the frequency with which the rim swings on the tread; slower movements lose less
Z_TREAD = -math.log(JUDGED) / 2 / math.pi


def rebound(r):
    """The share of a blow's energy that the tread gives back, for everything that is calculated from here on"""
    global Z_TREAD
    Z_TREAD = -math.log(r) / 2 / math.pi
    GIVE.clear()
HUB = {"L": np.array([0, 60.0, 0]), "R": np.array([0, -60.0, 0])}
# how the wheels meet the ground: (hub, |y| of the contact, mm it comes later); force on the tread that a rigid frame must see: calc_wheel.py, calc_drop.STATES
STATES = {"left wheel, |y| 142": ((("L", 142.0, 0.0),), 12681.0, "hub"), "left wheel, |y| 190": ((("L", 190.0, 0.0),), 11798.0, "hub"),
          "both wheels, crowns": ((("L", 90.0, 0.0), ("R", 90.0, 0.0)), 6500.0, "tread"), "both wheels, shoulders": ((("L", 109.0, 0.0), ("R", 109.0, 0.0)), 6500.0, "tread"),
          "both wheels, left one 2 deg low": ((("L", 109.0, 0.0), ("R", 90.0, 6.9)), 6500.0, "both wheels, shoulders"),
          "right wheel, |y| 142": ((("R", 142.0, 0.0),), 12681.0, "left wheel, |y| 142"), "right wheel, |y| 190": ((("R", 190.0, 0.0),), 11798.0, "left wheel, |y| 190"),
          "both wheels, right one 2 deg low": ((("L", 90.0, 6.9), ("R", 109.0, 0.0)), 6500.0, "both wheels, shoulders")}
PITCH = range(-180, 180, 30)
FREQ = (1000.0, 200.0, 140.0, 100.0, 80.0, 65.0, 50.0)


def skew(p):
    x, y, z = p
    return np.array([[0, z, -y], [-z, 0, x], [y, -x, 0]], float)     # w -> w x p


def at_point(p):
    """Motion (6) about the origin -> motion of the point p"""
    return np.block([[np.eye(3), skew(p)], [np.zeros((3, 3)), np.eye(3)]])


def mass6(m, I_, d=(0, 0, 0)):
    """Mass matrix (t, mm) about a point from which the centre of mass is d away; m in kg, I_ in kg m2"""
    t = at_point(d)
    return t.T @ np.block([[np.eye(3) * m / 1e3, np.zeros((3, 3))], [np.zeros((3, 3)), np.asarray(I_) * 1e3]]) @ t


class Landing:
    """data: landing.npz. mods: {name: dict(on=piece of the frame, m=kg, com, I=kg m2, f=(Hz along x, y, z), part=kg of it that the piece's mass holds already (all; or mass, com_mm, I_com_kgm2), zeta)}, drop: m. state: how
    the wheels meet the ground; the rim of a wheel that lands is a mass of its own between tread and hub."""

    def __init__(self, data, state, mods=(), drop=.22):
        s, names = self, [str(n) for n in data["names"]]
        s.names, s.at, s.drop = [*names, *mods], [*data["at"], *[np.array(q["com"], float) for q in mods.values()]] if mods else list(data["at"]), drop
        n, k, s.data, s.state = len(names), 6 * len(s.names), data, state
        M, C, J = np.zeros((k, k)), np.zeros((k, k)), np.zeros((k, 6 * n))
        for j in range(n):
            M[6 * j:6 * j + 6, 6 * j:6 * j + 6], J[6 * j:6 * j + 6, 6 * j:6 * j + 6] = data["M"][j], np.eye(6)
        for h, *_ in STATES[state][0]:
            j = 6 * names.index("hub " + h)
            M[range(j, j + 3), range(j, j + 3)] -= M_RIM
        s.mod, spring = dict(mods), []
        for i, (q, d) in enumerate(s.mod.items()):
            j, p = 6 * (n + i), names.index(d["on"])
            t, a = at_point(s.at[n + i] - s.at[p]), 6 * p
            M[j:j + 6, j:j + 6], J[j:j + 6, a:a + 6] = mass6(d["m"], d["I"]), t
            w = d.get("part", d["m"])
            w = w if isinstance(w, dict) else dict(mass=w, com_mm=s.at[n + i], I_com_kgm2=np.array(d["I"]) * w / d["m"])
            M[a:a + 6, a:a + 6] -= mass6(w["mass"], w["I_com_kgm2"], np.array(w["com_mm"]) - s.at[p])
            c = 1 / ((2 * math.pi * np.array(d["f"])) ** 2 * d["m"] / 1e3)
            C[range(j, j + 3), range(j, j + 3)] = c
            spring.append((j, c, d.get("zeta", BOLTED)))
        F = J @ data["F"] @ J.T + C
        R = np.vstack([at_point(p) for p in s.at])
        P = np.eye(k) - R @ np.linalg.solve(R.T @ M @ R, R.T @ M)
        S = np.linalg.cholesky(M).T
        Q = S @ P @ F @ P.T @ S.T
        e, v = np.linalg.eigh((Q + Q.T) / 2)
        o = [i for i in np.argsort(-e) if e[i] > 1e-6 * e.max()]
        s.w, s.V, s.M, s.R, s.k, s.J = 1 / np.sqrt(e[o]), np.linalg.solve(S, v[:, o]), M, R, k, J
        s.Vr, s.z = np.linalg.solve(np.linalg.cholesky(R.T @ M @ R), R.T).T, np.full(len(o), ZETA)
        for j, c, z in spring:                                      # damping of a mode: by the share of its energy in the module's spring
            m = M[j, j]
            s.z += (z - ZETA) * np.clip(s.w ** 2 * ((m * s.V[j:j + 3]) ** 2 * c[:, None]).sum(0), 0, 1)
        s.law = data["flat_d"], data["flat_F"]

    def hub(self, h):
        return 6 * self.names.index("hub " + h)

    def pad(self, y):
        if y < W.Y_STEP:
            d, F = self.law
            return lambda x: float(np.interp(x, d, F)) + max(x - d[-1], 0.0) * (F[-1] - F[-2]) / (d[-1] - d[-2])
        c = math.pi * W.RO * W.E_TPU * .6 * 1.6 / 6.5                # as calc_wheel.pads()
        return lambda x: c * max(x, 0.0) ** 2 if x < 2.5 else c * (6.25 + 5 * (x - 2.5))

    def run(s, pitch, give=None, rigid=False, dt=2e-5):
        """Steps of 0.1 ms: time (s), force on each tread (N), acceleration (6 of each piece, mm/s2), force on each piece (its load less its inertia), force on the hubs (12)"""
        give, con, a = soft(s.data, s.state) if give is None else give, STATES[s.state][0], math.radians(pitch)
        turn, gs = np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]]), []
        tilt = math.atan2(con[1][2] - con[0][2], con[0][1] + con[1][1]) if len(con) > 1 else 0.0
        for h, y, _ in con:
            sg, side = (1 if h == "L" else -1), y >= W.Y_STEP and len(con) == 1
            nr, ny, r = (math.sqrt(1 - (y / W.RS) ** 2), -sg * y / W.RS, W.RS * math.sqrt(1 - (y / W.RS) ** 2)) if side else (math.cos(tilt), -math.sin(tilt), 297.0)
            n, g = turn @ np.array([0, ny, nr]), np.zeros(s.k)
            j = s.hub(h)
            g[j:j + 6] = np.r_[n, np.cross(turn @ np.array([0, sg * y, -r]) - HUB[h], n)]
            gs.append(g)
        n0 = turn @ np.array([0, -math.sin(tilt), math.cos(tilt)]) if len(con) > 1 else n
        g, m = np.array(gs), len(con)
        gf, gr, pad = g @ s.V, g @ s.Vr, [s.pad(y) if len(con) == 1 or y < W.Y_STEP else s.pad(0.0) for _, y, _ in con]
        k, v0 = 1 / (give + 1 / K_HUB), math.sqrt(2 * 9.81 * s.drop) * 1e3
        c, rv, r_ = .1 * math.sqrt(k * .025), s.Vr.T @ s.M @ (s.R @ np.r_[-v0 * n0, 0, 0, 0]), np.zeros(6)
        w, f_, fv, fa = s.w, *np.zeros((3, len(s.w)))
        x, xv, out = -np.array([q[2] for q in con]), np.full(m, v0), []
        x0, den = x.copy(), 1 + s.z * w * dt + (w * dt) ** 2 / 4
        for i in range(int(.05 / dt)):                              # rigid motion and modes: Newmark, average acceleration; rim: small steps
            hub, hv = -(gr @ r_ + (0 if rigid else gf @ f_)) + x0, -(gr @ rv + (0 if rigid else gf @ fv))
            N = k * (hub - x) + c * (hv - xv)
            pf = np.array([p(q) for p, q in zip(pad, x)])
            kt = np.array([(p(q + .01) - p(q)) / .01 for p, q in zip(pad, x)])
            pf = np.clip(pf + 2 * Z_TREAD / W_TREAD * kt * xv, 0, None)
            xv = xv + dt * (N - pf) / M_RIM
            x = x + dt * xv
            ra = gr.T @ N
            if not rigid:
                pr, pv = f_ + dt * fv + dt * dt / 4 * fa, fv + dt / 2 * fa
                fn = (gf.T @ N - w * w * pr - 2 * s.z * w * pv) / den
                f_, fv, fa = pr + dt * dt / 4 * fn, pv + dt / 2 * fn, fn
            rv = rv + dt * ra
            r_ = r_ + dt * rv
            if i % round(1e-4 / dt) == 0:
                acc = s.Vr @ ra + (0 if rigid else s.V @ fa)
                out.append((i * dt, pf, acc, g.T @ N - s.M @ acc, (g.T @ N)[s.hub("L"):s.hub("R") + 6]))
        return out

    def follow(self, H, name, dt=1e-4):
        """Acceleration (landings x steps x 6; g, rad/s2) of a piece or module under known forces on the hubs (landings x steps x 12): what is light does not change them"""
        j, h = 6 * self.names.index(name), slice(self.hub("L"), self.hub("R") + 6)
        P, w, z = H @ self.V[h], self.w, self.z
        x, v, c, out = *np.zeros((3, len(H), len(w))), []
        den = 1 + z * w * dt + (w * dt) ** 2 / 4
        for i in range(H.shape[1]):
            q, u = x + dt * v + dt * dt / 4 * c, v + dt / 2 * c
            c = (P[:, i] - w * w * q - 2 * z * w * u) / den
            x, v = q + dt * dt / 4 * c, u + dt / 2 * c
            out.append(c)
        a = np.stack(out, 1) @ self.V[j:j + 6].T + H @ self.Vr[h] @ self.Vr[j:j + 6].T
        return a / ([G * 1e3] * 3 + [1.0] * 3)

    def part(self, o, name, p, f, zeta):
        """What a light part of the frequency f feels that sits at the place p of a piece: pseudo-acceleration (g; steps x 3), a load on the part in its support"""
        j, dt = 6 * self.names.index(name), o[1][0] - o[0][0]
        a = np.stack([q[2][j:j + 6] for q in o])
        a = (a[:, :3] + np.cross(a[:, 3:], np.array(p) - self.at[j // 6])) / G / 1e3
        if f > 1e3:
            return -a
        w, x, v, c, out = 2 * math.pi * f, np.zeros(3), np.zeros(3), np.zeros(3), np.zeros_like(a)
        den = 1 + zeta * w * dt + (w * dt) ** 2 / 4
        for i in range(len(a)):
            q, u = x + dt * v + dt * dt / 4 * c, v + dt / 2 * c
            n = (-a[i] - 2 * zeta * w * u - w * w * q) / den
            x, v, c = q + dt * dt / 4 * n, u + dt / 2 * n, n
            out[i] = w * w * x
        return out


GIVE = {}


def soft(data, state):
    """mm/N of the wheel with which a rigid, empty frame sees the force of the wheel's own calculation"""
    _, F, where = STATES[state]
    if where in STATES:
        return soft(data, where)
    if state not in GIVE:
        b, lo, hi = Landing(data, state), 0.0, 4e-3
        for _ in range(11):
            g = (lo + hi) / 2
            o = b.run(0, g, rigid=True, dt=5e-5)
            f = max(np.linalg.norm(q[3][b.hub("L"):][:3]) if where == "hub" else q[1][0] for q in o)
            lo, hi = (g, hi) if f > F else (lo, g)
        GIVE[state] = g
    return GIVE[state]


class Fall:
    """All landings of the robot, empty from 0.22 m or with its 4 kg of cargo from 0.20 m: the forces on the hubs, and what anything that hangs on the frame then feels."""
    def __init__(self, data, cargo=False):
        self.data, self.cargo, self.drop, self.H = data, cargo, .20 if cargo else .22, {}
        for st in STATES:
            b = Landing(data, st, B_MODS(cargo), self.drop)
            self.H[st] = np.stack([[q[4] for q in b.run(a)] for a in PITCH])

    def felt(self, name, mod, without=()):
        """[(acceleration of its centre in g and rad/s2, state, pitch)]: the hardest instants of every landing for a module (as in Landing) that acts back on the frame"""
        out, mods = [], {n: q for n, q in B_MODS(self.cargo).items() if n not in (name, *without)} | {name: mod}
        for st, H in self.H.items():
            for a, q in zip(PITCH, Landing(self.data, st, mods, self.drop).follow(H, name)):
                r, y = np.hypot(q[:, 0], q[:, 2]), abs(q[:, 1])
                i = [(k * q[:, c]).argmax() for k in (1, -1) for c in range(3)] + [r.argmax(), (r ** 2 + y ** 2).argmax()]
                out += [(q[t], st, a) for t in sorted({int(t) for t in i})]
        return out


def worst(q):
    """Of a history of loads (steps x 3): the instants with the largest along the radius, sideways, in all"""
    r, s = np.hypot(q[:, 0], q[:, 2]), abs(q[:, 1])
    return [q[i] for i in sorted({int(r.argmax()), int(s.argmax()), int((r ** 2 + s ** 2).argmax())})]


def load():
    return dict(np.load(FILE))


# where the parts sit: piece of the frame, place
PLACES = {"plate L, pack": ("plate_L", (0, 104, -190)), "plate R, pack": ("plate_R", (0, -104, -190)), "plate L, computer": ("plate_L", (0, 95, 90)), "plate R, converters": ("plate_R", (0, -90, 90)),
          "pan, front": ("cross", (90, 0, -140)), "pan, rear": ("cross", (-90, 0, -140)), "bay, front": ("bay_F", (100, 0, 60)), "bay, rear": ("bay_R", (-100, 0, 90)),
          "mast's head": ("mast", (0, 0, 290)), "mast box": ("mast_box", (0, 0, 80)), "drives": ("axle", (0, 0, 0))}


def table(fall, zeta, freq=FREQ, m=.05):
    """Largest load along the radius and sideways (g) of a part of 50 g at each place, by its frequency"""
    t = {}
    for n, (j, p) in PLACES.items():
        for f in freq:
            q = np.array([v for v, _, _ in fall.felt("part", dict(on=j, m=m, com=p, I=np.eye(3) * m * 1.5e-4, f=(f,) * 3, zeta=zeta))])
            t[n, f] = np.hypot(q[:, 0], q[:, 2]).max(), abs(q[:, 1]).max()
    return t


def frame(h):
    """The frame of calc_drop.py with unit loads on both hubs and on all it carries; -> (frame, data of landing.npz)"""
    import calc_drop as D
    import calc_wheel as CW
    fr = D.Frame(h=h)
    for q in "LR":
        for i, w in enumerate(np.eye(6)):
            fr.add(f"hub {q}{i}", fr.seat[q], D.spread(fr.X[fr.seat[q]], np.ones(len(fr.seat[q])), w[:3], w[3:] * 1e3, D.O[q]))
    D.arm_loads(fr)
    for n, g in fr.G.items():
        for i, w in enumerate(np.eye(6)):
            fr.add(f"lump {n}{i}", slice(None), D.spread(fr.X, fr.wt[n], w[:3], w[3:], np.array(g["com_mm"])))
    fr.solve()
    names, at = [*fr.G, "hub L", "hub R"], [np.array(g["com_mm"]) for g in fr.G.values()] + [HUB["L"], HUB["R"]]
    keys = [f"lump {n}{i}" for n in fr.G for i in range(6)] + [f"hub {q}{i}" for q in "LR" for i in range(6)]
    sc = np.array([1.0] * (6 * len(fr.G)) + [1, 1, 1, 1e3, 1e3, 1e3] * 2)      # moments on the hubs are in N m
    c = [fr.key[k] for k in keys]
    F = np.zeros((len(c), len(c)))
    for i, k in enumerate(keys):
        q = np.zeros((len(fr.X), 3))
        if k[0] == "h":
            q[fr.seat[k[4]]] = D.spread(fr.X[fr.seat[k[4]]], np.ones(len(fr.seat[k[4]])), *np.split(np.eye(6)[int(k[5])] * sc[i], [3]), HUB[k[4]])
        else:
            n = k[5:-1]
            q = D.spread(fr.X, fr.wt[n], *np.split(np.eye(6)[int(k[-1])], [3]), np.array(fr.G[n]["com_mm"]))
        F[i] = np.einsum("nd,ndk->k", q, fr.U[:, :, c]) / sc[i] / sc
    M = [mass6(g["mass"], g["I_com_kgm2"]) for g in fr.G.values()]
    for q in "LR":                                                  # the far wheel is part of plate_R in inertia()
        w = fr.wheel[q]
        d = np.array(w["com_mm"]) - HUB[q]
        M.append(mass6(w["mass"], w["I_com_kgm2"], d))
    j = names.index("plate_R")
    M[j] = M[j] - mass6(fr.wheel["R"]["mass"], fr.wheel["R"]["I_com_kgm2"], np.array(fr.wheel["R"]["com_mm"]) - at[j])
    d, f = CW.flat_law()
    return fr, dict(names=np.array(names), at=np.array(at), F=F, M=np.array(M), flat_d=np.array(d), flat_F=np.array(f))


def main(h=8.0):
    import calc_drop as D
    fr, data = frame(h)
    print(f"{len(fr.X)} nodes", flush=True)
    old = load() if os.path.exists(FILE) else None
    mods = B_MODS()
    b = Landing(data, "left wheel, |y| 142", mods)
    print("modes, robot free, batteries and bays on their own springs, Hz: " + ", ".join(f"{w / 2 / math.pi:.0f}" for w in b.w[:10]))
    R = D.Report(fr)
    for drop, cargo in ((.22, False), (.20, True)):
        for st in STATES:
            b, cases, most = Landing(data, st, B_MODS(cargo), drop), [], {}
            for a in PITCH:
                o = b.run(a)
                L = np.stack([q[3] for q in o])                      # forces on the pieces, those of the modules brought to the piece that carries them
                L = L @ b.J
                acc = np.stack([q[2] for q in o])
                for j, n in enumerate(b.names):
                    v = np.linalg.norm(acc[:, 6 * j:6 * j + 3], axis=1).max() / G / 1e3
                    if v > most.get(n, (0, 0))[0]:
                        most[n] = v, a
                for t in sorted({int(np.linalg.norm(L[:, 6 * j:6 * j + 3], axis=1).argmax()) for j in range(len(fr.G) + 2)}):
                    d = {f"lump {n}{i}": L[t, 6 * j + i] for j, n in enumerate(fr.G) for i in range(6)}
                    d |= {f"hub {q}{i}": L[t, b.hub(q) + i] / (1 if i < 3 else 1e3) for q in "LR" for i in range(6)}
                    cases.append((f"pitch {a:+d}, {o[t][0] * 1e3:.1f} ms", d))
            W_ = R.judge(f"{drop:.2f} m{', 4 kg of cargo' if cargo else ''}, {st}, in time", cases, D.NEED)
            R.screws(W_, cases, D.NEED)
            R.feet(W_, cases, D.NEED)
            print("   largest acceleration: " + ", ".join(f"{n} {v:.0f} g" for n, (v, _) in most.items()), flush=True)
    bad, new, was = R.bad, {}, {}
    for r, z in [(JUDGED, BOLTED), (JUDGED, SOFT)] + [(r, BOLTED) for r in OTHERS]:
        rebound(r)
        t = table(Fall(data), z)
        new = new or t
        print(f"\nParts of 50 g, damping {100 * z:.0f} %, tread gives back {100 * r:.0f} %{'' if r == JUDGED else ' (for comparison)'}: g along the radius / sideways, by the part's own frequency (Hz)\n{'':22s}"
              + "".join(f"{'rigid' if f > 900 else f'{f:.0f}':>10s}" for f in FREQ))
        for n in PLACES:
            print(f"   {n:19s}" + "".join(f"{t[n, f][0]:6.0f}/{t[n, f][1]:3.0f}" for f in FREQ), flush=True)
    rebound(JUDGED)
    if old:
        was = table(Fall(old), BOLTED)
    far = [k for k in new if k not in was or max(abs(a / c - 1) for a, c in zip(new[k], was[k])) > .05]
    if far:
        np.savez_compressed(FILE, **data)
        print(f"landing.npz was out of date for {', '.join(sorted({n for n, _ in far}))} and is written anew: run calc_modules.py again")
    print(f"{bad} below their factor")
    return bad + bool(far)


def B_MODS(cargo=False):
    """What is heavy enough to act back on the frame. Frequencies along x, y, z: calc_modules.py finds them and says so when they no longer fit."""
    cube = lambda m, s: np.eye(3) * m * (s / 1e3) ** 2 / 6
    q = {f"pack {s}": dict(on=f"plate_{s}", m=3.3, com=(0, sg * 104.0, -185.0), I=np.diag([.012, .035, .035]), f=F_PACK, zeta=SOFT) for s, sg in (("L", 1), ("R", -1))}
    if cargo:
        c, b = B.CARGO["drawer"], B.CARGO["bay"]
        q |= {f"drawer {n}": dict(on="cross", m=.49 + c, com=(sg * 77.0, 0, -135.0), I=cube(.49 + c, 90), f=F_DRAWER, zeta=BOLTED, part=.49) for n, sg in (("F", 1), ("R", -1))}
        q["bay's cargo"] = dict(on="bay_R", m=b, com=(-100.0, 0, 90.0), I=cube(b, 80), f=F_BAY, zeta=SOFT, part=0.0)
    return q


F_PACK, F_DRAWER, F_BAY = (620.0, 510.0, 225.0), (215.0, 270.0, 440.0), (150.0, 90.0, 200.0)

if __name__ == "__main__":
    sys.exit(1 if main(*[float(q) for q in sys.argv[1:]]) else 0)
