"""Load against compression of one upright wheel on flat ground and on a straight edge parallel to the axle. Everything that can touch the ground
comes from the finished solids: crown pad, side pads and the shell's skin; the printed shell bends under them.
`python3 tyre.py` prints the table for sim/model.py; calc_wheel.py compares both."""
import ast
import math
from pathlib import Path

import numpy as np

import wheel as W
import wheel_fe
from tri import tri

VERSION = 2                            # of the table; 1 was an interim one from a 2D model, before it only the crown pad was counted
# Crown pad, N on its whole width (wheel_crown.py): flat ground; edge of R 3 ... 5. It is solid from 10 mm on.
CROWN = dict(flat=(*W.CROWN_F, (8.0, 500), (10.0, 900), (11.0, 1500), (12.0, 3500), (13.0, 12000)),
             edge=((0, 0), (1.25, 30), (2.8, 58), (4.4, 80), (5.9, 99), (8.3, 124), (10.0, 170), (10.8, 302), (11.1, 468), (11.9, 900)))
# Side pad with its closed rib printed solid in TPU 85A, N per mm along the axle against its compression: from a 3D model of the real pad (hyperelastic,
# large deflection) on flat ground and on a 90 deg edge of R 4. Without the rib an edge carried 107 N on a block and 10 N in a groove at 3.1 mm.
SIDE = dict(flat=((0, 0), (.3, 45), (.6, 90), (.8, 130), (1.0, 195), (1.2, 260), (1.4, 341), (1.6, 451), (1.8, 562), (2.0, 885)),
            edge=((0, 0), (.4, 7.5), (.6, 11.2), (.9, 18), (1.2, 27.6), (1.5, 37.4), (1.8, 48.6), (2.1, 59.7), (2.4, 72.8), (2.7, 85.9), (3.0, 105), (3.3, 126), (3.5, 159)))
TENSION = ((0, 0), (.8, 5), (1.3, 9), (1.7, 13), (2.2, 17), (2.6, 21.5), (3.1, 28), (3.5, 39), (3.6, 43))      # rib over an edge: compression, largest tension in it (%), plane strain
BAND = dict(low=(.9, .75), best=(1.0, 1.0), high=(1.3, 1.35))         # crown, side pads: scatter of TPU 85A and of its printing, friction; assumed
BEHIND = {0: (.71, .40), 15: (.88, .80), 30: (.985, .99), 50: (1.0, 1.0)}      # axle this far (mm) behind the edge of a flat tread: share of the law on flat ground, crown and side pads (plane strain)
STEP = 1.0


def outline(shapes, ys):
    """Largest radius of any part at |y| = ys, and of the shell alone."""
    top = {}
    for n in ("crown_pad", "side_pad", "shell"):
        v, f = tri(shapes[n], .03)
        X, r = np.asarray(v)[f], np.zeros(len(ys))
        for i, y in enumerate(ys):
            for a, b in ((0, 1), (1, 2), (2, 0)):
                A, B = X[:, a], X[:, b]
                m = (A[:, 1] - y) * (B[:, 1] - y) < 0
                if m.any():
                    p = A[m] + ((y - A[m, 1]) / (B[m, 1] - A[m, 1]))[:, None] * (B[m] - A[m])
                    r[i] = max(r[i], np.hypot(p[:, 0], p[:, 2]).max())
        top[n] = r
    return top


def curve(tab, scale=1.0):
    d, F = np.array(tab, float).T
    a = math.log(F[-1] / F[-3]) / (d[-1] - d[-3])                      # rubber goes on stiffening beyond the table
    return lambda x: scale * np.where(x <= d[-1], np.interp(x, d, F), F[-1] * np.exp(np.minimum(a * (x - d[-1]), 6)))


class Tyre:
    def __init__(self, shapes, D=None, ymax=140.0):
        self.D = D or wheel_fe.Dent(W, 1.0, nmax=90)
        m = self.m = self.D.m
        self.be = np.arange(self.D.b.max() - STEP / 2 / W.RS, math.acos(ymax / W.RS), -STEP / W.RS)
        self.y = W.RS * np.cos(self.be)
        o = outline(shapes, np.append(self.y, np.arange(85.0, 100.0, 2.0)))
        k = len(self.y)
        self.r0 = o["crown_pad"][k:].max()
        self.gap, self.skin = self.r0 - np.maximum(o["side_pad"], o["shell"])[:k], self.r0 - o["shell"][:k]
        hat = np.clip(1 - abs(self.D.b - self.be[:, None]) * W.RS / STEP, 0, None) * np.gradient(self.D.b)
        self.L = np.zeros((k + 1, 3 * len(m.X)))
        self.L[:-1, 3 * self.D.n] = -hat / hat.sum(1, keepdims=True)                             # the ground pushes straight up
        seat = np.flatnonzero((abs(m.X[:, 0] - W.SEAT) < .01) & (m.X[:, 1] > 75) & (m.X[:, 1] < 101.5))
        seat = seat[np.argsort(m.X[seat, 1])]
        w = np.gradient(m.X[seat, 1])
        self.L[-1, 3 * seat] = -w / w.sum()
        self.kind = None

    def prepare(self, kind):
        """Compliance of the shell; half width of the contact round the axle: 7 deg on flat ground (3 mm of compression), 1 deg on an edge."""
        if kind != self.kind:
            m, k = self.m, len(self.y)
            n = np.arange(len(m.LU))
            s = np.sinc(np.outer(n, [math.radians(3.5 if kind == "flat" else .5), 15 / W.SEAT if kind == "edge" else 40 / W.SEAT]) / math.pi)
            self.s, C = s, 0
            for i, (fr, lu) in enumerate(m.LU):
                Q = self.L * np.append(np.full(k, s[i, 0]), s[i, 1])[:, None]
                u = np.zeros((3 * len(m.X), k + 1))
                u[fr] = lu.solve(Q[:, fr].T)
                C = C + Q @ u
            self.C, self.kind = C, kind

    def press(self, d, kind, crown=1.0, side=1.0):
        """d mm below the free crown -> N in all, N on the crown pad, |y| of the resultant, |y| to which it touches, rubber left above the skin, how far the side pads are pressed in, inward bending of the shell."""
        self.prepare(kind)
        fc, fs, k = curve(CROWN[kind], crown), curve(SIDE[kind], side), len(self.y)

        def F(p):
            u = self.C @ p
            return np.append(fs(np.maximum(d - self.gap - u[:-1], 0)) * STEP, fc(max(d - u[-1], 0.0)))
        p = np.zeros(k + 1)
        for _ in range(80):
            r = F(p) - p
            if abs(r).max() < .01:
                break
            J = np.array([(F(p + .05 * e) - p - .05 * e - r) / .05 for e in np.eye(k + 1)]).T
            dp, g = np.linalg.solve(J, -r), 1.0
            while g > .02 and abs(F(p + g * dp) - p - g * dp).max() > abs(r).max():
                g /= 2
            p = p + g * dp
        else:
            raise RuntimeError(f"tyre: no balance at {d} mm")
        u = self.C @ p
        on = p[:-1] > .05
        self.p = p
        return dict(F=float(p.sum()), crown=float(p[-1]), at=float((p[:-1] @ self.y + p[-1] * 89.0) / p.sum()), y=float(self.y[on].max() + STEP / 2) if on.any() else W.Y_STEP,
                    left=float((self.skin - d + u[:-1]).min()), pressed=float((d - self.gap - u[:-1]).max()), sink=float(u.max()))

    def stress(self):
        """Peak von Mises of the printed shell under the last press, MPa."""
        m = self.m
        m.U = m.back([(self.p[:-1] * self.s[n, 0]) @ self.L[:-1] + self.p[-1] * self.s[n, 1] * self.L[-1] for n in range(len(m.LU))])
        return float((np.array([m.stress(t) for t in np.radians([0, .7, 1.5, 3, 5, 8])]).max(0) * self.D.ok * (m.reg == 0)).max())

    def sink(self, load, kind, *band):
        """Compression under a load (N)."""
        lo, hi = 0.0, 18.0
        for _ in range(22):
            c = (lo + hi) / 2
            lo, hi = (c, hi) if self.press(c, kind, *band)["F"] < load else (lo, c)
        self.press(hi, kind, *band)
        return hi


def sim_law():
    """The tables of sim/model.py, read without starting the simulation: {band: {kind: (mm, N)}} and the |y| where the load acts (mm; flat, edge)."""
    law, at = {}, None
    for n in ast.parse((Path(W.__file__).parents[1] / "sim/model.py").read_text()).body:
        name = n.targets[0].id if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) else ""
        if name == "TREADS":
            law = {k.arg: {kind: np.array(t, float).T for kind, t in zip(("flat", "edge"), ast.literal_eval(k.value))} for k in n.value.keywords}
        elif name == "LOAD_Y":
            at = np.array(ast.literal_eval(n.value.args[0])) * 1e3
    return law, at


if __name__ == "__main__":
    T = Tyre(dict(crown_pad=W.crown_pad(), side_pad=W.side_pad(), shell=W.shell()))
    print(f"table {VERSION}; free crown r {T.r0:.1f}; side pads {T.gap.min():.1f} mm and skin {T.skin.min():.1f} mm lower")
    for kind in ("flat", "edge"):
        for d in (1, 1.5, 2, 2.5, 3, 3.5, 4, 4.5, 5, 5.5, 6, 6.5, 7):
            lo, hi, q = (T.press(d, kind, *BAND[k]) for k in ("low", "high", "best"))
            print(f"{kind} {d:4.1f} mm: {lo['F']:5.0f} / {q['F']:5.0f} / {hi['F']:5.0f} N, side pads {100 * (1 - q['crown'] / q['F']):3.0f} %, to |y| {q['y']:.0f}, rubber left {q['left']:.1f}, shell bends {q['sink']:.2f} mm, {T.stress():.1f} MPa", flush=True)
    for s, k in BEHIND.items():
        print(f"axle {s} mm behind the edge: " + ", ".join(f"{P} N at {T.sink(P, 'flat', *k):.2f} mm" for P in (172, 400)))
    print("on the edge: " + ", ".join(f"{P} N at {T.sink(P, 'edge'):.2f} mm" for P in (172, 400, 600, 820, 900)))
