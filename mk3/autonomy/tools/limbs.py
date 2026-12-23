"""What the arms' tips get, judged as mk3/bench/lowlevel.py does (arms(), BLOW), in any full-physics run: from outside, the robot's code does not know of it.
    limbs.py <mission> --full ...    play.py with it: a line LIMB whenever a load that must never come has come, a line LIMBS at the end
    in a tool: import limbs; limbs.attach(); ... run ...; limbs.LAST.result()
N below 100 Hz along the arm (front 600, rear 570: never above), sideways (250 again and again, 500 never), across it in its plane (480 again and again, 570 never; 350 and
420 while its motor holds with more than 60 N m: shares of these); below 15 Hz sideways, front 80, rear 90. n: how often above (and back below 0.8 of it in between), at: s,
value, x, y, m/s. LIMBS_SERIES=<file.npy>: t, along front, along rear, side front, side rear, across front, across rear (100 Hz, N), largest of every 10 ms, m/s."""
import json, math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import paths  # noqa: F401
import mujoco
import numpy as np
import simworld, spec
from simworld import DT

LAST = None
A100, A15 = (1 - math.exp(-2 * math.pi * hz * DT) for hz in (100, 15))
LIM = dict(along_front=600.0, along_rear=570.0, side_again=250.0, side_never=500.0, across_again=1.0, across_never=1.0, side15_front=80.0, side15_rear=90.0)
NEVER = ("along_front", "along_rear", "side_never", "across_never")
SERIES = os.environ.get("LIMBS_SERIES")


class Limbs:
    def __init__(self, sim):
        r = sim.r
        self.u = [(r.bid[n], s, math.radians(spec.STOW_DEG)) for n, s in (("armF", 1), ("armR", -1))]
        self.y, self.z, self.big, self.rows, self.k = np.zeros((2, 3)), np.zeros((2, 3)), np.zeros((2, 3)), [], 0
        self.top, self.n, self.on, self.at, self.t = dict.fromkeys(LIM, 0.0), dict.fromkeys(LIM, 0), {}, {}, 0.0

    def step(self, sim):
        r, d, f, F = sim.r, sim.r.d, np.zeros(6), np.zeros((2, 3))
        k = r.carrier[d.contact.geom].max(1) if d.ncon else ()
        for i in np.flatnonzero(np.asarray(k) >= 2):
            mujoco.mj_contactForce(r.m, d, i, f)
            F[k[i] - 2] += d.contact.frame[i].reshape(3, 3).T @ f[:3] * (1.0 if r.carrier[d.contact.geom[i, 1]] >= 0 else -1.0)
        for i, (b, s, a) in enumerate(self.u):
            R = d.xmat[b].reshape(3, 3)
            u = R @ (s * math.cos(a), 0.0, math.sin(a))
            F[i] = F[i] @ u, F[i] @ R[:, 1], F[i] @ np.cross(u, R[:, 1])
        self.y += A100 * (F - self.y)
        self.z += A15 * (F - self.z)
        self.t += DT
        if self.t < 0.3:                                            # it settles after being set down
            return
        y = np.abs(self.y)
        if SERIES:
            self.big, self.k = np.maximum(self.big, y), self.k + 1
            if self.k % 5 == 0:
                self.rows.append([sim.t, *self.big.T.ravel(), float(sim.s["v"])])
                self.big = np.zeros((2, 3))
                if self.k % 5000 == 0:
                    self.save()
        (af, sf, cf), (ar, sr, cr) = y.tolist()
        h = np.abs(np.asarray(r.tau)[2:4]) > 60.0
        q = dict(along_front=af, along_rear=ar, side_again=max(sf, sr), side_never=max(sf, sr), across_again=max(cf / (350.0 if h[0] else 480.0), cr / (350.0 if h[1] else 480.0)),
                 across_never=max(cf / (420.0 if h[0] else 570.0), cr / (420.0 if h[1] else 570.0)), side15_front=abs(self.z[0, 1]), side15_rear=abs(self.z[1, 1]))
        for j, v in q.items():
            if v > self.top[j]:
                self.top[j] = float(v)
            on = v > (0.8 if self.on.get(j) else 1.0) * LIM[j]
            if on and not self.on.get(j):
                self.n[j] += 1
                self.at.setdefault(j, []).append([round(sim.t, 2), round(float(v), 2), *np.round(sim.s["pos"][:2], 1).tolist(), round(float(sim.s["v"]), 2)])
            self.on[j] = on

    def save(self):
        np.save(SERIES, np.array(self.rows, np.float32))

    def result(self):
        if SERIES:
            self.save()
        return dict(never=[j for j in NEVER if self.n[j]], top={j: round(v, 2) for j, v in self.top.items()}, n={j: v for j, v in self.n.items() if v},
                    at={j: v[:12] for j, v in self.at.items()}, s=round(self.t, 1))


def attach():
    was = simworld.Sim._after

    def after(self, s0):
        global LAST
        was(self, s0)
        if isinstance(self, simworld.KinSim):
            return
        L = LAST = self.__dict__.setdefault("limbs", None) or Limbs(self)
        self.limbs, n = L, [L.n[j] for j in NEVER]
        L.step(self)
        for j, k in zip(NEVER, n):
            if L.n[j] > k:
                print("   LIMB", j, L.at[j][-1], flush=True)
    simworld.Sim._after = after


if __name__ == "__main__":
    import limbs                                                    # so that saved states name the class limbs.Limbs, not __main__.Limbs
    import play
    limbs.attach()
    try:
        play.main()
    finally:
        if limbs.LAST:
            print("LIMBS", json.dumps(limbs.LAST.result()), flush=True)
