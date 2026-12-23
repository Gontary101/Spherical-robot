"""What the arms' tips get, judged as mk3/bench/lowlevel.py does (arms(), BLOW), in any full-physics run: from outside, the robot's code does not know of it.
    limbs.py <mission> --full ...    play.py with it: a line LIMB whenever a load that must never come has come, a line LIMBS at the end
    in a tool: import limbs; limbs.attach(); ... run ...; limbs.LAST.result()
N below 100 Hz along the arm (front 600, rear 570: never above), sideways (250 again and again, 500 never), across it in its plane (480 again and again, 570 never; 350 and
420 while its motor holds with more than 60 N m: shares of these); below 15 Hz sideways, front 80, rear 90. n: how often above (and back below 0.8 of it in between), at: one
entry each: t (s), N (largest), arm, x, y, v and w (m/s, rad/s, real; ask: what was asked), side (m/s of the tip sideways over the ground: turn rate times its distance
from the middle of the axle), before (the largest of it in the 0.1 s before), how (spot: turning on the spot, back, on, still), edge (mm, difference of the ground within 4 cm of the tip's strongest contact), what, mode. LIMBS_SERIES=<file.npy>: t, along front, along rear, side front, side rear, across front, across rear (100 Hz, N), largest of every 10 ms, m/s."""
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
        self.y, self.z, self.big, self.rows, self.k, self.w = np.zeros((2, 3)), np.zeros((2, 3)), np.zeros((2, 3)), [], 0, [0.0] * 50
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
        self.w = self.w[1:] + [abs(float(sim.s["w"]))]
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
        across = lambda k: ((cf / (350.0, 420.0)[k] if h[0] else cf / (480.0, 570.0)[k]), (cr / (350.0, 420.0)[k] if h[1] else cr / (480.0, 570.0)[k]))  # noqa: E731
        q = dict(along_front=(af, 0), along_rear=(ar, 1), side_again=(max(sf, sr), int(sr > sf)), side_never=(max(sf, sr), int(sr > sf)), across_again=(max(across(0)), int(np.argmax(across(0)))),
                 across_never=(max(across(1)), int(np.argmax(across(1)))), side15_front=(abs(self.z[0, 1]), 0), side15_rear=(abs(self.z[1, 1]), 1))
        for j, (v, i) in q.items():
            self.top[j] = max(self.top[j], float(v))
            on = v > (0.8 if self.on.get(j) else 1.0) * LIM[j]
            if on and not self.on.get(j):
                self.n[j] += 1
                self.at.setdefault(j, []).append(self.blow(sim, i, v))
            elif on:
                self.at[j][-1]["N"] = max(self.at[j][-1]["N"], round(float(v), 2))
            self.on[j] = on

    def blow(self, sim, i, N):
        """What the robot does and what lies under the tip (0 front, 1 rear) at this moment."""
        r, s, (edge, what) = sim.r, sim.s, self.edge(sim, i)
        v, w, b = float(s["v"]), float(s["w"]), r.bid["base"]
        x = float((r.d.geom_xpos[r.gid[("tipF", "tipR")[i]]] - r.d.xpos[b]) @ (math.cos(s["yaw"]), math.sin(s["yaw"]), 0.0))
        how = "back" if v < -0.05 else "on" if v > 0.05 else "spot" if abs(w) > 0.1 else "still"
        return dict(t=round(sim.t, 2), N=round(float(N), 2), arm=("front", "rear")[i], x=round(float(s["pos"][0]), 2), y=round(float(s["pos"][1]), 2), v=round(v, 2), w=round(w, 2),
                    ask=[round(float(q), 2) for q in getattr(sim, "asked", (math.nan,) * 2)], side=round(w * x, 2), before=round(max(self.w) * abs(x), 2), how=how, edge=edge, what=what, mode=sim.ll.mode)

    def edge(self, sim, i):
        r, d, f, best = sim.r, sim.r.d, np.zeros(6), (0.0, None, "")
        for j in range(d.ncon):
            g = d.contact.geom[j]
            if r.carrier[g].max() == 2 + i:
                mujoco.mj_contactForce(r.m, d, j, f)
                best = max(best, (float(np.hypot(f[0], np.hypot(f[1], f[2]))), d.contact.pos[j].copy(), r.m.geom(int(g[int(r.carrier[g].argmin())])).name), key=lambda q: q[0])
        if best[1] is None:
            return None, ""
        z, hit = [], np.zeros(1, np.int32)
        for dx in (-0.04, -0.02, 0.0, 0.02, 0.04):
            for dy in (-0.04, -0.02, 0.0, 0.02, 0.04):
                p = best[1] + (dx, dy, 0.10)
                for _ in range(6):                                  # through the robot itself, down to what is fixed
                    q = mujoco.mj_ray(r.m, d, p, np.array([0.0, 0.0, -1.0]), None, 1, -1, hit)
                    if q < 0:
                        break
                    p = p - (0.0, 0.0, q + 1e-4)
                    if r.m.geom_bodyid[hit[0]] == 0:
                        z.append(p[2])
                        break
        return (round(1000 * float(max(z) - min(z))) if z else None), best[2]

    def save(self):
        np.save(SERIES, np.array(self.rows, np.float32))

    def result(self):
        if SERIES:
            self.save()
        return dict(never=[j for j in NEVER if self.n[j]], top={j: round(v, 2) for j, v in self.top.items()}, n={j: v for j, v in self.n.items() if v},
                    at={j: v if j in NEVER else v[:12] for j, v in self.at.items()}, s=round(self.t, 1))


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
    simworld.Sim._after, go = after, simworld.Sim.advance

    def advance(self, v, w, T, **k):
        self.asked = v, w
        return go(self, v, w, T, **k)
    simworld.Sim.advance = advance


if __name__ == "__main__":
    import limbs                                                    # so that saved states name the class limbs.Limbs, not __main__.Limbs
    import play
    limbs.attach()
    try:
        play.main()
    finally:
        if limbs.LAST:
            print("LIMBS", json.dumps(limbs.LAST.result()), flush=True)
