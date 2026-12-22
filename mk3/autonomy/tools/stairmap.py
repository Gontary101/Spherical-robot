"""How exactly does the fine map show a flight of stairs? Simulated sensors with all their faults, the map of the real stack, the robot moved by
hand (no physics, arms as when driving). Risers and treads are fitted over a strip 0.5 m wide and compared, relative to the axle as the
robot believes it to be, with the truth. Sign: + = the map shows the riser too far away / the tread too high.
  1 standing square 0.6 m before the first riser, after an approach from 2.5 m
  2 climbing: the axle goes from notch to notch in 2.5 s, nose-up pitch 0 - 60 - 0 deg; risers i+1 and i+2 at pitch 0, 30 and 60
    stairmap.py <runs> [rise mm] [tread mm] [steps]"""
import math, os, sys
sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
import mujoco
import numpy as np
import navworlds, simworld
from perception import AXLE
from stack import Autonomy

N = int(sys.argv[1])
H, T, M = [float(q) / 1000 for q in (sys.argv[2:4] if len(sys.argv) > 3 else (128.6, 320))] + [int(sys.argv[4]) if len(sys.argv) > 4 else 7]
X1 = 3.0                                                            # first riser
riser = lambda j: X1 + (j - 1) * T                                  # noqa: E731  j = 1 ...
DX = math.sqrt(max(AXLE ** 2 - max(AXLE - H, 0.0) ** 2, 0.0))       # axle to the riser when the wheel stands against its nosing


def put(sim, x, z, pitch):
    """Axle at (x, 0, z), nose up by pitch."""
    d = sim.r.d
    d.qpos[:3] = x, 0.0, z
    d.qpos[3:7] = math.cos(pitch / 2), 0.0, -math.sin(pitch / 2), 0.0
    d.qvel[:] = 0
    mujoco.mj_forward(sim.r.m, d)
    sim.s = sim.r.state()


def fit(au, sim, j):
    """Riser j and the tread behind it as the raw fine map has them: errors in mm, or None."""
    p, x0, y0 = au.map.fine.out
    c, s = math.cos(au.yaw), math.sin(au.yaw)
    ax = sim.s["pos"][0]                                            # true axle; the map is read relative to the believed one
    a = np.arange(riser(j) - ax - 0.24, riser(j) - ax + 0.24, 0.01)
    X, Z = [], []
    for b in np.arange(-0.24, 0.25, 0.04):
        i, k = np.floor((au.pos[1] + s * a + c * b - y0) / 0.02).astype(int), np.floor((au.pos[0] + c * a - s * b - x0) / 0.02).astype(int)
        ok = (i >= 0) & (k >= 0) & (i < p.shape[0]) & (k < p.shape[1])
        z = np.full(len(a), np.nan)
        z[ok] = p[i[ok], k[ok]]
        q = a - (riser(j) - ax)
        lo, hi = z[(q > -0.22) & (q < -0.07)], z[(q > 0.07) & (q < 0.22)]
        if min(np.isfinite(lo).sum(), np.isfinite(hi).sum()) < 6:
            continue
        lo, hi = np.nanmedian(lo), np.nanmedian(hi)
        up = np.flatnonzero(z > 0.5 * (lo + hi))
        up = up[np.abs(q[up]) < 0.15]
        if hi - lo < 0.4 * H or len(up) == 0:
            continue
        X.append(q[up[0]] - 0.005)
        Z.append(hi - (au.pos[2] - sim.s["pos"][2]) - (j * H))
    return (1e3 * float(np.median(X)), 1e3 * float(np.median(Z)), len(X)) if len(X) >= 4 else None


def tell(name, rows):
    """rows: per moment the errors of several risers {j: (x, z)}. Shared: mean of the risers of one moment; own: what is left."""
    E = [np.array([q for q in r if q is not None])[:, :2] for r in rows if sum(q is not None for q in r) >= 2]
    seen = np.mean([q is not None for r in rows for q in r])
    if not E:
        print(f"{name}: seen {100 * seen:.0f} %, too little to say", flush=True)
        return
    A, S, O = np.concatenate(E), np.array([e.mean(0) for e in E]), np.concatenate([e - e.mean(0) for e in E])
    print(f"{name}: seen {100 * seen:.0f} %, {len(A)} fits | " + " | ".join(
        f"{n} mean {A[:, c].mean():+.0f}, 1 sigma {A[:, c].std():.0f}, 5..95 % {np.quantile(A[:, c], .05):+.0f}..{np.quantile(A[:, c], .95):+.0f}, shared {S[:, c].std():.0f}, own {O[:, c].std() * math.sqrt(len(A) / max(len(A) - len(E), 1)):.0f} mm"
        for n, c in (("riser", 0), ("tread", 1))), flush=True)


stand, climb = [], {}
for k in range(N):
    steps = [(riser(j) + 3.0, 0.0, 3.0, 1.0, 0.0, H * j) for j in range(1, M + 1)]
    w = navworlds.World("flight", navworlds._wall_specs([]), np.zeros(2), 0.0, np.array([6.0, 0.0]), steps=steps, seed=700 + k)
    sim = simworld.KinSim(w)
    au, t = Autonomy(prior=None, odometry=sim.odo), 0.0

    def tick(x, z, pitch):
        global t
        put(sim, x, z, pitch)
        sim.odo.step(sim.s, 0.1)
        t += 0.1
        sim.k, sim.t = sim.k + 50, t
        au.step(sim.sense())
    x = X1 - 2.5
    while x < X1 - 0.6 - 1e-6:
        x = min(x + 0.05, X1 - 0.6)
        tick(x, AXLE, 0.0)
    for _ in range(10):
        tick(x, AXLE, 0.0)
        stand.append([fit(au, sim, j) for j in (1, 2, 3, 4)])
    while x < X1 - DX - 1e-6:
        x = min(x + 0.03, X1 - DX)
        tick(x, AXLE, 0.0)
    for i in range(1, M - 2):                                       # wheel from the notch before riser i to the one before riser i + 1
        for q in np.linspace(0, 1, 26)[1:]:
            pitch = 60 * math.sin(math.pi * q)
            tick(riser(i) - DX + T * q, AXLE + H * (i - 1 + q * q * (3 - 2 * q)), math.radians(pitch))
            c = 0 if pitch < 8 else 30 if abs(pitch - 30) < 8 else 60 if pitch > 55 else None
            if c is not None and i > 1:
                climb.setdefault(c, []).append([fit(au, sim, i + a) for a in (1, 2)])
    print(f"run {k} done", flush=True)
print(f"flight {M} x {1e3 * H:.1f} / {1e3 * T:.0f} mm, {N} runs; raw fine map (the one handed to the controller hides closed stairs)")
for j in range(4):
    tell(f"1 standing 0.6 m before it, riser {j + 1} with riser {j + 2 if j < 3 else j}", [[r[j], r[j + 1 if j < 3 else j - 1]] for r in stand])
tell("1 standing, risers 1 to 4 together", stand)
for c in sorted(climb):
    tell(f"2 climbing, pitch {c} deg, risers i+1 and i+2", climb[c])
