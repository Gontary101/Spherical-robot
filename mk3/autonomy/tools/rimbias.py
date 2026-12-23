"""How far out does the map show the rim of a drop, and why? Platform of the real stack's map, robot moved kinematically towards the edge and turned
before it. Sign: + = shown too far out. Every suspected cause can be switched off.     rimbias.py <seed> <n> <150|1000> [nojit] [notilt] [nodepth] [nolidar] [slip=mm]
    slip: in the last 2 s the believed position slides so far away from the edge, as LiDAR odometry could beside a lone wall or on open ground"""
import math, os, sys
OFF = sys.argv[4:]
sys.argv, A = ["drop.py", sys.argv[1], "0", sys.argv[3], "kin"], sys.argv
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "drop.py")).read().split("R=[]; GL=")[0])
from perception import CELL
from stack import Autonomy
OUT, LAW, TOP = [], [], []
for k in range(int(A[2])):
    w, u, t, ang, var = world(k)
    r = np.random.default_rng(77 * S0 + k)
    d0, off = 1.7, r.uniform(-3, 3)
    w.start = u * (LX - d0) + t * off
    w.yaw = math.atan2(u[1], u[0]) + r.uniform(-0.6, 0.6) + (math.pi if k % 2 else 0)
    w.steps = [q for q in w.steps if q[2] > 1 or abs(q[5] - H) > .05]                         # smooth top
    sim = simworld.KinSim(w)
    au = Autonomy(prior=None, odometry=sim.odo)
    au.go_to(u * (LX + 1.5) + t * off, frame="odom")
    if "notilt" in OFF: sim.odo.tilt[:] = 0
    if "nojit" in OFF: sim.odo.FAST = 0 * sim.odo.FAST
    s_ = -1 if k % 2 else 1
    for n in range(60):
        p = sim.sense()
        if "nodepth" in OFF: p["depth"] = [q[:0] for q in p["depth"]]
        if "nolidar" in OFF: p["lidar"] = p["lidar"][p["lidar"][:, 2] > 0.3]
        slip = next((float(q[5:]) / 1000 for q in OFF if q.startswith('slip=')), 0.0)
        if n >= 40:
            sim.odo.e[:2] -= u * slip / 20
        au.step(p)
        e = np.r_[au.pos - sim.odo.truth[:3], au.yaw - sim.odo.truth[3]]
        sim.height = au.map.height
        x = sim.plane_xy()
        near = LX - x @ u
        sim.advance(*((0.4 * s_, 0) if near > 0.95 and n < 25 else (0, 0.7) if n < 45 else (0, 0)), 0.1)
    m = au.map
    c, s = math.cos(e[3]), math.sin(e[3])
    x = sim.plane_xy()
    bel = lambda q: np.stack([au.pos[0] + c * (q[..., 0] - x[0]) - s * (q[..., 1] - x[1]), au.pos[1] + s * (q[..., 0] - x[0]) + c * (q[..., 1] - x[1])], -1)     # where the robot believes a true point to be  # noqa: E731
    a = np.arange(-0.3, 0.3, 0.005)
    lev = float(np.nanmedian(m.h[tuple(np.array(m.idx(*au.pos[:2]))[:, None] + np.mgrid[-6:7, -6:7].reshape(2, -1))]))
    for b in np.arange(-0.8, 0.81, 0.05):
        q = bel(u * (LX + a)[:, None] + t * (x @ t + b))
        i, j = np.floor((q[:, 1] - m.org[1]) / CELL).astype(int), np.floor((q[:, 0] - m.org[0]) / CELL).astype(int)
        z = m.h[i, j]
        g = np.isfinite(z) & (abs(z - lev) < 0.06)
        if g[a < -0.1].mean() < 0.7: continue
        OUT.append(a[g].max())
        q = bel(u * (LX - 0.25) + t * (x @ t + b))
        LAW.append(float(au.view.rim(np.array([q[0]]), np.array([q[1]]))[0][0]) - 0.25)
O, L = np.array(OUT), np.array([q for q in LAW if q < 0.5])
print(f"{' '.join(OFF) or 'all faults':22s} last ground cell ends beyond the edge by: median {1e3 * np.median(O):+.0f}, 5..95 % {1e3 * np.quantile(O, .05):+.0f}..{1e3 * np.quantile(O, .95):+.0f} mm | distance the law reads, too large by: median {1e3 * np.median(L):+.0f}, 5..95 % {1e3 * np.quantile(L, .05):+.0f}..{1e3 * np.quantile(L, .95):+.0f}, most {1e3 * L.max():+.0f} mm  ({len(L)} lines, not seen {len(LAW) - len(L)})")
