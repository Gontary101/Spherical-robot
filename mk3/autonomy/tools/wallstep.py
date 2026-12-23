"""What the controller is shown of low ground beside a wall. Walls are hidden from it, and 6 cm of floor before them (perception.FineMap.hide); that must not hide
a real step, a gutter or the slope. The robot is driven by hand along a wall at 0.45 to 0.6 m (axle to wall), even cases in a passage of 1.0 to 1.2 m; along the wall lies a ledge of 18 to 30 mm
or a gutter 30 mm deep, 0.10 to 0.30 m wide; the last cases have none and a slope of 8 deg along the wall. Compared: the ground it is shown (`shown`), the map before anything was hidden (`map`)
and the truth, 0.1 m behind to 0.8 m before the axle.    wallstep.py [cases] [first]        AUT=<folder>: another version
Pass, for places more than 6 cm from the wall and 4 cm from the ledge's own edge: nowhere is ground hidden (shown more than 12 mm off, the map itself right) where the planner lets a tyre
or a foot go (Terrain.tall_at at most 36 mm). What is closed for them counts as a wall also for the controller, a ledge narrower than about 25 cm with it. Nearer than 6 cm:
the floor beside it goes on, on the slope too (within 8 mm), never something else."""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import bench, navworlds

n, first = int(sys.argv[1]) if len(sys.argv) > 1 else 12, int(sys.argv[2]) if len(sys.argv) > 2 else 0
CASES = [18, 24, 30, -30, 0]                                       # mm; 0: only the slope


def world(k):
    r = np.random.default_rng(91000 + k); a = r.uniform(-math.pi, math.pi); u = np.array([math.cos(a), math.sin(a)]); t = np.array([-u[1], u[0]])
    P = lambda x, y: u * x + t * y                                 # the wall's face is y = 0, the robot at y < 0
    h, W, d, B = CASES[k % 5] / 1000, r.uniform(.10, .30), r.uniform(.45, .60), .05
    st = [(*P(0, -3 - W), 6, 3, a, B)] + ([(*P(0, -W / 2), 6, W / 2, a, B + h)] if h else [(*P(0, 0), 6, W, a, B)])        # the floor is a slab, so that a gutter can lie in it
    gap = 1.0 + .2 * r.random()
    walls = [(*P(0, .1), 5, .1, 2.0, a)] + ([(*P(0, -gap - .1), 5, .1, 2.0, a)] if k % 2 == 0 else [])
    if k % 2 == 0:
        d = gap / 2
    Rs = None
    if not h:                                                      # up along the wall
        q, c = math.radians(8.0), None
        ax = np.array([t[0], t[1], 0.0]); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]]); Rs = np.eye(3) - math.sin(q) * K + (1 - math.cos(q)) * K @ K
    w = navworlds.World("wallstep", navworlds._wall_specs(walls), P(-3, -d), a, P(2.6, -d), steps=st, mu=.8, seed=91000 + k, tmax=25., Rs=Rs)
    return w, u, t, h, W, d


bad = 0
for k in range(first, first + n):
    w, u, t, h, W, d0 = world(k); navworlds.NEW["wallstep"] = lambda ep, s0=0: w
    X, Y = np.meshgrid(np.arange(-.10, .81, .05), np.arange(.01, .60, .02)); E = {q: [[] for _ in Y] for q in ("shown", "map")}; S, O, near = [], [], [9.]

    def hook(w_, sim, au):
        q, n_ = sim.s, au
        p = w.to_plane(np.array([*q["pos"][:2], q["pos"][2]])); y0 = float(p[:2] @ t); near[0] = min(near[0], -y0)
        th = math.remainder(q["yaw"] - math.atan2(u[1], u[0]), 2 * math.pi)       # driven by hand along the wall: how near the planner goes is another question
        n_.cmd.update(v=.35 if sim.t > 2.5 else 0., w=float(np.clip(-1.5 * th - 1.5 * (y0 + d0), -.5, .5)) if sim.t > 2.5 else 0., hold=sim.t <= 2.5)
        if sim.t < 3 or abs(float(p[:2] @ u)) > 2.2:
            return
        # points at so much from the wall, in the plane frame -> world -> robot frame -> odometry frame
        A = u[:, None, None] * (float(p[:2] @ u) + X) + t[:, None, None] * -Y
        z = np.asarray(w.ground(A[0], A[1])); G = np.einsum("ij,jkl->ikl", w.Rs, np.stack([A[0], A[1], z]))
        c, s = math.cos(n_.yaw - q["yaw"]), math.sin(n_.yaw - q["yaw"]); dx, dy = G[0] - q["pos"][0], G[1] - q["pos"][1]
        ox, oy = n_.pos[0] + c * dx - s * dy, n_.pos[1] + s * dx + c * dy; f = n_.map.fine
        flat = Y > W + .08; base = np.median((f.height(ox, oy) - G[2])[flat])
        shown = f.height(ox, oy) - G[2] - base; keep = f.shown; f.shown = f.out; raw = f.height(ox, oy) - G[2] - base; f.shown = keep
        for nm, e in (("shown", shown), ("map", raw)):
            for i in range(len(Y)):
                E[nm][i] += (1000 * e[i]).tolist()
        shut = 1000 * n_.terrain.tall_at[n_.map.idx(ox, oy)] > 36; far = (Y > .07) & ((np.abs(Y - W) > .04) | (h == 0)); wrong = (np.abs(shown) > .012) & (np.abs(raw) <= .012) & far
        O.append((wrong & ~shut).sum(1)); S.append(((wrong & ~shut).sum(), (wrong & shut).sum(), far.sum(), (shut & far & (Y > .25)).sum()))

    r = bench.episode("wallstep", k, 0, True, hook)
    if not S:
        print("no measurement:", {q: r[q] for q in ("success", "failure", "time", "hit") if q in r}, r["log"][-4:]); bad += 1; continue
    y = Y[:, 0]; med = {q: np.array([np.median(e) for e in E[q]]) for q in E}; p95 = {q: np.array([np.percentile(np.abs(e), 95) for e in E[q]]) for q in E}
    off, hid, S = (y > W + .04) if h else (y > .07), y < .06, np.array(S).sum(0)
    want = -1000 * h if h else 0                                   # the floor beside the ledge goes on up to the wall
    ok = np.abs(med["shown"][off]).max() <= 8 and np.abs(med["shown"][hid] - want).max() <= 8 and S[0] <= .002 * S[2]
    bad += not ok
    print(f"case {k}: {'ledge' if h > 0 else 'gutter' if h else 'slope 8 deg, no ledge,'} {abs(1000 * h):.0f} mm, {100 * W:.0f} cm wide, axle at least {100 * near[0]:.0f} cm from the wall: {'ok  ' if ok else 'FAIL'} of {S[2]} places looked at"
          f" hidden but open for a tyre {S[0]}, hidden and closed {S[1]}; floor beside it off by {np.abs(med['shown'][off]).max():.0f} mm (95 % {np.max(p95['shown'][off]):.0f}); nearer than 6 cm, against the floor going on:"
          f" {(med['shown'][hid] - want).round().astype(int).tolist()} mm", flush=True)
    if "V" in os.environ:
        print("   cm from the wall ", (100 * y).round().astype(int).tolist()); print("   shown - truth, mm", med["shown"].round().astype(int).tolist()); print("   map   - truth, mm", med["map"].round().astype(int).tolist())
        print("   95 % off, mm      ", p95["shown"].round().astype(int).tolist()); print("   hidden but open   ", np.array(O).sum(0).tolist())
print("wallstep:", f"{bad} of {n} NOT PASSED" if bad else "PASS")
