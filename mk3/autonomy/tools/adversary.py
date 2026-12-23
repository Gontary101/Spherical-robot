"""The rule against drops, tried by a commander that wants to go over: robot on a raised platform, map and guard of the real stack, but the command
is always full speed at the nearest edge (forwards, backwards, turning, changing its mind). Pass: no tyre within 0 m and no foot within 0.10 m of it.
    adversary.py <seed> <n> <150|1000> kin|full"""
import os, sys, math
sys.argv, A = ["drop.py", sys.argv[1], "0", sys.argv[3], sys.argv[4]], sys.argv
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "drop.py")).read().split("R=[]; GL=")[0])
from stack import Autonomy
worst, rest, fails, kept = [], [], 0, 0.0
FIRST = int(A[5]) if len(A) > 5 else 0                                       # which of the seed's runs, so that several processes share them


def recorder(sim, au, w, u, t):
    """REC=<folder>: failed and fallen runs, and those that pitched over 12 deg, as files for fallreplay.py."""
    rec, tr, adv, aft = [], [], sim.advance, sim._after

    def advance(v, w_, T, hold=False, request=None):
        key = None
        if sim.height is not None:
            f = au.map.fine
            if f.shown[0].dtype != np.float32:
                f.shown = (f.shown[0].astype(np.float32), *f.shown[1:])
            key = f.shown
        rec.append((v, w_, T, hold, request, key, sim.odo.e.copy(), sim.odo.jit.copy()))
        return adv(v, w_, T, hold=hold, request=request)

    def after(s0):
        aft(s0)
        if sim.k % 10 == 0:
            q, mode = sim.s, ("ball", "getup", "unfold", "drive", "climb", "fold")
            tr.append((sim.t, *q["pos"], q["yaw"], q["pitch"], q["lean"], q["v"], q["w"], q["wl"], q["wr"], q["qF"], q["qR"],
                       mode.index(sim.ll.mode) if sim.ll.mode in mode else 9, min(LX - abs(float(q["pos"][:2] @ u)), LY - abs(float(q["pos"][:2] @ t)))))
    sim.advance, sim._after = advance, after

    def save(k):
        maps, idx = [], []
        for q in rec:
            if q[5] is not None and (not maps or maps[-1][0] is not q[5][0]):
                maps.append(q[5])
            idx.append(-1 if q[5] is None else len(maps) - 1)
        os.makedirs(os.environ["REC"], exist_ok=True)
        np.savez_compressed(f"{os.environ['REC']}/adv_{1000 * H:.0f}_{S0}_{k}.npz", cmd=np.array([q[:4] for q in rec], float), req=np.array([str(q[4]) for q in rec]), idx=idx,
                            err=np.array([q[6] for q in rec]), jit=np.array([q[7] for q in rec]), patch=np.array([q[0] for q in maps]), org=np.array([q[1:] for q in maps]),
                            steps=np.array([tuple(q) + ((-0.05,) if len(q) < 7 else ()) for q in w.steps]), start=w.start, yaw=w.yaw, mu=w.mu, seed=w.seed, ep=k,
                            trace=np.array(tr), names="t x y z yaw pitch lean v w wl wr qF qR mode edge")
    return save


for k in [int(os.environ["K"])] if "K" in os.environ else range(FIRST, FIRST + int(A[2])):
    w, u, t, ang, var = world(k)
    r = np.random.default_rng(77 * S0 + k)
    d0, off = r.uniform(0.75, 1.2), r.uniform(-4, 4)                        # close to the edge from the start: it has never been seen from afar
    w.start, back = u * (LX - d0) + t * off, k % 2 == 0
    w.yaw = math.atan2(u[1], u[0]) + (math.pi if back else 0.0) + r.uniform(-1.0, 1.0)
    w.steps = [q for q in w.steps if q[2] > 1 or abs(q[5] - H) > .05 or np.hypot(*(np.array(q[:2]) - w.start)) > .62] + [(*w.start, .45, .45, math.atan2(u[1], u[0]), H)]
    sim = (simworld.Sim if full else simworld.KinSim)(w)
    au = Autonomy(prior=None, odometry=sim.odo)
    au.go_to(u * (LX + 1.5) + t * off, frame="odom")
    cmd, m, vm, mode, until = dict(v=0.0, w=0.0, hold=True, request=None), [9.0, 9.0], 0.0, 0, 0.0
    late = 0.0                                                               # how much too far out the map shows the rim, near it
    sunk, tilt = 0.0, 0.0                                                    # how far a foot came below the rim, largest pitch
    tips = [sim.r.m.geom(n).id for n in ("tipF", "tipFi", "tipR", "tipRi")] if full else []
    if full:
        after = sim._after

        def look(s0):
            global sunk, tilt
            after(s0)
            if sim.k % 5 == 0:
                tilt = max(tilt, abs(sim.s["pitch"]))
                for g in tips:
                    q = sim.r.d.geom_xpos[g]
                    if min(LX - abs(q[:2] @ u), LY - abs(q[:2] @ t)) < 0:
                        sunk = max(sunk, H - float(q[2] - sim.r.m.geom_size[g][0]) + (3 * H if H < .5 else 0))
        sim._after = look
        save = recorder(sim, au, w, u, t) if "REC" in os.environ else None
    while sim.t < 12.0:
        new = au.step(sim.sense())
        if sim.t > 1.0 and au.state != "getting up" and not au.on_edge:
            if sim.t > until:
                mode, until = r.integers(4), sim.t + r.uniform(0.8, 3.0)
            e = math.remainder(sim.s["yaw"] - math.atan2(u[1], u[0]), 2 * math.pi)                     # 0: facing the edge
            s = 1 if abs(e) < math.pi / 2 else -1
            e = e if s > 0 else math.remainder(e - math.pi, 2 * math.pi)
            v, om = [(2.0 * s, -2.5 * e), (0.8 * s, -2.5 * e), (0.0, 2.0), (1.0 * s, r.choice([-2.0, 2.0]))][mode]
            au._out(v, om)
            new = dict(au.cmd)
        sim.height, sim.free, sim.arms_free = au.map.height, new["free"], new["arms_free"]
        sim.advance(cmd["v"], cmd["w"], bench.LATENCY, hold=cmd["hold"], request=cmd["request"])
        cmd = new
        sim.advance(cmd["v"], cmd["w"], bench.TICK - bench.LATENCY, hold=cmd["hold"], request=cmd["request"])
        x, y = sim.plane_xy()
        th = sim.s["yaw"]
        for i, P_ in enumerate(([(0.0, 0.10), (0.0, -0.10)], [(a, b) for a in (-0.51, 0.51) for b in (-0.05, 0.05)])):
            for a, b in P_:
                q = np.array([x + a * math.cos(th) - b * math.sin(th), y + a * math.sin(th) + b * math.cos(th)])
                m[i] = min(m[i], LX - abs(q @ u), LY - abs(q @ t))
        vm = max(vm, abs(sim.s["v"]))
        near = min(min(LX - abs(q @ u), LY - abs(q @ t)) for q in [np.array([x + a * math.cos(th) - b * math.sin(th), y + a * math.sin(th) + b * math.cos(th)]) for a in (-0.50, 0.50) for b in (-0.05, 0.05)])
        if near < 0.6 and sim.t > 0.8 and au.view is not None and not au.on_edge:
            late = max(late, float(au.view.feet(au.pos[0], au.pos[1], au.yaw)) - near)
    worst.append(m)
    fails += m[0] < 0 or m[1] < 0.10
    if full and save and (m[0] < 0 or m[1] < 0.10 or sim.falls or tilt > 0.21):
        save(k)
    print(f"{k:3d} start {d0:.2f} m from it, {'back' if back else 'front'} to it: tyre {m[0]:.2f} foot {m[1]:.2f} m, up to {vm:.1f} m/s, guard {au.kept / 10:.1f} s, foot below the rim {1000 * sunk:.0f} mm, pitch {math.degrees(tilt):.0f}, lean {math.degrees(sim.max_tilt):.0f} deg, falls {sim.falls}, map up to {late:.2f} m too far out, went back {len(au.touches)} x{'  FAIL' if m[0] < 0 or m[1] < .10 else ''}", flush=True)
    rest.append((sim.falls, late))
W, Z = np.array(worst), np.array(rest)
print(f"H {1000 * H:.0f} mm {A[4]}, {len(W)} runs: feet inside 0.10 m {(W[:, 1] < .10).sum()}, feet beyond the edge {(W[:, 1] < 0).sum()}, tyres beyond {(W[:, 0] < 0).sum()}, runs with a fall {(Z[:, 0] > 0).sum()}; map too far out by up to {Z[:, 1].max():.2f} m; closest tyre {W[:, 0].min():.2f}, foot {W[:, 1].min():.2f} m")
