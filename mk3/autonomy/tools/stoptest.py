"""How fast does the robot really stop? Full physics on uneven slabs, grip 0.5 to 0.9: speed or turn rate is brought up, sometimes both, then
the command goes to 0. The way still covered is written as 0.03 m (0.04 rad) of settling + 0.15 s of reaction + v^2/2a; the worst a of all
stops goes into stack.py (A_STOP, W_STOP).    stoptest.py <seed> <worlds>"""
import math, os, sys
sys.argv, A = ["drop.py", sys.argv[1], "0", "1000", "full"], sys.argv
exec(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "drop.py")).read().split("R=[]; GL=")[0])
REACT, SETTLE, rows, falls = 0.15, (0.03, 0.04), [], 0
for k in range(int(A[2])):
    w, u, t, ang, var = world(k)
    r = np.random.default_rng(31 * S0 + k)
    w.start, w.yaw = np.zeros(2), float(r.uniform(-math.pi, math.pi))
    w.steps = [q for q in w.steps if q[2] > 1 or abs(q[5] - H) > .05 or np.hypot(*q[:2]) > .62] + [(0.0, 0.0, .45, .45, 0.0, H)]
    sim = simworld.Sim(w)
    sim.height = lambda x, y: w.ground(np.asarray(x) - sim.odo.pose()[0] + sim.s["pos"][0], np.asarray(y) - sim.odo.pose()[1] + sim.s["pos"][1])
    sim.advance(0, 0, 0.5)
    for q in range(6):
        v = float(r.choice([0.0, 0.3, 0.5, 0.8, 1.2])) * r.choice([-1, 1])
        v = max(v, -0.8)
        om = float(r.choice([0.0, 1.0, 2.0])) * r.choice([-1, 1]) if abs(v) < 0.9 else 0.0
        x = np.array(sim.plane_xy())
        if np.hypot(*x) > 1.5:                                     # stay in the middle of the platform
            v *= -1 if (x @ [math.cos(sim.s["yaw"]), math.sin(sim.s["yaw"])]) * v > 0 else 1
        for _ in range(int(r.integers(6, 14))):                    # also stops out of the acceleration
            sim.advance(v, om, 0.1)
        s, p0, y0, tilt = sim.s, np.array(sim.plane_xy()), sim.s["yaw"], 0.0
        v0, w0 = float(s["v"]), float(s["w"])
        far = turned = 0.0
        for _ in range(60):
            sim.advance(0.0, 0.0, 0.02)
            d = (np.array(sim.plane_xy()) - p0) @ [math.cos(y0), math.sin(y0)] * (1 if v0 > 0 else -1)
            far, turned = max(far, float(d)), max(turned, math.remainder(sim.s["yaw"] - y0, 2 * math.pi) * (1 if w0 > 0 else -1))
            tilt = max(tilt, abs(sim.s["pitch"]))
        a = v0 ** 2 / 2 / max(far - SETTLE[0] - abs(v0) * REACT, 1e-3) if abs(v0) > 0.25 else np.nan
        b = w0 ** 2 / 2 / max(turned - SETTLE[1] - abs(w0) * REACT, 1e-3) if abs(w0) > 0.6 else np.nan
        rows.append((v0, w0, far, turned, a, b, w.mu, math.degrees(tilt)))
        if sim.falls:
            falls += 1
            break
    print(f"world {k}: mu {w.mu:.2f}, {len(rows)} stops, falls {falls}", flush=True)
R_ = np.array(rows)
for n, c, unit, i0 in (("speed", 4, "m/s2", 0), ("turning", 5, "rad/s2", 1)):
    ok = np.isfinite(R_[:, c])
    a = np.minimum(R_[ok, c], 99)
    print(f"{n}: {ok.sum()} stops; deceleration worst {a.min():.2f}, 5 % {np.quantile(a, .05):.2f}, median {np.median(a):.2f} {unit}")
    for j in np.argsort(a)[:5]:
        q = R_[ok][j]
        print("   v %.2f w %.2f: went on for %.2f m, %.2f rad; mu %.2f, pitch %.0f deg" % (*q[:4], *q[6:]))
