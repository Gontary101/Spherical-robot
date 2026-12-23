"""Narrow places beside drops, kinematic, camera map as always: does it get through, or away, and does no part of it ever pass a rim?
  strip W: two platforms 1 m high, 3 m wide, joined by a strip W m wide and 3 m long (a bridge without rails), the goal beyond it
  rim R:   it is driven by hand, looking, to a place beside a drop, along it or askew, its tyre R m from it (inside the line that the law of the feet
           keeps), and let go there; the goal behind it on the platform. (Put down there it takes the ground around it for whole: it has never seen it.)
striptest.py [cases of each kind]"""
import math, os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
import bench, navworlds
N, bad, H = int(sys.argv[1]) if len(sys.argv) > 1 else 3, 0, 1.0
only = sys.argv[2:]
FEET = np.array([(a, b) for a in (-0.48, 0.48) for b in (-0.05, 0.05)] + [(0.0, 0.11), (0.0, -0.11)])


def world(kind, q, k):
    r = np.random.default_rng(900 + k)
    a = r.uniform(-math.pi, math.pi)
    u = np.array([math.cos(a), math.sin(a)])
    t = np.array([-u[1], u[0]])
    P = lambda x, y: u * x + t * y  # noqa: E731
    if kind == "strip":
        B = [(-3.0, 0.0, 1.5, 1.5), (0.0, 0.0, 1.5, q / 2), (3.0, 0.0, 1.5, 1.5)]
        s, g, yaw = (-3.2, r.uniform(-0.6, 0.6)), (3.2, r.uniform(-0.6, 0.6)), a + r.uniform(-math.pi, math.pi)
    else:
        B = [(0.0, 0.0, 4.0, 2.0)]
        side = r.choice([-1, 1])
        way, askew = r.choice([-1, 1]), 0.0 if k % 2 == 0 else r.uniform(-0.2, 0.2)         # 3.5 m at 0.2 rad towards the rim, then straight or askew
        s, g = (-way * 2.8, side * (2.0 - 0.11 - q - 3.5 * math.sin(0.2))), (r.choice([-1, 1]) * 2.5, 0.0)
        yaw = math.atan2(side * math.sin(0.2), way * math.cos(0.2))
        hand = [(4.0, 0.0, 0.0), (7.0, 0.5, 0.0), (1.0, 0.0, math.remainder((0.0 if way > 0 else math.pi) + askew - yaw, 2 * math.pi)), (0.5, 0.0, 0.0)]      # s, m/s, rad/s
        yaw += a
    st = [(*P(x, y), b, c, a, H) for x, y, b, c in B]
    w = navworlds.World("strip", navworlds._wall_specs([]), P(*s), yaw, P(*g), steps=st, mu=0.8, seed=900 + k, tmax=85.0)
    long = [(x, y, b + (kind == "strip" and x == 0.0), c) for x, y, b, c in B]              # (no rim at a joint)
    room = lambda p: max(min(b - abs((p @ u) - x), c - abs((p @ t) - y)) for x, y, b, c in long)  # noqa: E731
    w.hand = hand if kind == "rim" else []
    return w, room


def one(kind, q, k):
    w, room = world(kind, q, k)
    navworlds.NEW["strip"] = lambda ep, s0=0: w
    M, S = [9.0, 9.0], [0.0, 0.0, None]

    ends = np.cumsum([q[0] for q in w.hand])

    def hook(w_, sim, au):
        if len(ends) and sim.t < ends[-1]:
            _, v, om = w.hand[int(np.searchsorted(ends, sim.t + 1e-6))]
            au.cmd.update(v=v, w=om, hold=False)
            return
        c, s = math.cos(sim.s["yaw"]), math.sin(sim.s["yaw"])
        p = np.asarray(sim.s["pos"][:2])
        for i, (x, y) in enumerate(FEET):
            d = room(p + [c * x - s * y, s * x + c * y])
            M[i > 3] = min(M[i > 3], d)
        if S[2] is None or math.dist(S[2], p) > 0.15:
            S[2], S[0] = p.copy(), sim.t
        S[1] = max(S[1], sim.t - S[0])
    r = bench.episode("strip", k, 900, True, hook)
    ok = r["success"] and M[1] > 0 and M[0] > 0
    print(f"{kind} {q:.2f} m /{k}: {'ok  ' if ok else 'FAIL'} {r['failure'] or 'there'} {r['time']:.0f} s, nearest foot {M[0]:.2f} tyre {M[1]:.2f} m, longest stand {S[1]:.0f} s", [x["why"][:90] for x in r["log"] if x["state"] in ("recover", "stuck", "stand")][-3:], flush=True)
    return not ok


if __name__ == "__main__":
    for kind, Q in (("strip", (1.6, 1.3, 1.0)), ("rim", (0.15, 0.08, 0.04))):
        for q in Q:
            for k in range(N):
                if not only or f"{kind}{q}" in only or kind in only:
                    bad += one(kind, q, k)
    print("striptest:", "PASS" if not bad else f"{bad} NOT PASSED")
    sys.exit(bad > 0)
