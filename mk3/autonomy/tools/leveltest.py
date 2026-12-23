"""Does plane ground stay plane in the map, and the map upright, when the attitude is tilted and the height of the pose wanders?   leveltest.py [deg per axis] [case ...]
Real map (perception.ElevationMap), LiDAR returns off a ground given as a formula, 20 mm range noise. Errors of the pose as in simworld.Odometry: tilt fixed to the robot
(0.5 deg per axis on average; here 0.9 on both, a draw of 1 in 25), height + 6.5 mm per metre driven, and 1.5 mm from scan to scan.
Printed, the worst of the whole drive: difference between neighbouring cells of the map within 5 m beyond the true one (99.9 %; 34 mm without any error of the pose,
from the range noise alone); tilt of the map against the true ground within 4 m (the pose's own is 1.27 deg: more means it creeps); its height at the robot against
the pose's own error (what the map adds). `raw`: without ElevationMap.level."""
import math, os, sys, time
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
from perception import AXLE, CELL, ElevationMap

NEAR = float(os.environ.get('NEAR', 5))                           # m
TILT = math.radians(float(sys.argv[1]) if len(sys.argv) > 1 else 0.9)
S, C, EYE = math.sin(TILT), math.cos(TILT), np.array([0, 0, 0.45])
E = np.array([[1, 0, 0], [0, C, -S], [0, S, C]]) @ np.array([[C, 0, S], [0, 1, 0], [-S, 0, C]])
g2, g8 = math.tan(math.radians(2)), math.tan(math.radians(8))
turn = lambda t: (0.0, 0.0, 0.6 * min(max(t - 2, 0), 10.5))  # noqa: E731


def there(L, v=1.0):
    """Straight on for L m, half a turn, back."""
    T = L / v
    return lambda t: (v * t, 0, 0) if t < T else (L, 0, 0.6 * (t - T)) if t < T + math.pi / 0.6 else (L - v * (t - T - math.pi / 0.6), 0, math.pi)


GROUND = {"plane": lambda x, y: 0 * x, "2 deg": lambda x, y: g2 * x, "8 deg": lambda x, y: g8 * x, "8 deg across": lambda x, y: g2 * y,
          "crowned": lambda x, y: -0.025 * np.abs(y - 0.8), "foot of a ramp": lambda x, y: g8 * np.clip(x - 8, 0, 12),
          "kerb beside": lambda x, y: -0.12 * (y < -0.8), "edge 60": lambda x, y: -0.06 * (y > 1.2)}
CASES = {"turn, plane": ("plane", turn, 14), "turn, 8 deg": ("8 deg", turn, 14), "turn, edge 60": ("edge 60", turn, 14),
         "straight up 2 deg, 60 m": ("2 deg", lambda t: (t, 0, 0), 60), "straight up 8 deg, 60 m": ("8 deg", lambda t: (t, 0, 0), 60),
         "along 2 deg across, 40 m and back": ("8 deg across", there(40), 85), "crowned road, 40 m and back": ("crowned", there(40), 85),
         "foot and top of a ramp, 30 m and back": ("foot of a ramp", there(30), 65), "kerb beside it, 40 m and back": ("kerb beside", there(40), 85),
         "plane, 150 m and back": ("plane", there(150), 305)}


def run(ground, way, T, on, hz=5, rays=4000):
    G, r, m, z0, s_, e_ = GROUND[ground], np.random.default_rng(1), None, 0.0, np.geomspace(0.5, 9.0, 90), 1e-2
    at, worst, took, first = np.array(way(0.0)[:2]), np.zeros(3), [], None
    for k in range(int(T * hz)):
        t = k / hz
        x, y, a = way(t)
        z0 += 0.0065 * math.hypot(x - at[0], y - at[1])
        at = np.array([x, y])
        gx, gy = [float(G(x + u, y + v) - G(x - u, y - v)) / (2 * e_) for u, v in ((e_, 0), (0, e_))]
        up = np.array([-gx, -gy, 1]) / math.sqrt(1 + gx * gx + gy * gy)
        f = np.array([math.cos(a), math.sin(a), gx * math.cos(a) + gy * math.sin(a)])
        f /= np.linalg.norm(f)
        R = np.c_[f, np.cross(up, f), up]
        q, el = r.uniform(-math.pi, math.pi, rays), np.radians(r.uniform(-52, 7, rays))
        D = np.c_[np.cos(el) * np.cos(q), np.cos(el) * np.sin(q), np.sin(el)]
        W, o = D @ R.T, np.array([x, y, float(G(x, y))]) + up * AXLE + R @ EYE
        h = o[2] + s_[None, :] * W[:, 2:] - G(o[0] + s_[None, :] * W[:, :1], o[1] + s_[None, :] * W[:, 1:2])
        n = np.argmax(h < 0, 1)
        ok = n > 0
        a_, b_ = h[ok, n[ok] - 1], h[ok, n[ok]]
        s = s_[n[ok] - 1] + (s_[n[ok]] - s_[n[ok] - 1]) * a_ / (a_ - b_)
        B = D[ok] * (s + r.normal(0, 0.02, len(s)))[:, None] + EYE
        pose, Q = np.array([x, y, float(G(x, y)) + up[2] * AXLE + z0 + r.normal(0, 0.0015)]), R @ E
        m = ElevationMap((x, y)) if m is None else m
        c = time.perf_counter()
        if on:
            m.level(pose, Q, B)
        took.append(time.perf_counter() - c)
        m.update(t, pose, Q, EYE, B, np.zeros((0, 3)))
        if k % hz == 0 and k:
            i, j = [int(q) for q in m.idx(x, y)]
            w = slice(max(i - 120, 0), i + 121), slice(max(j - 120, 0), j + 121)
            X, Y = np.meshgrid(m.org[0] + (np.arange(m.N)[w[1]] + 0.5) * CELL, m.org[1] + (np.arange(m.N)[w[0]] + 0.5) * CELL)
            H = m.h[w] - G(X, Y)
            d = np.hypot(X - x, Y - y)
            far = np.abs(np.gradient(G(X, Y), axis=0)) + np.abs(np.gradient(G(X, Y), axis=1)) < 0.02          # not on an edge itself: half a cell decides there
            v = np.concatenate([np.abs(np.diff(np.where(far & (d < NEAR), H, np.nan), axis=q)).ravel() for q in (0, 1)])
            u = np.isfinite(H) & (d < 4) & far
            p = np.linalg.lstsq(np.c_[np.ones(u.sum()), X[u] - x, Y[u] - y], H[u], rcond=None)[0]
            now = np.array([1e3 * np.nanpercentile(v, 99.9), math.degrees(math.hypot(p[1], p[2])), 1e3 * abs(p[0] - z0)])
            worst = np.maximum(worst, now)
    edge = 1e3 * (np.nanmedian(m.h[w][(Y > 0.9) & (Y < 1.1) & (d < 3)]) - np.nanmedian(m.h[w][(Y > 1.3) & (Y < 1.5) & (d < 3)])) if ground == "edge 60" else None
    return worst, now, edge, 1e3 * np.median(took)


bad = 0
for name, (ground, way, T) in CASES.items():
    if len(sys.argv) > 2 and name not in sys.argv[2:]:
        continue
    for on in (False, True):
        if T > 100 and not on:
            continue
        w, now, edge, ms = run(ground, way, T, on)
        no = on and (w[0] > 45 or w[1] > 1.4 * math.degrees(TILT) + 0.2 or w[2] > 15 or edge is not None and not 50 < edge < 70)
        bad += no
        print(f"{name:40s}{'levelled' if on else 'raw     '} neighbours {w[0]:4.0f} mm, tilt worst {w[1]:.2f} end {now[1]:.2f} deg, height {w[2]:3.0f} mm" + (f", edge {edge:.0f} mm" if edge is not None else "") + (f", {ms:.1f} ms" if on else ""), "NOT PASSED" if no else "", flush=True)
sys.exit(bool(bad))
