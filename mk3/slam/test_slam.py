"""python test_slam.py [folder with scans]      quick checks (about a minute on one core). Without a folder only 3, 5 and 6, which need no recorded drive; run.sh makes one.
1. the estimator opens no truth: every file opened while it runs is watched    2. same poses in a folder that holds no truth at all
3. the IMU part of the filter alone follows a known motion    4. a late scan leaves the filter in step with time
5. loops: in a street of equal houses (alike.py) the same place is found again, driven in the opposite direction, and with a copy of that street in the map as well
   it says that it is not sure. (With ONLY the copy in the map it takes the copy: nothing in the scan speaks against it. Only the odometry can.)
6. faces.py: with one face per cell the same registration as small_gicp's own; with two, a wall of 23 cm seen from the other side does not pull the pose over"""
import json
import os
import sys
import tempfile

import numpy as np

opened = []
sys.addaudithook(lambda e, a: opened.append(str(a[0])) if e == "open" else None)
import lio as L  # noqa: E402
import odom  # noqa: E402
from data import Log  # noqa: E402

N = 60


def run(folder):
    log = Log(folder)
    log.files = log.files[:N]
    return np.array(odom.lio(log)[1])


def test_blind(folder):
    opened.clear()
    A = run(folder)
    assert opened and not [f for f in opened if "truth" in os.path.basename(f)], "the estimator opened the truth"
    with tempfile.TemporaryDirectory() as d:
        os.symlink(os.path.abspath(os.path.join(folder, "lidar")), os.path.join(d, "lidar"))
        for n in ("imu.csv", "wheels.csv"):
            if os.path.exists(os.path.join(folder, n)):
                os.symlink(os.path.abspath(os.path.join(folder, n)), os.path.join(d, n))
        m = json.load(open(os.path.join(folder, "meta.json")))
        json.dump({k: m[k] for k in ("T_body_lidar", "T_body_imu")}, open(os.path.join(d, "meta.json"), "w"))
        assert np.array_equal(A, run(d)), "other poses without the truth"
    print(f"ok  {N} scans: no truth opened, the same poses without it")


def test_propagate():
    """A circle of 1 m radius at 1 rad/s while the body rolls: position and attitude after 2 s."""
    n, dt = 2000, 0.001
    t = dt * np.arange(n + 1)
    R = [np.eye(3)]
    w = np.array([0.3, 0.0, 1.0])
    for _ in range(n):
        R.append(R[-1] @ L.exp3(w * dt))
    tm = t[1:] - dt / 2
    a = np.stack([-np.cos(tm), -np.sin(tm), 0 * tm], 1) + [0, 0, L.G]
    f = np.array([(R[i] @ L.exp3(w * dt / 2)).T @ a[i] for i in range(n)])
    I = np.column_stack([t[1:], np.tile(w, (n, 1)), f])
    z = np.zeros(3)
    _, p, v, Q, P, *_ = L.propagate(I, 0.0, np.array([1.0, 0, 0]), np.array([0.0, 1, 0]), np.eye(3), z, z, np.array([0, 0, -L.G]), np.eye(21) * 1e-6, np.array([0.05, 0.004, 3e-4, 5e-5, 0.005]), z)
    e, r = np.linalg.norm(p - [np.cos(2), np.sin(2), 0]), np.linalg.norm(L.log3(Q.T @ R[-1]))
    assert e < 1e-3 and r < 1e-6 and np.linalg.eigvalsh((P + P.T) / 2).min() > 0, (e, r)
    print(f"ok  IMU alone, 2 s on a circle: {1e3 * e:.3f} mm, {np.degrees(r):.1e} deg")


def test_late(folder):
    log = Log(folder)
    log.files = log.files[:N]
    t, T, _, _ = odom.lio(log)
    u, U, _, x = odom.lio(log, skip=0.3)
    e = np.linalg.norm((np.linalg.inv(T[-1]) @ U[-1])[:3, 3])
    assert t == u and e < 0.1 and not any(x["lost"]), e
    print(f"ok  30 % of the scans left out: same stamps, {100 * e:.1f} cm apart after {N} scans")


def test_loops():
    import alike
    import loops
    import slam
    eye, r, rays = np.array([0, 0, 0.376]), np.random.default_rng(1), []
    for k in range(10):                                            # ten scans of the Mid-360 (upside down) as autonomy/tools/scans.py models it
        i = np.arange(k * 100000, k * 100000 + 20000)
        az, el = 2 * np.pi * 10.31 * i / 200000, np.radians(-7 + 59 * ((i * 0.6180339887498949) % 1))
        rays.append(np.stack([np.cos(el) * np.cos(az), -np.cos(el) * np.sin(az), -np.sin(el)], 1))
    B, C = alike.town(1.0, 3)

    def piece(x, y, a, back=0.0):
        T, X = [], []
        for s in np.arange(-4, 4, 0.5):
            G = slam.turn(a)
            G[:3, 3] = x + s * np.cos(a), y + s * np.sin(a), 0.3145
            d = rays[len(T) % len(rays)]
            t = alike.cast(G[:3, :3] @ eye + G[:3, 3], d @ G[:3, :3].T, B, C) + r.normal(0, 0.02, len(d))
            T.append(G), X.append((d * t[:, None] + eye)[t < 39].astype(np.float32))
        return loops.Piece(T, X, len(T) // 2, 0.0), T[len(T) // 2]
    (a, A), (b, B1), (c, C1) = piece(0, -1, np.pi / 2), piece(0.5, 2, -np.pi / 2), piece(alike.APART, 2, np.pi / 2)
    for p, k in ((a, 0), (b, 1), (c, 2)):
        p.key = k
    look = lambda q, *t: slam.look(q, list(t), lambda p: {0: slam.turn(0), 1: slam.turn(0), 2: slam.turn(0) + np.pad([[50.0]], ((0, 3), (3, 0)))}[p.key], lambda p: None)  # noqa: E731
    one, both = look(b, a), look(b, a, c)
    e = np.linalg.norm((np.linalg.inv(A) @ B1 @ np.linalg.inv(one["D"]))[:3, 3])
    assert one["ok"] and e < 0.1 and not both["ok"], (one, both, e)
    print(f"ok  the same place from the other direction: {100 * e:.1f} cm off; with a copy of the street in the map too: refused (lead {both['lead']:.2f})")


def test_votes():
    """Which loops count for and against each other when it is decided whether they are taken (slam.story, Slam._enough). No scans: a straight way with a keyframe every metre."""
    import slam
    at = lambda x, y=0.0: slam.turn(0) + np.pad([[x], [y]], ((0, 2), (3, 0)))  # noqa: E731

    def robot(*gaps):                                              # 100 m, back over the same 100 m from `gaps` on; the odometry is right
        S = slam.Slam()
        x = [*range(101), *range(99, -1, -1)]
        S.G.odo = S.G.T = [at(float(k)) for k in x]
        S.way, S.G.gaps, S.X = [float(k) for k in range(len(x))], list(gaps), [None] * len(x)
        return S

    def loop(S, q, t, wrong=0.0):                                  # says that q stands where it truly stands seen from t, or `wrong` metres further on
        return dict(q=q, t=t, wq=S.way[q], wt=S.way[t], seen=(S.way[q] - 2.0, S.way[q] + 2.0), D=np.linalg.inv(S.G.odo[t]) @ at(wrong) @ S.G.odo[q])
    S = robot(60, 110)                                             # known map: keyframes 0 to 59; a piece of map of its own: 60 to 109; now: from 110 on
    right, elsewhere = loop(S, 145, 55), loop(S, 135, 65, 12.0)    # one into the map, right; one into the other piece, wrong: nothing can be said about them together
    assert slam.story(right, elsewhere, S.G) == 0 and slam.story(elsewhere, right, S.G) == 0
    S.wait = [elsewhere, loop(S, 120, 80, 12.0), loop(S, 125, 75, 12.0)]
    assert S._enough(right) == ([], False, [])                     # it counts as nothing: not as agreement
    S.wait += [loop(S, 150, 50)]
    assert not S._enough(loop(S, 155, 45))[1]                      # two right ones and three elsewhere are two
    S.wait += [loop(S, 155, 45)]
    m, enough, _ = S._enough(loop(S, 160, 40))
    assert len(m) == 2 and enough                                  # and not against: three right ones over 10 m join in spite of the wrong ones elsewhere
    S.G.loops = m + [loop(S, 160, 40)]
    assert S.G.joined(0, 160) and not S.G.firm(0, 160)             # but provisionally
    S.G.loops += [loop(S, 175, 25)]
    assert S.G.firm(0, 160)                                        # four over 25 m: sure
    two = [loop(S, 145 + 10 * k, 55 - 10 * k) | dict(lone=False) for k in range(5)]
    S.G.loops = two
    assert S.G.joined(0, 160) and not S.G.firm(0, 160)             # five, but to places of which there are more: they never make it sure
    S.wait = [loop(S, 160 + 5 * k, 40 - 5 * k, 30.0) | dict(lone=False) for k in range(2)]
    assert not S._enough(loop(S, 170, 30, 30.0) | dict(lone=False))[2] and S._enough(loop(S, 170, 30, 30.0)) == (S.wait, True, two)      # they give way to three with one that is there only once
    S.G.gaps, few = [40, 100], [loop(S, 60, 20)]                     # a piece of 60 keyframes between two cuts, held by one loop
    S.G.loops = few + [loop(S, q, 200 - q) for q in (110, 118, 126, 138)]
    assert S.G.joined(0, 150) and S.G.firm(50, 150) and not S.G.firm(0, 150)
    S.G.loops += [loop(S, q, 200 - q) for q in (165, 170, 175)]    # the last piece is firm with the middle one, so what leads from either of them to the first counts together
    assert S.G.firm(0, 150) and S.G.firm(0, 50)
    S.G.gaps = [100]
    S.G.loops, S.wait = [], S.wait + [loop(S, 158, 42, 12.0), loop(S, 159, 41, 12.0)]
    assert not S._enough(loop(S, 160, 40))[1]                      # two that contradict in the same piece of map do count against
    S.wait = [loop(S, 172 + k, 28 - k) for k in range(5)]
    assert not S._enough(loop(S, 177, 23))[1]                      # six right ones, but from 5 m of way only: they all look at the same thing
    S.G.loops = [loop(S, 130 + 5 * k, 70 - 5 * k, 12.0) for k in range(3, 6)]
    S.wait = [loop(S, 160 + 5 * k, 40 - 5 * k) for k in range(3)]
    S.G.T = S.G.odo[:110] + [at(12.0) @ q for q in S.G.odo[110:]]  # where the wrong ones have laid it
    assert S._enough(loop(S, 175, 25)) == (S.wait, True, S.G.loops)      # a provisional joining gives way to one that has more for it
    S = robot()                                                    # nothing cut, 12 m wrong: identical houses
    S.wait = [loop(S, 170, 30, 12.0)]
    assert not S._enough(loop(S, 175, 25, 12.0))[1]
    S.wait = [loop(S, 170, 30, 0.8)]
    assert S._enough(loop(S, 175, 25, 0.8))[1]                     # the odometry can be off so far: two are enough
    S.wait = [loop(S, 150 + 5 * k, 50 - 5 * k, 12.0) for k in range(5)]
    assert S._enough(loop(S, 176, 24, 12.0))[1]                    # the odometry was that far off after all: many say so
    print("ok  loops that cannot be compared count neither for nor against; what the odometry speaks against needs four over 25 m")


def test_faces():
    import faces
    import small_gicp
    r = np.random.default_rng(1)
    flat = lambda n, **k: np.stack([np.full(n, k[a]) if a in k else r.uniform(-6, 6, n) for a in "xyz"], 1) + r.normal(0, 0.01, (n, 3))  # noqa: E731
    room = [flat(9000, z=-1.0), flat(5000, x=6.0), flat(5000, x=-6.0)]                  # ground and two walls that say nothing about y; the wall at y = 0 is 23 cm thick
    near, far = np.concatenate([*room, flat(9000, y=0.0)]), np.concatenate([*room, flat(9000, y=0.23)])
    T, U = np.eye(4), np.eye(4)
    T[1, 3], U[1, 3] = -4, 4
    c, _ = small_gicp.preprocess_points(near - T[:3, 3], 0.2, 10)                       # from the one side, and then from the other
    d, _ = small_gicp.preprocess_points(far - U[:3, 3], 0.2, 10)
    a, b, f = small_gicp.GaussianVoxelMap(0.3), faces.Map(0.3, False), faces.Map(0.3)
    for m in (a, b, f):
        m.insert(c, T)
    X = T.copy()
    X[:3, 3] += [0.05, -0.06, 0.04]
    m, n = small_gicp.align(a, c, X, max_correspondence_distance=0.4), faces.align(b, c, X, 0.4)
    e = np.abs(m.T_target_source - n.T_target_source).max()
    assert e < 1e-6 and m.num_inliers == n.num_inliers and np.abs(m.H - n.H).max() < 1e-6 * np.abs(m.H).max(), e
    one, two = [faces.align(k, d, U, 0.4).T_target_source[1, 3] - 4 for k in (b, f)]
    assert abs(two) < 0.02 < 0.1 < abs(one), (one, two)
    print(f"ok  registration as small_gicp's ({1e3 * e:.1e} mm apart); the far side of a wall pulls the pose {100 * one:.1f} cm with one face per cell, {100 * two:.1f} cm with two")


if __name__ == "__main__":
    test_faces()
    test_propagate()
    test_loops()
    test_votes()
    if len(sys.argv) > 1:
        test_late(sys.argv[1])
        test_blind(sys.argv[1])
    else:
        print("left out: two checks that need the scans of a drive (late scans; no look at the truth). Make one: bash mk3/slam/run.sh round 1; then test_slam.py mk3/slam/run/data/round_1")
