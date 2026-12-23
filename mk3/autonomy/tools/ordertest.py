"""The price of a way must not depend on what else is looked at: the same candidates in another order, or one by one, have to give the same numbers, to the
last digit, over slopes, bumps, edges, unseen ground and people. Finds state that leaks from one candidate into the next.   ordertest.py [other fast.py]"""
import importlib.util, math, os, sys
sys.path[:0] = [os.path.dirname(os.path.dirname(os.path.abspath(__file__)))]
import numpy as np, scipy.ndimage as ndi
import fast
from local_planner import _ARMS, BUMP, DT, RIM, T, T_REACT
from planner import ANG, BALL, CELL, NH, PC
if len(sys.argv) > 1:
    q = importlib.util.spec_from_file_location("other_fast", sys.argv[1]); fast = importlib.util.module_from_spec(q); q.loader.exec_module(fast)
rng, n, bad = np.random.default_rng(0), 160, 0
field = lambda s, a: (lambda z: (a * z / np.abs(z).max()).astype(np.float32))(ndi.gaussian_filter(rng.normal(size=(n, n)), s))  # noqa: E731
far = lambda k: (ndi.distance_transform_edt(~k) * CELL).astype(np.float32)  # noqa: E731
for case in range(20):
    D, E = far(field(6, 1) > 0.55), far(np.abs(field(9, 1)) < 0.02)
    unseen, hidden, low = [far(field(5, 1) > q) for q in (0.6, 0.7, 0.65)]
    g = [field(12, 0.30) for _ in range(4)]                         # up to 17 deg
    V, vmax = np.abs(field(8, 9.0)).astype(np.float32), 30.0
    V = np.broadcast_to(V[:n // 2, :n // 2], (NH, n // 2, n // 2)).copy()
    P = np.c_[rng.uniform(-3, 3, (3, 2)), rng.uniform(-1, 1, (3, 2)), np.full((3, 1), 0.1), np.full((3, 1), 0.3), np.full((3, 1), 0.3)]
    U = np.stack([rng.uniform(-0.8, 2.0, (64, T)), rng.uniform(-2, 2, (64, T))], -1)
    U = np.repeat(U[:, ::6], 6, 1)[:, :T]
    x0, o = np.array([0.0, 0.0, rng.uniform(-3, 3), rng.uniform(0, 1.5), 0.0]), -n * CELL / 2

    def price(U):
        X = np.empty((len(U), T, 6))
        return fast.rollout(x0, U.copy(), DT, D, E, field_phi, vstep, tw[0], tw[1], BUMP, *g, unseen, hidden, low, RIM, o, o, CELL, n, BALL, _ARMS, V, ANG, o, o, PC, vmax, P, 3.5, T_REACT,
                            np.zeros(2), 1.0, 0.35, 0.0, X, 4.0, 4.5), X
    field_phi, vstep, tw = field(9, 1.5), np.where(field(5, 1) > 0.5, 0.4, 9.0).astype(np.float32), (field(6, 0.3), field(6, 0.3))
    J, X = price(U)
    k = rng.permutation(len(U))
    J2, X2 = price(U[k])
    one = np.array([price(U[i:i + 1])[0][0] for i in range(len(U))])
    d, e = np.abs(J2 - J[k]).max(), np.abs(one - J).max()
    bad += not (np.array_equal(J2, J[k]) and np.array_equal(X2, X[k]) and np.array_equal(one, J))
    if d or e or case == 0:
        print(f"case {case}: costs {np.nanmin(J):.2f} to {np.nanmax(J):.2f} s; other order: off by up to {d:.3g} s, path {np.abs(X2 - X[k])[..., :2].max():.3g} m; one by one {e:.3g} s")
print("PASS" if not bad else f"FAIL in {bad} of 20")
sys.exit(bad > 0)
