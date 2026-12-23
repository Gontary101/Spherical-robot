"""How much of its way through the town does the low level slow down for edges, and how often for none?   townspeed.py recording.npz ...
The recordings are made by pavetown.py: what the robot's two maps show along its wheels every 0.1 s of a mission, and the true ground there. LowLevel.allowed()
is asked at every one of these places for the speed the planner wanted; slowed: 5 % less than min(planner, V_OWN) by an edge; without an edge: no true step of 40 % of
the height that slowed it within 0.2 m of it, from 0.7 m behind to 1.7 m ahead, under the wheels or 6 cm beside them."""
import sys, os; a = sys.argv; sys.path[:0] = [os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", *q) for q in (("control",), ("sim",), ())]
import math
import numpy as np
import lowlevel as LL
RD = LL.RD


class Seen:
    """height(x, y) and steps(x, y) from one recorded look, in the robot's own frame (it stands at the origin, heading along x)."""
    def __init__(self, XS, YS, H, Q):
        self.X, self.Y, self.H, self.Q = XS, YS, H, Q

    def at(self, x, y):
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
        return np.abs(self.Y[:, None] - y.reshape(1, -1)).argmin(0).reshape(y.shape), np.clip(np.rint((x - self.X[0]) / 0.02), 0, len(self.X) - 1).astype(int)

    def __call__(self, x, y):
        i, j = self.at(x, y)
        return self.H[i, j]


class Both(Seen):
    def steps(self, x, y):
        i, j = self.at(x, y)
        return self.Q[np.minimum(i, 3), j]


def mission(f, own=False, flat=None):
    z = np.load(f)
    R, H, T, Q, X, Y = (z[k] for k in ("rows", "H", "T", "Q", "XS", "YS"))
    ll = LL.LowLevel()
    ll.mode = "drive"
    way = np.hypot(np.diff(R[:, 1], append=R[-1, 1]), np.diff(R[:, 2], append=R[-1, 2]))
    way[way > 1] = 0
    n = dict(way=0.0, slowed=0.0, false=0.0, t=0.0, t0=0.0, t1=0.0)
    for i in range(len(R)):
        d, vp = R[i, 7], abs(R[i, 4])
        if way[i] <= 0 or vp < 0.05:
            n["t"] += 0.1 * (way[i] > 0); n["t0"] += 0.1 * (way[i] > 0); n["t1"] += 0.1 * (way[i] > 0)
            continue
        yy = Y if d > 0 else -Y                                # (recorded looking the way it went)
        G = (Seen if own else Both)(X, yy, H[i].astype(float), Q[i].astype(float))
        s = dict(pos=np.zeros(3), yaw=0.0 if d > 0 else math.pi, v=R[i, 6] * 1.0, qF=3.0, qR=3.0, pitch=0.0, roll=0.0, lean=0.0)
        s = dict(s, yaw=0.0, v=abs(R[i, 6]))
        v = ll.allowed(s, vp, 0.1, G)
        want = min(vp, ll.V_OWN)
        n["way"] += way[i]; n["t0"] += way[i] / vp; n["t1"] += way[i] / want; n["t"] += way[i] / max(min(v, want), 0.05)
        if v < 0.95 * want:
            n["slowed"] += way[i]
            q = RD.seen(H[i][:4].astype(float), G, X[None, :] * np.ones((4, 1)), yy[:4, None] * np.ones((1, len(X)))).max(0)
            e = max(np.abs(RD.steps(T[i][r].astype(float))).max(0)[X < 1.7].max() for r in ([0, 1, 2, 3], [4, 4, 5, 5]))
            n["false"] += way[i] * (e < 0.4 * q[X < 1.7].max())
    return n


if __name__ == "__main__":
    for own in (False, True):
        N = []
        for f in a[1:]:
            n = mission(f, own); N.append(n)
            print("%-28s %s: %4.0f m, slowed %4.1f %%, without an edge %4.1f %% | time %4.0f s, x%.2f of the planner's own speeds, x%.2f of them up to %.1f m/s" % (os.path.basename(f), "own map alone" if own else "both maps    ", n["way"], 100 * n["slowed"] / n["way"], 100 * n["false"] / n["way"], n["t"], n["t"] / n["t0"], n["t"] / n["t1"], LL.LowLevel.V_OWN), flush=True)
        w = sum(n["way"] for n in N)
        print("all: %.0f m, slowed %.1f %%, without an edge %.1f %%" % (w, 100 * sum(n["slowed"] for n in N) / w, 100 * sum(n["false"] for n in N) / w))
