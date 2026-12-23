"""The way every part takes when the robot is drawn apart (shot `inside`), so that no part goes through another one.

    python3 tools/draw_apart.py find  [minutes, 20]      starts from ways.json if it is there, writes it again whenever it is better
    python3 tools/draw_apart.py check                    all pairs of parts in steps of 1.5 mm; prints who goes through whom; exit 1 if any does

A part goes from its place to `to` (m, robot axes) between `from` and `from + long` of the movement; `first`: y before x and z, or z before x and y. Where it ends comes
from filmspec.explode_offset, longer only where two parts would end inside each other. Again after every new robot.glb. Fasteners are one part for each group of screws: they are not
looked at (screws in many directions cannot all leave their holes in one). JOBS=n: on n processors (all)."""
import json
import multiprocessing
import os
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); sys.path.insert(0, FILM)
import apart  # noqa: E402
import filmspec as FS  # noqa: E402

H, DEEP, REACH, FEW = .002, .0004, .002, 5          # m: cell; how far behind a surface counts; how far from it is looked; so many points must be behind it
TRY = [(a, b) for b in (.35, .5, .7) for a in np.round(np.arange(0, 1.001 - b, .05), 2)]


class Part:
    def __init__(self, name, tri, turn, meta, rng):
        self.name, self.R, self.meta = name, turn, meta; n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); a = np.linalg.norm(n, axis=1); tri, n, a = tri[a > 0], n[a > 0], a[a > 0]; n /= a[:, None]

        def spread(step, least, most):
            k = int(np.clip(a.sum() / 2 / step ** 2 * 1.5, least, most)); f = rng.choice(len(a), k, p=a / a.sum()); u, v = rng.random((2, k)); s = u + v > 1; u[s], v[s] = 1 - u[s], 1 - v[s]
            return tri[f, 0] + u[:, None] * (tri[f, 1] - tri[f, 0]) + v[:, None] * (tri[f, 2] - tri[f, 0]), n[f]
        self.p, _ = spread(.0025, 80, 30000); self.q, self.n = spread(.0008, 400, 500000); self.lo, self.hi = tri.min((0, 1)), tri.max((0, 1)); self.tree = None
        self.o = self.lo - 2 * H; self.shape = np.ceil((self.hi - self.lo) / H).astype(int) + 5; self.grid = np.zeros(self.shape, bool); c = ((self.q - self.o) / H).astype(int)
        for d in np.array(np.meshgrid(*[(-1, 0, 1)] * 3)).reshape(3, -1).T: self.grid[tuple(np.clip(c + d, 0, self.shape - 1).T)] = True

    def behind(self, p):
        """How many of these points lie behind the surface, inside the material."""
        c = ((p - self.o) / H).astype(int); m = ((c >= 0) & (c < self.shape)).all(1); m[m] = self.grid[tuple(c[m].T)]
        if m.sum() < FEW: return 0
        if self.tree is None: self.tree = cKDTree(self.q)
        p = p[m]; d, i = self.tree.query(p, distance_upper_bound=REACH); k = np.isfinite(d); d, i, p = d[k], i[k], p[k]; s = ((p - self.q[i]) * self.n[i]).sum(1)
        return int(((s < -DEEP) & (-s > .7 * d)).sum())


def deep(a, b, rel):
    """a stands `rel` away from its home, b at home: points of each inside the other."""
    lo, hi = np.maximum(a.lo + rel, b.lo) - H, np.minimum(a.hi + rel, b.hi) + H
    if (lo >= hi).any(): return 0
    p = a.p + rel; p = p[((p > lo) & (p < hi)).all(1)]; q = b.p[((b.p > lo) & (b.p < hi)).all(1)] - rel
    return (b.behind(p) if len(p) else 0) + (a.behind(q) if len(q) else 0)


ROBOT = None


def _job(what, *a): return getattr(ROBOT, what)(*a)


def way(w, X):
    """Displacement (m, robot axes) at every X of 0 ... 1; the same as filmspec.explode_offset."""
    return np.array([FS.along(w, x) for x in np.atleast_1d(X)])


class Robot:
    def __init__(self):
        F = FS.film(); s = FS.shot(F, "inside"); r = FS.shot_rec(s); t = float(FS.rec_time(F, s, 0)); rng = np.random.default_rng(0); path = os.path.join(FS.ROBOT, "robot.glb"); N = json.load(open(os.path.join(FS.ROBOT, "robot.json")))["nodes"]
        self.parts, self.old = {}, FS.ways()
        for name, tri in sorted(apart.meshes(path, triangles=True).items()):
            if name.startswith("fasteners"): continue
            m = N[name]; p, q = FS.pose(r["B"].get(m["body"], r["B"]["base"]), r["hz"], t); w, x, y, z = q / np.linalg.norm(q)
            R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
            self.parts[name] = Part(name, (tri - np.array(r["home"].get(m["body"], [0, 0, 0]))) @ R.T + p, R, m, rng)
        self.names = list(self.parts); self.home = {}; self.X = np.linspace(0, 1, 41); self.pool = None
        self.W = {n: dict(self.old.get(n) or {"to": [round(float(x), 4) for x in FS.explode_offset(self.parts[n].meta, 1.0, n, plain=True)], "from": 0.0, "long": 1.0, "first": ""}) for n in self.names}

    def path(self, n, w=None): return way(w or self.W[n], self.X) @ self.parts[n].R.T

    def pair(self, a, b, A, B, step):
        """Worst count on the common way, and the first and last moment. A, B: where both are at the moments self.X."""
        a_, b_ = self.parts[a], self.parts[b]; rel = A - B; lo, hi = b_.lo - a_.hi, b_.hi - a_.lo                     # their boxes meet while rel is between these
        if ((rel.max(0) < lo) | (rel.min(0) > hi)).any(): return 0, 0, 0, 0
        k = (a, b)
        if k not in self.home: self.home[k] = deep(a_, b_, np.zeros(3))
        worst, first, last, much = 0, 1.0, 0.0, 0
        for i in range(len(rel) - 1):
            d = rel[i + 1] - rel[i]; n = max(1, int(np.ceil(np.linalg.norm(d) / (step if np.linalg.norm(rel[i]) > .006 else .001))))      # finer where they leave each other
            if ((np.maximum(rel[i], rel[i + 1]) < lo) | (np.minimum(rel[i], rel[i + 1]) > hi)).any() or not np.abs(d).any(): continue
            for j in range(1, n + 1):
                e = rel[i] + d * j / n
                if (e < lo).any() or (e > hi).any() or np.abs(e).max() < .0008: continue
                c = deep(a_, b_, e) - int(1.3 * self.home[k])
                if c >= FEW: worst = max(worst, c); x = self.X[i] + (self.X[i + 1] - self.X[i]) * j / n; first, last = min(first, x), max(last, x); much += 1
        return worst, first, last, much

    def row(self, i, P, step):
        a = self.names[i]; return [((a, b), c) for b in self.names[i + 1:] if (c := self.pair(a, b, P[a], P[b], step))[0]]

    def all(self, step):
        P = {n: self.path(n) for n in self.names}; return dict(x for r in self.run("row", [(i, P, step) for i in range(len(self.names))]) for x in r)

    def run(self, what, jobs):
        global ROBOT
        if not self.pool:
            for p in self.parts.values(): p.tree = p.tree or cKDTree(p.q)
            ROBOT = self; self.pool = multiprocessing.get_context("fork").Pool(int(os.environ.get("JOBS", os.cpu_count())))
        return self.pool.starmap(_job, [(what, *j) for j in jobs], chunksize=1)


    def cost(self, n, w, P, step, stop=1e18):
        A, c = self.path(n, w), 0.0
        for b in self.names:
            if b == n: continue
            x = self.pair(*((n, b, A, P[b]) if n < b else (b, n, P[b], A)), step); c += 40 * (x[0] > 0) + x[3] + (400 if x[0] and x[2] > .99 else 0)
            if c > stop: break
        return c

    def find(self, minutes):
        end = time.time() + 60 * minutes; step = .004; bad = self.all(step); best = len(bad); print(f"{len(self.names)} parts, {best} pairs go through each other", flush=True); rng = np.random.default_rng(1); tired = {}
        while bad and time.time() < end:
            P = {n: self.path(n) for n in self.names}; in_ = {}
            for (a, b), c in bad.items():
                for n in (a, b): in_[n] = in_.get(n, 0) + 1
            for n in sorted(in_, key=lambda n: -in_[n] + 3 * tired.get(n, 0) + rng.random()):
                if time.time() > end: break
                now = self.cost(n, None, P, step)
                if not now: continue
                w0 = self.W[n]; to = np.array(w0["to"]); L = [dict(w0, **{"from": float(a), "long": b, "first": f}) for a, b in TRY for f in ("", "y", "z")]; rng.shuffle(L); L = L[:36]
                L += [dict(w0, to=[round(float(x), 4) for x in to * k]) for k in ((1.15, 1, 1), (1, 1.15, 1), (1, 1, 1.15), (1.2, 1.2, 1.2), (.85, 1, 1), (1, .85, 1), (1, 1, .85))] if now >= 400 or tired.get(n, 0) > 2 else []
                L = [w for w in L if w["to"][2] >= min(0, w0["to"][2]) - 1e-9]; c = self.run("cost", [(n, w, P, step, now) for w in L]); i = int(np.argmin(c)); keep = L[i] if c[i] < now else None      # nothing nearer to the floor
                if keep: self.W[n] = keep; P[n] = self.path(n); tired[n] = 0
                else: tired[n] = tired.get(n, 0) + 1
            bad = self.all(step); print(f"{time.strftime('%T')} {len(bad)} pairs", flush=True)
            if len(bad) < best or not os.path.exists(FS.WAYS): best = len(bad); json.dump(self.W, open(FS.WAYS, "w"), indent=0, separators=(",", ":"))
        return bad


if __name__ == "__main__":
    t0 = time.time(); R = Robot(); print(f"{len(R.names)} parts, {time.time() - t0:.0f} s", flush=True)
    if sys.argv[1] == "find": R.find(float(sys.argv[2]) if len(sys.argv) > 2 else 20)
    else:
        bad = R.all(.0015)
        for (a, b), c in sorted(bad.items(), key=lambda x: -x[1][0]): print(f"  {a} / {b}: {c[0]} points inside, from {c[1]:.2f} to {c[2]:.2f} of the movement")
        print(f"{len(bad)} pairs of parts go through each other"); sys.exit(1 if bad else 0)
