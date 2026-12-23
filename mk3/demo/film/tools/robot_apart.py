"""The robot drawn apart (exploded view), from the plan of the assembly: every piece hangs free on the line on which it goes in, in the order of the build. For shots with "apart" (robot_shots.py).

    ROBOT=<folder with robot_layout.json, robot_build.json> python3 tools/robot_apart.py [draw <out.png> [front|rear]]      -> robot_apart.json there; exit 0: no part in another; 1: some are, listed

Rule: what goes in first stays in the middle. Each next group (equal parts with one line, or a whole unit, drawn apart itself before) comes from far along its line and stops GAP before
the first thing it would meet. Cables have no line in the plan: they take the one of the six main directions on which they end nearest. Labels and pads stay on their part.
Then every pair is held against each other where it hangs, with the meshes of the CAD. No order of time is shown and nothing moves: it is a drawing, only the lines and their order are the plan's."""
import hashlib
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.dirname(HERE), HERE]
import filmspec as FS  # noqa: E402
import robot_build as RB  # noqa: E402

OUT = "robot_apart.json"
GRID = .003                                                       # m: a line is free when nothing lies within one cell of this size beside it
DOT = .0016                                                       # m between the points that stand for a surface
GAP = .010, .16, .045                                             # m: at least, share of the group's size across its line, at most
FREE = .02                                                       # m: so far out goes what has nothing before it


def dots(t, rng):
    """Points on the triangles, one per DOT^2, and all corners"""
    a, b, c = t[:, 0], t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]; A = np.linalg.norm(np.cross(b, c), axis=1) / 2; n = int(A.sum() / DOT ** 2) + 1; i = rng.choice(len(t), n, p=A / A.sum()); u, v = rng.random(n), rng.random(n); s = u + v > 1; u[s], v[s] = 1 - u[s], 1 - v[s]
    return np.concatenate([a[i] + u[:, None] * b[i] + v[:, None] * c[i], np.unique(t.reshape(-1, 3).round(5), axis=0)]).astype(np.float32)


def out(P, Q, d):
    """How far P has to go along d until it has passed everything of Q (list of clouds) that lies on its line (m); -1 when nothing does"""
    a = np.cross(d, [0, 0, 1.0] if abs(d[2]) < .9 else [1.0, 0, 0]); a /= np.linalg.norm(a); b = np.cross(d, a); E = np.stack([a, b], 1).astype(np.float32); d = np.asarray(d, np.float32); p = P @ E; lo = p.min(0) - 2 * GRID; hi = p.max(0) + 2 * GRID; Q = [x for x, box in Q if (y := box @ E).min(0)[0] < hi[0] and y.min(0)[1] < hi[1] and (y.max(0) > lo).all()]
    if not Q: return -1.0
    Q = np.concatenate(Q); q = Q @ E; k = ((q > lo) & (q < hi)).all(1)
    if not k.any(): return -1.0
    n = ((hi - lo) / GRID).astype(int) + 1; cell = lambda x: (lambda i: i[:, 0] * n[1] + i[:, 1])(((x - lo) / GRID).astype(int)); back = np.full(n[0] * n[1], np.inf, np.float32); np.minimum.at(back, cell(p), P @ d); top = np.full(n[0] * n[1], -np.inf, np.float32); np.maximum.at(top, cell(q[k]), Q[k] @ d)
    back = np.pad(back.reshape(n), 1, constant_values=np.inf); back = np.min([np.roll(back, (i, j), (0, 1)) for i in (-1, 0, 1) for j in (-1, 0, 1)], axis=0)[1:-1, 1:-1]; s = (top.reshape(n) - back)[np.isfinite(back) & np.isfinite(top.reshape(n))]
    return float(s.max()) if len(s) else -1.0


class Apart:
    def __init__(self):
        self.B = RB.Build(); self.plan = json.load(open(os.path.join(FS.ROBOT, RB.OUT))); self.P, self.U = self.plan["pieces"], self.plan["units"]; rng = np.random.default_rng(1); gone = set(self.P) ^ {n for n in self.B.tri if n[-1] != "~"}
        if gone: raise SystemExit(f"NOT CHECKED: plan and layout are not of the same pieces: {sorted(gone)[:6]}")
        self.dot = {n: dots(self.B.tri[n], rng) for n in self.P}; self.on = {}; [self.on.setdefault(x["on"], []).append(n) for n, x in self.P.items() if "on" in x]

    def family(self, n): return [n, *(q for m in self.on.get(n, []) for q in self.family(m))]

    def unit(self, u):
        """-> {piece: way from its place in the robot (m)} for everything in unit u"""
        G = {}
        for n, x in self.P.items():
            if x["in"] == u and "on" not in x: d = x.get("dir"); G.setdefault((re.sub(r"\d+", "#", n), None if d is None else tuple(np.round(d, 2)), "t" in x), []).append((x.get("t", 1e9), {q: np.array(x["first"][0]) * x["first"][1] if "first" in x else np.zeros(3) for q in self.family(n)}, d, False))
        for n, x in self.U.items():
            if x["in"] == u: G[n, None, True] = [(x["t"], self.unit(n), x["dir"], True)]
        at, Q = {}, []
        for (name, _, moves), L in sorted(G.items(), key=lambda g: -min(x[0] for x in g[1])):
            w = {k: v for x in L for k, v in x[1].items()}; c = np.concatenate([self.dot[n] + v.astype(np.float32) for n, v in w.items()]); best = None
            for d in [L[0][2]] if L[0][2] is not None else RB.AXES:
                if not moves: best = (0, np.zeros(3)); break
                d = np.array(d, float); d /= np.linalg.norm(d); one = self.dot[next(iter(L[0][1]))] if not L[0][3] else c; flat = one - np.outer(one @ d.astype(np.float32), d); s = max(out(c, Q, d), 0 if L[0][3] else FREE - GAP[0]) + float(np.clip(GAP[1] * np.linalg.norm(np.ptp(flat, axis=0)), GAP[0], GAP[2])); best = min(best or (9e9, 0), (s, d), key=lambda x: x[0])
            for n, v in w.items(): at[n] = v + best[0] * best[1]; q = self.dot[n] + at[n].astype(np.float32); a, b = q.min(0), q.max(0); Q.append((q, np.array([[(a, b)[i][0], (a, b)[j][1], (a, b)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])))
        q = np.concatenate([b for _, b in Q]); lo, hi = q.min(0), q.max(0); print(f"  {u}: {len(at)} pieces, {'  '.join(f'{x:.2f}' for x in hi - lo)} m", flush=True); return at

    def check(self, at):
        """Every pair of pieces where they hang, thinner by RB.THIN: those that go through each other. A pair that has kept its place to each other is as in the CAD."""
        f = self.B.fcl; N = list(at); W = np.array([at[n] for n in N]); lo, hi = (np.array([g(self.B.tri[n].reshape(-1, 3)) for n in N]) + W for g in (lambda x: x.min(0), lambda x: x.max(0))); O = {}; hit, seen = [], 0
        body = lambda i: O.get(i) or O.setdefault(i, f.CollisionObject(self.B.model(N[i]), f.Transform(np.eye(3), W[i])))
        for i in range(len(N)):
            for j in np.flatnonzero(((lo[i] < hi[i + 1:]) & (hi[i] > lo[i + 1:])).all(1) & (np.abs(W[i] - W[i + 1:]).max(1) > 1e-6)) + i + 1: seen += 1; f.collide(body(i), body(int(j)), f.CollisionRequest(), f.CollisionResult()) and hit.append((N[i], N[j]))
        return hit, seen


def key(): return hashlib.sha256("".join(str(FS.sha(os.path.join(FS.ROBOT, n))) for n in ("robot.glb", "robot_layout.json", RB.OUT)).encode()).hexdigest()[:16]


def proven():
    """The ways of all pieces; ends the program when they are not from these very files or when parts go through each other."""
    f = os.path.join(FS.ROBOT, OUT); D = json.load(open(f)) if os.path.exists(f) else {}
    if D.get("key") != key(): raise SystemExit(f"NOT CHECKED: {f} is missing or belongs to other files: run tools/robot_apart.py")
    if D["faults"]: raise SystemExit(f"{f}: parts go through each other: {D['faults'][:6]}")
    return D


if __name__ == "__main__":
    A = Apart(); at = A.unit("robot"); bad, seen = A.check(at); box = np.array([[f(A.dot[n] + v) for n, v in at.items()] for f in (lambda x: x.min(0), lambda x: x.max(0))]); lo, hi = box[0].min(0), box[1].max(0)
    json.dump(dict(key=key(), low=round(float(lo[2]), 4), size=[lo.round(4).tolist(), hi.round(4).tolist()], pieces={n: v.round(6).tolist() for n, v in at.items()}, faults=bad), open(os.path.join(FS.ROBOT, OUT), "w"))
    print(f"{len(at)} pieces drawn apart, {' x '.join(f'{x:.2f}' for x in hi - lo)} m; {seen} pairs near each other, {len(bad)} go through each other {bad[:8]}"); sys.exit(1 if bad else 0)
