"""The robot is put together from the parts that lie on the floor (shot `assembly`): which piece moves when and how, planned backwards and proven free of collisions.

    ROBOT=<folder with robot.glb, parts.json, robot_layout.json> SEQ=<sequence.json of the same CAD> python3 tools/robot_build.py [free]      -> robot_build.json;   free: plan without looking for collisions (seconds)
    ... robot_build.py check [step mm] [cores]                                          the proof alone: every pair, relative steps of at most `step` (1.5)

Order and directions are those of cad/sequence.py: it takes the finished CAD apart one piece at a time and proves that every piece can slide out along a line while the pieces after it are
still there. This program plays the same thing with many pieces on their way at once. It plans from the finished robot back to the floor (time r, seconds before the end), as sequence.py does:
  robot     stands closed on the floor (r = 0), rises to LIFT and swings its arms out to the pose in which it is assembled (sweep.py proves that way)
  unit      a group built on the bench (hemisphere, battery pack, mast ..): leaves the robot along its line and hovers over the place where its parts lie, where it comes apart itself
  piece     leaves its unit along its line (screws turn with their pitch), flies in one curve to its place on the floor and lands on it from straight above
  extra     what sequence.py does not list (cables, pads, labels, press nuts): leaves as soon as a line is free (CLEAR directions), cables straighten on the way without changing their length
Every new way is held against all that were planned before, at the same moment; it starts later or curves higher until it is free.
poses(plan, r) gives every piece's place for a list of moments; robot_shots.py uses it with time running forwards."""
import hashlib
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); FILM = os.path.dirname(HERE); sys.path[:0] = [FILM, HERE, os.path.join(FILM, "..", "..")]
import filmspec as FS  # noqa: E402

OUT = "robot_build.json"; LIFT = 1.18; SWING = 120.0; PIV = .185  # m: height of the axle while it is put together; deg: arms out while it is put together; m: arm pivots
RISE, OPEN = (.0, .75), (.12, .85)                               # s: robot lifts off, arms swing out
DT = 1 / 400                                                     # s: planning looks at the ways in these steps
PITCH = {2: .4, 2.5: .45, 3: .5, 4: .7, 5: .8, 6: 1.0, 8: 1.25}  # mm


def bodies(tri, want):
    """Takes a mesh that holds many parts apart -> {part: numbers of its triangles}. want: {part: box (6 numbers, m)}. A screw and its press nut can share corners: then a part ends in the
    file where everything so far is closed."""
    span = lambda k: np.array([*tri[k].min((0, 1)), *tri[k].max((0, 1))]); L = [k for _, k in FS.pieces(tri)]; S = np.array([span(k) for k in L]); names = list(want); C = np.array([want[n] for n in names], float); out = {}
    D = np.abs(S[:, None] - C[None]).max(2); used = {}
    for j, i in sorted(((j, int(D[:, j].argmin())) for j in range(len(names))), key=lambda x: D[x[1], x[0]]):
        if D[i, j] < 6e-4 and i not in used: used[i] = j
    left = [j for j in range(len(names)) if j not in used.values()]
    for i, j in used.items():
        runs = [L[i]]; mine = [m for m in left if (C[m][:3] > S[i][:3] - 3e-4).all() and (C[m][3:] < S[i][3:] + 3e-4).all()]
        if mine:
            _, f = np.unique(tri[L[i]].reshape(-1, 3).round(5), axis=0, return_inverse=True); f = f.reshape(-1, 3); odd, cut = set(), [0]
            for x, (a, b, c) in enumerate(f, 1):
                for e in ((a, b), (b, c), (a, c)): odd ^= {(min(e), max(e))}
                if not odd: cut.append(x)
            runs = [L[i][a:b] for a, b in zip(cut, cut[1:])]; R = np.array([span(k) for k in runs])
            for m in mine:
                x = int(np.abs(R - C[m]).max(1).argmin())
                if np.abs(R[x] - C[m]).max() < 6e-4: out[names[m]] = runs[x]; left.remove(m); runs[x] = runs[x][:0]
        out[names[j]] = np.concatenate(runs)
    if left or len(used) != len(L): raise SystemExit(f"{len(L)} bodies in the mesh, {len(names)} wanted, not found: {[names[j] for j in left][:9]}")
    return out


def ease(x, a=0.0, b=1.0): x = np.clip((np.asarray(x, float) - a) / (b - a), 0, 1); return x * x * x * (10 + x * (6 * x - 15))


def go(x): """Starts softly, then runs."""; x = np.clip(x, 0, None); return np.where(x < .5, x * x, x - .25)


def quat(R):
    """Rotation matrix -> (w, x, y, z)"""
    K = np.array([[R[0][0] - R[1][1] - R[2][2], 0, 0, 0], [R[0][1] + R[1][0], R[1][1] - R[0][0] - R[2][2], 0, 0], [R[0][2] + R[2][0], R[1][2] + R[2][1], R[2][2] - R[0][0] - R[1][1], 0], [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1], R[0][0] + R[1][1] + R[2][2]]]) / 3
    q = np.linalg.eigh(K)[1][:, 3]; return q[[3, 0, 1, 2]] * (1 if q[3] >= 0 else -1)


def qmul(a, b): (w, x, y, z), (W, X, Y, Z) = np.moveaxis(a, -1, 0), np.moveaxis(b, -1, 0); return np.stack([w * W - x * X - y * Y - z * Z, w * X + x * W + y * Z - z * Y, w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W], -1)


def qrot(q, v): u = q[..., 1:]; c = np.cross(u, v); return v + 2 * (q[..., :1] * c + np.cross(u, c))


def slerp(a, b, x):
    """From the turns a (k, 4) to the turn b by the shares x."""
    b = np.where((a @ b)[:, None] >= 0, b, -np.asarray(b, float)); w = np.arccos(np.clip((a * b).sum(1), -1, 1))[:, None]; x = np.asarray(x)[:, None]; near = w < 1e-4; z = np.where(near, 1, np.sin(w))
    q = np.where(near, a + (b - a) * x, (np.sin((1 - x) * w) * a + np.sin(x * w) * b) / z); return q / np.linalg.norm(q, axis=1, keepdims=True)


def frame(plan, u, r):
    """Where the middle of a unit's axes is at the moments r: robot, then every unit on the way to it."""
    if u == "robot": return np.outer(plan["z0"] + (LIFT - plan["z0"]) * ease(r, *RISE), [0, 0, 1.0])
    m = plan["units"][u]; x = np.clip((r - m["t"]) / m["T"], 0, 1); S = ease(x, .3, 1); return (1 - S)[:, None] * (frame(plan, m["in"], r) + np.outer(m["L"] * go(2 * x) / float(go(.6)), m["dir"])) + S[:, None] * np.array(m["at"]) + (4 * S * (1 - S))[:, None] * np.array(m.get("by", [0, 0, 0]))


def arms(plan, body, r):
    """The arm's swing: from stowed to the pose of the assembly."""
    if body[:3] not in ("arm", "tip"): return None
    e = body[3]; a = math.radians(SWING) * (1 if e == "F" else -1) * ease(r, *OPEN); return np.array([PIV if e == "F" else -PIV, 0, 0]), np.stack([np.cos(a / 2), 0 * a, np.sin(a / 2), 0 * a], 1)


def pose(plan, n, r):
    """-> places (len(r), 3) and turns (len(r), 4) of piece n: a point of the CAD at home goes to place + turn * point; and how straight a cable is (0 .. 1)"""
    r = np.atleast_1d(np.asarray(r, float)); m = plan["pieces"][n]; one = np.tile([1.0, 0, 0, 0], (len(r), 1))
    if "on" in m: p0, q0, _ = pose(plan, m["on"], r); F = 0                                  # stuck on another piece: goes where that goes, comes off along a line of that piece
    else:
        F = frame(plan, m["in"], r); arm = arms(plan, m["body"], r)
        if arm: q0 = arm[1]; p0 = arm[0] - qrot(q0, np.tile(arm[0], (len(r), 1)))
        else: p0, q0 = np.zeros((len(r), 3)), one
    if "t" not in m: return p0 + F, q0, np.zeros(len(r))
    c = np.array(m["mid"]); x = np.clip((r - m["t"]) / m["T"], 0, 1); S, V = ease(x, m["s"], .84), ease(x, m["s"], .8); s = m["L"] * go(m["k"] * x); d = np.tile(m["dir"], (len(r), 1)); d = qrot(q0, d) if "on" in m else d      # middle of the piece: along its line, over into the fall on its place
    h = p0 + qrot(q0, np.tile(c, (len(r), 1))) + F + s[:, None] * d + (np.outer(np.array(m["first"][1]) * ease(x, 0, m["s"] / 2), m["first"][0]) if m.get("first") else 0); f = np.array(m["floor"]) + np.outer(m["H"] * (1 - ease(x, m["s"], 1)) ** 1.0, [0, 0, 1.0])
    p = (1 - S)[:, None] * h + S[:, None] * f + (4 * S * (1 - S))[:, None] * np.array(m.get("by", [0, 0, 0])); q = slerp(q0, np.array(m["q"]), V)
    if m.get("pitch"): w = -2 * np.pi * np.minimum(s, m["thread"]) / m["pitch"] * m["turn"]; ax = np.array(m["axis"]); q = qmul(q, np.concatenate([np.cos(w / 2)[:, None], np.sin(w / 2)[:, None] * ax], 1))
    still = r < m["t"]; q = np.where(still[:, None], q0, q); return p - qrot(q, np.tile(c, (len(r), 1))), q, V


# ------------------------------------------------------------------------------------------------- cables
def chord(line):
    """Direction in which a cable will lie straight, and the flat side of its loop."""
    c = np.asarray(line, float); a = c[-1] - c[0]; m = len(c) // 2; t = c[min(m + 1, len(c) - 1)] - c[m - 1]; a = a if np.linalg.norm(a) > .3 * np.linalg.norm(np.diff(c, axis=0), axis=1).sum() else t; a = a / np.linalg.norm(a)
    n = np.linalg.svd(c - c.mean(0))[2][2]; n = n - (n @ a) * a; n = n if np.linalg.norm(n) > .1 else np.cross(a, [1, 0, 0] if abs(a[0]) < .7 else [0, 1, 0]); return a, n / np.linalg.norm(n)


def bent(line, V, a):
    """The middle line of a cable, straightened by the share V: every bit of it turns towards a, its length stays. The middle of the length stays where it is."""
    c = np.asarray(line, float); e = np.diff(c, axis=0); l = np.linalg.norm(e, axis=1); t = e / l[:, None]; x = np.cross(t, a); s_ = np.linalg.norm(x, axis=1); w = np.arctan2(s_, t @ a) * V; x = x / np.maximum(s_, 1e-9)[:, None]
    t = t * np.cos(w)[:, None] + np.cross(x, t) * np.sin(w)[:, None]; p = np.concatenate([np.zeros((1, 3)), np.cumsum(t * l[:, None], 0)]); return p - middle(p) + middle(c)


def middle(c): l = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]); return np.array([np.interp(l[-1] / 2, l, c[:, i]) for i in range(3)])


def tube(line, r, n=12, ends=True):
    """Round rod along a line -> corners, triangles"""
    c = np.asarray(line, float); t = np.gradient(c, axis=0); t /= np.linalg.norm(t, axis=1, keepdims=True); u = np.cross(t[0], [1, 0, 0] if abs(t[0][0]) < .7 else [0, 1, 0]); u /= np.linalg.norm(u); w = np.arange(n) * 2 * np.pi / n; v = []
    for i in range(len(c)): u = u - (u @ t[i]) * t[i]; u /= np.linalg.norm(u); v.append(c[i] + r * (np.cos(w)[:, None] * u + np.sin(w)[:, None] * np.cross(t[i], u)))
    i, j = np.arange(len(c) - 1)[:, None] * n, np.arange(n)[None]; a, b = (i + j).ravel(), (i + (j + 1) % n).ravel(); f = np.concatenate([np.stack([a, b, b + n], 1), np.stack([a, b + n, a + n], 1)]); m = (len(c) - 1) * n
    if ends: k = np.arange(1, n - 1); f = np.concatenate([f, np.stack([0 * k, k + 1, k], 1), np.stack([m + 0 * k, m + k, m + k + 1], 1)])
    return np.concatenate(v), f


THIN = .00012                                                    # m: so much thinner are pieces when they are held against each other (as SHRINK in cad/sequence.py)
BEND = 12                                                        # steps in which the planner sees a cable straighten


# ------------------------------------------------------------------------------------------------- the plan
AXES = [np.array(a, float) for a in ((0, 1, 0), (0, -1, 0), (1, 0, 0), (-1, 0, 0), (0, 0, 1), (0, 0, -1))]
SLANT = [np.array(a) / np.linalg.norm(a) for a in np.ndindex(3, 3, 3) for a in [np.array(a) - 1.0] if np.abs(a).sum() > 1]      # and between them, for cables
TURN = np.diag([-1.0, -1, 1])                                    # the layout is written in the workshop's axes, the robot stands turned by 180 deg


class Build:
    def __init__(self):
        import fcl
        import robot_layout as RL
        self.fcl = fcl; self.G, self.J = RL.load(); self.L = json.load(open(os.path.join(FS.ROBOT, "robot_layout.json"))); self.Q = json.load(open(os.environ.get("SEQ", os.path.join(FS.ROBOT, "sequence.json"))))["units"]; P = self.J["parts"]
        self.piece = {p.split("#")[0] if "#" not in p else p: n for n, x in self.L["pieces"].items() for p in x["parts"]}; self.cells = {}
        for p in self.piece: "#" in p and self.cells.setdefault(p.split("#")[0], []).append(self.piece[p])
        self.tri = {n: np.concatenate([self.G[n][p] for p in x["parts"]]) for n, x in self.L["pieces"].items()}; self.body = {n: P[x["parts"][0].split("#")[0]][1] for n, x in self.L["pieces"].items()}; self.kind = {n: P[x["parts"][0].split("#")[0]][3] for n, x in self.L["pieces"].items()}
        self.mid = {n: (t.min((0, 1)) + t.max((0, 1))) / 2 for n, t in self.tri.items()}; self.rad = {n: float(np.linalg.norm(t.reshape(-1, 3) - self.mid[n], axis=1).max()) for n, t in self.tri.items()}; self.bvh, self.hulls, self.list = {}, {}, {}; self.wire = {n: (np.array(self.J["cables"][n][0])[::2], self.J["cables"][n][1] / 2, chord(self.J["cables"][n][0])) for n, x in self.L["pieces"].items() if "R" not in x}
        for n, (c, r, _) in self.wire.items(): self.mid[n] = middle(c); self.rad[n] = float(np.linalg.norm(np.diff(c, axis=0), axis=1).sum()) / 2 + r
        C = {n for n, p in P.items() if p[3] == "consumable"}; self.soft = {frozenset((self.piece[a], self.piece[b])) for a, b, *_ in self.J["links"] if (a in C or b in C) and a in self.piece and b in self.piece}      # a cable and what the CAD says holds it (snap clip, terminal, plug, slit grommet)
        self.plan = dict(z0=-float(min(t[..., 2].min() for t in self.tri.values())), units={}, pieces={n: dict({"in": "robot"}, body=self.body[n], mid=self.mid[n].round(6).tolist()) for n in self.tri})

    def model(self, n, v=0):
        """Its mesh; of a cable the one that is straightened by v of BEND steps."""
        if (n, v) not in self.bvh: self.bvh[n, v] = self.mesh(self.thin(n)) if n not in self.wire else self.mesh((lambda p, f: p[f])(*tube(bent(self.wire[n][0], v / BEND, self.wire[n][2][0]), self.wire[n][1] - THIN)))
        return self.bvh[n, v]

    def mesh(self, t): m = self.fcl.BVHModel(); m.beginModel(len(t), 3 * len(t)); m.addSubModel(t.reshape(-1, 3), np.arange(3 * len(t)).reshape(-1, 3)); m.endModel(); return m

    def hull(self, n):
        """Corners of the convex hull."""
        if n not in self.hulls:
            from scipy.spatial import ConvexHull
            v = np.unique(self.tri[n].reshape(-1, 3).round(5), axis=0); self.hulls[n] = v[ConvexHull(v).vertices]
        return self.hulls[n]

    def of(self, names):
        """Pieces that contain these parts, in this order, each once."""
        return list(dict.fromkeys(q for p in names for q in (self.cells.get(p) or [self.piece[p]] if p in self.piece or p in self.cells else [])))

    def axis(self, n):
        """A screw's line: its longest side, from the tip to the head (the end with more metal)."""
        v = self.tri[n].reshape(-1, 3); v = np.unique(v.round(6), axis=0); c = v.mean(0); w, E = np.linalg.eigh(np.cov((v - (v.min(0) + v.max(0)) / 2).T)); return E

    def items(self, u): return self.list[u] if u in self.list else self.listed(u)

    def listed(self, u):
        """What leaves unit u, the last one first: (name, move), as sequence.py has it"""
        o, seen = [], set()
        for m in self.Q[u][::-1]:
            if self.Q.get(m["what"]): o.append((m["what"], m)); seen |= set(self.of(m["parts"])); continue
            j = m["what"]; m = m if "parts" in m else dict(m, parts=[j + x for x in ("", "_washer", "_nut", "_nwasher")]); main = self.of([m["what"]]); rest = [q for q in self.of(m["parts"]) if q not in main]; new = [q for q in main + rest if q not in seen]; seen |= set(new); o += [(q, dict(m, rider=q in rest)) for q in new]
        return o

    def thin(self, n, by=None):
        """A piece shrunk by this much, so that lying against something does not count as going through it."""
        by = THIN if by is None else by; t = self.tri[n]; u, i = np.unique(t.reshape(-1, 3).round(6), axis=0, return_inverse=True); i = i.reshape(-1, 3); c = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]); c /= np.maximum(np.linalg.norm(c, axis=1), 1e-15)[:, None]
        A, b = np.zeros((len(u), 3, 3)), np.zeros((len(u), 3)); f = np.unique(np.concatenate([np.concatenate([i[:, [k]], c.round(2)], 1) for k in range(3)]), axis=0); k = f[:, 0].astype(int); np.add.at(A, k, f[:, 1:, None] * f[:, None, 1:]); np.add.at(b, k, -by * f[:, 1:]); return (u + np.linalg.solve(A + .02 * np.eye(3), b[..., None])[..., 0])[i]

    def blockers(self, n, d, among, step=.003):
        """Pieces that n meets when it leaves along d. What it is pressed or screwed into counts only when it meets it again after it came free."""
        f = self.fcl; a = f.CollisionObject(self.mesh(self.thin(n)), f.Transform()); v = self.tri[n].reshape(-1, 3); lo, hi = v.min(0), v.max(0); out = set(); rq = f.CollisionRequest()
        for m in among:
            if m == n or frozenset((m, n)) in self.soft: continue
            l, h = self.box[m]; near = lo < h + .001; far = hi > l - .001; k = np.arange(0, .7, step); ok = np.ones(len(k), bool)
            for x in range(3): ok &= (lo[x] + k * d[x] < h[x]) & (hi[x] + k * d[x] > l[x])
            if not ok.any(): continue
            o = self.still.setdefault(m, f.CollisionObject(self.model(m), f.Transform())); held = None
            for q in k[ok]:
                a.setTransform(f.Transform(np.eye(3), q * d)); hit = f.collide(a, o, rq, f.CollisionResult()) > 0; held = hit if held is None and q == 0 else held
                if hit and not held: out.add(m); break
                if held and not hit: held = False
        return out

    def extras(self):
        """As order(), read from order.json when that is of the same CAD."""
        f = os.path.join(FS.ROBOT, "order.json"); key = hashlib.sha256(json.dumps([self.Q, self.J["links"], sorted(self.tri), 3]).encode()).hexdigest()
        if os.path.exists(f) and (d := json.load(open(f)))["of"] == key: self.list, self.riders = {u: [tuple(x) for x in L] for u, L in d["list"].items()}, d["riders"]; return [tuple(x) for x in d["bad"]]
        bad = self.order(); json.dump({"of": key, "list": self.list, "riders": self.riders, "bad": bad}, open(f, "w")); return bad

    def order(self):
        """Puts what sequence.py does not list into the order: each leaves as soon as one of its lines is free. -> pairs of a listed piece and an extra in its way that nothing solves"""
        self.box = {n: (t.min((0, 1)), t.max((0, 1))) for n, t in self.tri.items()}; self.still = {}; U = [u for u in self.Q if self.Q[u] and u != "robot"] + ["robot"]; inside = {}
        for u in U: inside[u] = {q for n, m in self.listed(u) for q in (inside[n] if self.Q.get(n) else [n])}
        have = set().union(*inside.values()); C = self.J["cables"]; lone = [n for n in self.tri if n not in have]; new = [n for n in lone if n in C or n.startswith("tail_")]; self.riders = {}; near = {}
        for a, b, *_ in self.J["links"]: near.setdefault(a, set()).add(b); near.setdefault(b, set()).add(a)
        for n, j in self.J["joints"].items(): near[n] = set(j["members"])
        for n in sorted(set(lone) - set(new)):                   # pads, labels, tapes, seals: stuck on a part before it is mounted; on the one from which they come off along a line
            H = [self.piece[x] for x in near.get(n, ()) if self.piece.get(x) in have] + self.touching(n, 9); h, d = next(((h, D) for h in H if h in have and (D := [d for d in AXES if not self.blockers(n, d, [h])])), (next(h for h in H if h in have), AXES[4:5])); self.riders[n] = [h, [x.tolist() for x in d]]
        home, left = {}, list(new)
        while left:                                              # the smallest unit that holds everything an extra is fixed to
            found = []
            for n in left:
                H = {self.piece[x] for x in near.get(re.sub("_(washer|nut|nwasher)$", "", n), ()) if x in self.piece} - {n}; H = H or set(self.touching(n)); K = {h for h in H if h in have or h in home}
                if K and (len(K) == len(H) or not found and n == left[-1]): home[n] = next(u for u in sorted(U, key=lambda u: len(inside[u])) if all(h in inside[u] for h in K)); found.append(n); break
            if not found: home[left[0]] = "robot"; found = left[:1]
            for n in found: left.remove(n); [inside[u].add(n) for u in U if home[n] == u or inside[home[n]] < inside[u] or home[n] in {q for q, _ in self.listed(u)}]
        for _ in range(4):
            bad = self.sorted_in(U, new, home, inside); move = {e: n for n, e in bad if self.Q.get(n) and e in home and home[e] != n and n not in (tried := vars(self).setdefault("tried", {}).setdefault(e, []))}
            if not move: break
            for e, n in move.items(): self.tried[e].append(n); home[e] = n; inside[n].add(e)
        return bad

    def sorted_in(self, U, new, home, inside):
        """The order in every unit, with the pieces `new` in the units home[..] -> what is in the way of what"""
        bad = []
        for u in U:
            E = {n for n in new if home[n] == u}; R = set(inside[u]); L = self.listed(u); o = []; ways = {}
            for n in E:
                j = self.J["joints"].get(re.sub("_(washer|nut|nwasher)$", "", n)); D = [-np.array(j["n"], float)] if j else AXES + ([] if self.kind[n] == "fastener" else [np.array([math.copysign(.0, 1), math.copysign(1, self.mid[n][1]), 0])])
                ways[n] = [(d, self.blockers(n, d, R)) for d in D] if j else sorted(((d, self.blockers(n, d, R)) for d in AXES + SLANT), key=lambda x: (len(x[1]), -abs(x[0][1])))

            def clear():
                again = True
                while again:
                    again = False
                    for n in sorted(E):
                        d = next((d for d, b in ways[n] if not b & R), None)
                        if d is not None: E.discard(n); R.discard(n); o.append((n, dict(what=n, how="screw" if self.kind[n] == "fastener" and n in self.J["joints"] else "slide", dir=d.tolist(), extra=True))); again = True
            for n, m in L:
                clear(); G = inside[n] if self.Q.get(n) else {n}; d = np.array(m["dir"], float); d /= np.linalg.norm(d); stay = {e for e in E if e not in G}; hit = set()
                for g in G:
                    if stay and not m.get("first"): hit |= self.blockers(g, d, [e for e in stay if self.meet(g, d, e)])
                bad += [(n, e) for e in hit]; o.append((n, m)); R -= G
            clear(); o += [(n, dict(what=n, how="slide", dir=[0, math.copysign(1, self.mid[n][1]), 0], extra=True, stuck=True)) for n in sorted(E)]; bad += [("nothing frees", n) for n in E]; self.list[u] = o
        return bad

    def meet(self, n, d, m):
        """Do the boxes meet anywhere along d?"""
        (a, b), (c, e) = self.box[n], self.box[m]; k = np.arange(0, .7, .01)[:, None] * d; return bool(((a + k < e + .01) & (b + k > c - .01)).all(1).any())

    def touching(self, n, k=1):
        """The k pieces it lies closest to."""
        a, b = self.box[n]; M = [m for m in self.tri if m != n and (self.box[m][0] < b + .004).all() and (self.box[m][1] > a - .004).all()]; f = self.fcl; o = [(f.distance(f.CollisionObject(self.model(n), f.Transform()), f.CollisionObject(self.model(m), f.Transform()), f.DistanceRequest(), f.DistanceResult()), m) for m in M]; return [m for _, m in sorted(o)[:k]]


class World:
    """Where every piece is at every moment (steps of DT), and whether a new way is free."""
    def __init__(self, B, T=14.0):
        self.B, self.r = B, np.arange(0, T, DT); self.N = list(B.tri); self.i = {n: k for k, n in enumerate(self.N)}; K = len(self.r); self.p, self.q, self.c = np.zeros((len(self.N), K, 3), np.float32), np.zeros((len(self.N), K, 4), np.float32), np.zeros((len(self.N), K, 3), np.float32); self.v = np.zeros((len(self.N), K), np.int8)
        self.rad = np.array([B.rad[n] for n in self.N]); self.obj = {}; self.calls = 0
        self.lo, self.hi = (np.array([B.tri[n].min((0, 1)) if n not in B.wire else B.mid[n] - B.rad[n] for n in self.N]), np.array([B.tri[n].max((0, 1)) if n not in B.wire else B.mid[n] + B.rad[n] for n in self.N]))
        for n in self.N: self.put(n)

    def way(self, n): p, q, v = pose(self.B.plan, n, self.r); return p, q, np.round(v * BEND).astype(int) * (n in self.B.wire)

    def put(self, n): p, q, v = self.way(n); i = self.i[n]; self.p[i], self.q[i], self.v[i], self.c[i] = p, q, v, p + qrot(q, np.tile(self.B.mid[n], (len(p), 1)))

    def object(self, n, v=0):
        if (n, v) not in self.obj: self.obj[n, v] = self.B.fcl.CollisionObject(self.B.model(n, v), self.B.fcl.Transform())
        return self.obj[n, v]

    def hits(self, model, box, c, rad, p, q, ks, free, soft=()):
        """First (moment, other piece) where a body on the way (p, q; middle c, radius rad, box at home) meets another one at the steps ks. free (pieces, steps): these have their proof
        elsewhere. soft: pieces that hold it: they may touch until they have come apart once."""
        f = self.B.fcl; rq, con = f.CollisionRequest(), np.array([1, -1, -1, -1.0]); me = f.CollisionObject(model, f.Transform()); D = self.c[:, ks] - c[ks][None]; J, K = np.nonzero((np.einsum("nki,nki->nk", D, D) < (self.rad[:, None] + rad) ** 2) & ~free)
        if not len(J): return None
        k = ks[K]; Q, P = self.q[J, k].astype(float), self.p[J, k].astype(float); x = qrot(Q * con, c[k] - P); keep = np.linalg.norm(np.maximum(0, np.maximum(self.lo[J] - x, x - self.hi[J])), axis=1) < rad; y = qrot(q[k] * con, self.c[J, k] - p[k])
        keep &= np.linalg.norm(np.maximum(0, np.maximum(box[0] - y, y - box[1])), axis=1) < self.rad[J]; J, K, k, Q, P = J[keep], K[keep], k[keep], Q[keep], P[keep]; T, R = qrot(Q * con, p[k] - P), qmul(Q * con, q[k]); held = {self.i[n]: True for n in soft}      # the mover seen from the other piece
        for i in np.lexsort((K, np.where(K % 8 == 0, 0, np.where(K % 2 == 0, 1, 2)) * ~np.isin(J, list(held)))):
            j = J[i]; self.calls += 1; me.setTransform(f.Transform(R[i], T[i])); hit = f.collide(me, self.object(self.N[j], self.v[j, k[i]]), rq, f.CollisionResult()) > 0
            if held.get(j): held[j] = hit
            elif hit: return float(self.r[k[i]]), self.N[j]
        return None


DELAY = (0, .02, .045, .08, .12, .17, .23, .3, .4, .52, .68, .88, 1.1, 1.4, 1.8, 2.3)      # s: how much later a piece tries again
TRY = 140                                                        # ways that are tried for one piece


ROUND = ("out", "line", "down", "left", "right", "up", "leftup", "rightup")


def lying(w, x):
    """Turn and place of a cable that lies straight on the floor."""
    a, n = w[2]; e = np.array([*x["along"], 0.0]); z = np.array([0, 0, 1.0]); R = np.stack([e, np.cross(z, e), z], 1) @ np.stack([a, np.cross(n, a), n]); R = TURN @ R; return R, TURN @ [*x["mid"], w[1]] - R @ middle(w[0])


def schedule(B, free=False):
    """Fills B.plan, from the finished robot to the last part on the floor. free: without looking for collisions."""
    import time
    plan, P, U = B.plan, B.plan["pieces"], B.plan["units"]; pit = lambda d: PITCH[min(PITCH, key=lambda k: abs(k - d))] / 1e3; inside = {}; now = time.time(); stuckon = {}
    for q, (h, _) in B.riders.items(): stuckon.setdefault(h, []).append(q); P[q]["on"] = h; B.soft.add(frozenset((q, h)))

    def members(u):
        if u not in inside: inside[u] = [q for n, m in B.items(u) for q in (members(n) if B.Q.get(n) else [n] + stuckon.get(n, []))]
        return inside[u]
    todo = [[.5, "robot", B.items("robot"), 0]]; listed = set(members("robot")); extra = [n for n in P if n not in listed]; print(f"{len(listed)} pieces in the sequence, {len(extra)} extra: " + " ".join(extra[:60]), flush=True)
    F = {n: (TURN @ np.array(x["R"]), TURN @ np.array(x["p"])) if "R" in x else lying(B.wire[n], x) for n, x in B.L["pieces"].items()}; W = None if free else World(B); stuck, late, seat, lines, flat = [], 0.0, {}, {}, {}

    def out(q, t=None):
        """Corners of a piece in the pose of the assembly: arms swung out."""
        t = B.tri[q] if t is None else t; a = arms(plan, B.body[q], np.array([99.0])); return t if a is None else (a[0] + qrot(np.tile(a[1], (t.size // 3, 1)), t.reshape(-1, 3) - a[0])).reshape(t.shape)

    def beside(v, T, d): E = np.linalg.svd(d[None])[2][1:]; a, b = T.reshape(-1, 3) @ E.T, v @ E.T; return bool(((b.min(0) < a.max(0) + .015) & (b.max(0) > a.min(0) - .015)).all())

    def past(n, h, d):
        """How far n goes along d (in the robot's axes) until it is beyond h."""
        v, w = (B.hull(q) if q not in B.wire else B.wire[q][0] for q in (n, h)); return max(float(np.ptp(v @ d)), float((w @ d).max() - (v @ d).min()) if beside(w, v, d) else 0)

    def leaves(m): return P[P[m]["on"]].get("t", 1e9) if "on" in P[m] else P[m].get("t", 1e9)      # when it leaves its unit

    def fly(n, u, m, t, c=0):
        """One piece out of unit u from moment t on; c: which way round (0: the straight one)."""
        p = P[n]; R, f = F[n]; d = np.array(m["dir"], float); d /= np.linalg.norm(d); screw = B.kind[n] == "fastener"; k, h, push = (2.0, 1.0, 0) if c == 0 else (2.0 + .5 * (c % 3), (1.0, 1.4, 1.9)[c % 3], .5 + .22 * ((c - 1) // len(ROUND)))
        p.update({"in": u}, t=round(t, 4), s=.3, k=k, dir=d.round(5).tolist(), q=quat(R).round(7).tolist(), floor=(R @ B.mid[n] + f).round(6).tolist()); L = (past(n, p["on"], d) if "on" in p else run(n, u, d, t)) + (.012 if screw else .02); p["L"] = round(L / float(go(k * .3)), 4)
        base = pose(plan, p["on"], t) if "on" in p else None; at = B.mid[n] + d * L + frame(plan, u, np.array([t]))[0] if base is None else (base[0] + qrot(base[1], (B.mid[n] + d * L)[None]))[0]; v = np.array(p["floor"]) - at; far = float(np.linalg.norm(v)); p["T"] = round(.62 + .3 * far + L / 1.6, 3); p["H"] = round(min(.6, h * (.18 + .25 * far)), 3); p["by"] = [0, 0, 0]
        if "on" in p: p["L"] = round((L + .04 * c) / float(go(k * .3)), 4)
        if c:                                                    # round what stands in the straight way: off the middle of its unit, or to one side, or over it, or under it
            mid = frame(plan, u, np.array([t]))[0]; x = at + v * np.clip((mid - at) @ v / max(v @ v, 1e-9), .2, .8); out = x - mid; out = out / np.linalg.norm(out) if np.linalg.norm(out) > .02 else d; side = np.cross(v, [0, 0, 1.0]); side /= max(np.linalg.norm(side), 1e-9)
            w = dict(out=out, line=d if base is None else qrot(base[1], d[None])[0], left=side, right=-side, up=np.array([0, 0, 1.0]), down=np.array([0, 0, -1.0]), leftup=(side + [0, 0, 1]) / 1.4, rightup=([0, 0, 1] - side) / 1.4)[ROUND[(c - 1) % len(ROUND)]] * push * min(1, .25 + .4 * far); p["by"] = w.round(4).tolist()
        if m.get("first"): p["first"] = [m["first"][0], m["first"][1] / 1e3]
        if m["how"] == "screw":
            j = B.J["joints"].get(n.removesuffix("_nut"), {}); p.update(axis=d.tolist(), turn=1, thread=round(min(float(np.ptp(B.tri[n].reshape(-1, 3) @ d)), 2 * j.get("d", 4) / 1e3), 4), pitch=pit(j.get("d", 4))); p["thread"] = round(max(1, round(p["thread"] / p["pitch"])) * p["pitch"], 6)

    def run(n, u, d, t):
        """How far a piece goes along its line before it may turn off: past everything that still stands beside the line in its unit."""
        if n not in lines:
            v = B.tri[n].reshape(-1, 3); E = np.linalg.svd(d[None])[2][1:]; a, b = (v @ E.T).min(0), (v @ E.T).max(0); own = float(np.ptp(v @ d)); low = float((v @ d).min()); lines.clear(); o = [own]
            for q in members(u):
                if q == n or leaves(q) < 1e8: continue
                if q not in flat: w = B.hull(q) if q not in B.wire else B.wire[q][0]; flat[q] = w
                w = flat[q]; g = w @ E.T; ok = ((g.min(0) < b + .015) & (g.max(0) > a - .015)).all()
                if ok: o.append(min(float((w @ d).max()) - low, .75))
            lines[n] = max(o)
        return lines[n]

    def clash(n, group=None):
        """First thing in the way of piece n (or of a unit with these members)."""
        if group: x = U[n]; T = np.concatenate([out(q) for q in group]); box = T.min((0, 1)), T.max((0, 1)); mid = (box[0] + box[1]) / 2; p = frame(plan, n, W.r); q = np.tile([1.0, 0, 0, 0], (len(p), 1)); rad = float(np.linalg.norm(T.reshape(-1, 3) - mid, axis=1).max()); s = .3
        else: x = P[n]; p, q, v = W.way(n); mid, box, rad, s = B.mid[n], (W.lo[W.i[n]], W.hi[W.i[n]]), B.rad[n], x["s"]
        if n not in seat:                                        # who is in the same unit still, and until when: pairs on the line that sequence.py proved
            own = {W.i[g] for g in group} if group else {W.i[g] for g in [n] + stuckon.get(n, [])}; home = P[n]["in"] if not group else x["in"]; seat.clear(); begin = np.array([-1e9 if not (P[m]["in"] == home or up(P[m]["in"], home)) else min([leaves(m)] + [U[w]["t"] for w in line_of(P[m]["in"], home)]) for m in W.N]); seat[n] = begin, np.isin(np.arange(len(W.N)), list(own)), thick(n, group)
        for g in () if group else stuckon.get(n, []):            # what is stuck on it comes along
            if bad := ride(g, x["t"], x["T"], s): return bad
        begin, own, model = seat[n]; c = p + qrot(q, np.tile(mid, (len(p), 1))); k0, k1 = int(x["t"] / DT), int((x["t"] + x["T"]) / DT) + 2; ks = np.arange(k0, min(k1, len(W.r))); line = x["t"] + s * x["T"]; r = W.r[ks]; free = own[:, None] | (r[None] <= line) & (r[None] <= begin[:, None])
        if not group and n not in B.wire:
            h = B.hull(n); z = p[ks[::3], 2] + np.einsum("ki,hi->kh", 2 * np.stack([q[ks[::3], 1] * q[ks[::3], 3] - q[ks[::3], 0] * q[ks[::3], 2], q[ks[::3], 2] * q[ks[::3], 3] + q[ks[::3], 0] * q[ks[::3], 1], .5 - q[ks[::3], 1] ** 2 - q[ks[::3], 2] ** 2], 1), h).min(1)
            if z.min() < -2e-4: return 0, f"floor {1e3 * z.min():.0f} mm"
        if "on" in P.get(n, {}): free = own[:, None] | np.zeros((1, len(ks)), bool); return W.hits(model, box, c, rad, p, q, ks, free, [x["on"]])
        if group or n not in B.wire: return W.hits(model, box, c, rad, p, q, ks, free)
        S = [m for w in B.soft if n in w for m in w if m != n]; return next((b for u in np.unique(v[ks]) if (b := W.hits(B.model(n, u), box, c, rad, p, q, ks[v[ks] == u], free[:, v[ks] == u], S))), None)

    def ride(g, t, T, s):
        p, q, v = W.way(g); c = p + qrot(q, np.tile(B.mid[g], (len(p), 1))); ks = np.arange(int(t / DT), min(int((t + T) / DT) + 2, len(W.r))); begin, own, _ = next(iter(seat.values())); r = W.r[ks]; free = own[:, None] | (r[None] <= t + s * T) & (r[None] <= begin[:, None]); return W.hits(B.model(g), (W.lo[W.i[g]], W.hi[W.i[g]]), c, B.rad[g], p, q, ks, free)

    def thick(n, group): return B.mesh(np.concatenate([out(q, B.thin(q) if q not in B.wire else None) for q in group])) if group else B.model(n)

    def line_of(a, b):
        """Units on the way from a up to (not with) b."""
        o = []
        while a != b and a != "robot": o.append(a); a = U[a]["in"] if a in U else "robot"
        return o

    def up(a, b):
        while a != "robot" and a != b: a = U[a]["in"] if a in U else "robot"
        return a == b
    def free_way(g, u, h):
        """Takes a pad or label off its host, on the way or on the floor."""
        best = None
        for w in (.45, .55, .65, .75, .85, 1.0, 1.1, 1.3, 1.6, 2.0):
            for d in B.riders[g][1]:
                for c in (0, 1, 3, 4, 5, 6):
                    fly(g, u, dict(how="slide", dir=d), h["t"] + w * h["T"], c); seat.clear(); bad = None if free else clash(g); best = best or (dict(P[g]), bad)
                    if not bad: W and W.put(g); return
        P[g].clear(); P[g].update(best[0]); stuck.append((g, best[1])); W and W.put(g)
        if os.environ.get("TALK"): print(f"    {g} on {P[g]['on']}: NOT FREE, first in the way {best[1]}", flush=True)
    end, done = 0, 0
    while todo:
        i = min(range(len(todo)), key=lambda j: todo[j][0]); t, u, L, k = todo[i]
        if k == len(L): todo.pop(i); continue
        n, m = L[k]; todo[i][3] += 1; done += 1
        if B.Q.get(n):
            M = members(n); at = np.mean([F[q][0] @ B.mid[q] + F[q][1] for q in M if F[q]], 0); d = np.array(m["dir"], float); d /= np.linalg.norm(d); T = np.concatenate([out(q) for q in M]); at = np.array([at[0], at[1], 0]) - (T.min((0, 1)) + T.max((0, 1))) / 2 * [1, 1, 0] + [0, 0, .32 - T[..., 2].min()]
            best, i_, c, mid = None, 0, 0, (T.min((0, 1)) + T.max((0, 1))) / 2; seat.clear(); lines.clear()
            for q in M: P[q]["in"] = n
            L_ = max([float(np.ptp(T.reshape(-1, 3) @ d))] + [min(.9, float((B.hull(q) @ d).max() - (T.reshape(-1, 3) @ d).min())) for q in members(u) if q not in M and leaves(q) > 1e8 and P[q]["in"] == u and q not in B.wire and beside(B.hull(q), T, d)]) + .03
            for go_ in range(1 if free else TRY):
                w = DELAY[i_]; h = .15 * (c % 3); x = U[n] = dict({"in": u}, t=round(t + w, 4), T=round(.8 + L_ / 2.5 + .1 * (c > 0), 3), dir=d.round(5).tolist(), L=round(L_, 4), at=(at + [0, 0, h]).round(4).tolist())
                if c: o = np.cross(d, [0, 0, 1.0]); o = o / np.linalg.norm(o) if np.linalg.norm(o) > .1 else np.array([1.0, 0, 0]); x["by"] = (dict(out=d, line=d, down=np.array([0, 0, -1.0]), left=o, right=-o, up=np.array([0, 0, 1.0]), leftup=(o + d) / 1.4, rightup=(d - o) / 1.4)[ROUND[(c - 1) % len(ROUND)]] * (.35 + .25 * ((c - 1) // len(ROUND)))).round(4).tolist()
                bad = None if free else clash(n, M); best = best or (dict(U[n]), bad)
                if not bad: break
                y = P.get(bad[1]); moving = y and leaves(bad[1]) - .05 < bad[0] < leaves(bad[1]) + y.get("T", 1) or y and y["in"] != u and y["in"] != "robot"; c = c + 1 if not moving and c < 2 * len(ROUND) else 0; i_ += (1 if moving else 3) * (c == 0)
                if i_ >= len(DELAY): break
            if bad: U[n] = best[0]; stuck.append((n, best[1])); w = 0
            if os.environ.get("TALK"): print(f"  UNIT {n} of {u}: {'NOT FREE' if bad else 'free'} at r = {U[n]['t']:.2f}, asked {t:.2f}, try {go_ + 1}, first in the way {best[1]}, last {bad}", flush=True)
            if W: [W.put(q) for q in M]
            t = U[n]["t"]; todo.append([t + .4, n, B.items(n), 0]); todo[i][0] = t + .05; late = max(late, w); continue
        if not F[n]: continue
        best, i_, c = None, 0, 0; seat.clear(); lines.clear()
        for go_ in range(1 if free else TRY):
            w = DELAY[i_]; fly(n, u, m, t + w, c); bad = None if free else clash(n); best = best or (dict(P[n]), bad)
            if not bad: break
            other = P.get(bad[1]); moving = other and "t" in other and other["t"] - .05 < bad[0] < other["t"] + other["T"]      # something on its way: wait; something that stands: go round it
            c = c + 1 if not moving and c < 2 * len(ROUND) else 0; i_ += (1 if moving else 3) * (c == 0)
            if i_ >= len(DELAY): break
        if bad: P[n].clear(); P[n].update(best[0]); stuck.append((n, best[1])); w = 0
        if os.environ.get("TALK"): print(f"    {n} of {u}: {'NOT FREE' if bad else 'free'} at r = {P[n]['t']:.2f}, asked {t:.2f}, try {go_ + 1}, first in the way {best[1]}, last {bad}", flush=True)
        if W: [W.put(q) for q in [n] + stuckon.get(n, [])]
        p = P[n]; end = max(end, p["t"] + p["T"])
        for g in stuckon.get(n, []): free_way(g, u, p)
        end = max([end] + [P[g]["t"] + P[g]["T"] for g in stuckon.get(n, [])]); todo[i][0] = t + (.006 if m["how"] == "screw" else .02) + min(w, .1); late = max(late, w)
        if done % 50 == 0: print(f"  {done} moves, r = {t:.2f} s, {len(stuck)} not free, {time.time() - now:.0f} s", flush=True)
    plan["end"] = round(end, 3); print(f"{len(stuck)} not free: " + "; ".join(f"{n} meets {o} at {r:.2f} s" for n, (r, o) in stuck[:40])); return plan


# ------------------------------------------------------------------------------------------------- the proof
def check(B, plan, step=.0015, share=(0, 1)):
    """Every pair of pieces from the closed robot to the floor, looked at whenever one has moved by at most `step` against the other. Pieces are thinner by THIN all round, so that lying against
    something is no fault. Two that hold each other in the finished robot (thread, press fit, clip, a cable and its holder) may do so until they have come apart once.
    share (i, n): this program does every n-th piece. -> faults [(r, piece, piece)], number of pairs, number of looks"""
    B.plan = plan; r = np.arange(0, plan["end"] + DT, DT); N = list(B.tri); f = B.fcl; rq = f.CollisionRequest(); X = {n: pose(plan, n, r) for n in N}; C = np.array([X[n][0] + qrot(X[n][1], np.tile(B.mid[n], (len(r), 1))) for n in N]); rad = np.array([B.rad[n] for n in N]); bad, pairs, looks = [], 0, 0
    con = lambda q: q * [1, -1, -1, -1]

    def rel(a, b, p, q, P, Q): return qrot(con(Q), p - P), qmul(con(Q), q)                    # piece a seen from piece b
    for i in range(share[0], len(N), share[1]):
        n = N[i]; near = np.linalg.norm(C[i + 1:] - C[i][None], axis=2) < (rad[i + 1:, None] + rad[i] + 2 * step); p, q, v = X[n]
        for j in np.flatnonzero(near.any(1)) + i + 1:
            m = N[j]; P, Q, V = X[m]; a, b = rel(n, m, p, q, P, Q); c = a + qrot(b, np.tile(B.mid[n], (len(r), 1))); d = np.zeros(len(r)); turned = 2 * np.arccos(np.clip(np.abs((b[1:] * b[:-1]).sum(1)), 0, 1)); d[1:] = np.linalg.norm(np.diff(c, axis=0), axis=1) + turned * rad[i]
            for w, x in ((n, v), (m, V)): d[1:] += np.abs(np.diff(x)) * B.rad[w] * 1.6 * (w in B.wire)
            d[d < 1e-7] = 0; first = np.argmax(d > 0) if (d > 0).any() else None
            if first is None: continue
            ks = [k for k in np.flatnonzero(near[j - i - 1]) if d[k] > 0]; pairs += 1; hold = None; A, Z = {}, {}
            for k in ks:
                u = max(1, math.ceil(d[k] / step)); t = r[k - 1] + DT * np.arange(1, u + 1) / u
                pa, qa, va = pose(plan, n, t); pb, qb, vb = pose(plan, m, t); aa, bb = rel(n, m, pa, qa, pb, qb)
                if hold is None: hold = f.collide(f.CollisionObject(B.model(n), f.Transform()), f.CollisionObject(B.model(m), f.Transform()), rq, f.CollisionResult()) > 0 or frozenset((n, m)) in B.soft
                hit = False
                for y in range(u):
                    e, g = (int(round(va[y] * BEND)) if n in B.wire else 0), (int(round(vb[y] * BEND)) if m in B.wire else 0); looks += 1
                    if e not in A: A[e] = f.CollisionObject(B.model(n, e), f.Transform())
                    if g not in Z: Z[g] = f.CollisionObject(B.model(m, g), f.Transform())
                    A[e].setTransform(f.Transform(bb[y], aa[y])); hit = f.collide(A[e], Z[g], rq, f.CollisionResult()) > 0
                    if not hit: hold = False
                    elif not hold: bad.append((round(float(t[y]), 4), n, m)); break
                if hit and not hold: break
    return bad, pairs, looks


def prove(step, cores):
    from multiprocessing import get_context
    global WORK
    B = Build(); plan = json.load(open(os.path.join(FS.ROBOT, OUT))); [B.model(n) for n in B.tri]; low = min(float((pose(plan, n, t)[0][0] + qrot(np.tile(pose(plan, n, t)[1][0], (len(B.hull(n)), 1)), B.hull(n)))[:, 2].min()) for n in B.tri if n not in B.wire for t in np.arange(0, plan["end"], .1)); WORK = (B, plan, step, 4 * cores)
    with get_context("fork").Pool(cores) as pool: o = pool.map(job, range(4 * cores), 1)
    bad = sorted(b for x in o for b in x[0]); print(f"{len(bad)} faults in {sum(x[1] for x in o)} pairs, {sum(x[2] for x in o)} looks, relative steps of at most {1e3 * step} mm; lowest point {1e3 * low:.2f} mm above the floor")
    for t, a, b in bad[:60]: print(f"  {t:.3f} s: {a} / {b}")
    json.dump(bad, open(os.path.join(FS.ROBOT, "build_faults.json"), "w")); return not bad and low > -5e-4


def job(i): B, plan, step, n = WORK; return check(B, plan, step, (i, n))


if __name__ == "__main__":
    if "check" in sys.argv: a = sys.argv[sys.argv.index("check") + 1:]; sys.exit(0 if prove(float(a[0]) / 1e3 if a else .0015, int(a[1]) if len(a) > 1 else 1) else 1)
    import time
    t = time.time(); B = Build(); bad = B.extras(); print(f"{len(bad)} in the way, {time.time() - t:.0f} s: " + "; ".join(f"{a} / {b}" for a, b in bad)); plan = schedule(B, "free" in sys.argv); json.dump(plan, open(os.path.join(FS.ROBOT, OUT), "w"), indent=0); print(f"{plan['end']:.2f} s, {len(plan['units'])} units")
