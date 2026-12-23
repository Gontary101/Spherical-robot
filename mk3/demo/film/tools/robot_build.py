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


def ease(x, a=0.0, b=1.0): x = np.clip((np.asarray(x, float) - a) / (b - a), 0, 1); return x * x * x * (10 + x * (6 * x - 15))


def go(x): """Starts softly, then runs."""; x = np.clip(x, 0, None); return np.where(x < .5, x * x, x - .25)


def quat(R):
    """Rotation matrix -> (w, x, y, z)"""
    K = np.array([[R[0][0] - R[1][1] - R[2][2], 0, 0, 0], [R[0][1] + R[1][0], R[1][1] - R[0][0] - R[2][2], 0, 0], [R[0][2] + R[2][0], R[1][2] + R[2][1], R[2][2] - R[0][0] - R[1][1], 0], [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1], R[0][0] + R[1][1] + R[2][2]]]) / 3
    q = np.linalg.eigh(K)[1][:, 3]; return q[[3, 0, 1, 2]] * (1 if q[3] >= 0 else -1)


def qmul(a, b): (w, x, y, z), (W, X, Y, Z) = np.moveaxis(a, -1, 0), np.moveaxis(b, -1, 0); return np.stack([w * W - x * X - y * Y - z * Z, w * X + x * W + y * Z - z * Y, w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W], -1)


def qrot(q, v): u = q[..., 1:]; c = np.cross(u, v); return v + 2 * (q[..., :1] * c + np.cross(u, c))


def slerp(a, b, x):
    a, b = np.asarray(a, float), np.asarray(b, float); d = float(a @ b); b, d = (b, d) if d >= 0 else (-b, -d); w = math.acos(min(1, d)); x = np.asarray(x)[:, None]
    q = a + (b - a) * x if w < 1e-4 else (np.sin((1 - x) * w) * a + np.sin(x * w) * b) / math.sin(w); return q / np.linalg.norm(q, axis=1, keepdims=True)


def frame(plan, u, r):
    """Where the middle of a unit's axes is at the moments r: robot, then every unit on the way to it."""
    if u == "robot": return np.outer(plan["z0"] + (LIFT - plan["z0"]) * ease(r, *RISE), [0, 0, 1.0])
    m = plan["units"][u]; x = np.clip((r - m["t"]) / m["T"], 0, 1); S = ease(x, .25, 1); return (1 - S)[:, None] * (frame(plan, m["in"], r) + np.outer(m["L"] * go(1.5 * x) / 1.25, m["dir"])) + S[:, None] * np.array(m["at"])


def arms(plan, body, r):
    """The arm's swing: from stowed to the pose of the assembly."""
    if body[:3] not in ("arm", "tip"): return None
    e = body[3]; a = math.radians(SWING) * (1 if e == "F" else -1) * ease(r, *OPEN); return np.array([PIV if e == "F" else -PIV, 0, 0]), np.stack([np.cos(a / 2), 0 * a, np.sin(a / 2), 0 * a], 1)


def pose(plan, n, r):
    """-> places (len(r), 3) and turns (len(r), 4) of piece n: a point of the CAD at home goes to place + turn * point; and how straight a cable is (0 .. 1)"""
    r = np.atleast_1d(np.asarray(r, float)); m = plan["pieces"][n]; F = frame(plan, m["in"], r); one = np.tile([1.0, 0, 0, 0], (len(r), 1)); arm = arms(plan, m["body"], r)
    if arm: q0 = arm[1]; p0 = arm[0] - qrot(q0, np.tile(arm[0], (len(r), 1)))
    else: p0, q0 = np.zeros((len(r), 3)), one
    if "t" not in m: return p0 + F, q0, np.zeros(len(r))
    c = np.array(m["mid"]); x = np.clip((r - m["t"]) / m["T"], 0, 1); S, V = ease(x, m["s"], .94), ease(x, m["s"], .86); s = m["L"] * go(m["k"] * x); d = np.array(m["dir"])      # middle of the piece: along its line, over into the fall on its place
    h = p0 + qrot(q0, np.tile(c, (len(r), 1))) + F + s[:, None] * d + (np.outer(np.array(m["first"][1]) * ease(x, 0, m["s"] / 2), m["first"][0]) if m.get("first") else 0); f = np.array(m["floor"]) + np.outer(m["H"] * (1 - ease(x, m["s"], 1)) ** 1.0, [0, 0, 1.0])
    p = (1 - S)[:, None] * h + S[:, None] * f; a = q0[-1] if arm else one[0]; q = slerp(a, m["q"], V)
    if m.get("pitch"): w = -2 * np.pi * np.minimum(s, m["thread"]) / m["pitch"] * m["turn"]; ax = np.array(m["axis"]); q = qmul(q, np.concatenate([np.cos(w / 2)[:, None], np.sin(w / 2)[:, None] * ax], 1))
    still = r < m["t"]; q = np.where(still[:, None], q0, q); return p - qrot(q, np.tile(c, (len(r), 1))), q, V


# ------------------------------------------------------------------------------------------------- the plan
AXES = [np.array(a, float) for a in ((0, 1, 0), (0, -1, 0), (1, 0, 0), (-1, 0, 0), (0, 0, 1), (0, 0, -1))]
TURN = np.diag([-1.0, -1, 1])                                    # the layout is written in the workshop's axes, the robot stands turned by 180 deg


class Build:
    def __init__(self):
        import fcl
        import robot_layout as RL
        self.fcl = fcl; self.G, self.J = RL.load(); self.L = json.load(open(os.path.join(FS.ROBOT, "robot_layout.json"))); self.Q = json.load(open(os.environ.get("SEQ", os.path.join(FS.ROBOT, "sequence.json"))))["units"]; P = self.J["parts"]
        self.piece = {p.split("#")[0] if "#" not in p else p: n for n, x in self.L["pieces"].items() for p in x["parts"]}; self.cells = {}
        for p in self.piece: "#" in p and self.cells.setdefault(p.split("#")[0], []).append(self.piece[p])
        self.tri = {n: np.concatenate([self.G[n][p] for p in x["parts"]]) for n, x in self.L["pieces"].items()}; self.body = {n: P[x["parts"][0].split("#")[0]][1] for n, x in self.L["pieces"].items()}; self.kind = {n: P[x["parts"][0].split("#")[0]][3] for n, x in self.L["pieces"].items()}
        self.mid = {n: (t.min((0, 1)) + t.max((0, 1))) / 2 for n, t in self.tri.items()}; self.rad = {n: float(np.linalg.norm(t.reshape(-1, 3) - self.mid[n], axis=1).max()) for n, t in self.tri.items()}; self.bvh = {}
        self.plan = dict(z0=-float(min(t[..., 2].min() for t in self.tri.values())), units={}, pieces={n: dict({"in": "robot"}, body=self.body[n], mid=self.mid[n].round(6).tolist()) for n in self.tri})

    def model(self, n):
        if n not in self.bvh: self.bvh[n] = self.mesh(self.tri[n])
        return self.bvh[n]

    def mesh(self, t): m = self.fcl.BVHModel(); m.beginModel(len(t), 3 * len(t)); m.addSubModel(t.reshape(-1, 3), np.arange(3 * len(t)).reshape(-1, 3)); m.endModel(); return m

    def of(self, names):
        """Pieces that contain these parts, in this order, each once."""
        return list(dict.fromkeys(q for p in names for q in (self.cells.get(p) or [self.piece[p]] if p in self.piece or p in self.cells else [])))

    def axis(self, n):
        """A screw's line: its longest side, from the tip to the head (the end with more metal)."""
        v = self.tri[n].reshape(-1, 3); v = np.unique(v.round(6), axis=0); c = v.mean(0); w, E = np.linalg.eigh(np.cov((v - (v.min(0) + v.max(0)) / 2).T)); return E

    def items(self, u):
        """What leaves unit u, the last one first: (name, move)"""
        o, seen = [], set()
        for m in self.Q[u][::-1]:
            if self.Q.get(m["what"]): o.append((m["what"], m)); seen |= set(self.of(m["parts"])); continue
            j = m["what"]; m = m if "parts" in m else dict(m, parts=[j + x for x in ("", "_washer", "_nut", "_nwasher")]); main = self.of([m["what"]]); rest = [q for q in self.of(m["parts"]) if q not in main]; new = [q for q in main + rest if q not in seen]; seen |= set(new); o += [(q, dict(m, rider=q in rest)) for q in new]
        return o


def schedule(B, free=False):
    """Fills B.plan, from the finished robot to the last part on the floor."""
    plan, P, U = B.plan, B.plan["pieces"], B.plan["units"]; pit = lambda d: PITCH[min(PITCH, key=lambda k: abs(k - d))] / 1e3
    inside = {}

    def members(u):
        if u not in inside: inside[u] = [q for n, m in B.items(u) for q in (members(n) if B.Q.get(n) else [n])]
        return inside[u]
    todo = [[.55, "robot", B.items("robot"), 0]]; listed = set(members("robot")); extra = [n for n in P if n not in listed]; print(f"{len(listed)} pieces in the sequence, {len(extra)} extra")
    for q in members("robot"): P[q]["in"] = "robot"
    F = {n: (TURN @ np.array(x["R"]), TURN @ np.array(x["p"])) for n, x in B.L["pieces"].items() if "R" in x}

    def fly(n, u, m, t):
        """One piece out of unit u from moment t on."""
        p = P[n]; R, f = F[n]; d = np.array(m["dir"], float); d /= np.linalg.norm(d); v = B.tri[n].reshape(-1, 3); own = float(np.ptp(v @ d)); screw = B.kind[n] == "fastener"; clear = own + (.012 if screw else .02)
        p.update({"in": u}, t=round(t, 4), s=.3, k=2.0, dir=d.round(5).tolist(), q=quat(R).round(7).tolist(), floor=(R @ B.mid[n] + f).round(6).tolist()); p["L"] = round(clear / float(go(p["k"] * p["s"])), 4)
        far = float(np.linalg.norm(np.array(p["floor"]) - B.mid[n] - frame(plan, u, np.array([t]))[0])); p["T"] = round(.62 + .34 * far, 3); p["H"] = round(min(.5, .22 + .25 * far), 3)
        if m.get("first"): p["first"] = [m["first"][0], m["first"][1] / 1e3]
        if m["how"] == "screw": p.update(axis=d.tolist(), turn=1, pitch=pit(1e3 * min(np.ptp(v @ a) for a in np.linalg.svd(np.eye(3) - np.outer(d, d))[0][:, :2].T) / 1.7), thread=round(own, 4))
        return p
    end = 0
    while todo:
        i = min(range(len(todo)), key=lambda j: todo[j][0]); t, u, L, k = todo[i]
        if k == len(L): todo.pop(i); continue
        n, m = L[k]; todo[i][3] += 1
        if B.Q.get(n):
            M = members(n); at = np.mean([F[q][0] @ B.mid[q] + F[q][1] for q in M if q in F], 0); d = np.array(m["dir"], float); T = np.concatenate([B.tri[q] for q in M]); at = np.array([at[0], at[1], 0]) - (T.min((0, 1)) + T.max((0, 1))) / 2 * [1, 1, 0] + [0, 0, .32 - T[..., 2].min()]
            U[n] = dict({"in": u}, t=round(t, 4), T=.8, dir=(d / np.linalg.norm(d)).round(5).tolist(), L=round(float(np.ptp(T.reshape(-1, 3) @ d)) + .06, 4), at=at.round(4).tolist())
            for q in M: P[q]["in"] = n
            todo.append([t + .45, n, B.items(n), 0]); todo[i][0] = t + .05; continue
        p = fly(n, u, m, t); end = max(end, p["t"] + p["T"]); todo[i][0] = t + (.006 if m["how"] == "screw" else .02)
    plan["end"] = round(end, 3); return plan


if __name__ == "__main__":
    B = Build(); plan = schedule(B, "free" in sys.argv); json.dump(plan, open(os.path.join(FS.ROBOT, OUT), "w"), indent=0); print(f"{plan['end']:.2f} s, {len(plan['units'])} units")
