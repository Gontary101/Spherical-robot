"""The robot is put together from the parts that lie on the floor (shot `assembly`): which piece moves when and how, planned backwards and proven free of collisions.

    ROBOT=<folder with robot.glb, parts.json, robot_layout.json> SEQ=<sequence.json of the same CAD> python3 tools/robot_build.py [free]      -> robot_build.json;   free: plan without looking for collisions (seconds)
    ... robot_build.py mend                                                             gives the pieces that `check` has found another way; then `check` again: it only holds those against all others
    ... robot_build.py check [step mm] [cores] [part] [parts]                           the proof alone: every pair, relative steps of at most `step` (1.5). With part (from 0) and parts only a share of it; `total <mm> <parts>` puts them together
    ... robot_build.py join                                                             what mending could not help comes in joined to its neighbour (joined.json); then layout, plan and check again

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
RISE, OPEN, FIRST = (.0, 1.1), dict(F=(.12, .9), R=(.3, 1.08)), .9                     # s: robot lifts off, arms swing out (one ahead: side by side their tips would meet halfway), the first part leaves
OVER, NEXT, HOVER, CROWD = 2.6, .10, .22, 150                                            # s: the units come apart one after the other, the first of them this long before the robot is in its units; m, height of their lowest point over the floor; so many pieces on their way at the same time
AWAY = .5                                                        # share of its line that a piece takes for a first small move (off a wall, out of a thread) before it leaves along the line
TURNED = .25                                                     # s: so long a hand turns the knob of a drawer
RIDE = .6                                                        # share of its host's way that a label or pad surely rides along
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


def peeled(x, rubber):
    """Moment at which a stuck-on piece has come off its host: 2 mm away; a grommet, squeezed out of the wall it grips: at the end of its line."""
    u = np.linspace(0, x["s"], 200); return x["t"] + x["T"] * (x["s"] if rubber else float(u[np.searchsorted(x["L"] * along(u, x["k"], x["s"], 0), .002).clip(0, 199)]))


def ease(x, a=0.0, b=1.0): x = np.clip((np.asarray(x, float) - a) / (b - a), 0, 1); return x * x * x * (10 + x * (6 * x - 15))


def go(x): """Starts softly, then runs."""; x = np.clip(x, 0, None); return np.where(x < .5, x * x, x - .25)


def along(x, k, s, stop):
    """How far along its line: runs on beyond the end of the line (x = s) while the curve to the floor takes over; stop: slows down there, because the floor is near."""
    return np.where(x > s, go(k * s) + k * .06 * (1 - np.exp(-(x - s) / .06)), go(k * x)) if stop else go(k * x)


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
    m = plan["units"][u]
    if m.get("stay"): return frame(plan, m["in"], r)             # what is left of a unit hovers where the unit does
    x = np.clip((r - m["t"]) / m["T"], 0, 1); S = ease(x, .3, 1); g = along(x, 2.0, .3, m.get("stop")); return (1 - S)[:, None] * (frame(plan, m["in"], r) + np.outer(m["L"] * g / float(go(.6)), m["dir"])) + S[:, None] * np.array(m["at"]) + (4 * S * (1 - S))[:, None] * np.array(m.get("by", [0, 0, 0]))


def arms(plan, body, r):
    """The arm's swing: from stowed to the pose of the assembly."""
    if body[:3] not in ("arm", "tip"): return None
    e = body[3]; a = math.radians(SWING) * (1 if e == "F" else -1) * ease(r, *OPEN[e]); return np.array([PIV if e == "F" else -PIV, 0, 0]), np.stack([np.cos(a / 2), 0 * a, np.sin(a / 2), 0 * a], 1)


def lock(plan, m, r):
    """A drawer's lock is opened by hand before the drawer moves: knob, shaft and crank turn by a quarter, the crank draws the bolts in."""
    k = m["lock"]; t = (plan["units"].get(k["of"]) or plan["pieces"].get(k["of"], {})).get("t", 1e9); e = ease(r, t - TURNED, t); one = np.tile([1.0, 0, 0, 0], (len(r), 1))
    if "slide" in k: return np.outer(1 - np.cos(math.pi / 2 * e), k["slide"]), one      # drawn by a pin of the crank in a slot of the bolt, as unlatch() in cad/sequence.py
    a = math.radians(k["turn"]) * e; q = np.stack([np.cos(a / 2), np.sin(a / 2), 0 * a, 0 * a], 1); c = np.tile(k["at"], (len(r), 1)); return c - qrot(q, c), q


def pose(plan, n, r):
    """-> places (len(r), 3) and turns (len(r), 4) of piece n: a point of the CAD at home goes to place + turn * point; and how much of a cable lies on the floor still (0 .. 1)"""
    r = np.atleast_1d(np.asarray(r, float)); m = plan["pieces"][n]; one = np.tile([1.0, 0, 0, 0], (len(r), 1))
    if "on" in m: p0, q0, _ = pose(plan, m["on"], r); F = 0                                  # stuck on another piece: goes where that goes, comes off along a line of that piece
    else:
        F = frame(plan, m["in"], r); arm = arms(plan, m["body"], r)
        if arm: q0 = arm[1]; p0 = arm[0] - qrot(q0, np.tile(arm[0], (len(r), 1)))
        elif "lock" in m: p0, q0 = lock(plan, m, r)
        else: p0, q0 = np.zeros((len(r), 3)), one
    if "t" not in m: return p0 + F, q0, np.zeros(len(r))
    if m.get("lay"): return p0 + F, q0, np.clip((r - m["t"]) / m["T"], 0, 1)                   # a cable is laid along its way in the robot: this share of its length still lies on the floor
    c = np.array(m["mid"]); x = np.clip((r - m["t"]) / m["T"], 0, 1); S, V = ease(x, m["s"], .84), ease(x, m["s"], .8); x1 = AWAY * m["s"] if m.get("first") else 0; s = m["L"] * along(np.clip(x - x1, 0, None), m["k"], m["s"] - x1, m.get("stop")); o = ease(x, 0, x1) * m["first"][1] if x1 else s; d = np.tile(m["dir"], (len(r), 1)); d = qrot(q0, d) if "on" in m else d      # middle of the piece: along its line, over into the fall on its place
    h = p0 + qrot(q0, np.tile(c, (len(r), 1))) + F + s[:, None] * d + (np.outer(o, m["first"][0]) if x1 else 0); f = np.array(m["floor"]) + np.outer(m["H"] * (1 - ease(x, m["s"], 1)) ** 1.0, [0, 0, 1.0])
    p = (1 - S)[:, None] * h + S[:, None] * f + (4 * S * (1 - S))[:, None] * np.array(m.get("by", [0, 0, 0])); q = slerp(q0, np.array(m["q"]), V)
    if m.get("pitch"): w = -2 * np.pi * np.minimum(o, m["thread"]) / m["pitch"] * m["turn"]; ax = np.array(m["axis"]); q = qmul(q, np.concatenate([np.cos(w / 2)[:, None], np.sin(w / 2)[:, None] * ax], 1))
    still = r < m["t"]; q = np.where(still[:, None], q0, q); return p - qrot(q, np.tile(c, (len(r), 1))), q, V


# ------------------------------------------------------------------------------------------------- cables
def cut(line, a, b):
    """The part of a middle line from a to b (shares of its length)."""
    c = np.asarray(line, float); l = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]); l /= l[-1]; x = np.concatenate([[a], l[(l > a + 1e-6) & (l < b - 1e-6)], [b]]); return np.stack([np.interp(x, l, c[:, i]) for i in range(3)], 1)


def middle(c): l = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]); return np.array([np.interp(l[-1] / 2, l, c[:, i]) for i in range(3)])


def tube(line, r, n=12, ends=True):
    """Round rod along a line -> corners, triangles"""
    c = np.asarray(line, float); t = np.gradient(c, axis=0); t /= np.linalg.norm(t, axis=1, keepdims=True); u = np.cross(t[0], [1, 0, 0] if abs(t[0][0]) < .7 else [0, 1, 0]); u /= np.linalg.norm(u); w = np.arange(n) * 2 * np.pi / n; v = []
    for i in range(len(c)): u = u - (u @ t[i]) * t[i]; u /= np.linalg.norm(u); v.append(c[i] + r * (np.cos(w)[:, None] * u + np.sin(w)[:, None] * np.cross(t[i], u)))
    i, j = np.arange(len(c) - 1)[:, None] * n, np.arange(n)[None]; a, b = (i + j).ravel(), (i + (j + 1) % n).ravel(); f = np.concatenate([np.stack([a, b, b + n], 1), np.stack([a, b + n, a + n], 1)]); m = (len(c) - 1) * n
    if ends: k = np.arange(1, n - 1); f = np.concatenate([f, np.stack([0 * k, k + 1, k], 1), np.stack([m + 0 * k, m + k, m + k + 1], 1)])
    return np.concatenate(v), f


THIN = .00012                                                    # m: so much thinner are pieces when they are held against each other (as SHRINK in cad/sequence.py)


# ------------------------------------------------------------------------------------------------- the plan
AXES = [np.array(a, float) for a in ((0, 1, 0), (0, -1, 0), (1, 0, 0), (-1, 0, 0), (0, 0, 1), (0, 0, -1))]
TURN = np.diag([-1.0, -1, 1])                                    # the layout is written in the workshop's axes, the robot stands turned by 180 deg


WINDOW = re.compile(r"ring_screw_\w+").fullmatch                 # as in cad/sequence.py: screws in the windows of the ring between the drives go out of their thread, then sideways
IN_BOX = re.compile(r"latch_screw_\w+").fullmatch                # the same: inside a drawer, which is open at the top: out of the thread, then up
SNAP = re.compile(r"\bsnaps over ([\d.]+) mm")                   # the same: what the CAD says about a link; for so long the two may touch
FITS = .00012, .0002, .0003, .00045, .0006, .0008, .001           # m: two parts that the CAD links may overlap as deep as in their seat, 1 mm at most, all the way out (World.fit() in cad/sequence.py)
SPRING = [(re.compile(r"latch_ball_(\w)"), r"latch_{}")]           # a ball on a spring gives way: up to 1 mm deep in what it holds is its travel, not a fault
PLUNGER = re.compile(r"arm_detent_plunger_(\w)\d"), "arm_detent_pin_"      # a screw with such a ball in its end, and what the ball snaps behind: the ball goes back into the screw, the screw itself must not touch
TOUCH = .0003                                                    # m: two parts that overlap by less than this on their way (threads, seals, press fits, the triangles of round surfaces) are listed, not counted as a fault
ROTOR = .026                                                     # m: the middle of an arm's drive turns with the arm (radius 25.95 mm in cad/sweep.py)


class Build:
    def __init__(self):
        import fcl
        import robot_layout as RL
        self.fcl = fcl; self.G, self.J = RL.load(); self.L = json.load(open(os.path.join(FS.ROBOT, "robot_layout.json"))); self.Q = json.load(open(os.environ.get("SEQ", os.path.join(FS.ROBOT, "sequence.json"))))["units"]; P = self.J["parts"]
        self.piece = {p.split("#")[0] if "#" not in p else p: n for n, x in self.L["pieces"].items() for p in x["parts"]}; self.cells = {}
        for p in self.piece: "#" in p and self.cells.setdefault(p.split("#")[0], []).append(self.piece[p])
        for u in [u for u, L in self.Q.items() if L and u != "robot"]:      # a unit that is one piece here (a rim piece with its nuts) leaves as that piece
            one = self.of([p for m in self.Q[u] for p in m.get("parts") or [m["what"]]])
            if len(one) == 1: self.Q = {v: [dict(m, what=one[0]) if m["what"] == u else m for m in L] for v, L in self.Q.items() if v != u}
        self.tri = {n: np.concatenate([self.G[n][p] for p in x["parts"]]) for n, x in self.L["pieces"].items()}; self.body = {n: P[x["parts"][0].split("#")[0]][1] for n, x in self.L["pieces"].items()}; self.kind = {n: P[n if n in P else x["parts"][0].split("#")[0]][3] for n, x in self.L["pieces"].items()}
        self.mid = {n: (t.min((0, 1)) + t.max((0, 1))) / 2 for n, t in self.tri.items()}; self.rad = {n: float(np.linalg.norm(t.reshape(-1, 3) - self.mid[n], axis=1).max()) for n, t in self.tri.items()}; self.bvh, self.hulls, self.list, self.fits, self.grips = {}, {}, {}, {}, {}
        for n in self.tri:                                      # a screw turns about its own axis: its middle lies on it
            if self.kind[n] == "fastener" and (j := self.joint(n)): a, x = np.array(j["n"]), np.array(j["seat"]); self.mid[n] = x + ((self.mid[n] - x) @ a) * a
        self.rad = {n: float(np.linalg.norm(t.reshape(-1, 3) - self.mid[n], axis=1).max()) for n, t in self.tri.items()}; self.wire = {n: (np.array(self.J["cables"][n][0])[::2], self.J["cables"][n][1] / 2) for n, x in self.L["pieces"].items() if "R" not in x}
        for n, (c, r) in self.wire.items():                      # a cable is two bodies: in the robot (n) until it is all on the floor, on the floor (n~) as soon as its first bit is
            x = self.L["pieces"][n]; e = TURN @ [*x["along"], 0]; m = TURN @ [*x["mid"], r]; self.tri[n], self.tri[n + "~"] = ((lambda v, f: v[f])(*tube(k, r)) for k in (c, m + np.linspace(-.5, .5, 9)[:, None] * x["length"] * e))
            for k in (n, n + "~"): v = self.tri[k].reshape(-1, 3); self.mid[k] = (v.min(0) + v.max(0)) / 2; self.rad[k] = float(np.linalg.norm(v - self.mid[k], axis=1).max()); self.body[k] = self.body[n]
        C = {n for n, p in P.items() if p[3] == "consumable"}; self.soft = {frozenset((self.piece[a], self.piece[b])) for a, b, *_ in self.J["links"] if (a in C or b in C) and a in self.piece and b in self.piece}      # a cable and what the CAD says holds it (snap clip, terminal, plug, slit grommet)
        self.snap = {frozenset((self.piece[l[0]], self.piece[l[1]])): float(SNAP.search(l[2])[1]) / 1e3 for l in self.J["links"] if len(l) > 2 and SNAP.search(l[2]) and l[0] in self.piece and l[1] in self.piece}
        self.links = {frozenset((self.piece[l[0]], self.piece[l[1]])) for l in self.J["links"] if l[0] in self.piece and l[1] in self.piece} - self.soft; self.give = {frozenset((n, m)): .001 for a, b in SPRING for n in self.tri if (k := a.fullmatch(n)) for m in self.tri if re.fullmatch(b.format(k[1]), m)}
        self.plan = dict(z0=-float(min(t[..., 2].min() for t in self.tri.values())), units={}, pieces={n: dict({"in": "robot"}, body=self.body[n], mid=self.mid[n].round(6).tolist()) for n in self.tri if n[-1] != "~"})

    def joint(self, n): return self.J["joints"].get(re.sub("_(nut|washer|nwasher)$", "", n), {})

    def model(self, n):
        if n not in self.bvh: self.bvh[n] = self.mesh(self.thin(n))
        return self.bvh[n]

    def turning(self, n, m, by=THIN):
        """Body of n for a pair with m: an arm's drive without its middle when m is on that arm, for the middle turns with the arm."""
        if (k := PLUNGER[0].fullmatch(n)) and m.startswith(PLUNGER[1] + k[1]):
            if (n + "|", by) not in self.bvh:                    # without what stands out of its end
                t = self.thin(n, by); y = t[..., 1] * np.sign(self.mid[n][1]); a = np.hypot(t[..., 0] - self.mid[n][0], t[..., 2] - self.mid[n][2]); self.bvh[n + "|", by] = self.mesh(t[(y <= y[a > .8 * a.max()].max() + 1e-5).all(1)])
            return self.bvh[n + "|", by]
        if not (n in ("arm_act_F", "arm_act_R") and self.body[m][:3] in ("arm", "tip") and self.body[m][3] == n[-1]): return self.thinner(n, by)
        if (n + "|", by) not in self.bvh: t = self.thin(n, by); x = PIV if n[-1] == "F" else -PIV; self.bvh[n + "|", by] = self.mesh(t[(np.hypot(t[..., 0] - x, t[..., 2]) > ROTOR).all(1)])
        return self.bvh[n + "|", by]

    def pair(self, n, m, by=THIN):
        """Bodies of two pieces that are held against each other, each thinner by `by`. Linked ones: the smaller one is thinner by as much as they overlap in their seat."""
        p = frozenset((n, m)); A, Z = self.turning(n, m, by), self.turning(m, n, by)
        if p not in self.links and p not in self.give or n in self.wire or m in self.wire: return A, Z
        a, b = (n, m) if self.rad[n] <= self.rad[m] else (m, n); f = self.fcl
        if p not in self.fits:
            o = f.CollisionObject(self.turning(b, a), f.Transform()); self.fits[p] = self.give.get(p) or next((x for x in FITS if not f.collide(f.CollisionObject(self.thinner(a, x), f.Transform()), o, f.CollisionRequest(), f.CollisionResult())), THIN)
        if self.fits[p] <= by: return A, Z
        return (self.thinner(a, self.fits[p]), Z) if a == n else (A, self.thinner(a, self.fits[p]))

    def thinner(self, n, by):
        if by <= THIN: return self.model(n)
        if (n, by) not in self.bvh: self.bvh[n, by] = self.mesh(self.thin(n, by))
        return self.bvh[n, by]

    def grip(self, n):
        """What touches a piece in its seat: it may do so until they have come apart once."""
        if n not in self.grips:
            f = self.fcl; a = f.CollisionObject(self.model(n), f.Transform()); lo, hi = self.tri[n].min((0, 1)), self.tri[n].max((0, 1)); self.grips[n] = [m for m, t in self.tri.items() if m != n and m[-1] != "~" and (t.min((0, 1)) < hi).all() and (t.max((0, 1)) > lo).all() and (frozenset((m, n)) in self.soft or f.collide(a, f.CollisionObject(self.model(m), f.Transform()), f.CollisionRequest(), f.CollisionResult()))]
        return self.grips[n]

    def where(self, plan, n, r):
        """Places and turns of a body at the moments r; far away while it is not there."""
        away = np.array([0, 0, 99.0])
        if n[-1] == "~": t = plan["pieces"][n[:-1]].get("t", 1e9); return np.where((r < t)[:, None], away, 0.0), np.tile([1.0, 0, 0, 0], (len(r), 1))
        p, q, v = pose(plan, n, r); return (np.where((v >= 1)[:, None], away, p) if n in self.wire else p), q

    def mesh(self, t): m = self.fcl.BVHModel(); m.beginModel(len(t), 3 * len(t)); m.addSubModel(t.reshape(-1, 3), np.arange(3 * len(t)).reshape(-1, 3)); m.endModel(); return m

    def hull(self, n):
        """Corners of the convex hull."""
        if n not in self.hulls:
            from scipy.spatial import ConvexHull
            v = np.unique(self.tri[n].reshape(-1, 3).round(5), axis=0); self.hulls[n] = v[ConvexHull(v).vertices]
        return self.hulls[n]

    def of(self, names):
        """Pieces that contain these parts, in this order, each once."""
        return list(dict.fromkeys(q for p in names if p not in self.J["joined"] for q in (self.cells.get(p) or [self.piece[p]] if p in self.piece or p in self.cells else [])))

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

    def blockers(self, n, d, among, step=.003, first=None, reach=.7):
        """Pieces that n meets when it leaves along d. What it is pressed or screwed into counts only when it meets it again after it came free. first: from this place on (3 numbers, m), not from its seat; reach: only so far (m)"""
        f = self.fcl; at = np.zeros(3) if first is None else np.asarray(first, float); a = f.CollisionObject(self.mesh(self.thin(n) + at), f.Transform()); v = self.tri[n].reshape(-1, 3) + at; lo, hi = v.min(0), v.max(0); out = set(); rq = f.CollisionRequest()
        for m in among:
            if m == n or frozenset((m, n)) in self.soft and (m in self.wire or n in self.wire): continue
            l, h = self.box[m]; near = lo < h + .001; far = hi > l - .001; k = np.arange(0, reach, step); ok = np.ones(len(k), bool)
            for x in range(3): ok &= (lo[x] + k * d[x] < h[x]) & (hi[x] + k * d[x] > l[x])
            if not ok.any(): continue
            o = self.still.setdefault(m, f.CollisionObject(self.model(m), f.Transform())); held = None
            for q in k[ok]:
                a.setTransform(f.Transform(np.eye(3), q * d)); hit = f.collide(a, o, rq, f.CollisionResult()) > 0; held = hit if held is None and q == 0 and first is None else held
                if hit and not held: out.add(m); break
                if held and not hit: held = False
        return out

    def extras(self):
        """As order(), read from order.json when that is of the same CAD."""
        f = os.path.join(FS.ROBOT, "order.json")
        # A changed mesh can alter the unobstructed extraction order even if
        # all names and declared connections stay exactly the same.
        key = hashlib.sha256(json.dumps([self.Q, key_for_extras(self.tri)]).encode()).hexdigest()
        if os.path.exists(f) and (d := json.load(open(f)))["of"] == key: self.list, self.riders = {u: [tuple(x) for x in L] for u, L in d["list"].items()}, d["riders"]; self.soft |= {frozenset(x) for x in d["rubber"]} | {frozenset((q, h)) for q, (h, _) in self.riders.items()}; self.links -= self.soft; return [tuple(x) for x in d["bad"]]
        bad = self.order(); self.soft |= {frozenset((q, h)) for q, (h, _) in self.riders.items()}; self.links -= self.soft; json.dump({"of": key, "list": self.list, "riders": self.riders, "rubber": [sorted(x) for x in self.soft if "rubber" in x], "bad": bad}, open(f, "w")); return bad

    def order(self):
        """Puts what sequence.py does not list into the order: each leaves as soon as one of its lines is free. -> pairs of a listed piece and an extra in its way that nothing solves"""
        self.box = {n: (t.min((0, 1)), t.max((0, 1))) for n, t in self.tri.items()}; self.still = {}; U = [u for u in self.Q if self.Q[u] and u != "robot"] + ["robot"]; inside = {}
        for u in U: inside[u] = {q for n, m in self.listed(u) for q in (inside[n] if self.Q.get(n) else [n])}
        have = set().union(*inside.values()); C = self.J["cables"]; lone = [n for n in self.tri if n not in have and n[-1] != "~"]; new = [n for n in lone if n in C or n.startswith("tail_")]; self.riders = {}; near = {}
        for a, b, *_ in self.J["links"]: near.setdefault(a, set()).add(b); near.setdefault(b, set()).add(a)
        for n, j in self.J["joints"].items(): near[n] = set(j["members"])
        over = lambda n: {self.piece[x] for x in near.get(n, ()) if self.piece.get(x) in have and self.kind[self.piece[x]] != "fastener"}; own = []
        for n in sorted((n for n in set(lone) - set(new) if len(over(n)) > 1), key=lambda n: (-len(over(n)), n)):      # stuck across several pieces (light line round the rim): it can go on only when they all sit, in a step of its own; what is one piece with it rides on it
            if not near[n] & set(own): own.append(n)
        new += own; have = have | set(own); self.own = own
        for n in sorted(set(lone) - set(new)):                   # pads, labels, tapes, seals: stuck on a part before it is mounted; on the one from which they come off along a line
            H = sorted([h for h in [self.piece[x] for x in near.get(n, ()) if self.piece.get(x) in have] + self.touching(n, 9) if self.kind[h] != "fastener"], key=lambda h: h not in own or h not in {self.piece.get(x) for x in near.get(n, ())})
            if near.get(n, set()) & set(C):                      # a rubber grommet for a cable: it is squeezed out of the wall it grips, on the side where nothing else is in the way
                h = next(h for h in H if h in have); self.riders[n] = [h, sorted((x.tolist() for x in AXES), key=lambda x: len(self.blockers(n, np.array(x), have - {h})))]; self.soft.add(frozenset((n, h, "rubber"))); continue
            h, d = next(((h, D) for h in H if h in have and (D := [d for d in AXES if not self.blockers(n, d, [h])])), (next(h for h in H if h in have), AXES[4:5])); self.riders[n] = [h, [x.tolist() for x in d]]
        home, left = {}, list(new)
        while left:                                              # the smallest unit that holds everything an extra is fixed to
            found = []
            for n in left:
                H = {self.piece[x] for x in near.get(re.sub("_(washer|nut|nwasher)$", "", n), ()) if x in self.piece} - {n}; H = H or set(self.touching(n)); K = {h for h in H if h in have and h not in own or h in home}
                if K and (len(K) == len(H) or not found and n == left[-1]): home[n] = next(u for u in sorted(U, key=lambda u: len(inside[u])) if all(h in inside[u] for h in K)); found.append(n); break
            if not found: home[left[0]] = "robot"; found = left[:1]
            for n in found: left.remove(n); [inside[u].add(n) for u in U if home[n] == u or inside[home[n]] < inside[u] or home[n] in {q for q, _ in self.listed(u)}]
        for _ in range(6):
            self.outer = {}; bad = self.sorted_in(U, new, home, inside)
            if self.outer:
                for c, u in self.outer.items(): print(f"  {c} is laid in {u}, not in {home[c]} already"); home[c] = u; [inside[v].discard(c) for v in U if v != u and inside[v] < inside[u]]
                continue
            move = {e: n for n, e in bad if self.Q.get(n) and e in home and home[e] != n and n not in (tried := vars(self).setdefault("tried", {}).setdefault(e, []))}
            if not move: break
            for e, n in move.items(): self.tried[e].append(n); home[e] = n; inside[n].add(e)
        return bad

    def sorted_in(self, U, new, home, inside):
        """The order in every unit, with the pieces `new` in the units home[..] -> what is in the way of what"""
        bad = []
        for u in U:
            E = {n for n in new if home[n] == u}; C = {n for n in E if n in self.wire}; E -= C; R = set(inside[u]); L = self.listed(u); o = []; ways = {}; holds = {}
            for n in E: ways[n] = sorted(((d, self.blockers(n, d, R - C), None) for d in AXES), key=lambda x: (len(x[1]), -abs(x[0][1])))
            for n in E & set(self.own):                          # out of its groove first, a few mm, then up: by itself and with what rides on it (the arms are swung out then)
                T = [n] + [q for q, h in self.riders.items() if h[0] == n]; W = []; X = {q for q in R if self.body[q][:3] in ("arm", "tip")}; hosts = {self.piece[l[1 - k]] for l in self.J["links"] for k in (0, 1) if l[k] in T and l[1 - k] in self.piece} - set(T)
                for a in AXES:
                    s = next((s for s in (.003, .004, .005, .006, .008, .01, .014) if not any(self.blockers(q, d, hosts & R, first=s * a) for q in T for d in AXES[4:5]) and not any(self.blockers(q, a, R - C - set(T), step=.0005, reach=s + .0001) for q in T)), None)
                    if s: W += [(d, set().union(*(self.blockers(q, d, R - C - X - set(T), first=s * a) for q in T)), [a.tolist(), 1e3 * s]) for d in AXES[4:5]]
                ways[n] = sorted(ways[n] + W, key=lambda x: len(x[1])); holds[n] = hosts; print(f"  {n}: {[(d.tolist(), sorted(b)[:12], f) for d, b, f in ways[n][:2]]}", flush=True)

            def lay(n): C.discard(n); R.discard(n); o.append((n, dict(what=n, how="lay", dir=[0, 0, 1])))

            def clear(G=None):
                again = True; near = set(G or ()) | {self.piece[p] for g in G or () for p in self.joint(g).get("members", ()) if p in self.piece}
                while again:
                    again = False
                    for n in sorted(E):
                        if n in holds and G is not None and not near & holds[n]: continue      # it stays until the first piece it is stuck on is loosened: the wheels are off then, a hand gets there
                        d, first = next(((d, f) for d, b, f in ways[n] if not b & R), (None, None))
                        if d is not None: [lay(c) for c in sorted(C) if self.meet(n, d, c) and self.blockers(n, d, [c])]; E.discard(n); R.discard(n); o.append((n, dict(what=n, how="slide", dir=d.tolist(), extra=True, **({"first": first} if first else {})))); again = True
            for n, m in L:
                if m["how"] == "slide" and not m.get("first") and not self.Q.get(n) and set(self.L["pieces"][n]["parts"]) - set(m.get("parts", [n])):      # it carries nuts that sequence.py moves without it: is its line still free?
                    d0 = np.array(m["dir"], float) / np.linalg.norm(m["dir"]); d = next((d for d in [d0, *AXES] if not self.blockers(n, d, R - {n} - C)), None)
                    if d is not None and d is not d0: print(f"  {n} with its nuts goes along {d.tolist()} instead of {m['dir']}", flush=True); m = dict(m, dir=d.tolist())
                G = inside[n] if self.Q.get(n) else {n}; clear(G); d = np.array(m["dir"], float); d /= np.linalg.norm(d); stay = {e for e in E if e not in G}; hit = set()
                for c in sorted(C - G):                          # a cable is laid by hand, after everything that holds it and that it would be in the way of
                    if any(frozenset((c, g)) in self.soft for g in G) or not m.get("first") and any(self.meet(g, d, c) and self.blockers(g, d, [c]) for g in G): lay(c)
                clear(G)
                for c in [c for c in R if c in self.wire and c in new and home[c] != u and c not in G] if not m.get("first") else ():      # one that was laid in a smaller unit already
                    if not any(frozenset((c, g)) in self.soft for g in G) and any(self.meet(g, d, c) and self.blockers(g, d, [c]) for g in G): self.outer[c] = u
                for g in G:
                    if stay and not m.get("first"): hit |= self.blockers(g, d, [e for e in stay & E if self.meet(g, d, e)])
                if m["how"] == "screw" and (WINDOW(m["what"]) or IN_BOX(m["what"])) and self.blockers(n, d, R - {n} - C): j = self.joint(n); x = np.array([j["seat"][0], 0, j["seat"][2]]) if WINDOW(m["what"]) else np.array([0, 0, 1.0]); m = dict(m, first=[d.tolist(), j["L"] + .5], dir=(x / np.linalg.norm(x)).tolist())
                bad += [(n, e) for e in hit]; o.append((n, m)); R -= G
            for c in sorted(C): lay(c)
            clear(); o += [(n, dict(what=n, how="slide", dir=[0, math.copysign(1, self.mid[n][1]), 0], extra=True)) for n in sorted(E)]; bad += [("nothing frees", n) for n in E]; self.list[u] = o
        return bad

    def meet(self, n, d, m):
        """Do the boxes meet anywhere along d?"""
        (a, b), (c, e) = self.box[n], self.box[m]; k = np.arange(0, .7, .01)[:, None] * d; return bool(((a + k < e + .01) & (b + k > c - .01)).all(1).any())

    def touching(self, n, k=1):
        """The k pieces it lies closest to."""
        a, b = self.box[n]; M = [m for m in self.tri if m != n and m[-1] != "~" and (self.box[m][0] < b + .004).all() and (self.box[m][1] > a - .004).all()]; f = self.fcl; o = [(f.distance(f.CollisionObject(self.model(n), f.Transform()), f.CollisionObject(self.model(m), f.Transform()), f.DistanceRequest(), f.DistanceResult()), m) for m in M]; return [m for _, m in sorted(o)[:k]]


class World:
    """Where every body is at every moment (steps of DT), and whether a new way is free."""
    def __init__(self, B, T=20.0, precise=False):
        # The fine pass uses relative angular speed derived from dot products
        # of consecutive quaternions. A float32 round trip can make a pair
        # rigidly attached to an open arm seem to move at every sample.
        dtype = float if precise else np.float32
        self.B, self.r = B, np.arange(0, T, DT); self.N = list(B.tri); self.i = {n: k for k, n in enumerate(self.N)}; K = len(self.r); self.p, self.q, self.c = np.zeros((len(self.N), K, 3), dtype), np.zeros((len(self.N), K, 4), dtype), np.zeros((len(self.N), K, 3), np.float32)
        self.rad = np.array([B.rad[n] for n in self.N]); self.obj = {}; self.lo, self.hi = (np.array([getattr(B.tri[n], k)((0, 1)) for n in self.N]) for k in ("min", "max"))
        self.down = np.zeros(len(self.N))                        # from when on a piece lies on the floor
        for n in self.N: self.put(n)

    def put(self, n):
        for k in (n, n + "~") if n in self.B.wire else (n,): p, q = self.B.where(self.B.plan, k, self.r); i = self.i[k]; self.p[i], self.q[i], self.c[i] = p, q, p + qrot(q, np.tile(self.B.mid[k], (len(p), 1))); x = self.B.plan["pieces"][k.rstrip("~")]; self.down[i] = x["t"] + x["T"] if "t" in x else 1e9

    def object(self, n):
        if n not in self.obj: self.obj[n] = self.B.fcl.CollisionObject(self.B.model(n), self.B.fcl.Transform())
        return self.obj[n]

    def over(self, n, t, team):
        """Who lands later than a piece that lies on the floor from t on, and comes through it on the way (moment, who)."""
        M = np.array([j for j in np.flatnonzero((self.down > t) & (self.down < 1e8)) if self.N[j].rstrip("~") not in team], int)
        if not len(M): return None
        K = np.arange(int(t / DT) + 2, min(len(self.r), int(self.down[M].max() / DT) + 2)); p, q = (x[-1:].astype(float) for x in self.B.where(self.B.plan, n, self.r[-1:])); c = p[0] + qrot(q, self.B.mid[n][None])[0]; f = self.B.fcl; me = f.CollisionObject(self.B.model(n), f.Transform(q[0], p[0])); rq = f.CollisionRequest()
        J, k = np.nonzero((np.linalg.norm(self.c[np.ix_(M, K)] - c, axis=2) < self.rad[M][:, None] + self.B.rad[n]) & (self.r[K][None] < self.down[M][:, None])) if len(K) else ((), ())
        for j, i in zip(M[J] if len(J) else (), K[k] if len(J) else ()):
            o = self.object(self.N[j]); o.setTransform(f.Transform(self.q[j, i].astype(float), self.p[j, i].astype(float))); hit = f.collide(me, o, rq, f.CollisionResult()) > 0; o.setTransform(f.Transform())
            if hit: return float(self.r[i]), self.N[j]
        return None

    def hits(self, model, box, c, rad, p, q, ks, free, soft=()):
        """First (moment, other piece) where a body on the way (p, q; middle c, radius rad, box at home) meets another one at the steps ks. free (pieces, steps): these have their proof
        elsewhere. soft: pieces that hold it: they may touch until they have come apart once."""
        f = self.B.fcl; rq, con = f.CollisionRequest(), np.array([1, -1, -1, -1.0]); me = f.CollisionObject(model, f.Transform()); D = self.c[:, ks] - c[ks][None]; J, K = np.nonzero((np.einsum("nki,nki->nk", D, D) < (self.rad[:, None] + rad) ** 2) & ~free)
        if not len(J): return None
        k = ks[K]; Q, P = self.q[J, k].astype(float), self.p[J, k].astype(float); x = qrot(Q * con, c[k] - P); keep = np.linalg.norm(np.maximum(0, np.maximum(self.lo[J] - x, x - self.hi[J])), axis=1) < rad; y = qrot(q[k] * con, self.c[J, k] - p[k])
        keep &= np.linalg.norm(np.maximum(0, np.maximum(box[0] - y, y - box[1])), axis=1) < self.rad[J]; J, K, k, Q, P = J[keep], K[keep], k[keep], Q[keep], P[keep]; T, R = qrot(Q * con, p[k] - P), qmul(Q * con, q[k]); held = {self.i[n]: True for n in soft}      # the mover seen from the other piece
        for i in np.lexsort((K, np.where(K % 8 == 0, 0, np.where(K % 2 == 0, 1, 2)) * ~np.isin(J, list(held)))):
            j = J[i]; me.setTransform(f.Transform(R[i], T[i])); hit = f.collide(me, self.object(self.N[j]), rq, f.CollisionResult()) > 0
            if held.get(j): held[j] = hit
            elif hit: return float(self.r[k[i]]), self.N[j]
        return None


DELAY = (0, .02, .045, .08, .12, .17, .23, .3, .38, .47, .57, .68, .8, .95, 1.1, 1.3, 1.5, 1.8, 2.1, 2.4, 2.8, 3.2, 3.7, 4.3)      # s: how much later a piece tries again
TRY = 500                                                        # ways that are tried for one piece


ROOM, ASIDE = .1, ((0, 0), (-.15, 0), (.15, 0), (0, .2), (0, -.2), (-.3, 0), (.3, 0), (0, .35), (0, -.35), (-.45, 0), (.45, 0))      # m, between two units that hover side by side; where else over the floor a unit may hover
ROUND = ("out", "line", "down", "left", "right", "up", "leftup", "rightup")
LAPS = (0, .5), (1, .8), (2, 1.1), (1, 1.6), (2, 2.1)             # every way round once more: longer along the line first, and a wider bend; the last two for large pieces only (a ring that has to go over its whole wheel)


WATCH = [n for n in os.environ.get("WATCH", "").split(";") if n]      # names, with ; between them: every try of these is printed; ONLY=units: the plan ends when the robot is in its units


def unit_stroke(move, clearance):
    """Limit the straight part of a downward extraction before trying lateral paths.

    frame() continues along the extraction axis after the bend starts. Bound even
    its largest continuation by the available height less 20 mm. The resulting
    shorter stroke still has to pass the pair and floor checks along the curve.
    """
    if move.get("stop") and move["dir"][2] < 0 and clearance > 0:
        drop = -move["dir"][2] * float(along(1., 2., .3, True) / go(.6))
        reserve = min(.02, .1 * clearance)
        return min(move["L"], math.floor(1e4 * (clearance - reserve) / drop) / 1e4)
    return move["L"]


def high_bends(w):
    """Move towards the destination before descending between waiting units.

    The ordinary detours go to the sides of the route, or vertically up
    and down. A transverse wall across the route calls for both forward
    displacement and lift. Try shorter bends first, in units of ROOM.
    """
    horizontal = np.array([w[0], w[1], 0.])
    distance = float(np.linalg.norm(horizontal))
    if distance <= ROOM or w[2] >= -ROOM: return []
    direction = horizontal / distance
    bends = [ROOM * (reach * direction + [0., 0., lift])
             for reach in (1.5, 2.5, 3.5, 4.5, 5.5) if reach * ROOM <= distance
             for lift in (1, 2, 3)]
    return [v.round(4).tolist() for v in sorted(bends, key=np.linalg.norm)]


def release_wait(x, obstacle, r):
    """Two sliders leave the same carrier along one axis.

    If the first one runs into the second before either can bend, try
    starting behind the obstruction once it has begun to move. The regular
    search and collision checks still apply if this attempt fails.
    """
    if (obstacle and obstacle.get("in") == x["in"] and obstacle.get("dir") == x.get("dir")
            and x["t"] < r < x["t"] + x.get("s", 0) * x["T"] and r < obstacle.get("t", 0)):
        # Mend tries every second delay. Start with the first of those
        # options that puts extraction behind the obstruction.
        return next((w for w in DELAY[::2] if x["t"] + w > obstacle["t"]), 0)
    return 0


def prior_hit(plan, n, faults, original):
    """A proved hit on the unchanged carrier path cannot be repaired by
    delaying a piece or bending its individual extraction. Reuse it only
    when both paths still have the same proof identity. A lock may follow
    a separate drawer's clock, so leave those cases to the normal search.
    """
    P = plan["pieces"]
    before = P[n]["t"] - TURNED - DT
    current = None

    def follows_lock(q):
        while q:
            if "lock" in P[q]: return True
            q = P[q].get("on")
        return False

    for r, a, b in faults:
        if r >= before or n not in (a, b): continue
        other = b if n == a else a
        pair = [n] if other == "floor~" else [n, other.rstrip("~")]
        if any(follows_lock(q) for q in pair): continue
        if current is None: current = ways(plan)
        if all(current[q] == original[q] for q in pair): return r, other
    return None


def unit_floor(path, ks, bottom):
    """A unit translates without turning. Its lowest assembled vertex follows its frame."""
    return float(path[ks, 2].min()) + bottom < -2e-4


def release_duration(first):
    """Seconds for the initial slide, at a mean speed near 150 mm/s."""
    return max(.001, round(first[1] / 150., 3)) if first else 0.


def release_unit(plan, name, first):
    """Apply the CAD's preliminary slide to the whole rigid group.

    The deck and IMU must move sideways before descending. Use a parent
    translation so pose(), the floor check, the camera and the proof all
    follow the same path. A zero stroke with an offset destination follows
    frame()'s easing curve and stops exactly at the prescribed offset.
    """
    units = plan["units"]
    move = units[name]
    if not first or move.get("stay"):
        return
    direction, mm = first
    lead = name + " (initial slide)"
    parent = move["in"]
    if parent == lead:
        parent = units[lead]["in"]
    elif lead in units and units[lead].get("initial_for") != name:
        raise ValueError(f"{lead} is already in the plan")
    duration = release_duration(first)
    start = round(move["t"] - duration, 4)
    if start < 0:
        raise ValueError(f"{name} would start before the plan")
    # This operation requires a stationary parent. Do not lose any of a
    # moving parent's translation by replacing it with a fixed destination.
    q = parent
    while q != "robot":
        carrier = units[q]
        if not carrier.get("stay") and carrier["t"] + carrier["T"] > start:
            raise ValueError(f"{name} needs {q} at rest before its initial slide")
        q = carrier["in"]
    if start < RISE[1]:
        raise ValueError(f"{name} needs the robot at rest before its initial slide")
    at = frame(plan, parent, np.array([start]))[0] + np.asarray(direction) * (mm / 1000.)
    units[lead] = {"in": parent, "t": start, "T": duration, "dir": direction,
                   "L": 0., "at": at.tolist(), "initial_for": name}
    move["in"] = lead


def schedule(B, free=False, faults=None):
    """Fills B.plan, from the finished robot to the last part on the floor. free: without looking for collisions.
    First the robot comes apart into its units and single parts, left and right side at the same time; the units hover over the places of their parts. Then the units come apart, one after the other.
    faults: what check() has found in B.plan: the pieces that are on their way then get another moment or another way, which is held against everything as finely as check() does. -> pieces that found none"""
    import time
    plan, P, U = B.plan, B.plan["pieces"], B.plan["units"]; pit = lambda d: PITCH[min(PITCH, key=lambda k: abs(k - d))] / 1e3; now = time.time(); inside, stuckon, lines, seat, flat, stuck, late = {}, {}, {}, {}, {}, [], {}; talk = os.environ.get("TALK")
    original = ways(plan) if faults is not None else None
    for q, (h, _) in B.riders.items(): stuckon.setdefault(h, []).append(q); P[q]["on"] = h; B.soft.add(frozenset((q, h)))

    def members(u):
        if u not in inside: inside[u] = [q for n, m in B.items(u) for q in (members(n) if B.Q.get(n) else [n] + stuckon.get(n, []))]
        return inside[u]
    at_ = {u: {q: k for k, (n, _) in enumerate(B.items(u)) for q in (members(n) if B.Q.get(n) else [n] + stuckon.get(n, []))} for u in ["robot", *(u for u in B.Q if u != "robot")]}      # place in the order of its unit
    lost = [n for n in P if n not in set(members("robot"))]; print(f"{len(P) - len(lost)} pieces in the sequence, {len(lost)} not: " + " ".join(lost[:60]), flush=True)
    trust = {q for u in B.Q for q, k in B.items(u) if not B.Q.get(q) and not k.get("extra") and k["how"] != "lay"}
    for k in B.J.get("locks", {}).values():
        up = {q: n for n, _ in B.items("robot") for q in (members(n) if B.Q.get(n) else [n])}
        for q in [*k["turns"], *k["slides"]]:
            if q in P and "on" not in P[q]: P[q]["lock"] = {"of": up[q], **({"slide": k["slides"][q]} if q in k["slides"] else {"at": k["at"], "turn": k["turn"]})}
    F = {n: (TURN @ np.array(x["R"]), TURN @ np.array(x["p"])) for n, x in B.L["pieces"].items() if "R" in x}; W = None if free else World(B, precise=faults is not None); leaves = lambda m: P[P[m]["on"]].get("t", 1e9) if "on" in P[m] else P[m].get("t", 1e9)      # when it leaves its unit

    def out(q, t=None):
        """Corners of a piece in the pose of the assembly: arms swung out."""
        t = B.tri[q] if t is None else t; a = arms(plan, B.body[q], np.array([99.0]))
        if a is None and "lock" in P[q]: d, w = lock({"units": {P[q]["lock"]["of"]: {"t": 0}}}, P[q], np.array([99.0])); return (d[0] + qrot(np.tile(w[0], (t.size // 3, 1)), t.reshape(-1, 3))).reshape(t.shape)
        return t if a is None else (a[0] + qrot(np.tile(a[1], (t.size // 3, 1)), t.reshape(-1, 3) - a[0])).reshape(t.shape)

    def beside(v, T, d): E = np.linalg.svd(d[None])[2][1:]; a, b = T.reshape(-1, 3) @ E.T, v @ E.T; return bool(((b.min(0) < a.max(0) + .015) & (b.max(0) > a.min(0) - .015)).all())

    def past(v, others, d):
        """How far a body with the corners v goes along d until it is beyond the others."""
        return max([float(np.ptp(v @ d))] + [min(.9, float((w @ d).max() - (v @ d).min())) for w in others if beside(w, v, d)])

    def corners(q):
        if q not in flat: flat[q] = out(q, B.hull(q)[None])[0]
        return flat[q]

    def round_(c, d, at, mid, v, far):
        """Way round what stands in the straight way: off the middle of its unit, or to one side, or over it, or under it."""
        x = at + v * np.clip((mid - at) @ v / max(v @ v, 1e-9), .2, .8); o = x - mid; o = o / np.linalg.norm(o) if np.linalg.norm(o) > .02 else d; side = np.cross(v, [0, 0, 1.0]); side = side / np.linalg.norm(side) if np.linalg.norm(side) > .02 else np.array([1.0, 0, 0])
        w = dict(out=o, line=d, left=side, right=-side, up=np.array([0, 0, 1.0]), down=np.array([0, 0, -1.0]), leftup=(side + [0, 0, 1]) / 1.4, rightup=([0, 0, 1] - side) / 1.4)[ROUND[(c - 1) % len(ROUND)]]; return (w * LAPS[min((c - 1) // len(ROUND), len(LAPS) - 1)][1] * min(1, .25 + .4 * far)).round(4).tolist()

    def fly(n, u, m, t, c=0):
        """One piece out of unit u from moment t on; c: which way round (0: the straight one)."""
        p = P[n]; p.update({"in": u}, t=round(t, 4))
        if m["how"] == "lay": p.update(lay=1, T=round(.12 + .3 * float(np.linalg.norm(np.diff(B.wire[n][0], axis=0), axis=1).sum()), 3)); return
        R, f = F[n]; d = np.array(m["dir"], float); d /= np.linalg.norm(d); screw = B.kind[n] == "fastener"; k, h = 2.0 + .5 * (c % 3), (1.0, 1.4, 1.9)[c % 3]; on = "on" in p
        if n not in lines: lines.clear(); lines[n] = past(B.hull(n), [B.hull(p["on"])], d) if on else past(corners(n), [corners(q) for q in members(u) if q != n and at_[u][q] > at_[u][n]], d)
        L = lines[n] + (.012 if screw else .02) + (min(.15, B.rad[n]) + .05 * (c // 9) if on else 0 if screw else LAPS[max(0, c - 1) // len(ROUND)][0] * min(.15, .5 * B.rad[n]))      # later tries: further out along the line before it turns
        p.update(s=.3, k=k, dir=d.round(5).tolist(), q=quat(R).round(7).tolist(), floor=(R @ B.mid[n] + f).round(6).tolist(), L=round(L / float(go(k * .3 * (1 - AWAY * bool(m.get("first"))))), 4))
        base = pose(plan, p["on"], t) if on else None; mid = frame(plan, u, np.array([t]))[0]; at = B.mid[n] + d * L + mid if base is None else (base[0] + qrot(base[1], (B.mid[n] + d * L)[None]))[0]; v = np.array(p["floor"]) - at; far = float(np.linalg.norm(v))
        p.update(T=round(.62 + .3 * far + L / 1.6 + (.15 if m.get("first") else 0), 3), H=round(min(.6, h * (.18 + .25 * far)), 3), by=[0, 0, 0] if not c else round_(c, d if base is None else qrot(base[1], d[None])[0], at, mid, v, far))
        if u != "robot" and d[2] < -.3 and not on: p["stop"] = 1        # the floor is near: it slows down at the end of its line
        if m.get("first"): p["first"] = [m["first"][0], m["first"][1] / 1e3]
        if m["how"] == "screw": j = B.joint(n); x = pit(j.get("d", 4)); p.update(axis=(np.array(m["first"][0]) if m.get("first") else d).tolist(), turn=1, pitch=x, thread=round(max(1, round(min(float(np.ptp(B.hull(n) @ d)), 2 * j.get("d", 4) / 1e3) / x)) * x, 6))      # whole turns

    def way(n, x, s):
        """Steps of this way, and who has his proof already: what leaves the same unit later stands still beside the line that sequence.py has proven."""
        prefix = U.get(x["in"], {})
        if prefix.get("initial_for") == n:
            ks = np.arange(int(prefix["t"] / DT), min(int((x["t"] + x["T"]) / DT) + 2, len(W.r)))
            return ks, np.zeros((1, len(ks)), bool)
        if n not in seat: u = x["in"]; k = at_[u].get(n, None) if n in P else min(at_[u][q] for q in members(n)); seat.clear(); seat[n] = np.array([at_[u].get(m, -1) > k and m in trust and (n in trust or n in B.Q) for m in W.N])
        h = P[x["on"]] if "on" in x else None; ks = np.arange(int((min(x["t"], h["t"] + RIDE * h["T"]) if h else x["t"]) / DT), min(int((x["t"] + x["T"]) / DT) + 2, len(W.r))); return ks, seat[n][:, None] & (W.r[ks] <= x["t"] + s * x["T"])[None]

    def clash(n):
        """First thing in the way of a piece and of what is stuck on it."""
        x = P[n]
        if x.get("lay"):                                         # only the bit on the floor is new
            p, q = B.where(plan, n + "~", W.r); ks = np.arange(int(x["t"] / DT) + 1, len(W.r), 8); own = np.array([m in (n, n + "~") for m in W.N])[:, None] | np.zeros((1, len(ks)), bool); return W.hits(B.model(n + "~"), (W.lo[W.i[n + "~"]], W.hi[W.i[n + "~"]]), p + B.mid[n + "~"], B.rad[n + "~"], p, q, ks, own)
        on = "on" in x; ks, free = way(n, x, x["s"]); rub = on and frozenset((n, x["on"], "rubber")) in B.soft; team = [n] + stuckon.get(n, []); own = np.array([m in team for m in W.N])[:, None]; free = own | (free if not on else np.array([m == x["on"] for m in W.N])[:, None] & (W.r[ks] <= peeled(x, rub))[None])
        for g in team:                                           # what is stuck on it may come off from RIDE on; then it is looked at by itself
            p, q = B.where(plan, g, W.r); h = B.hull(g); m_ = slice(None) if g == n else slice(int((ks <= (x["t"] + RIDE * x["T"]) / DT).sum())); K = ks[m_][::3]; w = np.stack([q[K, 1] * q[K, 3] - q[K, 0] * q[K, 2], q[K, 2] * q[K, 3] + q[K, 0] * q[K, 1], .5 - q[K, 1] ** 2 - q[K, 2] ** 2], 1); z = p[K, 2] + 2 * (w @ h.T).min(1)
            if z.min() < -2e-4: return 0, f"floor {1e3 * z.min():.0f} mm"
            if bad := W.hits(B.model(g), (W.lo[W.i[g]], W.hi[W.i[g]]), p + qrot(q, np.tile(B.mid[g], (len(p), 1))), B.rad[g], p, q, ks[m_], free[:, m_], [x["on"]] if on else () if n in trust else B.grip(n)): return bad
            if bad := W.over(g, x["t"] + x["T"], team): return bad
        return None

    def try_(n, put, test, t, wait=0):
        """Tries moments and ways until one is free; keeps the first one if none is."""
        best, i, c = None, 0, 0
        for k in range(1 if free else TRY + bool(wait)):
            w = wait if wait and k == 0 else DELAY[i]; put(t + w, c); x = P if n in P else U; bad = None if free else test()
            if bad and (best is None or bad[0] - t - w > best[2]): best = dict(x[n]), bad, bad[0] - t - w      # the one that comes furthest, should none be free
            if not bad: break
            if n in WATCH: print(f"    {n} t + {w:.3f} way {c}: {bad}")
            if wait and k == 0: continue
            # All remaining attempts start at this moment or later. A hit
            # before that is on the unchanged carrier path. Keep the fault.
            # Locks can start turning TURNED seconds before the extraction.
            if faults is not None and 0 < bad[0] < t + w - TURNED - DT: break
            o = bad[1].rstrip("~"); y = P.get(o); moving = y and leaves(o) - .05 < bad[0] < leaves(o) + y.get("T", 1)      # something on its way: wait; something that stands: go round it
            moving = moving and faults is None                   # mending: all ways round before it starts later, for what it held waits for it
            c = c + 1 if not moving and c < (len(ROUND) * (len(LAPS) if B.rad[n] > .2 else 3) if n in P else 3 * len(ASIDE) - 1) else 0; i += (1 if moving else 2) * (c == 0)
            if i >= len(DELAY): break
        if bad: x[n].clear(); x[n].update(best[0]); stuck.append((n, best[1], bad)); w = 0
        if talk: print(f"  {n}: {'NOT FREE' if bad else 'free'} at r = {x[n]['t']:.2f}, asked {t:.2f}, try {k + 1}, in the way {best and best[1]}, last {bad}", flush=True)
        return w

    def unit(n, u, m, t):
        """A whole unit goes to hover over the floor places of its parts."""
        M = members(n); at = np.mean([F[q][0] @ B.mid[q] + F[q][1] for q in M if q in F], 0); d = np.array(m["dir"], float); d /= np.linalg.norm(d); T = np.concatenate([out(q) for q in M]); box = T.min((0, 1)), T.max((0, 1)); mid = (box[0] + box[1]) / 2; at = np.array([at[0], at[1], 0]) - mid * [1, 1, 0] 
        out_ = lambda q: np.concatenate([corners(x) for x in (members(q) if B.Q.get(q) else [q])]); down = [(q, -k["dir"][2] / np.linalg.norm(k["dir"]), np.array(k["dir"]) / np.linalg.norm(k["dir"])) for q, k in B.items(n) if k["how"] != "lay" and k["dir"][2] < -.3]; nr = lambda q: at_[n][members(q)[0] if B.Q.get(q) else q]
        low = [1.4 * past(out_(q), [corners(o) for o in M if at_[n][o] > nr(q)], d2) * z - out_(q)[:, 2].min() for q, z, d2 in down]; at = at + [0, 0, max([HOVER - box[0][2]] + [x + .08 for x in low])]      # high enough for what comes out at the bottom
        for q in M: P[q]["in"] = n
        v = np.concatenate([corners(q) for q in M]); L = past(v, [corners(q) for q in members(u) if at_[u][q] > at_[u][M[0]]], d) + .03; rad = float(np.linalg.norm(T.reshape(-1, 3) - mid, axis=1).max()); model = None if free else B.mesh(np.concatenate([out(q, B.thin(q)) for q in M])); own = None if free else np.array([q in set(M) for q in W.N])[:, None]

        looks = []

        def put(t, c):
            if u != "robot" and B.items(u)[-1][0] == n: U[n] = {"in": u, "t": round(t, 4), "T": .001, "dir": d.round(5).tolist(), "L": 0.0, "stay": 1}; return      # the last one stays where the unit hovers
            g = at + [*ASIDE[c // 3 % len(ASIDE)], .15 * (c % 3)]; U[n] = dict({"in": u}, t=round(t, 4), T=round(.8 + L / 2.5 + .1 * (c > 0), 3), dir=d.round(5).tolist(), L=round(L, 4), at=g.round(4).tolist(), **({"stop": 1} if u != "robot" and d[2] < -.3 else {}))
            release_unit(plan, n, m.get("first"))
            f = frame(plan, U[n]["in"], np.array([t]))[0]
            U[n]["L"] = unit_stroke(U[n], f[2] + box[0][2])
            if c: a = f + mid + d * U[n]["L"]; w = g + mid - a; U[n]["by"] = round_(c, d, a, f, w, float(np.linalg.norm(w)))

        def test():
            p = frame(plan, n, W.r); q = np.tile([1.0, 0, 0, 0], (len(p), 1)); ks, free_ = way(n, U[n], .3)
            bad = (0., "floor~") if unit_floor(p, ks, box[0][2]) else W.hits(model, box, p + mid, rad, p, q, ks, own | free_)
            looks.append(bad)
            if bad or not U[n]["L"] or len(looks) > 3 * len(ASIDE): return bad
            for v_ in {P[q]["in"] for q in members(u) if q not in M and "t" not in P[q]} - {u}:      # room for the ways of the parts between it and the other units of the same whole that hover there
                w_ = frame(plan, v_, W.r[-1:])[0]; T_ = np.concatenate([corners(q) for q in members(v_)]) + w_
                if (np.maximum(T_.min(0) - box[1] - p[-1], box[0] + p[-1] - T_.max(0)) < ROOM).all(): return W.r[-1], "near " + v_
            if u != "robot" and (rest := [q for q in members(u) if q not in M and "t" not in P[q] and P[q]["in"] == u]):      # and between it and what is left of its own whole: the wheel's ring still has to come out past the star
                w_ = frame(plan, u, W.r[-1:])[0]; T_ = np.concatenate([corners(q) for q in rest]) + w_; far_ = float(np.clip(.9 * max(B.rad[q] for q in rest), ROOM, .28))
                if (np.maximum(T_.min(0) - box[1] - p[-1], box[0] + p[-1] - T_.max(0)) < far_).all(): return W.r[-1], "near what is left of " + u
        t += release_duration(m.get("first"))
        w = try_(n, put, test, t)
        if W: [W.put(q) for q in M]
        return w

    def pads(n, u):
        """Takes pads and labels off their host, on its way or on the floor."""
        for g in stuckon.get(n, []):
            best, h = None, P[n]
            for w, d, c in ((w, d, c) for w in (.4, .5, RIDE, .7, .8, .9, 1.0, 1.1, 1.3, 1.6, 2.0) for d in B.riders[g][1] for c in range(18)):
                lines.clear(); fly(g, u, dict(how="slide", dir=d), h["t"] + w * h["T"], c); seat.clear(); bad = None if free else clash(g); best = best or (dict(P[g]), bad)
                if g in WATCH: print(f"    {g} at {w} of its host's way, along {d}, way {c}: {bad}")
                if not bad: break
            if bad: P[g].clear(); P[g].update(best[0]); stuck.append((g, best[1], bad)); talk and print(f"  {g} on {n}: NOT FREE, first in the way {best[1]}, last {bad}", flush=True)
            if W: W.put(g)
    step = {True: ((.1, .11), (.045, .045), (0, .02)), False: ((.1, .05), (.045, .025), (0, .012))}; after = {}; sub = []; done = 0
    for s_ in B.soft:
        for c, g in (list(s_), list(s_)[::-1]) if len(s_) == 2 else ():      # a cable goes before what holds it
            if c in B.wire: after.setdefault(g, []).append(c)

    def waits(n, before):
        """Unit in whose neighbourhood a piece finds no way, and that comes apart later: then the piece and the rest of its unit wait for it."""
        b = stuck[-1][2] if stuck and stuck[-1][0] == n else None; v = P.get(b[1].rstrip("~"), {}) if b else {}; i = next((i for i in range(k + 1, len(sub)) if "t" not in v and sub[i][0] == v.get("in")), None)
        if i is None or v["in"] == before["in"] or (n, v["in"]) in late: return None
        late[n, v["in"]] = 1; stuck.pop(); P[n].clear(); P[n].update(before); return i

    def room(t):
        """First moment from t on at which not too many are on their way already."""
        A = np.array([(x["t"], x["t"] + x["T"]) for x in P.values() if "t" in x and not x.get("lay")]).reshape(-1, 2)
        while (n := (A[:, 0] <= t) & (A[:, 1] > t) | (A[:, 0] > t) & (A[:, 0] < t + .5)).sum() >= CROWD: t = float(np.sort(A[n, 1])[max(0, int(n.sum()) - CROWD)]) + DT
        return t

    def apart_(u, t0, start=0):
        """All of unit u, from the moment t0 on, or what is left of it -> when it is done"""
        nonlocal done
        clock = dict(L=t0, R=t0); last = None
        for no, (n, m) in enumerate(B.items(u)):
            if no < start: continue
            M = members(n) if B.Q.get(n) else [n] + stuckon.get(n, []); y0, y1 = min(B.tri[q][..., 1].min() for q in M), max(B.tri[q][..., 1].max() for q in M); S = "LR" if u != "robot" or y0 < -.02 and y1 > .02 else "L" if y1 > .02 else "R"
            kind = (m["how"], m.get("step"), tuple(np.round(m["dir"], 3)), S) if m["how"] != "slide" else (m["what"], S); same = last and last[0] == kind; t = last[1] if same else max(clock[k] for k in S)      # screws of one step go together
            t = max([t] + [P[c]["t"] + P[c]["T"] for q in M for c in after.get(q, []) if "t" in P[c] and c not in M]); seat.clear(); lines.clear(); done += 1
            if u != "robot": t = room(t)
            if B.Q.get(n): w = unit(n, u, m, t); sub.append((n, U[n]["t"] + .45 * U[n]["T"], NEXT * len(sub) if u == "robot" else 0, 0)); size = 1
            else:
                before = dict(P[n], **{"in": u}); w = try_(n, lambda t, c: fly(n, u, m, t, c), lambda: clash(n), t); size = B.rad[n]
                if u != "robot" and (i := waits(n, before)) is not None: sub.insert(i + 1, (u, 0, 0, no)); talk and print(f"  {n} and the rest of {u} wait for {sub[i][0]}", flush=True); break
                if W: W.put(n)
                pads(n, u)
            last = (kind, t); g = next(x for a, x in step[u == "robot"] if size >= a)
            for k in S: clock[k] = max(clock[k], t + g + min(w, .1) * (not same))
            if done % 50 == 0: print(f" {done} moves, r = {t:.2f} s, {len(stuck)} not free, {time.time() - now:.0f} s", flush=True)
        return max(clock.values())
    if faults is not None:
        def fine(L, span=None):
            """The first two that go through each other, one of them in L; span: only between these moments."""
            # Restrict the broad phase to the requested interval. meet still
            # receives the complete time base and the same mask on that grid.
            sl = slice(W.r.searchsorted(span[0]), W.r.searchsorted(span[1], "right")) if span else slice(None)
            C = W.c[:, sl]
            for g in L:
                i = W.i[g]; near = np.linalg.norm(C - C[i][None], axis=2) < (W.rad + W.rad[i] + .004)[:, None]; X = W.p[i], W.q[i]
                mask = np.zeros(len(W.r), bool)
                for j in np.flatnonzero(near.any(1)):
                    if j == i or W.N[j] == g + "~" or W.N[j] + "~" == g or span and W.N[j].rstrip("~") in L: continue
                    mask[sl] = near[j]
                    t, _ = meet(B, plan, g, W.N[j], W.r, mask, .0015, X, (W.p[j], W.q[j]), TOUCH / 2)
                    if t is not None: return t, W.N[j]
            return None

        def again(n):
            if bad := clash(n): return bad
            W.put(n); [W.put(g) for g in stuckon.get(n, [])]; return fine([n] + stuckon.get(n, []))

        def around(n):
            """A unit goes round what is in its way to the place where it hovers: same moments, same place, so that nothing after it changes. -> is there such a way"""
            u, M, x = U[n]["in"], members(n), U[n]; T = np.concatenate([out(q) for q in M]); mid = (T.min((0, 1)) + T.max((0, 1))) / 2; rad = float(np.linalg.norm(T.reshape(-1, 3) - mid, axis=1).max()); d = np.array(x["dir"]); old = x.copy(); f = frame(plan, u, np.array([x["t"]]))[0]
            box = T.min((0, 1)), T.max((0, 1))
            x["L"] = unit_stroke(x, f[2] + box[0][2])
            w = np.array(x["at"]) - f - d * x["L"]
            model = B.mesh(np.concatenate([out(q, B.thin(q)) for q in M])); own = np.array([q in set(M) for q in W.N])[:, None]; far = float(np.linalg.norm(w))
            start = 0 if x["L"] != old["L"] else 1
            bends = [round_(c, d, f + mid + d * x["L"], f, w, far) if c else [0, 0, 0]
                     for c in range(start, len(LAPS) * len(ROUND) + 1)]
            for c, bend in enumerate(bends + high_bends(w), start):
                x["by"] = bend
                p = frame(plan, n, W.r); ks, free_ = way(n, x, .3)
                bad = (0., "floor~") if unit_floor(p, ks, box[0][2]) else W.hits(model, box, p + mid, rad, p, np.tile([1.0, 0, 0, 0], (len(p), 1)), ks, own | free_)
                if not bad: [W.put(q) for q in M]; bad = fine(M, (x["t"], x["t"] + x["T"]))
                if n in WATCH: print(f"    {n} way {c}: {bad}", flush=True)
                if not bad: return True
                # All bends are multiplied by S, which is exactly zero in
                # the initial straight section. Its collisions remain faults.
                if 0 < bad[0] < x["t"] + .3 * x["T"] - DT: break
            x.clear(); x.update(old); [W.put(q) for q in M]; return False

        def riding(q, r):
            """The unit that carries this piece at this moment."""
            u = P[q]["in"]; o = None
            while u != "robot":
                if not U[u].get("stay") and not U[u].get("initial_for") and U[u]["t"] - .01 <= r <= U[u]["t"] + U[u]["T"] + .01: o = u if o is None or U[u]["t"] > U[o]["t"] else o
                u = U[u]["in"]
            return o
        new, units, blocked = [], [], set()
        for r, a, b in sorted(faults):
            # The floor is a fixed obstacle. Only the real piece or its carrier can move.
            pieces = [q.rstrip("~") for q in (a, b) if q != "floor~"]
            moving = (q for q in pieces if "t" in P[q] and P[q]["t"] - .01 <= r <= P[q]["t"] + P[q]["T"] + .01)
            n = max(moving, key=lambda q: (q not in B.wire, "on" not in P[q], P[q]["t"]), default=None)
            if n in new or n in blocked: continue
            if n is None and (V := sorted({v for q in pieces if (v := riding(q, r))}, key=lambda v: -U[v]["t"])):      # two units, or a unit and what stands in its way
                if not set(V) & set(units):
                    v = next((v for v in V if around(v)), None); units.extend(V); print(f"  {a} / {b} at {r:.3f} s: " + (f"{v} goes round" if v else f"no other way for {', '.join(V)}"), flush=True)
                    if not v: stuck.append((V[0], (r, b), None))
                continue
            if n is None or n in B.wire or "on" in P[n]: stuck.append((n or a, (r, b), None)); print(f"  {a} / {b} at {r:.3f} s: not one piece on its own way", flush=True); continue
            if earlier := prior_hit(plan, n, faults, original):
                blocked.add(n); stuck.append((n, earlier, None))
                print(f"  {n} already hits {earlier[1]} at {earlier[0]:.3f} s before extraction at {P[n]['t']:.3f} s", flush=True)
                continue
            obstacle = next((P[q] for q in pieces if q != n), None)
            wait = release_wait(P[n], obstacle, r)
            u = P[n]["in"]; m = dict(next(m for q, m in B.items(u) if q == n)); seat.clear(); lines.clear()
            try_(n, lambda t, c: fly(n, u, m, t, c), lambda: again(n), P[n]["t"], wait)
            W.put(n); pads(n, u); new.append(n)
        plan["end"] = round(max(x["t"] + x["T"] for x in P.values() if "t" in x), 3); print(f"{len(new)} pieces and {len(units)} units have a new way, {len(stuck)} not mended: " + "; ".join(f"{n} meets {b[1]} at {b[0]:.2f} s" for n, b, _ in stuck)); return [n for n, *_ in stuck]
    k = -1; T1 = apart_("robot", FIRST); plan["units_from"] = round(T1, 3); print(f" the robot is in its units at r = {T1:.2f} s", flush=True); k = 0
    if os.environ.get("ONLY") == "units": raise SystemExit(f"{len(stuck)} not free: {stuck}")
    while k < len(sub): n, t, x, no = sub[k]; seat.clear(); lines.clear(); apart_(n, max(T1 - OVER + x, t, *(P[q]["t"] for q, _ in B.items(n)[:no] if "t" in P.get(q, {}))), no); k += 1
    plan["end"] = round(max(x["t"] + x["T"] for x in P.values() if "t" in x), 3); print(f"{len(stuck)} not free: " + "; ".join(f"{n} meets {b[1]} at {b[0]:.2f} s" for n, b, _ in stuck)); plan["left"] = [n for n, *_ in stuck]; return plan


# ------------------------------------------------------------------------------------------------- the proof
def check(B, plan, step=.0015, share=(0, 1), only=None):
    """Every pair of pieces from the closed robot to the floor, looked at whenever one has moved by at most `step` against the other, or by as much as they are apart. Pieces are thinner by THIN all round, so that lying against
    something is no fault. Two that hold each other in the finished robot (thread, press fit, clip, a cable and its holder) may do so until they have come apart once.
    share (i, n): this program does every n-th piece; only: pairs with one of these. -> faults [(r, piece, piece)], number of pairs, number of looks, touches: as the faults, but nowhere deeper than TOUCH"""
    r = np.arange(0, plan["end"] + DT, DT); N = list(B.tri); X = {n: B.where(plan, n, r) for n in N}; C = np.array([X[n][0] + qrot(X[n][1], np.tile(B.mid[n], (len(r), 1))) for n in N]); rad = np.array([B.rad[n] for n in N]); bad, small, pairs, looks = [], [], 0, 0; only = set(only) if only is not None else None
    for i in range(share[0], len(N), share[1]):
        near = np.linalg.norm(C[i + 1:] - C[i][None], axis=2) < (rad[i + 1:, None] + rad[i] + 2 * step)
        for j in np.flatnonzero(near.any(1)) + i + 1:
            if only is not None and N[i].rstrip("~") not in only and N[j].rstrip("~") not in only: continue
            t, k = meet(B, plan, N[i], N[j], r, near[j - i - 1], step, X[N[i]], X[N[j]]); pairs += k > 0; looks += k
            if t is not None: q, _ = meet(B, plan, N[i], N[j], r, near[j - i - 1], step, X[N[i]], X[N[j]], TOUCH / 2); (small if q is None else bad).append((round(t if q is None else q, 4), N[i], N[j]))
    return bad, pairs, looks, small


def meet(B, plan, n, m, r, near, step, X, Y, by=THIN):
    """Follows two pieces over the moments r wherever they are `near` each other; X, Y: their places and turns then -> (first moment they go through each other or None, number of looks)"""
    f = B.fcl; rq, dq = f.CollisionRequest(), f.DistanceRequest(); con = np.array([1, -1, -1, -1.0]); rel = lambda p, q, P, Q: (qrot(Q * con, p - P), qmul(Q * con, q))      # the first piece seen from the second
    a, b = rel(*X, *Y); c = a + qrot(b, np.tile(B.mid[n], (len(r), 1))); d = np.zeros(len(r)); d[1:] = np.linalg.norm(np.diff(c, axis=0), axis=1) + 2 * np.arccos(np.clip(np.abs((b[1:] * b[:-1]).sum(1)), 0, 1)) * B.rad[n]; d[d < 1e-7] = 0
    moves = np.append((d[1:] > 0) & (d[1:] < 9) & (near[1:] | near[:-1]), False); looks, k, K = 0, 0, len(r) - 1
    if not moves.any(): return None, 0
    A, Z = (f.CollisionObject(x, f.Transform()) for x in B.pair(n, m, by)); pair = frozenset((n, m)); P = plan["pieces"]; gone = np.cumsum(d)
    rub = next((peeled(P[x], frozenset((n, m, "rubber")) in B.soft) for x, y in ((n, m), (m, n)) if P.get(x, {}).get("on") == y), None); hold = pair in B.soft or f.collide(A, Z, rq, f.CollisionResult()) > 0
    if pair in B.snap: rub = float(r[np.searchsorted(gone, B.snap[pair]).clip(0, K)])
    while k < K:
        if not moves[k]: v = np.flatnonzero(moves[k:]); k = k + int(v[0]) if len(v) else K; continue
        A.setTransform(f.Transform(b[k], a[k])); far = f.distance(A, Z, dq, f.DistanceResult()); looks += 1
        if far > 2 * step:                                       # nothing can meet before one of them has moved as far as they are apart
            hold = False; q = int(np.searchsorted(gone, gone[k] + far - step, "right")) - 1
            if q > k: k = q; continue
        k += 1; u = max(1, math.ceil(d[k] / step)); t = r[k - 1] + (r[1] - r[0]) * np.arange(1, u + 1) / u; aa, bb = rel(*B.where(plan, n, t), *B.where(plan, m, t))
        for y in range(u):
            A.setTransform(f.Transform(bb[y], aa[y])); looks += 1; hit = f.collide(A, Z, rq, f.CollisionResult()) > 0
            if rub and t[y] <= rub: continue                     # it is just being peeled off (a grommet: squeezed out of its wall) or snaps out
            if not hit: hold = False
            elif not hold: return float(t[y]), looks
    return None, looks


# what is proven: robot_proof.json {"layout": {"key", "faults"}, "build": {"key", "step", "ways", "faults"}}
PROOF = "robot_proof.json"
sha = lambda *x: hashlib.sha1("|".join(x).encode()).hexdigest()[:16]


def key(kind):
    """What a proof belongs to: these files and, for the plan, this way of reading it."""
    import inspect
    o = [str(FS.sha(os.path.join(FS.ROBOT, n))) for n in ("robot.glb", "parts.json", "robot_layout.json")] + [json.dumps(json.load(open(f))) for f in [os.path.join(FS.ROBOT, "joined.json")] if os.path.exists(f)]
    if kind == "build": o += [str(FS.sha(os.path.join(FS.ROBOT, "sequence.json")))] + [inspect.getsource(g) for g in (pose, frame, arms, lock, ease, go, along, peeled, slerp, qrot, qmul, meet, check, Build.where, Build.turning, Build.thin, Build.pair, cut, middle, tube)] + [str(c) for c in (LIFT, SWING, PIV, RISE, OPEN, AWAY, THIN, ROTOR, DT, FITS, TOUCH, TURNED, PLUNGER[0].pattern, [(a.pattern, b) for a, b in SPRING])]
    return sha(*o)


def key_for_extras(tri):
    return [sorted(tri), key("layout"), FS.sha(__file__)]


def ways(plan):
    """What the way of each piece follows from: its own entry, its host's, its units'."""
    def chain(n): x = plan["pieces"][n]; u = x["in"]; o = [json.dumps(x, sort_keys=True)] + (chain(x["on"]) if "on" in x else []); return o + [json.dumps(y, sort_keys=True) for y in up(u)]
    def up(u): return [] if u == "robot" else [plan["units"][u], *up(plan["units"][u]["in"])]
    return {n: sha(str(plan["z0"]), *chain(n)) for n in plan["pieces"]}


def record(kind=None, value=None):
    """Reads what is proven, or writes one entry."""
    p = os.path.join(FS.ROBOT, PROOF); o = json.load(open(p)) if os.path.exists(p) else {}
    if kind: o[kind] = value; json.dump(o, open(p + ".new", "w"), indent=0); os.replace(p + ".new", p)
    return o


def proven(kind, step=.0015):
    """Faults of the plan or of the layout as they lie in ROBOT. Ends the program if there is no finished proof or it is of other files."""
    o = record().get(kind)
    if not o: raise SystemExit(f"{kind}: there is no proof in {os.path.join(FS.ROBOT, PROOF)}")
    if o["key"] != key(kind): raise SystemExit(f"{kind}: the proof is of another robot, another plan or another way of counting")
    if kind == "build":
        if o["step"] > step + 1e-9: raise SystemExit(f"build: proven in steps of {1e3 * o['step']} mm only, {1e3 * step} are asked for")
        if o["ways"] != ways(json.load(open(os.path.join(FS.ROBOT, OUT)))): raise SystemExit("build: the plan has changed since its proof")
    return o["faults"]


def since(step):
    """What there is to prove: the pieces with a new way since the last proof of the same files (None: all of them), and what that one found between the others."""
    plan = json.load(open(os.path.join(FS.ROBOT, OUT))); W = ways(plan); k = key("build"); old = record().get("build", {})
    if old.get("key") != k or old["step"] > step + 1e-9 or set(old["ways"]) != set(W): return plan, dict(key=k, step=step, ways=W), None, [], []
    only = {n for n in W if W[n] != old["ways"][n]}; return plan, dict(key=k, step=step, ways=W), only, *([x for x in old[q] if len(x) > 2 and not {x[1].rstrip("~"), x[2].rstrip("~")} & only] for q in ("faults", "touches"))


def prove(step, cores, part=0, parts=1):
    """The proof of the whole plan. Is there one of the same files with the same step already, only the pieces whose ways have changed since are held against all others again.
    parts > 1: only this part of the pairs, into a file of its own; total() puts them together. So it runs on as many processors as there are."""
    if not (0 < step and cores >= 1 and 0 <= part < parts):
        raise SystemExit("use a positive step and worker count and 0 <= part < parts")
    from multiprocessing import get_context
    global WORK
    import time
    B = Build(); B.extras(); plan, head, only, _, _ = since(step); [B.model(n) for n in B.tri]; under = {}
    if only is not None: print(f"{len(only)} pieces have a new way since the last proof", flush=True)
    low, rs = [], np.arange(0, plan["end"], .02)                # lowest corner of every piece over the floor
    for n in B.tri if not part else ():
        if n in B.wire or n[-1] == "~": continue
        p, q, _ = pose(plan, n, rs); z = p[:, 2] + 2 * (np.stack([q[:, 1] * q[:, 3] - q[:, 0] * q[:, 2], q[:, 2] * q[:, 3] + q[:, 0] * q[:, 1], .5 - q[:, 1] ** 2 - q[:, 2] ** 2], 1) @ B.hull(n).T).min(1); low.append((float(z.min()), n, float(rs[z.argmin()])))
        if z.min() < -5e-4: under[n] = [round(low[-1][2], 3), n, "floor~"]
    # check() evaluates each trajectory on the full time grid before visiting
    # its subset of pairs. Give each worker one strided subset, so it only pays
    # this cost once. Across all parts the first indices still partition range(N).
    m = cores * parts; WORK = (B, plan, step, m, only); o, t0 = [], time.time(); mine = range(part, m, parts) if only is None or only else []
    with get_context("fork").Pool(cores) as pool:
        for x in pool.imap_unordered(job, mine, 1): o.append(x); print(f"  share {len(o)} of {len(mine)}, {time.time() - t0:.0f} s, {sum(len(y[0]) for y in o)} faults so far", flush=True)
    r = dict(head, share=share_stamp(part, parts, only), faults=[list(b) for x in o for b in x[0]] + list(under.values()), touches=[list(b) for x in o for b in x[3]], pairs=sum(x[1] for x in o), looks=sum(x[2] for x in o), low=min(low)[0] if low else 9.0)
    if parts == 1: return total(step, [r])
    json.dump(r, open(os.path.join(FS.ROBOT, f"proof_{part}of{parts}.json"), "w")); print(f"part {part + 1} of {parts}: {len(r['faults'])} faults, {time.time() - t0:.0f} s"); return True


def share_stamp(part, parts, only):
    """Bind this work to the selected pairs as well as the trajectories.

    A partial recheck and an exhaustive run can have the same head. They
    may not be interchanged when joining the proofs on another machine.
    """
    return dict(part=part, parts=parts, only=None if only is None else sorted(only),
                checker=FS.sha(__file__), plan=FS.sha(os.path.join(FS.ROBOT, OUT)))


def check_shares(rows, only):
    if not rows or any(row.get("share") != share_stamp(i, len(rows), only) for i, row in enumerate(rows)):
        raise SystemExit("missing, duplicate, stale or incompatible shares of the assembly proof")


def total(step, L):
    """Puts the parts of a proof together and writes it down. -> is it clean"""
    _, head, only, kept, light = since(step)
    check_shares(L, only)
    if any({k: x[k] for k in head} != head for x in L): raise SystemExit("the parts of the proof are of other files, or of another plan")
    bad, small = (sorted([b for x in L for b in x[k]] + old, key=lambda b: (b[0], b[1:])) for k, old in (("faults", kept), ("touches", light)))
    print(f"{len(bad)} faults in {sum(x['pairs'] for x in L)} pairs, {sum(x['looks'] for x in L)} looks, relative steps of at most {1e3 * step} mm; lowest point {1e3 * min(x['low'] for x in L):.2f} mm above the floor")
    for t, a, b in bad[:60]: print(f"  {t:.3f} s: {a} / {b}")
    print(f"and {len(small)} pairs that touch, nowhere deeper than {1e3 * TOUCH:.1f} mm: " + "; ".join(f"{a} / {b}" for _, a, b in small))
    record("build", dict(head, faults=bad, touches=small)); return not bad


def join():
    """What still goes through something after mending comes in already joined to a neighbour: joined.json {piece: neighbour}; robot_layout.py lays the two down as one, then plan and proof again. -> faults that this cannot help"""
    f = os.path.join(FS.ROBOT, "joined.json"); old = json.load(open(f)) if os.path.exists(f) else {}; faults = proven("build", 1.0); B = Build(); B.extras(); P = json.load(open(os.path.join(FS.ROBOT, OUT)))["pieces"]; new, left = {}, []; fc = B.fcl
    for r, a, b in faults:
        L = [n for n in (a.rstrip("~"), b.rstrip("~")) if n in P and n not in B.wire and "t" in P[n] and P[n]["t"] - .01 <= r <= P[n]["t"] + P[n]["T"] + .01]
        if set(L) & set(new): continue
        n = max(L, key=lambda n: ("on" in P[n], -B.rad[n]), default=None)      # a label or pad, else the smaller one
        if n is None: left.append((r, a, b)); continue
        if "on" in P[n]: new[n] = P[n]["on"]; continue
        o = fc.CollisionObject(B.model(n), fc.Transform()); lo, hi = B.tri[n].min((0, 1)) - .002, B.tri[n].max((0, 1)) + .002; near = []
        for m in P:
            if m == n or m in B.wire or m in new or m in old or B.kind[m] == "fastener" or m.startswith("cells") or (B.tri[m].min((0, 1)) > hi).any() or (B.tri[m].max((0, 1)) < lo).any(): continue
            d = fc.distance(o, fc.CollisionObject(B.model(m), fc.Transform()), fc.DistanceRequest(), fc.DistanceResult())
            if d < .001: near.append((frozenset((n, m)) in B.links, P[m]["in"] == P[n]["in"], B.rad[m], m))
        if near: new[n] = max(near)[3]
        else: left.append((r, a, b))
    json.dump({**old, **new}, open(f, "w"), indent=0); print(f"{len(new)} pieces come in joined to a neighbour: " + "; ".join(f"{n} on {h}" for n, h in new.items()) + f"; {len(left)} faults that joining does not help: " + "; ".join(f"{a} / {b} at {r:.2f} s" for r, a, b in left)); return left


def job(i): B, plan, step, n, only = WORK; return check(B, plan, step, (i, n), only)


def main():
    import time
    if "check" in sys.argv: a = sys.argv[sys.argv.index("check") + 1:]; sys.exit(0 if prove(float(a[0]) / 1e3 if a else .0015, *(int(x) for x in a[1:])) else 1)      # check [mm] [cores] [part, from 0] [parts]
    if "join" in sys.argv: sys.exit(1 if join() else 0)
    if "total" in sys.argv: a = sys.argv[sys.argv.index("total") + 1:]; sys.exit(0 if total(float(a[0]) / 1e3, [json.load(open(os.path.join(FS.ROBOT, f"proof_{i}of{a[1]}.json"))) for i in range(int(a[1]))]) else 1)      # total <mm> <parts>
    q = os.path.join(FS.ROBOT, OUT); t = time.time(); B = Build(); bad = B.extras(); print(f"{len(bad)} in the way, {time.time() - t:.0f} s: " + "; ".join(f"{a} / {b}" for a, b in bad))
    if "mend" in sys.argv: B.plan = json.load(open(q)); left = schedule(B, faults=proven("build", 1.0)); plan = B.plan
    else: plan = schedule(B, "free" in sys.argv); left = plan.pop("left")
    json.dump(plan, open(q, "w"), indent=0); print(f"{plan['end']:.2f} s, {len(plan['units'])} units, {time.time() - t:.0f} s of work"); sys.exit(1 if left else 0)


if __name__ == "__main__": FS.checked(main)
