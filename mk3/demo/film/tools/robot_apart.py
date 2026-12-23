"""The robot drawn apart (exploded view), from the plan of the assembly: every piece hangs free on the line on which it goes in, in the order of the build. For shots with "apart" (robot_shots.py).

    ROBOT=<folder with robot_layout.json, robot_build.json> python3 tools/robot_apart.py [shots]      -> robot_apart.json and film_apart.json there; exit 0: no part in another; 1: some are, listed. shots: only the cameras once more
    then, with the same ROBOT and FILM=$ROBOT/film_apart.json: render.py --shots r_apart_front,r_apart_rear

Rule: what goes in first stays in the middle. Each next group (equal parts with one line, or a whole unit, drawn apart itself before) comes from far along its line and stops GAP before
the first thing it would meet. Cables have no line in the plan: they take the one of the six main directions on which they end nearest. Labels and pads stay on their part.
Then every pair is held against each other where it hangs, with the meshes of the CAD. No order of time is shown and nothing moves: it is a drawing, only the lines and their order are the plan's."""
import hashlib
import json
import math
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
GAP = .008, .08, .03                                              # m: at least, share of the group's size across its line, at most
HEAD = .012                                                       # m from the tip of a screw to its hole (a washer: half of that)
Y, Z = np.array([0, 1.0, 0]), np.array([0, 0, 1.0])
# What the plan does not say, because a drawing has all of it at once. Left and right are the same.
CENTRE = "axle with mast and bays"                                # stays in the middle: left half goes left, right half right
RING = [("tyre", r"(shell|crown_pad|side_pad)\d+_([LR])", dict(shell=.045, crown_pad=.085, side_pad=.085)), ("rim", r"(plate_rim)_([LR])\d", dict(plate_rim=.04))]      # equal pieces round the axle: each this far (m) out along its own radius, together one group on the axle
ALONG = [(r"right half", -Y), (r"mast|front bay|bay_R|console|bay_lid|belt panel .", Z), (r"deck.*|belly_pan|.* drawer", -Z), (r"rod_L|rod_R|guide_.*", None)]      # another line than the plan's: up from the axle, down from it, or (None) to the side they are on
ASIDE = [(r"battery pack .|pack_(top|minus|plus|post\d)_.|lead\d_.", (0, 0, -.10)), (r"computer|comp_(cover|gasket)|clamp", (0, 0, .12)), (r"front drawer", (.12, 0, 0)), (r"rear drawer", (-.12, 0, 0)), (r"belt panel F", (.24, 0, .36)), (r"belt panel R", (-.24, 0, .36)), (r"front bay|console", (.09, 0, 0)), (r"bay_R|bay_lid", (-.09, 0, 0))]      # m: off the axle first, so that each module has air round it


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
        self.dot = {n: dots(self.B.tri[n], rng) for n in self.P}; self.on = {}; [self.on.setdefault(x["on"], []).append(n) for n, x in self.P.items() if "on" in x]; self.B.box = {n: (t.min((0, 1)), t.max((0, 1))) for n, t in self.B.tri.items()}; self.held = self.screws()

    def family(self, n): return [n, *(q for m in self.on.get(n, []) for q in self.family(m))]

    def screws(self):
        """-> {screw, washer or nut: (part it sits on, line away from it, how far)}: a screw stays before its own hole"""
        B, o = self.B, {}; nut = {B.piece[j["members"][-1]]: j for j in B.J["joints"].values() if len(j["members"]) > 1 and j["members"][-1] in B.piece}
        for n in self.P:
            if B.kind[n] != "fastener" or "on" in self.P[n]: continue
            j = B.joint(n) or nut.get(n); below = re.search("_(nut|nwasher)$", n) or n in nut; M = [B.piece[m] for m in j["members"] if m in B.piece] if j else []; M = [m for m in M if B.kind[m] != "fastener"]; h = (M[-1] if below else M[0]) if M else next((m for m in B.touching(n, 9) if B.kind[m] != "fastener"), None)
            if h is None: continue
            d = np.array(j["n"], float) * (1 if below else -1) if j else np.array(self.P[n]["dir"], float); d /= np.linalg.norm(d); v = B.tri[n].reshape(-1, 3) @ d; o[n] = h, d, (HEAD / 2 if "washer" in n else HEAD if below else float(np.ptp(v)) + HEAD)
        return o

    def unit(self, u):
        """-> {piece: way from its place in the robot (m)} for everything in unit u"""
        G, B = {}, self.B; side = lambda n: math.copysign(1, B.mid[n][1]) * Y
        for kind, pat, far in RING:                              # the pieces of a ring, out of whichever unit they are in
            for S in "LR":
                M = [n for n in self.P if (m := re.fullmatch(pat, n)) and m[2] == S]
                if not M or {"tyre": "hemisphere " + S, "rim": "robot"}[kind] != u: continue
                w = {}
                for n in M: c = B.mid[n] * [1, 0, 1]; w.update({q: far[re.fullmatch(pat, n)[1]] * c / np.linalg.norm(c) for q in self.family(n)})
                G[kind, S] = [(max(self.late(n) for n in M), w, side(M[0]), True, kind)]
        ringed = {n for n in self.P if any(re.fullmatch(p, n) for _, p, _ in RING)}
        for n, x in self.P.items():
            if x["in"] == u and "on" not in x and n not in self.held and n not in ringed: d = x.get("dir"); G.setdefault((re.sub(r"\d+", "#", n), None if d is None else tuple(np.round(d, 2))), []).append((x.get("t", 1e9), {q: np.zeros(3) for q in self.family(n)}, d, False, n))
        for n, x in self.U.items():
            if x["in"] == u and (w := self.unit(n)): G[n, None] = [(x["t"], w, x["dir"], True, n)]
        at, Q = {}, []
        for _, L in sorted(G.items(), key=lambda g: (g[1][0][4] != CENTRE, -min(x[0] for x in g[1]))):
            w = {k: v for x in L for k, v in x[1].items()}; name = L[0][4]; w.update({q: w[h] + d * s for q, (h, d, s) in self.held.items() if h in w and q not in w})
            w = {k: v + next((np.array(a) for p, a in ASIDE if re.fullmatch(p, name)), np.zeros(3)) for k, v in w.items()}; c = np.concatenate([self.dot[n] + v.astype(np.float32) for n, v in w.items()]); best = None; line = next(((d if d is not None else side(name)) for p, d in ALONG if re.fullmatch(p, name)), L[0][2])
            for d in [line] if line is not None else [side(name), Z, -Z]:
                d = np.array(d, float); d /= np.linalg.norm(d); one = c if L[0][3] else self.dot[name]; flat = one - np.outer(one @ d.astype(np.float32), d); s = out(c, Q, d) if Q else -1.0; s = max(s, 0) + float(np.clip(GAP[1] * np.linalg.norm(np.ptp(flat, axis=0)), GAP[0], GAP[2])) if s > 0 else 0.0; best = min(best or (9e9, 0), (s, d), key=lambda x: x[0])
            for n, v in w.items(): at[n] = v + best[0] * best[1]; q = self.dot[n] + at[n].astype(np.float32); a, b = q.min(0), q.max(0); Q.append((q, np.array([[(a, b)[i][0], (a, b)[j][1], (a, b)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])))
        if not Q: return at
        q = np.concatenate([b for _, b in Q]); lo, hi = q.min(0), q.max(0); print(f"  {u}: {len(at)} pieces, {'  '.join(f'{x:.2f}' for x in hi - lo)} m", flush=True); return at

    def late(self, n):
        """When a piece leaves the robot in the plan (s before the end)"""
        x = self.P[n]; return x.get("t", 1e9)

    def check(self, at):
        """Every pair of pieces where they hang, thinner by RB.THIN: those that go through each other. A pair that has kept its place to each other is as in the CAD."""
        f = self.B.fcl; N = list(at); W = np.array([at[n] for n in N]); lo, hi = (np.array([g(self.B.tri[n].reshape(-1, 3)) for n in N]) + W for g in (lambda x: x.min(0), lambda x: x.max(0))); O = {}; hit, seen = [], 0
        body = lambda i: O.get(i) or O.setdefault(i, f.CollisionObject(self.B.model(N[i]), f.Transform(np.eye(3), W[i])))
        for i in range(len(N)):
            for j in np.flatnonzero(((lo[i] < hi[i + 1:]) & (hi[i] > lo[i + 1:])).all(1) & (np.abs(W[i] - W[i + 1:]).max(1) > 1e-6)) + i + 1: seen += 1; f.collide(body(i), body(int(j)), f.CollisionRequest(), f.CollisionResult()) and hit.append((N[i], N[j]))
        return hit, seen


def key(): return hashlib.sha256("".join(str(FS.sha(os.path.join(FS.ROBOT, n))) for n in ("robot.glb", "robot_layout.json", RB.OUT)).encode()).hexdigest()[:16]


VIEWS = {"r_apart_front": 42.0, "r_apart_rear": 180.0 - 42.0}      # deg between the robot's front and the camera, seen from above
CAMERA = 225.0, 20.0, 6.0                                         # deg from +x, deg over the horizontal, m: from the open corner of the workshop, the bench and the high window behind
ROOM = np.array([[-3.45, -4.2, .12], [3.45, 4.2, 3.6]])           # m from the middle of the workshop: nothing stands or hangs in here
MIDDLE = 1.25                                                     # m over the floor
HOUSE = dict(door_sky=.35, window_sky=.4)                         # nets before the workshop's own lights: the room steps back behind the robot
LAMPS = [dict(at=[56.5, -1.4, 2.3], to=[60, 0, 1.25], size=[2.0, 1.6], power=230, colour=[1, .95, .88], spread=80), dict(at=[60.9, -4.1, 2.2], to=[60, 0, 1.2], size=[2.4, 1.4], power=190, colour=[.92, .96, 1], spread=80), dict(at=[60.2, .3, 3.9], to=[60, 0, 1], size=[4.0, 2.2], power=110, colour=[1, .98, .95], spread=60)]      # soft boxes with a honeycomb: little of them on the floor


def shots():
    """Both pictures: the whole of it inside the picture, the lens as long as that allows"""
    D = json.load(open(os.path.join(FS.ROBOT, OUT))); out = []
    if D["key"] != key(): raise SystemExit("NOT CHECKED: robot_apart.json belongs to other files: run tools/robot_apart.py")
    if D["faults"]: raise SystemExit(f"parts go through each other: {D['faults'][:6]}")
    c = np.array([[(a, b)[i][0], (a, b)[j][1], (a, b)[k][2]] for a, b in D["boxes"].values() for i in (0, 1) for j in (0, 1) for k in (0, 1)]); up = max(ROOM[0, 2] - c[:, 2].min(), MIDDLE - (c[:, 2].min() + c[:, 2].max()) / 2)
    for name, off in VIEWS.items():
        turn = CAMERA[0] - off; t = np.radians(turn); w = c @ np.array([[np.cos(t), np.sin(t), 0], [-np.sin(t), np.cos(t), 0], [0, 0, 1.0]]) + [0, 0, up]; a, e = np.radians(CAMERA[:2]); d = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)]); right = np.cross(-d, [0, 0, 1.0]); right /= np.linalg.norm(right); high = np.cross(right, -d); aim = (w.min(0) + w.max(0)) / 2
        if (w < ROOM[0] - 1e-6).any() or (w > ROOM[1]).any(): raise SystemExit(f"{name}: {w.min(0).round(2)} .. {w.max(0).round(2)} m does not fit into the free part of the workshop {ROOM.tolist()}")
        for _ in range(30): q = w - aim - d * CAMERA[2]; z = -q @ d; x, y = q @ right / z, q @ high / z; aim = aim + CAMERA[2] * ((x.min() + x.max()) / 2 * right + (y.min() + y.max()) / 2 * high)
        lens = min(.94 * 18 / np.abs(x).max(), .92 * 10.125 / np.abs(y).max()); pos = aim + d * CAMERA[2]
        out.append(dict(id=name, rec="unfold", dur=round(1 / 24, 4), speed=0, scene="studio", size=[3840, 2160], note="every part drawn apart on the line on which it goes in", show=dict(layout=True, house=HOUSE, apart=dict(key=D["key"], up=round(float(up), 4), turn=turn, ways=D["pieces"])),
                        camera=dict(pos=(pos + FS.STUDIO).round(4).tolist(), aim=(aim + FS.STUDIO).round(4).tolist(), lens=round(float(lens), 2), fstop=16, focus=CAMERA[2], hand=0), lamps=LAMPS)); print(f"{name}: lens {lens:.1f} mm, camera at {pos.round(2)}, nearest part {z.min():.2f} m, furthest {z.max():.2f} m")
    json.dump(dict(fps=24, width=1920, height=1080, test=True, note="made by tools/robot_apart.py", shots=out), open(os.path.join(FS.ROBOT, "film_apart.json"), "w"))


def main():
    if "shots" in sys.argv: shots(); sys.exit(0)
    A = Apart(); at = A.unit("robot"); bad, seen = A.check(at); box = {n: [(A.dot[n].min(0) + v).round(4).tolist(), (A.dot[n].max(0) + v).round(4).tolist()] for n, v in at.items()}; b = np.array(list(box.values())); lo, hi = b[:, 0].min(0), b[:, 1].max(0)
    json.dump(dict(key=key(), size=[lo.round(4).tolist(), hi.round(4).tolist()], pieces={n: v.round(6).tolist() for n, v in at.items()}, boxes=box, faults=bad), open(os.path.join(FS.ROBOT, OUT), "w"))
    print(f"{len(at)} pieces drawn apart, {' x '.join(f'{x:.2f}' for x in hi - lo)} m; {seen} pairs near each other, {len(bad)} go through each other {bad[:8]}")
    if bad: sys.exit(1)
    shots(); sys.exit(0)


if __name__ == "__main__": FS.checked(main)
