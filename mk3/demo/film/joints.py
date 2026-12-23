"""Does the robot touch itself in a recording? Every pair of groups that move against each other (body, wheels, arms, tips, mast), with the meshes of robot.glb that are rendered, at the recording's
full rate and finer: never more than 4 mm of motion between two looks. What verify.py sees only in the pictures it looks at (0.04 s of two arms in each other is one of them), this sees between them.
    python3 joints.py rec/unfold.json ...      (python with numpy, scipy, python-fcl); python3 joints.py test   known answers
Where two parts are in each other at home already (threads, bearings, flanges: the CAD draws them so) only what comes on top counts."""
import json
import math
import os
import sys

import fcl
import numpy as np

import apart
import filmspec as FS
import pierce

LIMIT, STEP = .001, .004                                          # m: how deep is too deep, as in verify.py; m: motion of any point between two looks. A place nearer than STEP / 4 to one already seen is not looked at again
# drawn as one part although one half of it turns: (part, part, why). Listed in the report, not counted
JOINED = [("fasteners_wheel_", "drive_", "screws in the actuator's output flange; the CAD draws flange and stator as one body"), ("shaft_", "drive_", "same flange"),
          ("fasteners_arm_arm", "arm_act_", "same screws, same drawing"), ("arm_hub_", "arm_act_", "the arm is screwed to its actuator's output flange; same drawing"),
          ("fasteners_body_base_", "pinion", "its four screws turn with it; the CAD puts them with the body's"), ("pinion", "servo", "screwed to the servo's horn; the CAD draws servo and horn as one body")]
SOFT = ("crown_pad", "side_pad", "arm_detent_plunger")            # pads give way under load, sprung balls to their pins: touch.py bends them in the picture, verify.py looks at them there


def joined(a, b): return any((a.startswith(p) and b.startswith(q)) or (b.startswith(p) and a.startswith(q)) for p, q, _ in JOINED)


def mat(p, q=None):
    w, x, y, z = np.asarray(p[3:7] if q is None else q, float); n = math.sqrt(w * w + x * x + y * y + z * z); w, x, y, z = w / n, x / n, y / n, z / n; M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]; M[:3, 3] = p[:3]; return M


class Robot:
    def __init__(self, folder=None, bodies=()):
        folder = folder or FS.ROBOT; N = json.load(open(os.path.join(folder, "robot.json")))["nodes"]; self.G, self.s = {}, {}
        for n, t in apart.meshes(os.path.join(folder, "robot.glb"), triangles=True).items():
            b = N[n]["body"]; b += "i" if n.endswith("1") and b.startswith("tip") and b + "i" in bodies else ""
            if n == "pinion" or n.startswith(SOFT): continue      # the pinion turns with the rack: film/blender_film.py, known answers there
            self.add(n, b, t)

    def add(self, n, b, t): s = pierce.Surface(t); pierce.solid(s); s.name = n; s.ob = fcl.CollisionObject(s.fcl); self.s[id(s.fcl)] = s; self.G.setdefault(b, []).append(s)

    def ready(self):
        self.m, self.reach = {}, {}
        for b, L in self.G.items(): m = fcl.DynamicAABBTreeCollisionManager(); m.registerObjects([s.ob for s in L]); m.setup(); self.m[b] = m; v = np.concatenate([[s.lo, s.hi] for s in L]); self.reach[b] = v.min(0), v.max(0)
        self.home, self.seen = {}, {}
        return self

    def look(self, a, b, M, deep=False):
        """Pairs of parts of the groups a and b that are in each other when b stands at M (4 x 4, in the axes of a; both as in the CAD: the unit matrix): {(part, part): (m, place)}. deep: also those that are so at home, with their depth."""
        R, t = M[:3, :3], M[:3, 3]; X = fcl.Transform(R, t)
        for g, Y in ((a, fcl.Transform()), (b, X)):                # a too: it may stand where an earlier pair of groups left it
            for s in self.G[g]: s.ob.setTransform(Y)
            self.m[g].update()
        d = fcl.CollisionData(request=fcl.CollisionRequest(num_max_contacts=200000, enable_contact=True)); self.m[a].collide(self.m[b], d, fcl.defaultCollisionCallback); P, o = {}, {}
        for c in d.result.contacts:
            x, y, i, j = self.s[id(c.o1)], self.s[id(c.o2)], c.b1, c.b2
            if x in self.G[b]: x, y, i, j = y, x, j, i
            P.setdefault((x.name, y.name), (x, y, []))[2].append((i, j))
        for k, (x, y, ij) in P.items():
            if k in self.home and not deep: continue
            ij = np.array(ij); y_ = pierce.Surface.__new__(pierce.Surface); y_.tri, y_.n, y_._rim = y.tri[ij[:, 1]] @ R.T + t, y.n[ij[:, 1]] @ R.T, False; z = np.arange(len(ij)); q = pierce.out(x, y_, ij[:, 0], z), pierce.out(y_, x, z, ij[:, 0]); w = max(q, key=lambda e: e[0]); o[k] = float(w[0]), None if w[1] is None else np.round(w[1], 3).tolist()
        return o


def check(r, robot, t0=0.0, t1=1e9):
    """[(pair, m, time)] of a recording: what goes deeper into each other than LIMIT; and what was looked at."""
    hz, n = r["hz"], len(r["t"]); B = {b: np.array(P, float).reshape(-1, 7) for b, P in (r.get("bodies") or r["B"]).items() if b in robot.G}; B["mast"] = None; H = {b: np.array(r["home"].get(b, (0, 0, 0))[:3], float) for b in B}; m = np.array(r["mast"], float); bad, looks = {}, 0

    def pose(b, f):
        i = min(int(f), n - 2); u = f - i; b_ = "base" if b == "mast" else b; p, q = B[b_][i], B[b_][i + 1]; M = mat(p[:3] * (1 - u) + q[:3] * u, p[3:] * (1 - u) + (q[3:] if p[3:] @ q[3:] >= 0 else -q[3:]) * u); h = np.eye(4); h[:3, 3] = -H[b_]
        if b == "mast": h[2, 3] += m[i] * (1 - u) + m[i + 1] * u
        return M @ h
    names = [b for b in ("base", "mast", "wheelL", "wheelR", "armF", "tipF", "tipFi", "armR", "tipR", "tipRi") if b in B and b in robot.G]; pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:] if not (a[:5] == b[:5] == "wheel")]
    for a, b in pairs:
        if (a, b) not in robot.seen: robot.seen[a, b] = np.zeros((0, 24)); o = robot.look(a, b, np.eye(4), True); robot.home.update({k: v[0] for k, v in o.items()})
    f0, f1 = max(0, int(t0 * hz)), min(n - 1, int(math.ceil(t1 * hz)))
    for a, b in pairs:
        lo, hi = robot.reach[b]; C = np.array([[x, y, z, 1] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]).T; S = robot.seen[a, b]; f, last, step = float(f0), None, .25
        while f <= f1:
            M = np.linalg.inv(pose(a, f)) @ pose(b, f)
            if last is not None:                                  # never more than STEP between two looks
                d = np.linalg.norm(((M - last) @ C)[:3], axis=0).max()
                if d > STEP and step > 1e-3: f -= step; step = max(step * STEP / d * .9, 1e-3); f += step; continue
                step = min(step * (2 if d < STEP / 3 else 1), 1.0)
            last = M; key = (M @ C)[:3].ravel()
            if not len(S) or np.abs(S - key).max(1).min() > STEP / 4:
                S = robot.seen[a, b] = np.concatenate([S, key[None]]); looks += 1
                for k, (d, at) in robot.look(a, b, M, len(S) % 10 == 0).items():
                    d -= robot.home.get(k, 0.0)
                    if d > bad.get(k, (0,))[0]: bad[k] = d, f / hz, at, a, b
            f += step
    return bad, looks


def report(r, robot, t0=0.0, t1=1e9):
    bad, looks = check(r, robot, t0, t1); return [(f"{a} / {b}", d, t, at) for (a, b), (d, t, at, *_) in sorted(bad.items(), key=lambda x: -x[1][0]) if not joined(a, b)], looks


def test():
    """A 3 mm rod on an arm goes through a 2 mm wall and out again within one sixtieth of a second: has to be found, how fast ever; and it passes 5 mm beside a post: must not be."""
    wrong = 0
    for name, post, there in (("an arm at 20 rad/s through a wall", .0, True), ("the same arm 5 mm beside it", .0085, False)):
        R = Robot.__new__(Robot); R.G, R.s = {}, {}; R.add("wall", "base", pierce.box((.3, post - .001, .05), (.302, post + .001, .1))); R.add("rod", "armF", pierce.rod(.003, 0, .4, y=0.0)); R.ready(); n = 30; q = np.linspace(-3, 3, n); P = [[0, 0, 0, math.cos(x / 2), 0, math.sin(x / 2), 0] for x in q]
        r = dict(hz=60, t=list(range(n)), home=dict(base=[0, 0, 0], armF=[0, 0, 0]), mast=[0.0] * n, bodies=dict(base=[0, 0, 0, 1, 0, 0, 0] * n, armF=sum(P, []))); bad, looks = check(r, R); ok = bool([1 for d, *_ in bad.values() if d > LIMIT]) == there; wrong += not ok; print(f"{'ok   ' if ok else 'WRONG'} {name}: {1e3 * max([d for d, *_ in bad.values()] or [0]):.2f} mm in {looks} looks, {'has to be found' if there else 'has to pass'}")
    return wrong


if __name__ == "__main__":
    import time
    if sys.argv[1:] == ["test"]: sys.exit(test())
    e = test(); L = [(p, json.load(open(p))) for p in sys.argv[1:]]; robot = Robot(bodies=set().union(*[r["bodies"] for _, r in L])).ready()
    for p, r in L:
        t = time.time(); o, looks = report(r, robot); n = [x for x in o if x[1] > LIMIT]; e += len(n); print(f"{p}: {len(n)} pairs deeper than {1e3 * LIMIT:.0f} mm, {looks} looks, {time.time() - t:.0f} s", flush=True)
        for w, d, s, at in o[:12]: print(f"   {'FAIL' if d > LIMIT else 'ok  '} {w:50s} {1e3 * d:5.1f} mm at {s:.3f} s")
    sys.exit(1 if e else 0)
