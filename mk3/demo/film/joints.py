"""Does the robot touch itself in a recording? Every pair of groups that move against each other (body, wheels, arms, tips, mast), with the meshes of robot.glb that are rendered, at the recording's
full rate and finer: never more than 4 mm of motion between two looks. What verify.py sees only in the pictures it looks at (0.04 s of two arms in each other is one of them), this sees between them.
    python3 joints.py unfold push ...      (python with numpy, scipy, python-fcl; names or files); known answers first, result in out/joints.json; python3 joints.py test: only those
Check the original samples and the film's regular grid separately. Each uses its own body poses, mast and arm angles.
Where two parts are in each other at home already (threads, bearings, flanges: the CAD draws them so) only what comes on top counts."""
import broke  # noqa: F401  first: no error reads like a verdict
import json
import math
import os
import runpy
import sys
import time

import fcl
import numpy as np

import apart
import filmspec as FS
import pierce

# tools/arms.py checks costumes in Blender and may appear earlier on PYTHONPATH.
ARM_TABLE = os.path.join(FS.MK3, "control", "arms.py")

LIMIT, STEP = .001, .004                                          # m: how deep is too deep, as in verify.py; m: motion of any point between two looks. A place nearer than STEP / 2 to one already seen is not looked at again: so every place the robot was in is within that of one that was looked at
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
        folder = folder or FS.ROBOT; N = json.load(open(os.path.join(folder, "robot.json")))["nodes"]; self.G = {}
        for n, t in apart.meshes(os.path.join(folder, "robot.glb"), triangles=True).items():
            b = N[n]["body"]; two = b.startswith("tip") and b + "i" in bodies; b += "i" if n.endswith("1") and two else ""
            if n == "pinion" or n.startswith(SOFT): continue      # the pinion turns with the rack: film/blender_film.py, known answers there
            if two and n.startswith("fasteners"): y, side = FS.inner(N, b); k = (t[:, :, 1].mean(1) - y) * side > 0; self.add(n + "_1", b + "i", t[k]); t = t[~k]      # as in robot_materials.two_wheels
            self.add(n, b, t)

    def add(self, n, b, t): s = pierce.Surface(t); pierce.solid(s); s.name = n; s.ob = fcl.CollisionObject(s.fcl); self.G.setdefault(b, []).append(s)

    def ready(self):
        self.box = {b: (np.array([s.lo for s in L]), np.array([s.hi for s in L])) for b, L in self.G.items()}; self.reach = {b: (l.min(0), h.max(0)) for b, (l, h) in self.box.items()}
        self.home, self.raw, self.seen, self.all = {}, {}, {}, fcl.CollisionRequest(num_max_contacts=200000, enable_contact=True); return self

    def look(self, a, b, M=np.eye(4), deep=False, first=False):
        """Pairs of parts of the groups a and b that are in each other when b stands at M (4 x 4, in the axes of a; both as in the CAD: the unit matrix): {(part, part): (m more than at home, place)}.
        deep: also those that are deep in each other at home already. first: at home itself, writes down what is so there"""
        R, t = M[:3, :3], M[:3, 3]; X = fcl.Transform(R, t)
        (l, h), (l2, h2) = self.box[a], self.box[b]; c, e = (l2 + h2) / 2 @ R.T + t, (h2 - l2) / 2 @ np.abs(R).T; near = ((l[:, None] < c + e) & (h[:, None] > c - e)).all(2); P, o = {}, {}
        for i, j in zip(*np.nonzero(near)):
            x, y = self.G[a][i], self.G[b][j]
            if self.home.get((x.name, y.name), 0) > LIMIT and not deep: continue      # what the CAD draws into each other (shafts in bearings) only when it is asked for: that is most of the work
            x.ob.setTransform(fcl.Transform()); y.ob.setTransform(X); d = fcl.CollisionResult()      # x too: it may stand where an earlier pair of groups left it
            if fcl.collide(x.ob, y.ob, self.all, d): P[x.name, y.name] = x, y, [(c.b1, c.b2) for c in d.contacts]
        for k, (x, y, ij) in P.items():
            ij = np.array(ij); y_ = pierce.Surface.__new__(pierce.Surface); y_.tri, y_.n, y_._rim = y.tri[ij[:, 1]] @ R.T + t, y.n[ij[:, 1]] @ R.T, False; z = np.arange(len(ij)); w = max(pierce.out(x, y_, ij[:, 0], z), pierce.out(y_, x, z, ij[:, 0]), key=lambda e: e[0]); d = float(w[0])
            if first: self.raw[k] = d
            if first or self.home.get(k, 0) <= LIMIT:
                if d > LIMIT: d = min(d, self.apart(x, y, R, t, np.concatenate([x.n[ij[:, 0]], -y_.n]), refine=not first and not self.home.get(k)))      # (edges that only graze something round, or lie on it, make it look deeper than it is)
                if first: self.home[k] = d
                d -= self.home.get(k, 0)
            else: d -= self.raw[k]
            o[k] = d, None if w[1] is None else np.round(w[1], 3).tolist()
        return o

    def apart(self, x, y, R, t, n, best=1.0, refine=False):
        """The shortest shift of y (m) that takes the two parts out of each other: what is meant by how deep they are in each other. n: normals where they cross, out of x"""
        m = n.mean(0); L = [m, *n[np.unique(np.linspace(0, len(n) - 1, 6).astype(int))], *np.eye(3), *-np.eye(3)]; L = [v / np.linalg.norm(v) for v in L if np.linalg.norm(v) > 1e-6]; r = fcl.CollisionRequest()
        previous = 0.
        for d in (.00025, .0005, .001, .0015, .002, .003, .004, .006, .008, .012, .016, .024):
            clear = None
            for v in L:
                hi = d if clear is None else clear
                y.ob.setTransform(fcl.Transform(R, t + v * hi))
                if fcl.collide(x.ob, y.ob, r, fcl.CollisionResult()):
                    continue
                # A contact at exactly 4 mm otherwise reports as 6 mm.
                # Refine only a definite rejection with no home overlap.
                # Never change the decision or the baseline subtraction.
                if refine and previous >= LIMIT:
                    lo = previous
                    while hi - lo > 1e-7:
                        mid = (lo + hi) / 2
                        y.ob.setTransform(fcl.Transform(R, t + v * mid))
                        if fcl.collide(x.ob, y.ob, r, fcl.CollisionResult()):
                            lo = mid
                        else:
                            hi = mid
                    clear = hi
                else:
                    clear = hi
                    break
            if clear is not None:
                y.ob.setTransform(fcl.Transform(R, t))
                return clear
            previous = d
        y.ob.setTransform(fcl.Transform(R, t)); return best


def check(r, robot, t0=0.0, t1=1e9):
    """[(pair, m, time)] of a recording: what goes deeper into each other than LIMIT; and what was looked at."""
    hz, n = r["hz"], len(r["t"]); B = {b: np.array(P, float).reshape(-1, 7) for b, P in (r.get("B") or r["bodies"]).items() if b in robot.G}; B["mast"] = None; H = {b: np.array(r["home"].get(b, (0, 0, 0))[:3], float) for b in B}; m = np.array(r["mast"], float); bad, looks = {}, 0

    def pose(b, f):
        i = min(int(f), n - 2); u = f - i; b_ = "base" if b == "mast" else b; p, q = B[b_][i], B[b_][i + 1]; M = mat(p[:3] * (1 - u) + q[:3] * u, p[3:] * (1 - u) + (q[3:] if p[3:] @ q[3:] >= 0 else -q[3:]) * u); h = np.eye(4); h[:3, 3] = -H[b_]
        if b == "mast": h[2, 3] += m[i] * (1 - u) + m[i + 1] * u
        return M @ h
    names = [b for b in ("base", "mast", "wheelL", "wheelR", "armF", "tipF", "tipFi", "armR", "tipR", "tipRi") if b in B and b in robot.G]; pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:] if not (a[:5] == b[:5] == "wheel")]
    for a, b in pairs:
        if (a, b) not in robot.seen: robot.seen[a, b] = np.zeros((0, 24)); robot.look(a, b, first=True)
    f0, f1 = max(0, int(t0 * hz)), min(n - 1, int(math.ceil(t1 * hz)))
    for a, b in pairs:
        lo, hi = robot.reach[b]; S = robot.seen[a, b]; f, last, step, free = float(f0), None, .25, 0.0
        corners = lambda lo, hi: np.array([[x, y, z, 1] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]).T; C, D = corners(lo, hi), corners(*robot.reach[a])
        def gap(M):                                               # m of air at least, by the boxes round both groups
            p, q = (M @ C)[:3], (np.linalg.inv(M) @ D)[:3]; return max(np.max(p.min(1) - robot.reach[a][1]), np.max(robot.reach[a][0] - p.max(1)), np.max(q.min(1) - hi), np.max(lo - q.max(1)))
        while f <= f1:
            M = np.linalg.inv(pose(a, f)) @ pose(b, f)
            if last is not None:                                  # never more than STEP between two looks, or than the air there was at the last one
                d, most = np.linalg.norm(((M - last) @ C)[:3], axis=0).max(), max(STEP, free)
                if d > most:
                    # A proposal may have been shortened to hit an exact recording sample.
                    # Retrying it must start at the last accepted time, not f - step.
                    step = (f - previous) * most / d * .9
                    f = previous + step
                    if f <= previous:
                        raise ValueError(f"cannot resolve motion of {a} and {b} at sample {previous}")
                    continue
                step = min(step * (2 if d < most / 3 else 1), 1.0)
            last = M; key = (M @ C)[:3].ravel(); free = gap(M)
            # Measure both ends explicitly. A nearby sample from the interior
            # or a preceding take must not stand in for the final position.
            if free <= 0 and (f in (f0, f1) or not len(S) or
                              np.linalg.norm((S - key).reshape(-1, 3, 8), axis=1).max(1).min() > STEP / 2):
                S = robot.seen[a, b] = np.concatenate([S, key[None]]); looks += 1
                for k, (d, at) in robot.look(a, b, M, f in (f0, f1) or len(S) % 10 == 0).items():
                    if d > bad.get(k, (0,))[0]: bad[k] = d, f / hz, at, a, b
            # No interpolation interval may straddle a change of velocity in
            # the recording. Also visit the last sample, including short takes.
            previous = f
            f = min(f + step, math.floor(f) + 1.)
    return bad, looks


def report(r, robot, t0=0.0, t1=1e9):
    bad, looks = check(r, robot, t0, t1); return [(f"{a} / {b}", d, t, at) for (a, b), (d, t, at, *_) in sorted(bad.items(), key=lambda x: -x[1][0]) if not joined(a, b)], looks


def air(r):
    """(m, s): least air between the two arms by the controller's own table (control/arms.py), ten times between two moments of the recording: a second opinion that shares nothing with the meshes here."""
    clearance = runpy.run_path(ARM_TABLE)["air"]
    q = {}
    for k in "FR":
        a, b = (np.array((r.get("B") or r["bodies"])[n], float).reshape(-1, 7)[:, 3:].T for n in ("base", "arm" + k)); w = (a * b).sum(0); y = a[0] * b[2] - a[2] * b[0] + a[1] * b[3] - a[3] * b[1]
        x = np.mod((1 if k == "F" else -1) * 2 * np.arctan2(y, w), 2 * np.pi); q[k] = np.where(x > 5.3, x - 2 * np.pi, x)      # 0 folded in, 4.27 the stop
    n = len(q["F"])
    t = np.arange(10 * (n - 1) + 1) / 10
    g = clearance(*(np.interp(t, np.arange(n), q[k]) for k in "FR"))
    i = int(g.argmin())
    return float(g[i]), float(t[i] / r["hz"])


def test():
    """What is known beforehand: a rod on an arm that goes through a wall and out again within a sixtieth of a second has to be found, however fast it is; 5 mm beside it, not. Two arms that go through each other
    likewise, also where each of them has been looked at against the body before. A bar pressed 0.4 mm into a round one is 0.4 mm deep, not what its end is behind the round one's surface."""
    turn = lambda q: [0, 0, 0, math.cos(q / 2), 0, math.sin(q / 2), 0]; n = 30; go, wrong = np.linspace(-3, 3, n), 0; still = [0, 0, 0, 1, 0, 0, 0] * n; rod = lambda y: pierce.rod(.003, 0, .4, y=y); post = lambda y: pierce.box((.3, y - .001, .05), (.302, y + .001, .1)); far = pierce.box((-.1, -.1, .5), (.1, .1, .51)); ring = lambda y: pierce.rod(.04, y - .01, y + .01, n=48)[..., [1, 0, 2]]
    for name, parts, ways, lo, hi in (
            ("a slider enters a wall by 4 mm on the last sample",
             dict(base=pierce.box((-.02, -.04, -.04), (0., .04, .04)), armF=pierce.box((.013, -.012, -.012), (.03, .012, .012))),
             dict(armF=still[:-7] + [-.017, 0., 0., 1., 0., 0., 0.]), .00399, .00401),
            ("an arm at 20 rad/s through a wall", dict(base=post(0), armF=rod(0)), dict(armF=sum(map(turn, go), [])), LIMIT, 1),
            ("the same arm 5 mm beside it", dict(base=post(.0085), armF=rod(0)), dict(armF=sum(map(turn, go), [])), 0, .0001),
            ("two arms through each other", dict(base=far, armF=rod(0), armR=rod(.002) * [-1, 1, 1]), dict(armF=sum(map(turn, go), []), armR=sum(map(turn, -go * .7), [])), LIMIT, 1),
            ("two arms 2 mm beside each other", dict(base=far, armF=rod(0), armR=rod(.005) * [-1, 1, 1]), dict(armF=sum(map(turn, go), []), armR=sum(map(turn, -go * .7), [])), 0, .0001),
            ("a ring that turns between two others and lies on them", dict(base=np.concatenate([ring(.01), ring(.05)]), wheelL=ring(.03)), dict(wheelL=sum(map(turn, go), [])), 0, .0003),
            ("a bar pressed 0.4 mm into a round one", dict(base=pierce.rod(.034, -.1, .1, n=96), mast=pierce.box((-.004, -.05, .018), (.004, .05, .022))), dict(mast=-.0014), .0002, .0006)):
        R = Robot.__new__(Robot); R.G = {}; [R.add(b, b, t) for b, t in parts.items()]; R.ready(); m = ways.pop("mast", 0.0)
        bad, looks = check(dict(hz=60, t=list(range(n)), home={b: [0, 0, 0] for b in parts}, mast=[m * i / (n - 1) for i in range(n)], bodies=dict(dict(base=still), **ways)), R); d = max([x[0] for x in bad.values()] or [0]); ok = lo <= d <= hi; wrong += not ok
        print(f"{'ok   ' if ok else 'WRONG'} {name}: {1e3 * d:.2f} mm in {looks} looks, {f'has to be {1e3 * lo:.1f} mm or more' if hi == 1 else f'has to be {1e3 * lo:.1f} to {1e3 * hi:.1f} mm'}")
    return wrong


def recordings(path):
    """Two consistent kinematic tracks. FS.load retimes B and mast, but leaves bodies raw."""
    fingerprint = FS.sha(path)
    with open(path) as stream:
        r = json.load(stream)
    source = {k: r[k] for k in ("bodies", "home", "hz", "mast", "t")}
    del r
    film = FS.load(path)
    if FS.sha(path) != fingerprint:
        raise ValueError(f"{path} changed while loading")
    stamps = np.asarray(source["t"], float)
    n = len(stamps)
    if (n < 2 or stamps.shape != (n,) or not np.isfinite(stamps).all()
            or stamps[0] < 0 or np.any(np.diff(stamps) <= 0)
            or not math.isfinite(source["hz"]) or source["hz"] <= 0):
        raise ValueError(f"invalid sample times in {path}")
    if set(film["B"]) != set(source["bodies"]):
        raise ValueError(f"different body lists in {path}")
    for bodies, mast in ((source["bodies"], source["mast"]), (film["B"], film["mast"])):
        if len(mast) != n or not np.isfinite(mast).all() or any(
                np.size(track) != 7 * n or not np.isfinite(track).all() for track in bodies.values()):
            raise ValueError(f"incomplete pose samples in {path}")
    # The unretimed body array cannot be paired with the retimed mast.
    del film["bodies"]
    film["t"] = (np.arange(n) / film["hz"]).tolist()
    return fingerprint, {"source": source, "film": film}


def measure(path, name, r, robot):
    """A fresh spatial cache for each track. Report source times in simulation seconds."""
    t = time.time()
    o, looks = report(r, robot.ready())
    g, when = air(r)

    def seconds(v):
        if name == "film":
            return float(v)
        return float(np.interp(v * r["hz"], np.arange(len(r["t"])), r["t"]))

    bad = [(w, round(d, 5), round(seconds(s), 6)) for w, d, s, _ in o if d > LIMIT]
    print(f"{path} ({name}): {len(bad)} pairs of the robot's parts deeper than {1e3 * LIMIT:.0f} mm"
          f" in each other, {looks} looks at most {1e3 * STEP:.0f} mm apart, {time.time() - t:.0f} s; "
          f"by the controller's table the arms have {1e3 * g:.2f} mm of air at least,"
          f" at {seconds(when):.3f} s", flush=True)
    for w, d, s, at in o[:12]:
        if d > 1e-4:
            print(f"   {'FAIL' if d > LIMIT else 'ok  '} {w:50s} {1e3 * d:5.1f} mm at {seconds(s):.3f} s")
    return dict(samples=len(r["t"]), air=(g, seconds(when)), looks=looks, bad=bad)


def main():
    e = test()
    if e or sys.argv[1:] == ["test"]:
        sys.exit(f"{e} known answers are wrong: nothing is checked with a check that does not see them" if e else 0)
    if not sys.argv[1:]:
        sys.exit("nothing named to look at")
    paths = [p if os.path.exists(p) else os.path.join(FS.REC, p + ".json") for p in sys.argv[1:]]
    takes = [(p, *recordings(p)) for p in paths]
    mesh = os.path.join(FS.ROBOT, "robot.glb")
    mesh_sha = FS.sha(mesh)
    robot = Robot(bodies=set().union(*(streams["film"]["B"] for _, _, streams in takes)))
    f = os.path.join(FS.OUT, "joints.json")
    for p, stamp, streams in takes:
        tracks = {name: measure(p, name, r, robot) for name, r in streams.items()}
        if stamp != FS.sha(p) or mesh_sha != FS.sha(mesh):
            raise ValueError("recording or mesh changed during checks")
        for track in tracks.values():
            g = track["air"][0]
            e += len(track["bad"]) + (not math.isfinite(g) or g <= 0 or track["looks"] <= 0)
        os.makedirs(FS.OUT, exist_ok=True)
        if os.path.exists(f):
            with open(f) as stream:
                V = json.load(stream)
        else:
            V = {}
        V[os.path.basename(p)[:-5]] = dict(
            rec=stamp, robot=mesh_sha, checker=FS.sha(__file__), timeline=FS.sha(FS.__file__),
            samples=tracks["source"]["samples"], tracks=tracks,
            air=min(t["air"] for t in tracks.values()), looks=sum(t["looks"] for t in tracks.values()),
            bad=[row for t in tracks.values() for row in t["bad"]])
        with open(f + ".tmp", "w") as stream:
            json.dump(V, stream, indent=1)
        os.replace(f + ".tmp", f)
    sys.exit(1 if e else 0)


if __name__ == "__main__": FS.checked(main)
