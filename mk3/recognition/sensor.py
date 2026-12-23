"""
Camera and network for the fast simulation, where no pictures are rendered: what they would have reported, with the misses, false alarms, delays and errors
of the place that were measured in the test pictures. Nothing here is a wish: a report is always a measured case (`sensor.json`), drawn from the most similar ones.

    python3 sensor.py <plan.json> <truth.json> <dir> <dets,dets> <plan of the drives> <truth> <dir> <dets of the drives>   -> sensor.json (once, needs the pictures)

    eyes = Eyes(light="day", seed=0)
    memory.take(m, eyes.look(t, xy, yaw, z, things, clear, odo));  p["objects"] = m.objects(t)          the same memory as behind the real network

things: list of dict(id, cls, xy, z, size=(l, w, h)), the truth. clear(eye, points, id) -> bool per point: can it be seen from there?
odo: (x, y, yaw) where the robot believes itself; the finds are given in that frame.
How it draws: of the K measured looks at things of the same class in the same light that are nearest in distance and in the share hidden, one is taken; which one
hangs on a number that stays with the thing and changes only while the view does (LENGTH, fitted on the drives). So a miss lasts, as it does in the drives.
Things hidden by more than 85 % or smaller than 150 pixels are never found. False alarms stand at places of their own, come as often as in the pictures and stay as long.
Not in it: names mixed up between two real things (3 balls at dusk called dogs), dogs (none in the scene), pictures disturbed by rain, dirt or low sun.
"""
import json
import math
import os
import sys
import zlib

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import camera as C  # noqa: E402

LIGHT = ("day", "dusk", "night")
ALONE = dict(person=.405, ball=.30, bicycle=.379, car=.325, suitcase=.543, chair=.45, dog=.484)      # thresholds, all with the check of size and map
LOWER = dict(person=.334, ball=.15, bicycle=.379, car=.313, suitcase=.442, chair=.383, dog=.528)     # set on the tuning pictures (confirm.py), kept since 22 December 17:00 UTC
NIGHT = dict(ALONE, person=LOWER["person"])                           # a person missed is worse than a false one
SEARCH = dict(ball=LOWER["ball"])                                     # while a ball is being looked for
FLOOR, K = .15, 12
PERIOD, DELAY = 0.2, 0.15                                   # s: each camera's picture goes through the network 5 times a second (11 to 19 ms each, an estimate); picture to report (assumed)
FAR, HIDDEN, PIXELS = 10.5, .85, 150


def thresholds(light="day", search=False):
    return dict(NIGHT if light == "night" else ALONE, **(SEARCH if search else {}))


def _norm(x):
    return .5 * (1 + math.erf(x / math.sqrt(2)))


class Eyes:
    def __init__(self, light="day", seed=0, search=False, file=None, perfect=False):
        """perfect: finds everything that is to be seen, at its place (to tell the limit of the task from that of the network)."""
        m = json.load(open(file or os.path.join(HERE, "sensor.json")))
        self.light, self.search, self.perfect = light, search, perfect
        i = LIGHT.index(light)
        self.rows = {c: np.array([r[1:] for r in L if r[0] == i], float) for c, L in m["looks"].items()}
        self.false, self.rate, self.stay = [r[1:] for r in m["false"] if r[0] == i], m["false_per_picture"][light], m["false_stays"]
        self.length = m["length"]
        self.rng = np.random.default_rng([seed, 4711])
        self.z, self.ghost, self.t, self.queue = {}, [], {1: -9.0, -1: -9.0}, []
        self.last = {}
        w = json.load(open(os.path.join(HERE, "clothes.json")))
        self.looks, self.seed = {p: [r[2:] for r in w["looks"] if r[0] == p and r[1] == light] for p in range(-1, w["people"])}, seed
        self.dressed = [p for p in range(w["people"]) if len(self.looks[p]) > 5]

    # ------------------------------------------------------------------ clothes
    def _wear(self, who, r):
        """What one picture says of the clothes: one of the measured looks of the artificial person that `who` is dressed like (chosen by the seed, two may be dressed alike), at about this distance;
        for a false alarm one of the looks of the false alarms."""
        p = -1 if who is None else self.dressed[np.random.default_rng([self.seed, zlib.crc32(str(who).encode())]).integers(len(self.dressed))]
        L = self.looks[p]
        if not L:
            return None
        if p >= 0:
            L = sorted(L, key=lambda q: abs(math.log(q[0] / max(r, .5))))[:8]
        return L[self.rng.integers(len(L))][1:]

    # ------------------------------------------------------------------ geometry
    @staticmethod
    def eye(xy, yaw, z, side):
        """(axes, lens) of the front (1) or rear (-1) camera of a robot at xy on the ground z."""
        return C.pose(xy[0], xy[1], z, yaw + (0.0 if side > 0 else math.pi))

    @staticmethod
    def body(q):
        """Points on a thing, to see how much of it is hidden."""
        l, w, h = q["size"]
        k = np.linspace(-.8, .8, 3)
        e = np.array([(0, a * .5, (b + 1) / 2) for a in k for b in (-.8, -.4, 0, .4, .8)])
        return e * [1, max(l, w), h]

    def look(self, t, xy, yaw, z, things, clear, odo=None):
        for side in (1, -1):
            if t - self.t[side] >= PERIOD - 1e-6:
                self.t[side] = t
                q = self._picture(t, np.asarray(xy, float), yaw, z, side, things, clear)
                if odo is not None:
                    c, s = math.cos(odo[2] - yaw), math.sin(odo[2] - yaw)
                    for f in q["finds"]:
                        a, b = f["at"][0] - xy[0], f["at"][1] - xy[1]
                        f["at"] = (odo[0] + c * a - s * b, odo[1] + s * a + c * b)
                    q.update(xy=tuple(odo[:2]), yaw=odo[2])
                self.queue.append((t + DELAY, q))
        out = [q for a, q in self.queue if a <= t + 1e-6]
        self.queue = [q for q in self.queue if q[0] > t + 1e-6]
        return out

    def _picture(self, t, xy, yaw, z, side, things, clear):
        """dict(t, side, xy, yaw, finds=[dict(cls, conf, at, sd, fit, size)]) of one picture, in the world's frame."""
        R, o = self.eye(xy, yaw, z, side)
        th, finds = thresholds(self.light, self.search), []
        for q in things:
            v = np.asarray(q["xy"], float) - o[:2]
            r = float(np.hypot(*v))
            if q["cls"] not in self.rows or not .3 < r < FAR:
                continue
            P = self.body(q)
            a = math.atan2(v[1], v[0])
            P = np.c_[q["xy"][0] - math.sin(a) * P[:, 1], q["xy"][1] + math.cos(a) * P[:, 1], q["z"] + P[:, 2]]
            u, w, d = C.project(P, R, o)
            seen = (d > .2) & (u > 0) & (u < 720) & (w > 0) & (w < 720)
            if seen.mean() < .15:
                continue
            free = clear(o, P, q["id"]) & seen
            hidden = 1 - free.sum() / max(1, seen.sum())
            box = (min(u.max(), 720) - max(u.min(), 0)) * (min(w.max(), 720) - max(w.min(), 0))
            if hidden > HIDDEN or box * (1 - hidden) < PIXELS:
                continue
            if self.perfect or q.get("always"):               # always: a thing that has this name in every picture, for worst cases
                finds.append(dict(cls=q["cls"], conf=.9, at=tuple(q["xy"]), sd=.05, fit=True, size=q["size"], true=q["id"]))
                continue
            e = self._draw(q, r, hidden, self._mood((q["id"], side), v), th)
            if e is not None:
                n = v / r
                at = np.asarray(q["xy"]) + n * e[1] + np.array([-n[1], n[0]]) * e[2]
                finds.append(dict(cls=q["cls"], conf=float(e[0]), at=tuple(at), sd=float(e[3]), fit=True if e[4] else None, size=q["size"], true=q["id"]))
        if not self.perfect:
            finds += self._false(side, o, R, xy, th)
        for f in finds:
            if f["cls"] == "person":
                f["look"] = self._wear(f["true"], math.dist(f["at"], o[:2]))
        return dict(t=t, side=side, xy=tuple(xy), yaw=yaw, z=z, finds=finds)

    # ------------------------------------------------------------------ chance
    def _mood(self, key, v):
        """A number from the normal distribution that belongs to a thing and a camera; it wanders with the way the view has changed since the last picture."""
        s = self.z.get(key)
        if s is None:
            s = self.z[key] = [self.rng.normal(), np.array(v)]
        k = math.exp(-float(np.hypot(*(v - s[1]))) / self.length)
        s[0] = k * s[0] + math.sqrt(1 - k * k) * self.rng.normal()
        s[1] = np.array(v)
        return s[0]

    def near(self, cls, r, hidden):
        """The K measured looks most like this one, the worst first: (looks, weights)."""
        L = self.rows[cls]
        d = (np.log2(np.maximum(L[:, 0], 1) / max(r, 1)) / .5) ** 2 + ((L[:, 1] - hidden) / .15) ** 2
        i = np.argsort(d)[:K]
        w = np.exp(-.5 * np.minimum(d[i], 30)) + 1e-6
        j = np.argsort(L[i, 2])
        return L[i[j]], w[j] / w.sum()

    def chance(self, cls, r, hidden, search=False):
        """Hit rate of a single picture."""
        L, w = self.near(cls, r, hidden)
        return float(w[L[:, 2] >= thresholds(self.light, search)[cls]].sum())

    def _draw(self, q, r, hidden, mood, th):
        L, w = self.near(q["cls"], r, hidden)
        e = L[min(int(np.searchsorted(np.cumsum(w), _norm(mood))), len(L) - 1)]
        return e[2:] if e[2] >= th[q["cls"]] else None

    def _false(self, side, o, R, xy, th):
        """Places that look like something else: a new one now and then while the view changes, seen again with the measured share for every 0.3 m."""
        s = self.last.get(side)
        a = math.atan2(R[1, 2], R[0, 2])
        moved = 9.0 if s is None else float(np.hypot(*(xy - s[0]))) + 1.0 * abs(math.remainder(a - s[1], 2 * math.pi))
        self.last[side] = (xy.copy(), a)
        k = self.stay ** (moved / .3)
        self.ghost = [g for g in self.ghost if g["side"] != side or (self.rng.random() < k and self._shows(g["at"], o, a))]
        new = self.rate * (1 - (0 if s is None else k))      # so that the share of pictures with a false alarm is the measured one
        for _ in range(self.rng.poisson(new)):
            c, conf, r, b, sd, fit = self.false[self.rng.integers(len(self.false))]
            at = self.place(c, o, a, r, b) if fit and sd < .1 else (o[0] + r * math.cos(a + b), o[1] + r * math.sin(a + b))
            if at is None:                                   # nothing there to be measured: a direction only
                at, sd, fit = (o[0] + r * math.cos(a + b), o[1] + r * math.sin(a + b)), 1.0, 0
            self.ghost.append(dict(side=side, cls=c, conf=conf, at=at, sd=sd, fit=fit))
        return [dict(cls=g["cls"], conf=g["conf"], at=g["at"], sd=g["sd"], fit=True if g["fit"] else None, size=SIZE.get(g["cls"], (.5, .5, .5)), true=None)
                for g in self.ghost if g["side"] == side and g["conf"] >= th[g["cls"]]]

    def place(self, cls, o, a, r, b):
        """Where a false name with a measured place sits. Here just as far as in the pictures; a simulation with a scene puts it on something that stands there (trial.py)."""
        return o[0] + r * math.cos(a + b), o[1] + r * math.sin(a + b)

    @staticmethod
    def _shows(p, o, a):
        v = np.asarray(p) - o[:2]
        return .3 < np.hypot(*v) < 11 and abs(math.remainder(math.atan2(v[1], v[0]) - a, 2 * math.pi)) < math.atan(360 / 924.3)


SIZE = dict(person=(.5, .5, 1.7), ball=(.22, .22, .22), bicycle=(1.7, .5, 1.0), car=(4.3, 1.8, 1.45), suitcase=(.6, .25, .5), chair=(.5, .5, .85), dog=(.7, .3, .5))


# ---------------------------------------------------------------------- from the pictures to sensor.json
def table(plan, truth, d, dets, plan_dr, truth_dr, d_dr, dets_dr, net="dfine_s"):
    import collections

    import confirm as F
    import measure as M
    name = dict(sun=0, shade=0, dusk=1, night=2)
    looks, false, n = {c: [] for c in M.MAIN if c != "dog"}, [], [0, 0, 0]
    pairs, again = [], [0, 0]
    show = dict(plan=[p for p in json.load(open(plan)) if p["split"] == "test"], drive=json.load(open(plan_dr)))
    for part, P in show.items():
        T, D, where = json.load(open(truth if part == "plan" else truth_dr)), F.load(dets if part == "plan" else dets_dr), d if part == "plan" else d_dr
        was = {}
        for p in P:
            if p["id"] not in T:
                continue
            things, ig = F.split(T[p["id"]])
            for l in ("sun",) if p["sun"] else ("shade", "dusk", "night"):
                i = name[l]
                n[i] += 1
                S = [(q, f) for q, f, no in F.sort(p, D[f"{p['id']}|{l}|{net}"], where, FLOOR) if not no]
                hit, _ = M.judge([q for q, _ in S], things, ig)
                v, now = M.look(p, where), []
                for t, (s, j) in zip(things, hit):
                    f, e = S[j][1] if s else None, (0.0, 0.0, 0.0, 0.0, 0)
                    if s and f is not None:                 # (without a place it is a direction only: counted as not found)
                        x = np.array(t["centre"][:2]) - v.lens[:2]
                        x /= np.hypot(*x)
                        g = np.array(f["at"]) - v.odo[:2] - t["centre"][:2]
                        e = (round(s, 3), round(float(g @ x), 3), round(float(g @ [-x[1], x[0]]), 3), round(f["sd"], 3), int(bool(f["fit"])))
                    row = [i, round(t["dist"], 2), round(t["hidden"], 2), *e]
                    if t["cls"] in looks and part == "plan":
                        looks[t["cls"]].append(row)
                    if part == "drive":
                        pairs.append((p["drive"], p["view"], i, t["obj"], t["cls"], row))
                th = thresholds(LIGHT[i])
                _, wrong = M.judge([q for q, _ in S if q[1] >= FLOOR], things, ig)
                a = math.atan2(v.R[1, 2], v.R[0, 2])
                for w in wrong:
                    f = next((f for q, f in S if q[0] == w[0] and q[2] == w[2]), None)
                    if f is None:
                        continue
                    g = np.array(f["at"]) - v.lens[:2]
                    false.append([i, w[0], round(w[1], 3), round(float(np.hypot(*g)), 2), round(math.remainder(math.atan2(g[1], g[0]) - a, 2 * math.pi), 3), round(f["sd"], 2), int(bool(f["fit"]))])
                    if w[1] >= th[w[0]]:
                        now.append((w[0], f["at"]))
                if part == "drive":
                    for c, at in was.get((p["drive"], l, p["view"] - 1), ()):
                        if p["view"] < 5:
                            again[1] += 1
                            again[0] += any(c == e and math.dist(at, b) < .8 for e, b in now)
                    was[p["drive"], l, p["view"]] = now
    out = dict(note="from the test pictures (looks) and the drives (length, false_stays); looks: class -> [light, distance m, share hidden, confidence (0: not found), error along the view, across, said sd, fit]; "
                    "false: [light, class, confidence, distance, bearing rad, said sd, fit]",
               pictures=dict(zip(LIGHT, n)), looks=looks, false=false, false_stays=round(again[0] / max(1, again[1]), 2), false_again=again, length=1.0,
               false_per_picture={l: round(sum(f[0] == i for f in false) / n[i], 3) for i, l in enumerate(LIGHT)})
    out["length"], prof = fit(pairs, out)
    out["length_profile"] = prof
    json.dump(out, open(os.path.join(HERE, "sensor.json"), "w"), separators=(",", ":"))
    print("pictures", n, "| looks", {c: len(L) for c, L in looks.items()}, "| false alarms above the floor", collections.Counter((LIGHT[f[0]], f[1]) for f in false), "| seen again after 0.3 m", again, "| length", out["length"], prof)


def fit(pairs, model):
    """How long a hit or a miss lasts: the length (m) under which the hits of neighbouring views in the drives are most likely."""
    path = os.path.join(HERE, "sensor.tmp")
    json.dump(model, open(path, "w"))
    E = [Eyes(l, 0, file=path) for l in LIGHT]
    os.remove(path)
    x, w = np.polynomial.hermite_e.hermegauss(40)
    w = w / w.sum()
    by = {}
    for dr, view, i, obj, c, row in pairs:
        if c in E[i].rows:
            q = min(max(E[i].chance(c, row[1], row[2]), .03), .97)
            by.setdefault((dr, i, obj), {})[view] = (q, row[3] >= thresholds(LIGHT[i])[c])
    from statistics import NormalDist
    inv = NormalDist().inv_cdf
    prof = {}
    for s in (.1, .2, .3, .5, .8, 1.2, 2.0, 3.0, 5.0):
        k, L = math.exp(-.3 / s), 0.0
        for v in by.values():
            for a in v:
                if a + 1 in v:
                    (p1, h1), (p2, h2) = v[a], v[a + 1]
                    z1, z2 = inv(1 - p1), inv(1 - p2)       # found when the number lies above z
                    up = np.array([1 - _norm((z2 - k * q) / math.sqrt(1 - k * k)) for q in x])
                    f1 = (x > z1) == h1
                    L += math.log(max(float((w * f1 * (up if h2 else 1 - up)).sum()), 1e-9))
        prof[s] = round(L, 2)
    return max(prof, key=prof.get), prof


if __name__ == "__main__":
    table(*sys.argv[1:])
