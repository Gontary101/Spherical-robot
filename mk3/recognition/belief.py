"""Which of the people is the one the robot follows? ONE belief: a probability for everybody who is there and one for "out of sight"; together they are 1.

    b = Belief(like, light);  b.step(t, me, yaw, tracks, pictures, cloud, tall)  every tick;  b.begin(number)  once;  b.state() -> ("follow" | "unsure" | "search", body or None)

Only two things move it. (1) WHERE: a cloud of places where the guide can be by now, let loose at the last sure place and moment, at walking speed, round walls; whoever turns up where it is dense
may be the guide, elsewhere it is a stranger; places seen empty drop out. (2) LOOKS: is it a person at all (camera), and does it wear the same (clothes.py). Things that are no person hold no share.
The belief says whom to follow, never where it is safe to drive: the planner has everybody and everything from the LiDAR, whatever stands here.

Frame: odometry. tracks: rows of ../autonomy Tracker.people(all=True). pictures: dict(t, side 1 front or -1 rear, xy, yaw, finds=[dict(cls, conf, at, sd, fit, look)]). cloud: (n, 3) x, y, height over the ground.
tall(P) -> bool per place: nobody can walk there."""
import math

import numpy as np

FOLLOW, KEEP_ON, RIVAL = .8, .5, .3                         # share from which one is followed; share down to which the one followed stays it; if somebody else has that much, it follows nobody: it stands and looks
OTHERS = (.01, .03, .02, .06)                               # what else turns up anew like that, per m2 (assumed; the quarter has 4 to 6 walkers on 600 m2 of pavement): a track; a track, a name, a name where ... (as PRIOR)
N, REACH = 500, .7                                          # places in the cloud; m round a place that count as there
WALK, STAND, WAIT, AHEAD = (.4, 1.4), .3, .8, .5            # m/s; share that stands; share that stands at the next change (about 7 s later: who leads and is not followed any more waits, assumed); share that walks on as before (assumed: who gets lost has mostly turned off)
HIT = dict(day=((3.5, .96), (6.0, .93), (10.5, .80)), dusk=((3.5, .93), (6.0, .85), (10.5, .60)), night=((3.5, .90), (6.0, .75), (10.5, .40)))          # a single picture finds a person who is free to be seen (README, rounded down)
FALSE = dict(day=.03, dusk=.06, night=.15)                  # ... or gives that name to a thing (assumed from the false alarms; at night bollards)
VIEW, NEAR, FAR = math.radians(19), .9, 9.0                 # rad off the axis, m: where a picture would show somebody
VIEWS, TIME = 1.0, 20.0                                     # m, s: a new picture says only as much as the view has changed (measured: hits and misses last about 1 m of way; false names stay as well; how long a miss lasts while nothing moves is assumed)
PRIOR = (.3, .1, .1, .02)                                   # is it a person, before any picture: a track; a track where the map has something tall; a name; a name where the map has something tall
SLIP = (.002, .02, .05, .25, .5)                            # per s (assumed): it is no longer the person; seen by camera and LiDAR; the same with somebody else within BESIDE; a track without the camera, points without a track and without the camera, seen by neither
BESIDE = 1.2                                                # m: a track that the camera shows on a person can only have gone over to somebody who is that near
CLOTHES, TRUST = .5, 1.4                                    # weight of one look: half of what was measured (7 artificial people, an upper bound); all looks of one body together never count more than this (log-odds: 4 to 1),
                                                            # for somebody else may be dressed alike and the light may have changed
CELL, HITS, STOOD, SEEN, OLD, TAKEN = .1, 6, 2.0, 1.5, .75, (.5, .2)    # m, ticks, s, s, share, s: what stood at a place before the guide came there is not the guide. A cell is old when it has held points for STOOD; a body is an old thing if so much
CLEAR, HIDE = 1.0, .35                                      # of what the LiDAR sees of it is old, a track has gone over to it after TAKEN; m round the guide in which nothing becomes old; m round a body that are its own points
LEARN, FEW = 6, 2                                           # looks that make the memory of the clothes; from how many on it counts
MET, SWAP = .6, .15                                         # m; share exchanged when two people come that near and the tracker may mix them up


def logit(p):
    return math.log(p / (1 - p))


class Belief:
    def __init__(self, like=None, light="day", seed=0):
        self.like, self.light, self.rng = like, light, np.random.default_rng([seed, 31])
        self.B, self.n, self.t, self.out = {}, 0, None, 1.0
        self.P, self.w, self.on = np.zeros((N, 4)), np.full(N, 1 / N), None        # places and speeds; whom it follows
        self.mem, self.last, self.met, self.left = [[], []], None, {}, []
        self.G, self.E, self.L = np.zeros(1 << 20, np.uint8), np.full(1 << 20, np.inf), np.full(1 << 20, -np.inf)      # per cell (they repeat after 102 m): ticks with a point; the moment of the first and of the last one
        self.K = np.zeros(0, np.int64)                        # the cells that are not empty

    # ------------------------------------------------------------------ what there is
    def _new(self, x, v, track, tall):
        self.n += 1
        k = 2 * (track is None) + bool(tall is not None and np.any(tall(np.array(x, float) + np.array([(0, 0), (.15, 0), (-.15, 0), (0, .15), (0, -.15)]))))
        known, kin = self._known(np.array(x, float))
        self.B[self.n] = b = dict(kin=kin | {self.n}, id=self.n, x=np.array(x, float), v=np.array(v, float), track=track, seen=self.t, born=self.t, x0=np.array(x, float), p=logit(PRIOR[k]), others=OTHERS[k] + known, same=0.0, b=0.0, cam=None, shot=-9.0, missed=False, walked=False, was=False, near=0.0, view=None, miss=None, other=0.0, go=np.array(v, float), own=(np.array(x, float), np.array(v, float), self.t), old=None, stood=np.array(x, float), first=self.density(np.array(x, float)))
        return b

    def _known(self, x):
        """Per m2: a stranger who was here a moment ago and has lost their number (seen by the camera only, they get a new one every metre) is more likely than a new one.
        And the numbers they may have had."""
        self.left = [q for q in self.left if self.t - q[1] < 3.0]
        a = [(m, .5 + WALK[1] * (self.t - t), kin) for y, t, m, kin in self.left if np.linalg.norm(x - y) < .5 + WALK[1] * (self.t - t)]
        return sum(m / (math.pi * d ** 2) for m, d, _ in a), {k for *_, kin in a for k in kin}

    # ------------------------------------------------------------------ what stood there before
    def _cell(self, X, di=0, dj=0):
        i = np.floor(X / CELL).astype(np.int64)
        return ((i[:, 0] + di) & 1023) << 10 | ((i[:, 1] + dj) & 1023)

    def _before(self, C, R, dt):
        """Which bodies are something that stood there before the guide came? Whatever it is, a thing or somebody who waits, it is not the guide: they were elsewhere, in plain view."""
        if self.on is None or not len(C):
            return
        k = self.K                                            # seen empty: gone
        if len(k):
            m = np.floor(self.me / CELL).astype(np.int64)
            X = (np.c_[(k >> 10) - m[0], (k & 1023) - m[1]] + 512) % 1024 - 512
            X = (X + m + .5) * CELL
            k = k[(np.hypot(*(X - self.me).T) < 8.0) & self._free(R, X, .35)]
            self.G[k] -= np.minimum(self.G[k], 3)
            self.E[k[self.G[k] == 0]] = np.inf
            self.K = self.K[self.G[self.K] > 0]
        g = self.B.get(self.on)
        if g is not None and g["b"] >= FOLLOW and self.t - self.last[2] < .3:      # only while the guide is surely somewhere else: what turns up while they are lost may be they
            c = np.unique(self._cell(C[np.hypot(*(C - g["x"]).T) > CLEAR]))
            self.E[c[self.G[c] == 0]] = self.t
            self.G[c], self.L[c], self.K = np.minimum(self.G[c] + 1, 3 * HITS), self.t, np.union1d(self.K, c)
        else:
            late = self.K[self.E[self.K] > self.last[2] - STOOD]
            self.G[late], self.E[late] = 0, np.inf
        e = np.max([np.where((self.E[k] < self.t - STOOD) & (self.G[k] >= HITS), self.L[k], -np.inf) for k in (self._cell(C, i, j) for i in (-1, 0, 1) for j in (-1, 0, 1))], 0)
        for b in self.B.values():
            near = np.hypot(*(C - b["x"]).T) < HIDE
            if near.sum() < 3:
                continue
            a = float((e[near] > min(b["own"][2], self.last[2]) - SEEN).mean())   # it was still there when the body came, or when the guide got lost: what stood in the guide's shadow may have walked off (seed 3)
            if a >= OLD if b["old"] is None else (a >= OLD) == b["old"]:
                b["old"], b["other"] = a >= OLD, 0.0
            else:                                             # it changes only after TAKEN: a few points more or less do not make a thing a person
                b["other"] += dt
                if b["old"] is None or b["other"] > TAKEN[bool(b["old"])]:
                    b["old"], b["other"] = a >= OLD, 0.0
            if a < .5:
                b["go"] = b["go"] + min(dt / .7, 1.0) * (b["v"] - b["go"])
                b["own"] = b["x"].copy(), b["go"].copy(), self.t

    def _bodies(self, tracks, cloud, dt, tall):
        T, B = {r[0]: r for r in tracks}, self.B
        for b in B.values():
            if b["track"] is not None and b["track"] not in T:
                b["track"] = None                            # settled into the map: whoever stands there is carried by the points
        have = {b["track"]: b for b in B.values()}
        for i, r in T.items():
            b = have.get(i) or self._new(r[1:3], r[3:5], i, tall)
            b.update(x=np.array(r[1:3], float), stood=np.array(r[1:3], float), v=np.array(r[3:5], float), seen=max(b["seen"], self.t - r[8]))
            if not b["walked"] and np.linalg.norm(b["v"]) > .4 and np.linalg.norm(b["x"] - b["x0"]) > 1.0 and r[8] < .2:
                b["walked"], b["p"] = True, b["p"] + 2.0      # things do not walk
        C = np.zeros((0, 2)) if cloud is None else np.asarray(cloud, float).reshape(-1, 3)[:, :2]
        X = np.array([b["x"] for b in B.values() if b["track"] is not None]).reshape(-1, 2)
        if len(C) and len(X):
            C = C[np.hypot(C[:, None, 0] - X[None, :, 0], C[:, None, 1] - X[None, :, 1]).min(1) > .35]
        for b in B.values():
            if b["track"] is None:
                m = C[np.hypot(*(C - b["x"]).T) < .35] if len(C) else C
                b["v"] = np.zeros(2)
                if len(m) >= 3 and np.linalg.norm(m.mean(0) - b["stood"]) < .35:         # who walks off has a track again: points farther away are something else
                    u = m.mean(0) - self.me
                    b["x"] = b["x"] + min(1.0, 2 * dt) * np.clip(m.mean(0) + .12 * u / max(np.linalg.norm(u), 1e-6) - b["x"], -.2, .2)
                    b["seen"] = self.t

    def _same(self, dt):
        """Two numbers on one body become one, their shares are added. Two people very near each other may be mixed up by the tracker: a part of the shares is exchanged, once."""
        L = sorted(self.B.values(), key=lambda b: (b["track"] is None, -b["b"]))
        for i, a in enumerate(L):
            for c in L[i + 1:]:
                if a["id"] not in self.B or c["id"] not in self.B:
                    continue
                d, k = float(np.linalg.norm(a["x"] - c["x"])), (min(a["id"], c["id"]), max(a["id"], c["id"]))
                one = d < .45 and (a["track"] is None or c["track"] is None)
                c["near"] = c["near"] + dt if one else max(c["near"] - dt, 0.0)
                if one and c["near"] > .8:
                    a["b"], a["p"], a["was"], a["kin"] = a["b"] + c["b"], max(a["p"], c["p"]), a["was"] or c["was"], a["kin"] | c["kin"]
                    if c["cam"] and (a["cam"] is None or c["cam"][2] > a["cam"][2]):
                        a["cam"], a["missed"], a["shot"] = c["cam"], c["missed"], c["shot"]
                    if self.on == c["id"]:
                        self.on = a["id"]
                    del self.B[c["id"]]
                elif d < MET and a["p"] > 0 and c["p"] > 0 and a["was"] and c["was"] and not a["old"] and not c["old"]:
                    if k not in self.met:
                        a["b"], c["b"] = a["b"] + SWAP * (c["b"] - a["b"]), c["b"] + SWAP * (a["b"] - c["b"])
                    self.met[k] = self.t
                elif d > 1.2:
                    self.met.pop(k, None)

    # ------------------------------------------------------------------ the camera
    def _picture(self, q, cloud, tall):
        R = self._ranges(cloud)
        axis = q["yaw"] + (0.0 if q["side"] > 0 else math.pi)
        found = [f for f in q["finds"] if f["cls"] == "person" and f.get("fit")]
        pairs = sorted((float(np.linalg.norm(b["x"] - b["v"] * (self.t - q["t"]) - f["at"])) - 2 * min(f["sd"], .3), i, j) for i, b in self.B.items() for j, f in enumerate(found))
        hit, used = {}, set()
        for d, i, j in pairs:
            if d < .55 and i not in hit and j not in used:
                hit[i] = found[j]
                used.add(j)
        for j, f in enumerate(found):
            if j not in used and cloud is not None and len(cloud) and (np.hypot(*(np.asarray(cloud)[:, :2] - f["at"]).T) < .45).sum() >= 3:
                b = self._new(f["at"], (0, 0), None, tall)      # somebody who has never moved: only the camera can know
                hit[b["id"]] = f
        for i, b in self.B.items():
            x = b["x"] - b["v"] * (self.t - q["t"]) - q["xy"]
            d = float(np.hypot(*x))
            f = hit.get(i)
            if f is None and not (NEAR < d < FAR and abs(math.remainder(math.atan2(x[1], x[0]) - axis, 2 * math.pi)) < VIEW and self._free(R, b["x"], -.45 if b["track"] is not None else -.7)):
                continue
            H, F = next((h for lim, h in HIT[self.light] if d < lim), .3), FALSE[self.light]
            a = 1.0 if b["view"] is None else 1 - math.exp(-float(np.linalg.norm(x - b["view"])) / VIEWS - (q["t"] - b["shot"]) / TIME)
            if f:
                b["cam"], b["seen"] = (np.array(f["at"], float), b["v"].copy(), q["t"]), max(b["seen"], q["t"])
                if b["track"] is None:
                    b["stood"] = b["stood"] + .3 * (b["cam"][0] - b["stood"])
            b["missed"] = f is None
            if f and b["miss"] and a < b["miss"][0]:         # a view counts as a hit if one of its pictures shows them: the miss is taken back
                a, k, s = b["miss"]
                b["p"], b["b"] = b["p"] - k, b["b"] / s
            elif a < .12:
                continue                                      # the same view once more
            b["view"], b["shot"], p = x.copy(), q["t"], self.person(b)
            h, g = (H, F) if f else (1 - H, 1 - F)
            if f and i == self.on and b["b"] > .5:
                self.out *= (.2 + .8 * F / H) ** a            # a track that slips off goes to a thing four times in five (assumed): a person here speaks against that
            s, k = (h / (p * h + (1 - p) * g)) ** a, float(np.clip(b["p"] + a * math.log(h / g), -5, 5)) - b["p"]
            b["b"], b["p"], b["miss"] = b["b"] * s, b["p"] + k, None if f else (a, k, s)          # the guide is a person: somebody else only with p
            look = f and f.get("look")
            if look is None or self.like is None:
                continue
            if b["id"] == self.on and b["b"] > .9:
                for part, m in zip(look, self.mem):
                    if part is not None and len(m) < LEARN:
                        m.append(part)
            else:
                m = [np.median(m, 0) if len(m) >= FEW else None for m in self.mem]
                k = float(np.clip(b["same"] + a * CLOTHES * self.like(m, look, self.light), -TRUST, TRUST))
                b["b"], b["same"] = b["b"] * math.exp(k - b["same"]), k

    def _ranges(self, cloud):
        """The nearest thing in every direction (2 degrees)."""
        R = np.full(180, np.inf)
        if cloud is not None and len(cloud):
            v = np.asarray(cloud)[:, :2] - self.me
            np.minimum.at(R, (np.degrees(np.arctan2(v[:, 1], v[:, 0])) // 2).astype(int) % 180, np.hypot(v[:, 0], v[:, 1]))
        return R

    def _free(self, R, X, more=-.45):
        """Is the line to these places free (more < 0), or are the places themselves seen empty (more > 0)?"""
        v = np.atleast_2d(X) - self.me
        d, i = np.hypot(v[:, 0], v[:, 1]), (np.degrees(np.arctan2(v[:, 1], v[:, 0])) // 2).astype(int)
        out = np.minimum(np.minimum(R[(i - 1) % 180], R[i % 180]), R[(i + 1) % 180]) > d + more if more > 0 else R[i % 180] > d + more
        return out if np.ndim(X) == 2 else bool(out[0])

    # ------------------------------------------------------------------ out of sight
    def _loose(self, m, x, v, t0, tall):
        """The share m leaves a body: it goes to places round (x, v) where the guide was at t0."""
        if m <= 0:
            return
        n = int(round(N * m / max(self.out + m, 1e-9)))
        self.out += m
        if n < 1:
            if self.rng.random() > N * m / self.out:
                return
            n = 1
        i = self.rng.choice(N, n, replace=False)
        self.P[i, :2] = np.asarray(x) + self.rng.normal(0, .15, (n, 2))
        self._speeds(i, v)
        self.w[i] = self.w.mean()
        for _ in range(int(min(max(self.t - t0, 0.0), 8.0) / .25)):
            self._walk(i, .25, tall)
        self.w /= self.w.sum()

    def _speeds(self, i, v=None):
        n = len(i)
        a = self.rng.uniform(-math.pi, math.pi, n)
        if v is not None and np.hypot(*v) > .25:
            a = np.where(self.rng.random(n) < AHEAD, math.atan2(v[1], v[0]) + self.rng.normal(0, .6, n), a)
        s = np.where(self.rng.random(n) < (WAIT if v is None else STAND), 0.0, self.rng.uniform(*WALK, n))
        self.P[i, 2], self.P[i, 3] = s * np.cos(a), s * np.sin(a)

    def _walk(self, i, dt, tall):
        X = self.P[i, :2] + self.P[i, 2:] * dt
        bad = np.asarray(tall(X), bool) if tall is not None else np.zeros(len(i), bool)
        self.P[i[~bad], :2] = X[~bad]
        turn = bad | (self.rng.random(len(i)) < .15 * dt)
        if turn.any():
            self._speeds(i[turn])

    def density(self, x):
        return float(self.w[np.hypot(*(self.P[:, :2] - x).T) < REACH].sum()) / (math.pi * REACH ** 2)

    # ------------------------------------------------------------------ one tick
    def step(self, t, me, yaw, tracks=(), pictures=(), cloud=None, tall=None):
        dt = .1 if self.t is None else max(t - self.t, 1e-3)
        self.t, self.me, self.yaw = t, np.asarray(me, float), yaw
        self._bodies(tracks, cloud, dt, tall)
        R = self._ranges(cloud)
        self._before(np.zeros((0, 2)) if cloud is None else np.asarray(cloud, float).reshape(-1, 3)[:, :2], R, dt)
        self._same(dt)
        i = np.arange(N)
        if self.on is not None:
            self._walk(i, dt, tall)
            d = np.hypot(*(self.P[:, :2] - self.me).T)
            w = self.w * np.where((d < 8.0) & self._free(R, self.P[:, :2], .35), .3 ** (dt / .5), 1.0)      # seen empty
            self.out *= float(w.sum())
            self.w = w / w.sum()
            if 1 / float((self.w ** 2).sum()) < N / 3:
                self.P, self.w = self.P[self.rng.choice(N, N, p=self.w)], np.full(N, 1 / N)
                self.P[:, :2] += self.rng.normal(0, .05, (N, 2))
        for q in pictures or ():
            self._picture(q, cloud, tall)
        for b in list(self.B.values()):
            gone, was = t - b["seen"] > (1.0 if b["track"] is None else 1.5), b["b"]
            if b["b"] > 0:                                   # the track may have left the person
                sure = b["cam"] and t - b["cam"][2] < 1.5
                taken = b["old"]                             # it stays on something that stood there before: the guide has gone on from where the track last had points of its own
                m = b["b"] if gone or b["p"] < -1.5 or taken else b["b"] * min(SLIP[4 if t - b["seen"] > .3 else any(c is not b and c["p"] > 0 and not c["old"] and np.linalg.norm(c["x"] - b["x"]) < BESIDE for c in self.B.values()) if sure else 2 if b["track"] is not None else 3] * dt, 1.0)
                c = b["cam"] if b["cam"] and b["missed"] and t - b["cam"][2] < 8.0 else (b["x"] - b["v"] * (t - b["seen"]), b["v"], b["seen"])
                if taken and b["id"] != self.on:             # somebody who has stood there all the time: what they held goes to the others, not to places round them
                    b["b"] = m = 0.0
                elif taken:
                    c = b["own"]
                    b["was"], b["first"] = False, 0.0
                    if b["id"] == self.on and b["b"] >= KEEP_ON:
                        self.last = c
                b["b"] -= m
                self._loose(m, *c, tall)
            if gone:
                self.left.append((b["x"].copy(), b["seen"], (1 - was) * self.person(b), b["kin"]))
                del self.B[b["id"]]
        for b in self.B.values():                            # somebody turns up, or turns out to be a person: the guide, or a stranger?
            if b["p"] > 0 and not b["old"]:
                r = max(self.density(b["x"]), 0.0 if b["was"] else b["first"]) / b["others"]          # (where and when it was first seen, if it took a while to know that it is a person)
                b["b"] += self.out * (r * math.exp(b["same"]) if not b["was"] else .05 * dt * min(r, 1.0))
                b["was"] = True
            elif b["p"] < -1.5:
                b["was"], b["first"] = False, 0.0
        self._sum()
        if self.on is not None:
            b = max(self.B.values(), key=lambda b: b["b"], default=None)
            if b is not None and b["b"] >= FOLLOW and self.person(b) > .8:
                self.on = b["id"]
            b = self.B.get(self.on)
            if b is not None and b["b"] >= KEEP_ON and not (b["missed"] and b["cam"]):
                self.last = (b["x"].copy(), b["v"].copy(), t)
            elif b is not None and b["b"] >= KEEP_ON:
                self.last = b["cam"]

    def _sum(self):
        s = self.out + sum(b["b"] for b in self.B.values())
        self.out /= s
        for b in self.B.values():
            b["b"] /= s

    def begin(self, i):
        self.on, self.out = i, .03
        for b in self.B.values():
            b["b"], b["was"] = .97 * (b["id"] == i), b["was"] or b["p"] > 0
        b = self.B[i]
        self.last = (b["x"].copy(), b["v"].copy(), self.t)
        self.P[:, :2] = b["x"]
        self._speeds(np.arange(N), b["v"])

    def person(self, b):
        return 1 / (1 + math.exp(-b["p"]))

    def state(self):
        b = max(self.B.values(), key=lambda b: b["b"], default=None)
        if b is not None and self.person(b) > .8 and (b["b"] >= FOLLOW or b["id"] == self.on and b["b"] >= KEEP_ON and self.out + b["b"] >= 1 - RIVAL):
            return "follow", b
        rival = b and max((c["b"] for c in self.B.values() if c is not b), default=0.0)
        return ("search", None) if b is None or b["b"] < KEEP_ON or rival >= RIVAL else ("unsure", b)

    def worth(self, heading, cloud=None, seen=()):
        """How much a look this way (front and rear camera) can change the belief: the share of the guide's possible places it shows, and people of whom it is not known whether they are the guide.
        seen: headings looked at a moment ago."""
        R = self._ranges(cloud)
        s = 0.0
        for a in (heading, heading + math.pi):
            v = self.P[:, :2] - self.me
            d, e = np.hypot(v[:, 0], v[:, 1]), np.arctan2(v[:, 1], v[:, 0])
            ok = (d > NEAR) & (d < FAR) & (np.abs((e - a + math.pi) % (2 * math.pi) - math.pi) < VIEW) & self._free(R, self.P[:, :2])
            new = np.array([min((abs(math.remainder(x - h - k, 2 * math.pi)) for h in seen for k in (0, math.pi)), default=9.0) > VIEW for x in e]) if len(seen) else True
            s += self.out * float((self.w * ok * new).sum())
            for b in self.B.values():
                u = b["x"] - self.me
                if NEAR < np.hypot(*u) < FAR and abs(math.remainder(math.atan2(u[1], u[0]) - a, 2 * math.pi)) < VIEW:
                    k = max(self.density(b["x"]), b["first"]) * math.exp(b["same"]) / b["others"] * self.out
                    s += b["b"] * (1 - b["b"]) if b["was"] else self.person(b) * k / (1 + k)        # not yet known to be a person: what it would take over if it is one
        return s


# ---------------------------------------------------------------------- what the robot does while it has nobody
PERHAPS, APART = .1, 2.5                                     # share from which somebody is worth going nearer; m it keeps from them
SLOW, FAR_OFF, OFF, HOLD, GIVE_UP = .6, 15.0, .2, 2.5, 30.0     # m/s, m of way, m before the place (from farther off a corner still hides them), s per look, s without the guide until it says "lost"
STUCK, LOOKS = 4.0, 3                                        # s without coming .3 m nearer: something or somebody is in the way, it looks round from where it is; so many looks, then it goes on
WAYLESS = .7                                                 # s without a way over ground it has seen, until it stops and looks; never a step onto such ground: the next metre is judged at once


class Search:
    """Out of sight: once to the last sure place (slowly, only over ground seen before, no road), then look round where a look is worth most. If somebody might be the guide, it goes nearer
    for a better look, to where they stand now, and keeps APART: who stands still learns nothing new from the same view. Once to each in one search, also if they walk off or get a new number: no robot that keeps coming. Nothing after GIVE_UP: lost, and wait there.
    step(t, me, free, path, cloud) -> dict(xy, heading, v, state "going" | "looking" | "lost", n)"""

    def __init__(self, belief, t, me):
        self.b, self.t0, self.me = belief, belief.last[2], np.asarray(me, float)
        d = self.me - belief.last[0]
        self.to = belief.last[0] + d * min(OFF / max(np.linalg.norm(d), 1e-6), 1.0)
        self.way, self.phase, self.n, self.since, self.seen, self.asked = 0.0, "go", 0, -9.0, [], set()
        self.near, self.ok, self.again = (1e9, t), t, None     # .. and after how many looks it goes on to the last sure place, if something kept it from getting there

    def step(self, t, me, free=lambda P: True, path=None, cloud=None):
        """free(places) -> may it drive there; path: the planner's way, () as long as it has none, None without a planner (then the straight line counts)."""
        me = np.asarray(me, float)
        self.way, self.me = self.way + float(np.linalg.norm(me - self.me)), me.copy()
        if t - self.t0 > GIVE_UP:
            return dict(xy=me, heading=None, v=0.0, state="lost", n=-1)
        if self.phase == "look" and t - self.since > HOLD:
            c = max((b for b in self.b.B.values() if not b["kin"] & self.asked and b["b"] >= PERHAPS and self.b.person(b) > .5), key=lambda b: b["b"], default=None)
            if c is not None and (len(self.seen) >= 3 or c["b"] >= RIVAL):
                d = me - c["x"]
                self.asked |= c["kin"]
                self.again = None
                if np.linalg.norm(d) > APART + .5:
                    self.to, self.phase, self.n = c["x"] + d * APART / np.linalg.norm(d), "go", self.n + 1
                    self.near, self.ok = (1e9, t), t
            elif self.again is not None and len(self.seen) >= self.again:
                self.phase, self.near, self.ok, self.again, self.n = "go", (1e9, t), t, None, self.n + 1
        if self.phase == "go":
            n = float(np.linalg.norm(self.to - me))
            if n < self.near[0] - .3:
                self.near = n, t
            W = me + np.linspace(0, 1, max(int(n / .1), 2))[:, None] * (self.to - me) if path is None else np.array([q[:2] for q in path], float).reshape(-1, 2)
            if len(W) and free(W):                           # (until 23 December the straight line counted in the first moment, when there is no way yet: with a bicycle rack in between the robot never set out)
                self.ok = t
            a = W[np.hypot(*(W - me).T) < 1.0]
            now = not len(a) or free(a)
            if n > .35 and t - self.near[1] < STUCK and self.way < FAR_OFF and now and t - self.ok < WAYLESS:
                return dict(xy=self.to, heading=None, v=SLOW, state="going", n=self.n)
            if n > .35 and self.way < FAR_OFF and not self.asked:
                self.again = len(self.seen) + LOOKS
            self.phase, self.stand, self.since = "look", me.copy(), -9.0
        if t - self.since > HOLD:
            H = np.arange(0, 2 * math.pi, math.pi / 9)
            g = [self.b.worth(h, cloud, self.seen[-3:]) - .01 * abs(math.remainder(h - self.b.yaw, 2 * math.pi)) for h in H]
            self.head = float(H[int(np.argmax(g))])
            self.seen, self.since, self.n = self.seen + [self.head], t, self.n + 1
        return dict(xy=self.stand, heading=self.head, v=SLOW, state="looking", n=self.n)
