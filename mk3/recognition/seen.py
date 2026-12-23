"""
What a name changes for the robot. It adds caution or meaning and nothing else.

    seen = Seen()
    seen.step(t, xy, yaw, objects, tracks, cloud)     once per tick
        objects  p["objects"] (memory.Memory.objects), empty when nothing is recognised
        tracks   Tracker.people(all=True): (id, x, y, vx, vy, position sigma, speed sigma, radius, seconds since seen)
        cloud    LiDAR points 0.3 to 1.6 m over the ground, (n, 3): x, y in the odometry frame, height over the ground

    seen.movers    rows like `tracks` for people, dogs and bicycles that stand and that the tracker does not hold: known before they walk
    seen.v_max     speed limit now (m/s); inf when no name asks for one
    seen.closed    [(x, y, r, until)] the gap between two people who stand together
    seen.loose     [(x, y, r, cls)] stays an obstacle now, does not belong into the lasting map
    seen.rows(tracks)        the tracks and the movers, where whoever keeps their name keeps their number too (for "follow me")
    seen.name(track id)      class or None;   seen.objects(cls)   [(x, y, size, conf, t)] of what was found twice
    seen.reason(xy, yaw)     one sentence when something with a name stands in the way

    Seen(known)              known(P) -> for each place (n, 2) in the odometry frame: does the map have something fixed there, within the error of map and place (0.15 m)? Left out: never

THE RULE. Whatever LiDAR or depth cameras measure stays an obstacle, whatever the network says. This file never gets the obstacle map, never returns a point or a track to be taken
out, and its limits are joined to the others by min() and by adding rows. So a wrong name costs time and a missed one costs the extra caution, never the obstacle
(tests: test_rule, test_wrong_name).

| class     | what changes |
|---|---|
| person    | known while standing, before they walk (planner keeps 0.8 m where there is room); at most 1.0 m/s within 1.5 m; the gap between two who stand together is closed; in the way: wait and ask, never push |
| dog       | like a person, slower and wider: 0.8 m/s within 2 m |
| bicycle   | like a person at 1.0 m/s: somebody may ride off |
| ball      | rolling: at most 0.8 m/s within 5 m, and for 5 s after: a child may follow. Lying: 1.2 m/s within 1.0 m. Goal of "lost ball" |
| car       | may move off: at most 1.0 m/s within 1.5 m of its near side; not learned as lasting |
| chair     | may be moved by somebody: stays out of the lasting map |
| suitcase, bag | not pushed, not driven round for ever: reported, "may I ask you to move it?"; stays out of the lasting map |

At night the network calls bollards people. Such a name only slows down (and the thing stays the obstacle it is) if ALL of this holds: the camera puts it where the map has a post, it is lower
than 1 m, every LiDAR point around it belongs to the map, and it has never moved. A child beside the post, somebody sitting on it, or whatever begins to move is a person with the full distance (test_bollard).
Somebody "stands there" (movers) only where the LiDAR has points too and outside the robot's own hull: a false name beside the axle once closed the way all round.
The first sight already slows down (`sure` is not asked for); movers and the closed gap need less doubt, see below.
"""
import math

import numpy as np

# within `near` metres (gap between the hulls) at most `v` m/s
SLOW = dict(person=(1.5, 1.0), dog=(2.0, .8), bicycle=(1.5, 1.0), ball=(1.0, 1.2), car=(1.5, 1.0))
ROLLING = (5.0, .8, 5.0)                                     # m, m/s, s
EASE = 1.0                                                  # m/s^2 with which the limit falls on the way there
WALKS = ("person", "dog", "bicycle")
LOOSE = dict(chair=.35, suitcase=.35, ball=.15, bicycle=.9, car=2.4)
RADIUS = dict(person=.25, dog=.35, bicycle=.5, ball=.11, car=.0, suitcase=.3, chair=.3)      # (a car's near side is what is measured)
ROBOT = .315
REACH = 6.0                                                 # m: farther off the error of the place can be metres (README)
TALK = (.5, 2.0)                                            # m between two who stand together
POST = 1.0                                                  # m: a gap is closed only between two who are higher than that, measured by the LiDAR (at night the network takes bollards for people)
HOLD = 10.0                                                 # s that LiDAR points alone keep the name of somebody who stands where no camera looks
KEEP, TWICE = 2.0, 3.0                                      # s a closed gap lasts after it was last seen; s an unconfirmed name lasts
SLID = 2.0, 1.5                                             # s since the picture, m between track and picture: a track that broke off is put back to where the camera saw them stand
MOVED, MORE = .25, 5.0                                      # m from its first place: it moves; s for which LiDAR points that are not in the map count against a post
GONE = 1.0                                                  # s without any LiDAR point where somebody stood


class Seen:
    def __init__(self, known=None):
        self.known = known or (lambda P: np.zeros(len(P), bool))
        self.K, self.same, self.done, self.closed, self.t = {}, {}, {}, [], None     # same: number of an object -> number of the thing it turned out to be; done: forgotten, until a newer picture
        self.ball, self.extra = (-9.0, (0.0, 0.0)), 0

    # ------------------------------------------------------------------ one tick
    def step(self, t, xy, yaw, objects=(), tracks=(), cloud=None):
        dt = .1 if self.t is None else max(t - self.t, 1e-3)
        self.t, self.xy = t, np.asarray(xy, float)
        now = set()
        for o in objects or ():
            if self.done.get(o["id"], -9.0) >= o["t"]:
                continue
            new = np.array(o["xyz"][:2], float)
            i = self.same.get(o["id"], o["id"])
            if i not in self.K:                              # new, or an old one under a new number
                old = [(np.linalg.norm(k["xy"] - new), j) for j, k in self.K.items() if k["cls"] == o["cls"]]
                if old and min(old)[0] < .35 + 2 * min(o["sd"], .3):
                    i = min(old)[1]
                elif o["id"] in self.done or o["id"] in self.K:          # was forgotten: whoever comes back gets a new number, so that follow.py asks whether it can be the same one
                    self.extra += 1
                    i = 10 ** 6 + self.extra
                else:
                    i = o["id"]
                self.same[o["id"]] = i
            k = self.K.get(i)
            if k is not None and o["t"] > k["t"] and k["cls"] in WALKS and t - k["more"] < .5 and np.linalg.norm(new - k["xy"]) > max(1.0, .5 + 3 * o["sd"]):
                self.extra += 1                              # a metre off, and the LiDAR still has somebody at the old place (something the map does not know): this is somebody else, or nobody
                i = self.same[o["id"]] = 10 ** 6 + self.extra
                k["alone"], k = True, None
            now.add(i)
            if k is None:
                k = self.K[i] = dict(id=-1 - i, cls=o["cls"], xy=new, v=np.zeros(2), t=-9.0, seen=t, born=t, track=None, sure=False, high=0.0, body=-9.0, more=-9.0, moved=False, first=(new, o["sd"]))
            if o["t"] > k["t"]:                              # a new picture has shown it
                if k["track"] is None:                       # (the tracker knows better where somebody is who walks)
                    k["xy"] = new
                k["moved"] |= np.linalg.norm(new - k["first"][0]) > max(MOVED, 3 * (o["sd"] + k["first"][1]))
                k["cam"] = new, np.hypot(*o.get("v", (0.0, 0.0))) if o.get("measured", True) else 9.0
                k.update(t=o["t"], seen=t, at=new, conf=o["conf"], size=o["size"], sd=o["sd"], measured=o.get("measured", True), v=np.array(o.get("v", (0.0, 0.0))), sure=k["sure"] or o["sure"], left=False, alone=False)
        self._follow(t, dt, tracks, cloud)
        for i in [i for i, k in self.K.items() if self._over(i, k, now, t)]:
            self.done.update({o: self.K[i]["t"] for o, j in self.same.items() if j == i})
            del self.K[i]
        self.same = {a: b for a, b in self.same.items() if b in self.K}
        self._between(t)
        self._limit(t)
        self.movers = [(k["id"], *k["xy"], 0.0, 0.0, min(k["sd"], .5), .3, RADIUS[k["cls"]], t - k["seen"]) for k in self._standing(tracks)]
        self.loose = [(*k["xy"], LOOSE[k["cls"]], k["cls"]) for k in self.K.values() if k["cls"] in LOOSE]
        return self

    def _follow(self, t, dt, tracks, cloud):
        """The LiDAR looks all round, the camera 43 degrees: it carries on who was named, walking (tracker) or standing (points at the place)."""
        T = {r[0]: r for r in tracks}
        for k in self.K.values():
            if k["track"] is not None and k["track"] not in T:
                k["track"] = None                           # settled into the map: stands there, say the points below. Lost while walking: gone, whatever stands beside the place
                k["left"] = np.hypot(*k["v"]) > .3
                c = k.get("cam")                            # the camera has just seen them stand here: the track had slid off to something beside them
                if k["left"] and c and c[1] < .3 and t - k["t"] < SLID[0] and np.linalg.norm(c[0] - k["xy"]) < SLID[1]:
                    k.update(xy=c[0], at=c[0], v=np.zeros(2), left=False, seen=t)
        free = [r for r in tracks if all(k["track"] != r[0] for k in self.K.values())]
        P = sorted((float(np.hypot(r[1] - k["xy"][0], r[2] - k["xy"][1])), i, j) for i, k in self.K.items() if k["track"] is None and k["cls"] in WALKS for j, r in enumerate(free))
        used = set()
        C = None if cloud is None or not len(cloud) else np.asarray(cloud)[:, :2]
        for d, i, j in P:
            if d > .7:
                break
            k = self.K[i]
            if k["track"] is None and j not in used and not (C is not None and self._stays(k, free[j], C)):
                k.update(track=free[j][0], left=False)
                used.add(j)
        H = np.asarray(cloud)[:, 2] if C is not None else None
        for k in self.K.values():
            if k["cls"] not in WALKS:
                continue
            if C is None:
                k["body"] = t                                # (no LiDAR given: the picture is believed)
            else:
                near = np.hypot(*(C - k["xy"]).T) < .45
                if near.sum() >= 3:
                    k["body"] = t
                    if (~np.asarray(self.known(C[near]), bool)).sum() >= 2:
                        k["more"] = t                        # something stands there that the map does not have
                k["high"] = max(k["high"], float(H[np.hypot(*(C - k["xy"]).T) < .3].max(initial=0.0)))
            if k["track"] is not None:
                k["moved"] |= np.hypot(*T[k["track"]][3:5]) > .3
                r = T[k["track"]]
                k["xy"], k["v"], k["seen"] = np.array(r[1:3]), np.array(r[3:5]), t - r[8]
                k["at"] = k["xy"]
            elif C is not None and not k["left"]:
                m = C[np.hypot(*(C - k["xy"]).T) < .45]
                if len(m) >= 3:
                    u = m.mean(0) - self.xy
                    new = m.mean(0) + .12 * u / max(np.linalg.norm(u), 1e-6)     # the seen half of a body lies in front of its middle
                    new = k["xy"] + min(1.0, 2.0 * dt) * (new - k["xy"])
                    if np.linalg.norm(new - k["at"]) < .5:   # farther than that somebody else's points draw it away
                        k["xy"] = new
                    k["seen"] = t

    def _stays(self, k, r, C):
        """Somebody walks past somebody who stands: are there still points at the old place that the walker cannot be? Then the name stays there."""
        if k["measured"] is False or np.hypot(*k["v"]) > .3:
            return False
        m = C[(np.hypot(*(C - k["xy"]).T) < .3) & (np.hypot(C[:, 0] - r[1], C[:, 1] - r[2]) > .35)]
        return len(m) >= 3 and (~np.asarray(self.known(m), bool)).sum() >= 2

    def _over(self, i, k, now, t):
        """Is this name to be forgotten? (The obstacle stays in the map in any case.)"""
        if k["cls"] in WALKS and k["track"] is None and k["measured"] and t - max(k["seen"], k["t"]) > GONE:
            return True                                      # the LiDAR looks all round: nobody stands there any more, first sight or second
        if i in now and t - k["t"] < TWICE:
            return False
        if not k["sure"]:
            return k["track"] is None and t - k["t"] > TWICE
        if k["track"] is not None:
            return False
        if i not in now:                                     # memory.Memory has looked there for 3 s and found nothing
            return not k.get("alone") or t - k["t"] > HOLD   # (alone: its number went on to somebody else, the LiDAR keeps it)
        return k["cls"] in WALKS and t - k["t"] > HOLD

    def _standing(self, tracks):
        return [k for k in self.K.values() if k["cls"] in WALKS and k["track"] is None and k["measured"] and ROBOT + .15 < np.linalg.norm(k["xy"] - self.xy) < REACH
                and self.t - k["body"] < GONE and not self._post(k) and all(math.dist(k["xy"], r[1:3]) > .45 for r in tracks)]

    def _post(self, k):
        """Is this "person" a bollard of the map? Only if nothing at all speaks against it."""
        return k["high"] < POST and not k["moved"] and self.t - k["more"] > MORE and "cam" in k and bool(np.all(self.known(k["cam"][0][None])))

    # ------------------------------------------------------------------ what follows from it
    def _between(self, t):
        S = [k for k in self.K.values() if k["cls"] == "person" and k["sure"] and k["measured"] and k["high"] > POST and np.hypot(*k["v"]) < .25 and np.linalg.norm(k["xy"] - self.xy) < REACH]
        self.closed = [q for q in self.closed if q[3] > t]
        for i, a in enumerate(S):
            for b in S[i + 1:]:
                d = b["xy"] - a["xy"]
                n = float(np.linalg.norm(d))
                if TALK[0] < n < TALK[1]:
                    new = [(*(a["xy"] + f * d), .30, t + KEEP) for f in np.linspace(0, 1, 2 + int(n / .4))[1:-1]]
                    self.closed = [q for q in self.closed if all(math.dist(q[:2], p[:2]) > .3 for p in new)] + new

    def _limit(self, t):
        v = math.inf
        for k in self.K.values():
            if k["cls"] == "ball" and np.hypot(*k["v"]) > .4 and t - k["t"] < 1.0:
                self.ball = t, tuple(k["xy"])
            if k["cls"] in SLOW:
                near, w = SLOW[k["cls"]]
                v = min(v, self._ease(k["xy"], RADIUS[k["cls"]], near, w))
        if t - self.ball[0] < ROLLING[2]:
            v = min(v, self._ease(np.array(self.ball[1]), 0, *ROLLING[:2]))
        self.v_max = v

    def _ease(self, p, r, near, v):
        gap = max(float(np.linalg.norm(p - self.xy)) - r - ROBOT - near, 0.0)
        return math.sqrt(v * v + 2 * EASE * gap)

    # ------------------------------------------------------------------ answers
    def rows(self, tracks):
        by = {k["track"]: k["id"] for k in self.K.values() if k["track"] is not None and k["cls"] == "person"}
        return [(by.get(r[0], r[0]), *r[1:]) for r in tracks] + self.movers

    def persons(self, near=None):
        """For follow.py only, never for the planner: everybody with the name of a person, at any distance (movers ends at REACH, and somebody 6.4 m ahead is not lost) and also with a track
        that the tracker has not confirmed yet. The caller leaves out whom rows() has already.
        near: who is seen for a second within 0.8 m of this place counts before the second look from elsewhere, for the robot stands still while it looks for somebody."""
        return [(k["id"], *k["xy"], *k["v"], k["sd"], .3, RADIUS["person"], self.t - k["seen"]) for k in self.K.values()
                if k["cls"] == "person" and k["measured"] and not self._post(k) and self.t - max(k["seen"], k["body"]) < GONE
                and (k["sure"] or near is not None and self.t - k["born"] > 1.0 and math.dist(k["xy"], near) < .8)]

    def name(self, i):
        c = [k for k in self.K.values() if i in (k["track"], k["id"])]
        return min(c, key=lambda k: (not k["sure"], WALKS.index(k["cls"]) if k["cls"] in WALKS else 9))["cls"] if c else None

    def objects(self, cls):
        return [(*k["xy"], k["size"], k["conf"], k["t"]) for k in self.K.values() if k["cls"] == cls and k["sure"]]

    def reason(self, xy, yaw, far=1.6):
        say = dict(person="somebody stands in the way: waiting, then asking", dog="a dog is in the way: waiting", suitcase="a bag or suitcase is in the way: asking for it to be moved", bicycle="a bicycle is in the way",
                   chair="a chair is in the way", ball="a ball is in the way", car="a car is in the way")
        c, s = math.cos(yaw), math.sin(yaw)
        P = [(np.linalg.norm(k["xy"] - xy), k["cls"]) for k in self.K.values() if (k["xy"] - xy) @ (c, s) > 0 and abs((k["xy"] - xy) @ (-s, c)) < .5]
        P = [p for p in P if p[0] < far]
        return say[min(P)[1]] if P else None
