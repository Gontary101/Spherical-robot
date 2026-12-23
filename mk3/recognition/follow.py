"""
Whom to follow, by name. A name decides on a person and never on where it is safe to drive: that stays with the planner.

    again(q, dt, rows, name, others)   the row of the person followed under a new number, as a list of one, or []
    beside(q, rows, others, t)     while they are there: keeps in `others` the numbers of everybody who is seen at the same time somewhere else, with the time
    back(q, cam, others)       at the moment of the loss: back to where the CAMERA saw them last (the track may have slid off onto a piece of furniture since then)
    Search(q, t, me).step(t, me, free, path)     while they are lost: stands and looks around, goes once to where they were seen last, looks around there, reports them lost

q: dict(id, x, v) of the person when last seen, dt: seconds since; rows: (id, x, y, vx, vy, ...); name(id): "person", another class or None.
Within the first second a new number is the same person if it is where they must be now. After that only somebody with the NAME of a person counts, who stands where the lost one can have
stayed or walked on to, and only if nobody else is there: with two it cannot know, and looks on. Whoever was seen beside them (others) cannot be them. It never knows WHO somebody is: somebody else at exactly that place is taken for them.
"""
import math

import numpy as np

HAND = 1.0                                                  # s
AT, SPREAD, FAR = .8, .25, 1.5                              # m beside the way they were on: at first, more per second, at most (half a pavement)
WALKS = .4                                                  # m/s: who walks is somebody, also without a name
TURNS, EACH = (0.0, 45.0, -45.0, 90.0), 3.0                 # deg from where they should be, s for each: with a camera in front and one behind that is all round
FIRST, OFF = 3, .8                                          # looks before it goes; it goes to within 0.8 m of where they were seen last (a corner may hide them)
SLOW, FAR_OFF, TIME = .6, 15.0, 30.0                        # m/s, m and s at most on that way
SLIDES = 5.0                                                # s: older than that the camera's last place is no longer better than the track's
AHEAD = 6.0                                                 # s that somebody lost may have walked on without looking round


def reach(q, dt, xy):
    d, p = np.asarray(q["v"]) * min(dt, AHEAD), np.asarray(xy, float) - q["x"]
    f = min(max(float(p @ d) / max(float(d @ d), 1e-9), 0.0), 1.0)
    return float(np.linalg.norm(p - f * d)) < min(AT + SPREAD * dt, FAR)


def beside(q, rows, others, t=0.0):
    for r in rows:
        if r[0] != q["id"] and math.dist(r[1:3], q["x"]) > .8:
            others.setdefault(r[0], t)
    others.pop(q["id"], None)


def back(q, cam, others):
    """cam: dict(x, v, t) of the last picture that showed them, or None. Whoever was noted as somebody else after it was noted beside a track that may not have been them any more."""
    if cam is None or not .5 < q["t"] - cam["t"] < SLIDES:
        return False
    q.update(x=np.array(cam["x"], float), v=np.array(cam["v"], float))
    for i in [i for i, t in others.items() if t > cam["t"]]:
        del others[i]
    return True


def again(q, dt, rows, name, others=()):
    rows = [r for r in rows if name(r[0]) in (None, "person")]
    if dt <= HAND:
        c = [r for r in rows if r[0] not in others and math.dist(r[1:3], np.asarray(q["x"]) + np.asarray(q["v"]) * dt) < .6]
        return c if len(c) == 1 else []
    c = [r for r in rows if r[0] not in others and reach(q, dt, r[1:3]) and (name(r[0]) == "person" or math.hypot(r[3], r[4]) > WALKS)]
    return c if len(c) == 1 and name(c[0][0]) == "person" else []


class Search:
    """The person is lost. step gives dict(xy, heading, v, state): where to stand (odometry frame), which way to look, the highest speed; state "looking", "going" or "lost".
    free(points) -> bool: ground that has been seen, and no road. path: the planned way from here, (n, 2)."""

    def __init__(self, q, t, me):
        self.q, self.t, self.stand, self.turns, self.phase, self.way, self.was = q, t, np.array(me, float), TURNS[:FIRST], "first", 0.0, np.array(me, float)
        d = np.asarray(me, float) - q["x"]
        n = float(np.linalg.norm(d))
        self.to = np.asarray(q["x"], float) + d * min(OFF / max(n, 1e-6), 1.0)

    def _face(self, me):
        for d in (np.asarray(self.q["x"]) + np.asarray(self.q["v"]) * 3.0 - me, np.asarray(self.q["v"], float), self.to - self.was):
            if np.linalg.norm(d) > .3:
                return math.atan2(d[1], d[0])
        return 0.0

    def _next(self, phase, t, me):
        self.phase, self.t, self.stand, self.turns = phase, t, np.array(me, float), TURNS
        self.face = self._face(self.stand)

    def step(self, t, me, free=lambda P: True, path=()):
        me = np.asarray(me, float)
        if self.phase == "first":
            i = int((t - self.t) / EACH)
            if i < FIRST:
                return dict(xy=self.stand, heading=self._face(self.stand) + math.radians(self.turns[i]), v=SLOW, state="looking", n=i)
            n = np.linalg.norm(self.to - me)
            line = me + np.linspace(0, 1, max(int(n / .1), 2))[:, None] * (self.to - me)
            if .3 < n <= FAR_OFF and free(line):
                self.phase, self.t = "go", t
            else:
                self._next("last", t, me)
            self.was = me.copy()
        if self.phase == "go":
            self.way += float(np.linalg.norm(me - self.was))
            self.was = me.copy()
            if np.linalg.norm(self.to - me) > .35 and self.way < FAR_OFF and t - self.t < TIME and (not len(path) or free(np.asarray(path)[:, :2])):
                return dict(xy=self.to, heading=None, v=SLOW, state="going", n=10)
            self._next("last", t, me)                        # there, or no farther: once, not again
        i = int((t - self.t) / EACH)
        if i < len(TURNS):
            return dict(xy=self.stand, heading=self.face + math.radians(TURNS[i]), v=SLOW, state="looking", n=20 + i)
        return dict(xy=self.stand, heading=None, v=0.0, state="lost", n=30)
