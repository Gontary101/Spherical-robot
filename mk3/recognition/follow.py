"""
Whom to follow, by name. A name decides on a person and never on where it is safe to drive: that stays with the planner.

    again(q, dt, rows, name, others)   the row of the person followed under a new number, as a list of one, or []
    beside(q, rows, others)    while they are there: keeps in `others` the numbers of everybody who is seen at the same time somewhere else
    look(q, dt, me)            (heading in rad, number of the look) while they are lost: the robot stands still and looks around
    place(q, me, i)            where to look from: first where it stands, from the fourth look on where they were seen last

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
STAND, OFF = 3, .8                                          # looks from where it stands; after that it goes to within 0.8 m of where they were seen last and looks on from there: a corner may hide them


def reach(q, dt, xy):
    d, p = np.asarray(q["v"]) * dt, np.asarray(xy, float) - q["x"]
    f = min(max(float(p @ d) / max(float(d @ d), 1e-9), 0.0), 1.0)
    return float(np.linalg.norm(p - f * d)) < min(AT + SPREAD * dt, FAR)


def beside(q, rows, others):
    others.update(r[0] for r in rows if r[0] != q["id"] and math.dist(r[1:3], q["x"]) > .8)
    others.discard(q["id"])


def again(q, dt, rows, name, others=()):
    rows = [r for r in rows if name(r[0]) in (None, "person")]
    if dt <= HAND:
        c = [r for r in rows if r[0] not in others and math.dist(r[1:3], np.asarray(q["x"]) + np.asarray(q["v"]) * dt) < .6]
        return c if len(c) == 1 else []
    c = [r for r in rows if r[0] not in others and reach(q, dt, r[1:3]) and (name(r[0]) == "person" or math.hypot(r[3], r[4]) > WALKS)]
    return c if len(c) == 1 and name(c[0][0]) == "person" else []


def place(q, me, i):
    """Where to look from: None as long as it stays where it stands."""
    d = np.asarray(me, float) - q["x"]
    return None if i < STAND else np.asarray(q["x"], float) + (OFF * d / max(np.linalg.norm(d), 1e-6) if np.linalg.norm(d) > OFF else d)


def look(q, dt, me):
    to = np.asarray(q["x"]) + np.asarray(q["v"]) * min(dt, 3.0) - me
    i = int(max(dt - HAND, 0.0) / EACH)
    return math.atan2(to[1], to[0]) + math.radians(TURNS[i % len(TURNS)]), i
