"""
The same thing seen again from several places before it counts.

    m = Memory();  m.look(t, (x, y), found, in_view);  m.entered()  ->  list of dict(cls, xy, conf, n, looks, t, sd)

found: list of dict(cls, conf, at=(x, y) in the odometry frame, sd, fit) of one picture; what cannot have the size of its class (fit False) is left out.
in_view(x, y) -> True if the picture shows that place. A thing is entered when it was found at least TWICE from places at least APART m from each other and in
at least SHARE of the pictures that showed its place. Before that it is only a candidate: `candidates("person")` serves caution (slower, wider), never boldness.
Whatever is not entered stays what it was without this file: an obstacle in the map.
"""
import math

APART, SHARE, FORGET = 0.25, 0.4, 3.0                       # m, share, s without being found although in view
SPEED = dict(person=1.8, dog=3.0, bicycle=3.0)              # m/s, how far things of the class may move between two pictures


class Memory:
    def __init__(self):
        self.L = []

    def look(self, t, robot, found, in_view=lambda x, y: True):
        free = [f for f in found if f.get("fit") is not False]
        old = [q for q in self.L]
        pairs = []
        for i, q in enumerate(old):
            for j, f in enumerate(free):
                if f["cls"] == q["cls"]:
                    d = math.dist(q["xy"], f["at"])
                    far = math.dist(robot, f["at"])
                    gate = .35 + .03 * far + 2 * min(1.0, max(f["sd"], q["sd"])) + SPEED.get(q["cls"], 0) * min(1.0, t - q["t"])
                    if d < gate:
                        pairs.append((d / gate, i, j))
        ui, uj = set(), set()
        for _, i, j in sorted(pairs):
            if i in ui or j in uj:
                continue
            ui.add(i), uj.add(j)
            q, f = old[i], free[j]
            w = .7 if f["cls"] in SPEED else q["sd"] ** 2 / (q["sd"] ** 2 + f["sd"] ** 2)
            q.update(xy=tuple(a + w * (b - a) for a, b in zip(q["xy"], f["at"])), sd=max(.03, min(q["sd"], f["sd"])), t=t, n=q["n"] + 1, looks=q["looks"] + 1, conf=max(q["conf"], f["conf"]))
            q["from"].append(tuple(robot)), q["members"].append(f)
        for i, q in enumerate(old):
            if i not in ui and in_view(*q["xy"]):
                q["looks"] += 1
        self.L = [q for i, q in enumerate(old) if i in ui or not (in_view(*q["xy"]) and t - q["t"] > FORGET)]
        for j, f in enumerate(free):
            if j not in uj:
                self.L.append(dict(cls=f["cls"], xy=tuple(f["at"]), sd=f["sd"], conf=f["conf"], t=t, n=1, looks=1, **{"from": [tuple(robot)], "members": [f]}))

    @staticmethod
    def sure(q):
        return q["n"] >= 2 and q["n"] >= SHARE * q["looks"] and max(math.dist(a, b) for a in q["from"] for b in q["from"]) >= APART

    def entered(self, cls=None):
        return [q for q in self.L if self.sure(q) and cls in (None, q["cls"])]

    def candidates(self, cls=None):
        return [q for q in self.L if cls in (None, q["cls"])]
