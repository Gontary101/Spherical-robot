"""
The same thing seen again from several places before it counts, and the list p["objects"] for the autonomy.

    m = Memory();  m.look(t, (x, y), found, in_view);  m.entered()  ->  list of dict(cls, xy, conf, n, looks, t, sd)

found: list of dict(cls, conf, at=(x, y) in the odometry frame, sd, fit) of one picture; what cannot have the size of its class (fit False) is left out.
in_view(x, y) -> True if the picture shows that place. A thing is entered when it was found at least TWICE from places at least APART m from each other and in
at least SHARE of the pictures that showed its place. Before that it is only a candidate: `candidates("person")` serves caution (slower, wider), never boldness.
Whatever is not entered stays what it was without this file: an obstacle in the map.
objects(t): the interface of handoff/autonomy.md, dict(cls, conf, xyz, size, t) with more to it: id, sure (entered), sd (m, one sigma of the place), measured (depth or
LiDAR has seen a surface there, not only a size in the picture), v (vx, vy; 0 unless it has clearly moved).
"""
import math

APART, SHARE, FORGET = 0.25, 0.4, 3.0                       # m, share, s without being found although in view
SPEED = dict(person=1.8, dog=3.0, bicycle=3.0)              # m/s, how far things of the class may move between two pictures


SIZE = dict(person=(.5, .5, 1.7), ball=(.22, .22, .22), bicycle=(1.7, .5, 1.0), car=(4.3, 1.8, 1.45), suitcase=(.6, .25, .5), chair=(.5, .5, .85), dog=(.7, .3, .5))


def take(m, pictures):
    """Pictures (dict t, side: 1 front or -1 rear, xy, yaw, finds) into the memory, each with what its camera can see: 42 degrees wide, 0.5 to 10.5 m."""
    for p in pictures:
        a = p["yaw"] + (0.0 if p["side"] > 0 else math.pi)

        def in_view(x, y):
            u, v = x - p["xy"][0], y - p["xy"][1]
            return .8 < math.hypot(u, v) < 10.5 and abs(math.remainder(math.atan2(v, u) - a, 2 * math.pi)) < math.radians(19)
        m.look(p["t"], p["xy"], p["finds"], in_view)


class Memory:
    def __init__(self):
        self.L, self.n = [], 0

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
            if math.dist(q["xy"], f["at"]) > .15 + 2.5 * math.hypot(q["sd"], f["sd"]):
                w = .9                                      # it has moved: no mean of where it was and where it is
            q.update(xy=tuple(a + w * (b - a) for a, b in zip(q["xy"], f["at"])), sd=max(.03, min(q["sd"], f["sd"])), t=t, n=q["n"] + 1, looks=q["looks"] + 1, conf=max(q["conf"], f["conf"]))
            q["from"].append(tuple(robot)), q["members"].append(f)
            q["way"] = [w for w in q["way"] if t - w[0] < 1.0] + [(t, *f["at"], f["sd"])]
        for i, q in enumerate(old):
            if i not in ui and in_view(*q["xy"]):
                q["looks"] += 1
        self.L = [q for i, q in enumerate(old) if i in ui or not (in_view(*q["xy"]) and t - q["t"] > FORGET)]
        for j, f in enumerate(free):
            if j not in uj:
                self.L.append(dict(cls=f["cls"], xy=tuple(f["at"]), sd=f["sd"], conf=f["conf"], t=t, n=1, looks=1, id=self.n, way=[(t, *f["at"], f["sd"])], **{"from": [tuple(robot)], "members": [f]}))
                self.n += 1

    @staticmethod
    def sure(q):
        return q["n"] >= 2 and q["n"] >= SHARE * q["looks"] and max(math.dist(a, b) for a in q["from"] for b in q["from"]) >= APART

    def entered(self, cls=None):
        return [q for q in self.L if self.sure(q) and cls in (None, q["cls"])]

    def candidates(self, cls=None):
        return [q for q in self.L if cls in (None, q["cls"])]

    @staticmethod
    def speed(q):
        """(vx, vy) over the last second; nothing that the error of the place could make up."""
        a, b = q["way"][0], q["way"][-1]
        dt, d = b[0] - a[0], math.dist(a[1:3], b[1:3])
        if dt < .35 or d < .3 + 2 * max(a[3], b[3]):
            return 0.0, 0.0
        return (b[1] - a[1]) / dt, (b[2] - a[2]) / dt

    def objects(self, t, z=0.0):
        """What is known now. z: height of the ground under the robot in the odometry frame."""
        return [dict(id=q["id"], cls=q["cls"], conf=round(q["conf"], 3), xyz=(*q["xy"], z + SIZE[q["cls"]][2] / 2), size=q["members"][-1].get("size", SIZE[q["cls"]]), t=q["t"], sure=self.sure(q), sd=q["sd"],
                     measured=any(f["fit"] for f in q["members"][-5:]), v=self.speed(q)) for q in self.L if q["cls"] in SIZE]
