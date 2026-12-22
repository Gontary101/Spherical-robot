"""
Counts what the detectors found in the pictures of run.py against the truth: hit rate, false alarms, wrong names, error of the place.

    python3 measure.py <plan.json> <truth.json> <dir of pictures> <photos.json> <results.json> <dets.json ...>

Hit: a box of the right class above its threshold that covers the visible part, or the whole outline inside the picture, with an overlap (IoU) of at least 0.4.
Counted are things up to 10.5 m of which at least 150 pixels and 15 % are to be seen; smaller ones and unclear ones in the photographs count neither way. False alarm: a box that
lies on no thing of its class (IoU < 0.2 and less than half of it inside one). Thresholds come from the tuning pictures only: the lowest from 0.30 on that
leaves at most ALARM false alarms of a class per picture there.
"""
import collections
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "demo", "world")]
import camera as C  # noqa: E402
import fuse  # noqa: E402

MAIN = ("person", "ball", "bicycle", "car", "suitcase", "chair", "dog")
ALARM, IOU = 0.03, 0.4
PLACE = "dfine_s"                                           # the errors of the place are worked out for this one
DIST = ((1, 2), (2, 3.5), (3.5, 6), (6, 10.5))


def iou(a, b):
    x = max(0, min(a[2], b[2]) - max(a[0], b[0])) * max(0, min(a[3], b[3]) - max(a[1], b[1]))
    q = lambda c: max(1e-9, (c[2] - c[0]) * (c[3] - c[1]))                            # noqa: E731
    return x / (q(a) + q(b) - x), x / q(a)


def judge(dets, things, ignore=()):
    """[(hit confidence or 0, det or None)] per counted thing, [(class, confidence, box, class of the thing it lies on or None)] of the false alarms."""
    hit, used, wrong = [(0.0, None)] * len(things), set(), []
    order = sorted(range(len(dets)), key=lambda i: -dets[i][1])
    for i in order:
        c, s, b = dets[i]
        best = max(((max(iou(b, t["box"])[0], iou(b, t.get("full", t["box"]))[0]), j) for j, t in enumerate(things) if t["cls"] == c and hit[j][1] is None), default=(0, -1))
        if best[0] >= IOU:
            hit[best[1]] = (s, i)
            used.add(i)
    for i in order:
        c, s, b = dets[i]
        if i in used or c not in MAIN:
            continue
        on = [t for t in list(things) + list(ignore) if t["cls"] == c]
        if any(max(iou(b, t["box"])[0], iou(b, t.get("full", t["box"]))[0]) >= .2 or max(iou(b, t["box"])[1], iou(b, t.get("full", t["box"]))[1]) >= .5 for t in on):
            continue
        o = max(((iou(b, t["box"])[0], t["cls"]) for t in things if t["cls"] != c), default=(0, None))
        wrong.append((c, s, b, o[1] if o[0] > .3 else None))
    return hit, wrong


def counted(t):
    return t["cls"] in MAIN and t["px"] >= 150 and t["hidden"] <= .85 and t.get("dist", 0) < 10.5 and not t.get("open")


def rate(k, n):
    """'71 % (55 to 83, n 42)': share and its 95 % range (Wilson)."""
    if not n:
        return "-"
    p, z = k / n, 1.96
    m, d = (p + z * z / 2 / n) / (1 + z * z / n), z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n) / (1 + z * z / n)
    return f"{100 * p:.0f} % ({100 * max(0, m - d):.0f}-{100 * min(1, m + d):.0f}, n {n})"


def square(path):
    """A stored depth or number picture; of an upright one only the upper square goes through the network."""
    import cv2                                              # only here: counting and tests run without it
    im = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    return im[:im.shape[1]]


MOVES = ("chair", "armchair", "bike", "car", "ball", "crate", "carton", "cone", "parcel", "wetsign", "board", "prop_coat", "prop_scarf", "parasol", "table", "coffeetable", "door", "leaf")
FIXED = []


def fixed():
    """The map: solids of everything that always stands there (demo/world/campus.py), without what people move."""
    if not FIXED:
        import mujoco
        sys.path.insert(0, os.path.join(HERE, "..", "demo"))
        import campus
        G = [g for g in campus.geoms() if not g["name"].startswith(MOVES)]
        x = mujoco.MjModel.from_xml_string(f'<mujoco><worldbody>{campus.xml(G, part="all")}</worldbody></mujoco>')
        y = mujoco.MjData(x)
        mujoco.mj_forward(x, y)
        FIXED.extend([mujoco, x, y])
    return FIXED


class Look:
    """One picture with what depth picture and LiDAR measure at the same moment. Assumed errors of alignment, one draw per picture (one sigma): camera to LiDAR
    0.3 deg, tilt of the robot 0.2 deg, map of the ground 1.5 cm; odometry within one drive 1 cm and 0.2 deg."""
    def __init__(self, p, d, cal=True):
        import layout as L
        self.p, self.use_map = p, True
        r = np.random.default_rng([int(p["id"][2:]), 77])
        e = np.radians(r.normal(0, [.3, .2, .3])) * cal
        zt = square(f"{d}/{p['id']}_z.png").astype(np.float32) / 1000
        self.zt = np.where(zt > 0, zt, 60.0)
        self.depth = fuse.sim_depth(self.zt, int(p["id"][2:]))
        c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
        self.B = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])           # level frame of the robot -> world
        self.o = np.array([p["x"], p["y"], p["ground"]])
        eye = self.o + [0, 0, C.R_WHEEL] + C.rot(p["yaw"], p["pitch"]) @ C.LIDAR
        self.R, self.lens = C.pose(p["x"], p["y"], p["ground"], p["yaw"], p["pitch"], p["mount"])
        q = fuse.scan_from_depth(self.zt, self.R, self.lens, eye, C.rot(p["yaw"], p["pitch"]), int(p["id"][2:]), p["mount"])
        q = q[np.isfinite(q[:, 0])]
        q = q[r.random(len(q)) > .02]
        v = q - eye
        n = np.linalg.norm(v, axis=1, keepdims=True)
        q = eye + v * (1 + r.normal(0, .02, n.shape) / n)
        dz = r.normal(0, .015) * cal
        o = self.o
        self.ground = lambda x, y: L.ground(o[0] + c * np.asarray(x) - s * np.asarray(y), o[1] + s * np.asarray(x) + c * np.asarray(y)) - o[2] + dz
        self.scan = (q - self.o) @ self.B @ C.rot(e[0], e[1]).T
        self.pitch = p["pitch"] + e[2] * .7
        self.odo = r.normal(0, [.01, .01, math.radians(.2)]) * cal
        self.off = r.normal(0, [.03, .03, math.radians(.3)]) * cal
        self.N = square(f"{d}/{p['id']}_i.png")[::2, ::2]

    def known(self, P, tol):
        """Is there a fixed surface of the map where these points were measured? The robot believes itself 3 cm and 0.3 deg off (one sigma)."""
        mj, x, y = fixed()
        c, s = math.cos(self.off[2]), math.sin(self.off[2])
        Q = (P @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])) @ self.B.T + self.o + [self.off[0], self.off[1], 0]
        out, gid = np.zeros(len(Q), bool), np.zeros(1, np.int32)
        for i, q in enumerate(Q):
            v = q - self.lens
            n = np.linalg.norm(v)
            t = mj.mj_ray(x, y, self.lens, v / n, None, 1, -1, gid)
            out[i] = t > 0 and abs(t - n) < tol[i]
        return out

    def find(self, cls, box):
        """Place of the thing in a box in the robot's own frame, and in the odometry frame ("at")."""
        f = fuse.position(cls, box, self.depth, self.scan, self.pitch, self.ground, self.p["mount"], known=self.known if self.use_map else None)
        if f:
            c, s = math.cos(self.odo[2]), math.sin(self.odo[2])
            g = self.B @ np.array(f["xyz"])
            f["at"] = (self.o[0] + self.odo[0] + c * g[0] - s * g[1], self.o[1] + self.odo[1] + s * g[0] + c * g[1])
        return f

    def error(self, t, f):
        """(error of the middle, error of the distance to the seen surface, how, said sd) of a place found for the thing t."""
        if not f:
            return None
        g = self.B @ np.array(f["xyz"]) + self.o
        vv, uu = np.nonzero((self.N == t["k"]) & (self.zt < 60))
        if len(vv) == 0:
            return None
        X = (C.ray(uu * 2 + 1, vv * 2 + 1, self.p["mount"]) * self.zt[vv, uu][:, None]) @ self.R.T
        near = float(np.percentile(np.hypot(X[:, 0], X[:, 1]), 10))
        return float(np.hypot(*(g[:2] - t["centre"][:2]))), f["near"] - near, f["how"], f["sd"]


LOOKS = {}


def look(p, d):
    if (d, p["id"]) not in LOOKS:
        LOOKS[d, p["id"]] = Look(p, d)
    return LOOKS[d, p["id"]]


def place(p, t, b, d):
    v = look(p, d)
    return v.error(t, v.find(t["cls"], b))


def detail(net, P, J, R, d):
    """Tables of one detector: hit rate by class, distance, light, what is seen of a person, how much is hidden; errors of the place."""
    th, Q = R[net]["thresholds"], collections.defaultdict(list)
    for j in J[net]:
        if j["light"] == "photo" or j["split"] != "test":
            continue
        for t, (s, i) in zip(j["things"], j["judged"][0]):
            Q[t["cls"]].append(dict(t, light=j["light"], hit=s >= th[t["cls"]] and i is not None, det=j["dets"][i][2] if i is not None else None, pic=j["id"]))
    out = {}
    say = lambda k, L: (out.__setitem__(k, [sum(q["hit"] for q in L), len(L)]), rate(*out[k]))[1]                          # noqa: E731
    day = ("sun", "shade")
    print(f"\n== {net}: hit rate by distance (day), sun / shade / dusk / night")
    for c in MAIN[:-1]:
        L = Q[c]
        a = [say(f"{c} {lo}-{hi} m", [q for q in L if q["light"] in day and lo <= q["dist"] < hi]) for lo, hi in DIST]
        b = [say(f"{c} {x}", [q for q in L if q["light"] == x]) for x in ("sun", "shade", "dusk", "night")]
        e = [say(f"{c} hidden {n}", [q for q in L if q["light"] in day and f(q["hidden"])]) for n, f in (("under 0.3", lambda h: h < .3), ("0.3 to 0.85", lambda h: h >= .3))]
        print(f"{c:9s} 1-2 m {a[0]} | 2-3.5 m {a[1]} | 3.5-6 m {a[2]} | 6-10 m {a[3]} || {b[0]} / {b[1]} / {b[2]} / {b[3]} || free {e[0]} | partly hidden {e[1]}")
    L = [q for q in Q["person"] if q["light"] in day and q["hidden"] < .5]
    print("person, by how high the picture reaches on the body:", " | ".join(f"to {n}: " + say(f"person seen to {n}", [q for q in L if lo <= q["seen_to"] < hi]) for n, lo, hi in (("knee (under 0.6 m)", 0, .6), ("hip (0.6-1.0)", .6, 1.0), ("chest (1.0-1.45)", 1.0, 1.45), ("head", 1.45, 9))))
    big = lambda t: max(t["box"][2] - t["box"][0], t["box"][3] - t["box"][1]) >= 100                                      # noqa: E731
    F = [(t, h[0] >= th[t["cls"]]) for j in J[net] if j["light"] == "photo" for t, h in zip(j["things"], j["judged"][0]) if j["split"] == "test" and big(t)]
    print("same size and free (longer side at least 100 pixels, under 30 % hidden), pictures by day / photographs:")
    for c in MAIN[:-1]:
        x = say(f"{c} big and free", [q for q in Q[c] if q["light"] in day and q["hidden"] < .3 and big(q)])
        out[f"{c} big, photograph"] = [sum(h for t, h in F if t["cls"] == c), sum(t["cls"] == c for t, _ in F)]
        print(f"  {c:9s} {x} / {rate(*out[c + ' big, photograph'])}")
    print("each object by day:", ", ".join(f"{o} {sum(q['hit'] for q in L)} of {len(L)}" for o, L in sorted(((o, [q for q in Q[c] if q["obj"] == o and q["light"] in day]) for c in MAIN[:-1] for o in {q["obj"] for q in Q[c]}), key=lambda x: x[0]) if len(L) > 3))
    E = []
    if net == PLACE:
        print("place, by day (middle of the thing; distance to its front; reported too near or too far by more than 0.5 m):")
        for c in MAIN[:-1]:
            for q in Q[c]:
                if q["hit"] and q["light"] in day:
                    E.append((c, q["dist"], q["hidden"], place(P[q["pic"]], q, q["det"], d), q["pic"]))
            for n, f in [(f"{lo}-{hi} m", lambda x, h, lo=lo, hi=hi: lo <= x < hi) for lo, hi in ((1, 3.5), (3.5, 6), (6, 10.5))] + [("free", lambda x, h: h < .3), ("partly hidden", lambda x, h: h >= .3)]:
                K = [e for k, x, h, e, _ in E if k == c and f(x, h)]
                if any(K):
                    m, r = np.array([e[0] for e in K if e]), np.array([e[1] for e in K if e])
                    v = out[f"place {c} {n}"] = dict(n=len(K), none=sum(e is None for e in K), middle_median=round(float(np.median(m)), 3), middle_90=round(float(np.percentile(m, 90)), 3), front_median=round(float(np.median(abs(r))), 3),
                                                     front_90=round(float(np.percentile(abs(r), 90)), 3), too_near=int((r < -.5).sum()), too_far=int((r > .5).sum()), how=dict(collections.Counter(e[2] for e in K if e)))
                    print(f"  {c:9s} {n:13s} n {v['n']:3d}, no place {v['none']}: middle {v['middle_median']:.2f} m (90 %: {v['middle_90']:.2f}), front {v['front_median']:.2f} m (90 %: {v['front_90']:.2f}), too near {v['too_near']}, too far {v['too_far']}  {v['how']}")
    R[net]["detail"] = out
    return E


def main(plan, truth, d, photos, out, *files):
    P, T, F, D = {p["id"]: p for p in json.load(open(plan))}, json.load(open(truth)), {r["id"]: r for r in json.load(open(photos))}, {}
    for f in files:
        D.update(json.load(open(f)))
    nets = sorted({k.split("|")[2] for k in D})
    J = {}                                                  # net -> list of judged pictures
    for k, dets in D.items():
        i, light, net = k.split("|")
        if light == "photo":
            r = F[i]
            th, ig, split = [dict(t, px=9999, hidden=0) for t in r["objects"] if t["cls"] in MAIN], r["ignore"], r["split"]
        else:
            if i not in T:
                continue
            th, ig, split = [t for t in T[i] if counted(t)], [t for t in T[i] if not counted(t)], P[i]["split"]
        J.setdefault(net, []).append(dict(id=i, light=light, split=split, things=th, dets=dets, judged=judge(dets, th, ig)))
    R = {}
    for net in nets:
        th = {}
        tune = [j for j in J[net] if j["split"] == "tune" and j["light"] != "night"]
        for c in MAIN:
            s = sorted((w[1] for j in tune for w in j["judged"][1] if w[0] == c), reverse=True)
            k = int(ALARM * len(tune))
            th[c] = round(max(.30, (s[k] + .005) if len(s) > k else 0), 3)
        R[net] = dict(thresholds=th)
        print(f"\n== {net}: thresholds {th}")
        for name, sel in (("tuning", lambda j: j["split"] == "tune" and j["light"] != "night"), ("test, day", lambda j: j["split"] == "test" and j["light"] in ("sun", "shade")), ("dusk", lambda j: j["split"] == "test" and j["light"] == "dusk"),
                          ("night", lambda j: j["split"] == "test" and j["light"] == "night"), ("photographs", lambda j: j["split"] == "test" and j["light"] == "photo")):
            L = [j for j in J[net] if sel(j)]
            row = {}
            for c in MAIN:
                h = [j["judged"][0][i][0] >= th[c] for j in L for i, t in enumerate(j["things"]) if t["cls"] == c]
                fa = sum(w[0] == c and w[1] >= th[c] for j in L for w in j["judged"][1])
                row[c] = dict(hits=int(sum(h)), n=len(h), false=fa)
            R[net][name] = dict(pictures=len(L), classes=row)
            print(f"{name:12s} {len(L):4d} pictures | " + " | ".join(f"{c} {rate(v['hits'], v['n'])}, false {v['false']}" for c, v in row.items()) + f" | false alarms per picture {sum(v['false'] for v in row.values()) / max(1, len(L)):.2f}")
    for net in nets:                                        # the same scenes from three places of the camera
        th = R[net]["thresholds"]["person"]
        same = [i[2:] for i in T if P[i]["mount"] == "mast" and "le" + i[2:] in T and "te" + i[2:] in T]
        for m, a in (("built", "te"), ("level", "le"), ("mast", "ma")):
            L = [(t, h[0] >= th) for j in J[net] if j["id"][:2] == a and j["id"][2:] in same and j["light"] in ("sun", "shade") for t, h in zip(j["things"], j["judged"][0]) if t["cls"] == "person" and t["dist"] < 3.7]
            if L:
                R[net]["mount " + m] = dict(pictures=len(same), people=len(L), hits=sum(h for _, h in L), head=sum(t["head"] > .5 for t, _ in L), head_hit=sum(t["head"] > .5 and h for t, h in L), seen_to=float(np.median([t["seen_to"] for t, _ in L])))
                q = R[net]["mount " + m]
                print(f"{net} camera {m}: {len(same)} pictures, people up to 3.7 m hit {rate(q['hits'], q['people'])}, head in the picture {q['head']} of {q['people']}, reaches on the body to {q['seen_to']:.2f} m (median)")
    E = {net: detail(net, P, J, R, d) for net in nets} if any(j["light"] != "photo" for j in J[nets[0]]) else {}
    json.dump(R, open(out, "w"), indent=1)
    return P, T, F, J, R, E


if __name__ == "__main__":
    main(*sys.argv[1:])
