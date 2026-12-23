"""What somebody wears, for "follow me": colour of the upper and the lower clothing, from the camera picture and the depth picture. No face, nothing that says who it is: only "looks like the one I set out with".
The robot keeps it in memory for one mission and forgets it at the end.

read(picture, box, depth, xyz, pitch) -> [upper, lower], each (brightness, red, blue) or None if it is not to be seen
like(template, look, light)           -> log of the odds that both are the same person (0: says nothing), from the spread measured below
python clothes.py rows | table         -> clothes.json, from the test pictures (see below)"""
import json
import math
import os

import numpy as np

import camera as C
import fuse

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = ((.95, 1.40), (.18, .75))                            # m over the ground: jacket or shirt; trousers or skirt (a robot this low sees only the lower one when it is near)
FEW = 60                                                     # pixels of the halved picture that a part must have
MOST = 3.0                                                   # no single look counts for more than this


def read(picture, box, depth, xyz, pitch=0.0, m="built", k=2):
    R, o = fuse.eye(pitch, m)
    h, w = depth.shape
    x0, y0, x1, y1 = [int(round(v / k)) for v in box]
    v, u = np.mgrid[max(y0, 0):min(y1, h), max(x0, 0):min(x1, w)]
    z = depth[v, u]
    ok = z > .2
    P = o + (C.ray(u * k + k / 2, v * k + k / 2, m) * z[..., None]) @ R.T
    ok &= np.hypot(P[..., 0] - xyz[0], P[..., 1] - xyz[1]) < .40
    a = (picture[::k, ::k][v, u] / 255.0) ** 2.2 + .004
    out = []
    for lo, hi in PARTS:
        q = a[ok & (P[..., 2] > lo) & (P[..., 2] < hi)]
        if len(q) < FEW:
            out.append(None)
            continue
        c = np.median(q, 0)
        out.append((float(np.log2(c @ (.2126, .7152, .0722))), float(np.log2(c[0] / c[1])), float(np.log2(c[2] / c[1]))))
    return out


class Like:
    """Two looks of one person differ by the spread `same`, those of two people by `same` + `other` (covariances per part and light, measured)."""
    def __init__(self, file=None, d=None):
        d = d or json.load(open(file or os.path.join(HERE, "clothes.json")))
        self.S = {}
        for l, L in d["spread"].items():
            for i, (s, b) in enumerate(L):
                s, b = np.array(s), np.array(b)
                t = s + b
                self.S[l, i] = np.linalg.inv(s), np.linalg.inv(t), .5 * (np.linalg.slogdet(t)[1] - np.linalg.slogdet(s)[1])

    def __call__(self, a, b, light="day", n=1):
        """a: what is remembered, as the mean of n looks."""
        e = 0.0
        for i, (p, q) in enumerate(zip(a, b)):
            if p is None or q is None or (light, i) not in self.S:
                continue
            d = np.subtract(p, q)
            s, t, c = self.S[light, i]
            e += c - .5 * float(d @ s @ d) + .5 * float(d @ t @ d)
        return float(np.clip(e, -MOST, MOST))


def rows(plan, truth, d, dets, net="dfine_s"):
    """Every person found in the pictures: [picture, light, person or None (a false alarm), distance, confidence, upper, lower]."""
    import confirm as F
    import measure as M
    import run
    T, D, out = json.load(open(truth)), F.load(dets), []
    for p in json.load(open(plan)):
        if p["id"] not in T:
            continue
        L = [l for l in run.lights(p) if f"{p['id']}|{l}|{net}" in D]
        for l in L:
            S = [q for q in D[f"{p['id']}|{l}|{net}"] if q[0] == "person" and q[1] > .3]
            if not S:
                continue
            v, im = M.look(p, d), run.picture(d, p, l)
            for q in S:
                f = v.find("person", q[2])
                if not f or f["fit"] is False:
                    continue
                b = [(M.iou(q[2], t["box"])[0], t["obj"], t["dist"]) for t in T[p["id"]] if t["cls"] == "person"]
                o = max(b, default=(0, None, 0))
                if .1 < o[0] < .5:
                    continue
                a = read(im, q[2], v.depth, f["xyz"], v.pitch, p["mount"])
                out.append([p["id"], p["split"], l, o[1] if o[0] >= .5 else None, round(o[2], 2), round(q[1], 2), *[None if c is None else [round(x, 2) for x in c] for c in a]])
        M.LOOKS.clear()
    return out


GROUP = dict(sun="day", shade="day", dusk="dusk", night="night")


def table(files):
    """clothes.json from the rows: spread (per light and part the covariance of one person's looks and that between people) and looks (what sensor.py draws from)."""
    import collections
    L = [r for f in files for r in json.load(open(f)) if r[1] != "mount"]
    who = sorted({r[3] for r in L if r[3]})
    P, spread, n = collections.defaultdict(list), {}, {}
    for r in L:
        P[r[3], GROUP[r[2]]].append(r)
    for l in ("day", "dusk", "night"):
        spread[l], n[l] = [], []
        for i in (6, 7):
            X = [np.array([r[i] for r in P[p, l] if r[i] is not None]) for p in who]
            X = [x for x in X if len(x) >= 3]
            W = sum((x - x.mean(0)).T @ (x - x.mean(0)) for x in X) / sum(len(x) - 1 for x in X) + np.diag([.15, .03, .03]) ** 2
            B = np.cov(np.array([x.mean(0) for x in X]).T)
            spread[l].append((W.round(4).tolist(), (.5 * B + .5 * np.diag(np.diag(B))).round(4).tolist()))
            n[l].append((len(X), sum(map(len, X))))
    looks = [[who.index(r[3]) if r[3] else -1, GROUP[r[2]], r[4], r[6], r[7]] for r in L]
    json.dump(dict(note="colours of upper and lower clothing: log2 of brightness, red / green, blue / green; spread: [light][part] (one person, between people); looks: person (-1: no person), light, distance, upper, lower",
                   people=len(who), used=n, spread=spread, looks=looks), open(os.path.join(HERE, "clothes.json"), "w"), separators=(",", ":"))
    print(len(who), "people,", len(looks), "looks; people and looks behind the spread:", n)


if __name__ == "__main__":
    import sys
    if sys.argv[1] == "rows":                                # python clothes.py rows out.json plan.json truth.json pictures/ detections.json
        json.dump(rows(*sys.argv[3:7]), open(sys.argv[2], "w"))
    else:                                                    # python clothes.py table rows.json ...
        table(sys.argv[2:])
