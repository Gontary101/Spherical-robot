"""
What is really in the test pictures: per picture and object its class, the box of its visible part, how much of it other things hide, how much lies outside
the picture, distance, place, and for people whether the head is in view.

    python3 truth.py <plan.json> <poses.npz> <dir with the pictures> <truth.json>

The visible part comes from the number of the object in every pixel, the full outline from the meshes (drawn on a canvas three pictures wide and high).
"""
import json
import math
import os
import re
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import camera as C  # noqa: E402

OPEN = -1                                                   # side (along the thin axis) on which the case is open
CLS = [("P_", "person"), ("x_ball", "ball"), ("ball", "ball"), ("bike", "bicycle"), ("car", "car"), ("chair", "chair"), ("armchair", "chair"), ("x_suitcase", "suitcase"),
       ("bench", "bench"), ("tubplant", "plant"), ("parasol", "umbrella"), ("prop_umbrellas", "umbrella"), ("desk_bag", "suitcase")]


def cls_of(name):
    return next((c for p, c in CLS if re.match(re.escape(p) + r"(\d|_|-|$|[a-z]*-)", name) or (p.endswith("_") and name.startswith(p))), None) if not name.startswith("carton") else None


def outline(V, F, R, o, m, k=2):
    """Filled outline at 1/k size on a canvas with one picture of margin on every side; also the bounding box in picture pixels."""
    _, _, w, h, _ = C.mount(m)
    u, v, z = C.project(V, R, o, m)
    im = np.zeros((3 * h // k, 3 * w // k), np.uint8)
    T = F[(z[F] > 0.06).all(1)]
    P = np.stack([u, v], 1)[T] / k + [w / k, h / k]
    P = np.rint(np.clip(P, -3e4, 3e4)).astype(np.int32)
    for t in P:
        cv2.fillConvexPoly(im, t, 255)
    return im > 0


def one(p, d, index, lib, vis):
    N = cv2.imread(f"{d}/{p['id']}_i.png", cv2.IMREAD_UNCHANGED)
    N = N[:N.shape[1]]                                      # of an upright picture only the upper square goes through the network: that is the picture here
    _, _, w, h, _ = C.mount(p["mount"])
    R, o = C.pose(p["x"], p["y"], p["ground"], p["yaw"], p["pitch"], p["mount"])
    item = {i["obj"]: i for i in p["items"]}
    out = []
    for k in np.unique(N):
        name = index.get(str(int(k)), "")
        c = cls_of(name)
        if not c:
            continue
        S = N == k
        if S.sum() < 60:
            continue
        ys, xs = np.nonzero(S)
        it = item.get(name)
        if name.startswith("P_"):
            q = f"{name}|{it['pose']}"
            V, F = lib[q + "|v"], lib[name + "|f"]
        elif name + "|v" in lib.files or name + "|v" in vis.files:
            s = lib if name + "|v" in lib.files else vis
            V, F = s[name + "|v"].astype(float), s[name + "|f"]
        else:
            continue
        if it:
            a, b = math.cos(it["turn"]), math.sin(it["turn"])
            Q = V - it["centre"]
            V = np.stack([a * Q[:, 0] - b * Q[:, 1], b * Q[:, 0] + a * Q[:, 1], Q[:, 2]], 1) + it["at"]
        M = outline(V, F, R, o, p["mount"])
        full = M[h // 2:h // 2 + min(w, h) // 2, w // 2:w]
        vis_px, in_px, all_px = int(S.sum()), int(full.sum()) * 4, int(M.sum()) * 4
        if c == "plant" or c == "umbrella":
            in_px = max(in_px, vis_px)
        lo, hi = V.min(0), V.max(0)
        e = dict(obj=name, k=int(k), cls=c, box=[int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1], px=vis_px, hidden=round(max(0.0, 1 - vis_px / max(in_px, 1)), 3), cut=round(1 - in_px / max(all_px, 1), 3),
                 centre=[round(float(a), 3) for a in np.r_[(lo + hi) / 2]], size=[round(float(a), 3) for a in hi - lo])
        ys, xs = np.nonzero(full)
        if len(ys):
            e["full"] = [int(xs.min()) * 2, int(ys.min()) * 2, int(xs.max()) * 2 + 2, int(ys.max()) * 2 + 2]
        e["dist"] = round(float(np.hypot(*(np.array(e["centre"][:2]) - o[:2]))), 3)
        if name == "x_suitcase" and it:                       # the model is one half of a case: from its open side it is a shell, not a suitcase; such views do not count
            a, b = o[:2] - it["at"][:2]
            e["open"] = bool(OPEN * (-math.sin(it["turn"]) * a + math.cos(it["turn"]) * b) > 0)
        if c == "person":
            top = V[V[:, 2] > hi[2] - 0.24]
            u, v, z = C.project(top, R, o, p["mount"])
            ok = (u >= 0) & (u < w) & (v >= 0) & (v < min(w, h)) & (z > 0)
            e["head"] = round(float(ok.mean()), 2)
            u, v, z = C.project(V, R, o, p["mount"])
            ok = (u >= 0) & (u < w) & (v >= 0) & (v < min(w, h)) & (z > 0)
            e["seen_to"] = round(float((V[ok, 2].max() - lo[2]) if ok.any() else 0), 2)        # height up to which the picture reaches on this person
        out.append(e)
    return out


def main(plan, lib, d, out):
    P = [p for p in json.load(open(plan)) if os.path.exists(f"{d}/{p['id']}_i.png")]
    index, lib = json.load(open(d + "/index.json")), np.load(lib)
    vis = np.load(os.path.join(HERE, "..", "demo", "world", "out", "visible.npz"))
    T = {}
    for p in P:
        T[p["id"]] = one(p, d, index, lib, vis)
    json.dump(T, open(out, "w"))
    import collections
    print(len(T), "pictures,", dict(collections.Counter(e["cls"] for t in T.values() for e in t)))


if __name__ == "__main__":
    main(*sys.argv[1:])
