"""The robot drawn apart (shot `inside`): does every part stay above the floor and inside the picture?  Counts every corner of every part in robot.glb, needs no Blender, 20 s.
    python3 apart.py [shot]        also part of verify.py. Limits: 3 mm into the floor (the pads of the tyre give 2.3 mm), in the last REST seconds 3 % of the picture free on every side and nothing moves.
"""
import broke  # noqa: F401  first: no error reads like a verdict
import json
import os
import struct
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import filmspec as FS

FLOOR, MARGIN, REST = .003, 3.0, .5
KIND = {5120: "i1", 5121: "u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}


def meshes(path, triangles=False):
    """{part: corners in the robot's axes, everything in its home position} of a .glb; triangles: n x 3 x 3 instead"""
    b = open(path, "rb").read(); n = struct.unpack("<I", b[12:16])[0]; J = json.loads(b[20:20 + n]); D = b[28 + n:]; out = {}
    def corners(i):
        a = J["accessors"][i]; v = J["bufferViews"][a["bufferView"]]; o = v.get("byteOffset", 0) + a.get("byteOffset", 0); t = np.dtype(KIND[a["componentType"]]); st = v.get("byteStride") or 3 * t.itemsize
        return np.ndarray((a["count"], 3), t, D, o, (st, t.itemsize)).astype(float)
    def numbers(i):
        a = J["accessors"][i]; v = J["bufferViews"][a["bufferView"]]; return np.frombuffer(D, KIND[a["componentType"]], a["count"], v.get("byteOffset", 0) + a.get("byteOffset", 0)).astype(int)
    def walk(i, M):
        q = J["nodes"][i]; m = np.eye(4)
        if "matrix" in q: m = np.array(q["matrix"]).reshape(4, 4).T
        else:
            x, y, z, w = q.get("rotation", [0, 0, 0, 1]); m[:3, 3] = q.get("translation", [0, 0, 0])
            m[:3, :3] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]) * np.array(q.get("scale", [1, 1, 1]))
        M = M @ m
        for p in J["meshes"][q["mesh"]]["primitives"] if "mesh" in q else (): v = corners(p["attributes"]["POSITION"]) @ M[:3, :3].T + M[:3, 3]; out.setdefault(q["name"], []).append(v[numbers(p["indices"])].reshape(-1, 3, 3) if triangles else v)
        for c in q.get("children", []): walk(c, M)
    for i in J["scenes"][J.get("scene", 0)]["nodes"]: walk(i, np.eye(4))
    return {k: np.concatenate(v) for k, v in out.items()}


def cloud(F, s):
    """Corners of all parts as the robot stands, the part each belongs to, names, and how far each part has gone (parts x 3) at X of the movement."""
    G = meshes(os.path.join(FS.ROBOT, "robot.glb"), True); N = json.load(open(os.path.join(FS.ROBOT, "robot.json")))["nodes"]; r = FS.shot_rec(s); t = float(FS.rec_time(F, s, 0)); P, I, names, R = [], [], [], []
    if set(G) != set(N): raise SystemExit(f"robot.glb and robot.json do not have the same parts: {sorted(set(G) ^ set(N))[:5]}")
    for n in sorted(G):
        m = N[n]; p, q = FS.pose(r["B"].get(m["body"], r["B"]["base"]), r["hz"], t); w, u = q[0], q[1:]; turn = lambda c: c + 2 * np.cross(u, np.cross(u, c) + w * c)
        for sub, g in [(f"{n}#{i}", G[n][k]) for i, (_, k) in enumerate(FS.pieces(G[n]))] if n.startswith("fasteners") else [(n, G[n])]:
            v = np.unique(np.round(g.reshape(-1, 3), 3), axis=0); P.append(turn(v - np.array(r["home"].get(m["body"], [0, 0, 0]))) + p); I.append(np.full(len(v), len(names))); names.append(sub); R.append(turn)
    return np.concatenate(P), np.concatenate(I), names, lambda X: np.array([f(FS.explode_offset(None, X, n)) for f, n in zip(R, names)])


def check(F, s, say=False):
    """[(what, amount, limit, place, frame)], as steps.film gives them to verify.py"""
    P, I, names, gone = cloud(F, s); W, H, n = F["width"], F["height"], s["n"]; rest = n - int(round(REST * F["fps"])); o, deep, free, was = [], (-9.0, 0, 0), (99.0, 0, 0), None
    for k in list(range(0, rest, 6)) + list(range(rest, n)):
        A = P + gone(float(FS.val(s["explode"], k / (n - 1))))[I]; i = int(A[:, 2].argmin()); c = FS.camera(F, s, k); a = FS.project(c, F, A)[0]; d = np.concatenate([a / [W, H], 1 - a / [W, H]], 1) * 100; j = int(d.min(1).argmin()); m = float(d[j].min())
        if -A[i, 2] > deep[0]: deep = (-float(A[i, 2]), i, k)
        if m < free[0]: free = (m, j, k)
        if k >= rest:
            o.append((f"free beside {names[I[j]]} (% short of {MARGIN:.0f})", max(0.0, MARGIN - m), 0.0, tuple(A[j].round(2).tolist()), k))
            if was is not None: o.append(("moves in the picture while it should rest (pixels)", float(np.abs(a - was).max()), .1, None, k))
            was = a
        if say: print(f"  frame {k}: lowest {1e3 * A[i, 2]:.0f} mm ({names[I[i]]}), free " + ", ".join(f"{w} {x:.1f} %" for w, x in zip(("left", "above", "right", "below"), d.min(0))) + f" ({names[I[j]]})")
    o.append((f"{names[I[deep[1]]]} below the floor", max(0.0, deep[0]), FLOOR, tuple(P[deep[1]].round(2).tolist()), deep[2]))
    if free[0] < 0: o.append((f"{names[I[free[1]]]} cut by the edge of the picture (%)", -free[0], 0.0, None, free[2]))
    return o


def pairs():
    """Parts that go through each other on their ways: counted by tools/draw_apart.py, all parts and screws in steps of 1.5 mm; again if the robot, the ways or the counting have changed."""
    ok = lambda: FS.moves().get("proof", {}).get("key") == FS.moves_key(proof=True)
    if not ok(): subprocess.run([sys.executable, os.path.join(FS.HERE, "tools", "draw_apart.py"), "check"]); FS.moves.cache_clear()
    if not ok(): raise SystemExit("tools/draw_apart.py check did not finish")
    return [("pairs of parts that go through each other", FS.moves()["proof"]["pairs"], 0, None, None)]


def main():
    F = FS.film(os.environ.get("FILM") or FS.APART); s = FS.shot(F, (sys.argv[1:] or ["inside"])[0]); bad = [x for x in check(F, s, True) + pairs() if x[1] > x[2]]
    for x in bad: print("BAD", *x)
    print("all parts above the floor, inside the picture, at rest at the end" if not bad else f"{len(bad)} faults"); sys.exit(bool(bad))


if __name__ == "__main__": FS.checked(main)
