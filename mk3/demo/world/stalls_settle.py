"""
Pours the fruit of the market stalls into its crates, stacks the pumpkins and tips the setts of the building site on a heap, all as rigid bodies
in MuJoCo (convex hulls of the visible meshes): nothing hovers, nothing cuts into its neighbour. Result: stalls.json, read by stalls.build().

    <bpy python> stalls.py --fruit      first: out/fruit.npz
    python3 stalls_settle.py

stalls.json: {crate: [[variant, size, x, y, z, qw, qx, qy, qz], ...] in the crate's own frame, "stones": [[half sizes, x, y, z, qw, qx, qy, qz], ...]}
"""
import ast
import json
import math
import os
import re

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = open(os.path.join(HERE, "stalls.py")).read()
CRATE, WALL, SIZES, GOODS = (ast.literal_eval(re.search(rf"^{n} = (.*?)(?:\s+#.*)?$", SRC, re.M).group(1)) if n != "GOODS" else None for n in ("CRATE", "WALL", "SIZES", "GOODS"))
g = re.search(r"^GOODS = dict\((.*?)\)\n\n\n", SRC, re.M | re.S).group(1)
GOODS = eval("dict(" + g + ")", {"__builtins__": {}, "dict": dict})                                      # a table of names and numbers in our own file
FR = np.load(os.path.join(HERE, "out", "fruit.npz"))

HEAD = """<mujoco><option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="5" gravity="0 0 -9.81"><flag multiccd="enable"/></option>
<size memory="400M"/><default><geom solref="0.004 1" solimp="0.95 0.995 0.0004" friction="%g 0.01 0.0006" density="850"/></default>"""


def hulls(kind):
    return [FR[k] for k in sorted(FR.files) if k.split("|")[0] == kind]


def box(name, c, h, **k):
    return f'<geom name="{name}" type="box" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" size="{h[0]:.5f} {h[1]:.5f} {h[2]:.5f}"/>'


def run(xml, q, seconds, damp=0.0):
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    if q is not None:
        d.qpos[:] = q
    for i in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
        if damp:
            d.qvel *= 1 - damp
    pen = min([0.0] + [d.contact[i].dist for i in range(d.ncon)])
    return d.qpos.copy(), float(np.abs(d.qvel).max()), float(pen)


def bodies(T, H, start):
    a, w, used = "", "", sorted({(j, s) for j, s in T})
    for j, s in used:
        v = " ".join(f"{x:.5f}" for x in (H[j][ConvexHull(H[j]).vertices] * SIZES[s]).ravel())
        a += f'<mesh name="m{j}_{s}" vertex="{v}"/>'
    for i, (j, s) in enumerate(T):
        w += f'<body name="b{i}" pos="{start[i][0]:.5f} {start[i][1]:.5f} {start[i][2]:.5f}" quat="{" ".join(f"{x:.5f}" for x in start[i][3:])}"><freejoint/><geom type="mesh" mesh="m{j}_{s}"/></body>'
    return f"<asset>{a}</asset>", w


def pour(kind, seed, area, floor, rim, count, tall=True, fr=0.45):
    """Drops `count` pieces into the box of half size `area`; what rolls over the rim is left out."""
    r = np.random.default_rng(seed)
    H = hulls(kind)
    T = [(int(r.integers(len(H))), int(r.integers(len(SIZES)))) for _ in range(count)]
    d = max(float(np.ptp(h, axis=0).max()) for h in H) * SIZES[-1] * 1.03
    nx, ny = max(1, int(2 * area[0] / d)), max(1, int(2 * area[1] / d))
    st = []
    for i in range(count):
        k, l = i % (nx * ny), i // (nx * ny)
        q = r.normal(0, 1, 4)
        st.append([(k % nx - (nx - 1) / 2) * d, (k // nx - (ny - 1) / 2) * d, floor + 0.02 + d * (l + 0.5), *(q / np.linalg.norm(q))])
    A, W = bodies(T, H, st)

    def walls(top):
        z, h = (floor + top) / 2, (top - floor) / 2
        t = 0.03
        s = box("floor", (0, 0, floor - 0.02), (2, 2, 0.02) if not rim else (area[0] + t, area[1] + t, 0.02))
        if top > floor:
            for i, sg in enumerate((-1, 1)):
                s += box(f"wx{i}", (sg * (area[0] + t / 2), 0, z), (t / 2, area[1] + t, h)) + box(f"wy{i}", (0, sg * (area[1] + t / 2), z), (area[0] + t, t / 2, h))
                if rim:
                    for j, tg in enumerate((-1, 1)):              # corner posts
                        s += box(f"p{i}{j}", (sg * (CRATE[0] / 2 - 0.0125), tg * (CRATE[1] / 2 - 0.0105), CRATE[2] / 2 + 0.0085), (0.006, 0.0062, CRATE[2] / 2))
        return s
    doc = lambda top: HEAD % fr + A + "<worldbody>" + walls(top) + W + "</worldbody></mujoco>"                # noqa: E731
    q, _, _ = run(doc(floor + 1.2), None, 1.3)
    q, _, _ = run(doc(rim or floor), q, 1.4)
    P = q.reshape(-1, 7)
    lim = np.array(area) + (0.012 if rim else 0.0)
    ok = (np.abs(P[:, 0]) < lim[0]) & (np.abs(P[:, 1]) < lim[1]) & (P[:, 2] > floor)
    T, P = [t for t, k in zip(T, ok) if k], P[ok]
    A, W = bodies(T, H, P)
    q, v, pen = run(HEAD % fr + A + "<worldbody>" + walls(rim or floor) + W + "</worldbody></mujoco>", None, 1.5, damp=0.004)
    P = q.reshape(-1, 7)
    print(f"  {kind:12s} poured {count:3d} stay {len(P):3d}  top {P[:, 2].max():.3f} m  speed left {v:.4f}  deepest contact {1e3 * pen:.2f} mm", flush=True)
    return [[j, s, *(round(float(x), 5) for x in p)] for (j, s), p in zip(T, P)]


def stones(n=58, seed=3):
    r = np.random.default_rng(seed)
    S = np.clip(r.normal((0.050, 0.047, 0.045), 0.0045, (n, 3)), 0.036, 0.060)
    w = '<geom type="plane" size="3 3 0.1"/>'
    for i, s in enumerate(S):
        q = r.normal(0, 1, 4)
        q /= np.linalg.norm(q)
        w += (f'<body pos="{(i % 3 - 1) * 0.17 + r.normal(0, 0.02):.4f} {(i // 3 % 2 - 0.5) * 0.17:.4f} {0.15 + 0.19 * (i // 6):.4f}" quat="{" ".join(f"{x:.5f}" for x in q)}"><freejoint/>'
              f'<geom type="box" size="{s[0]:.5f} {s[1]:.5f} {s[2]:.5f}" density="2600"/></body>')
    q, v, pen = run((HEAD % 0.75) + "<worldbody>" + w + "</worldbody></mujoco>", None, 3.0)
    q, v, pen = run((HEAD % 0.75) + "<worldbody>" + w + "</worldbody></mujoco>", q, 1.5, damp=0.004)
    P = q.reshape(-1, 7)
    ok = (np.hypot(P[:, 0], P[:, 1]) < 0.62) | (P[:, 2] > 0.09)
    print(f"  stones {n}, {int(ok.sum())} stay, x {P[ok, 0].min():.2f} {P[ok, 0].max():.2f} y {P[ok, 1].min():.2f} {P[ok, 1].max():.2f} top {P[ok, 2].max():.3f}  speed left {v:.4f}  deepest contact {1e3 * pen:.2f} mm")
    return [[round(float(x), 5) for x in (*s, *p)] for s, p, k in zip(S, P, ok) if k]


def main():
    area = (CRATE[0] / 2 - WALL[0], CRATE[1] / 2 - WALL[1])
    vol = 4 * area[0] * area[1] * (CRATE[2] - WALL[2])
    out, k = {}, 0
    for stall, rows in GOODS.items():
        for i, row in enumerate(rows):
            for j, (kind, _) in enumerate(row):
                k += 1
                v = np.mean([ConvexHull(h).volume for h in hulls(kind)])
                out[f"{stall}_{i}{j}"] = pour(kind, 100 + k, area, WALL[2], CRATE[2] - 0.004, int(1.10 * 0.60 * vol / v))
    out["stall2_p"] = pour("pumpkin", 7, (0.265, 0.205), 0.0, 0.0, 9, fr=0.7)
    out["stones"] = stones()
    json.dump(out, open(os.path.join(HERE, "stalls.json"), "w"), separators=(",", ":"))
    print("stalls.json", os.path.getsize(os.path.join(HERE, "stalls.json")) // 1024, "KB")


if __name__ == "__main__":
    main()
