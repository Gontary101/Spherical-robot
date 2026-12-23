"""
Demo world, physics face: a European town square. A street with gutter, 120 mm kerb and a pavement with bollards, six
150 x 300 mm granite steps (or an 8 deg ramp) up to a square with a cafe, trees in planters and people, and a building with
a 1.0 m doorway and a lobby. Every number comes from world/layout.py, which also feeds the picture (world/build_scene.py), so
wheels meet the stones the camera sees: each slab near the route is its own box with its own height and tilt, kerb and step
edges are rounded, furniture has legs, and loose things are free bodies.

    geoms()                     [dict(name, type, size, pos, yaw/pitch/roll or quat, mat, solid[, dyn, body, mass, obj])]
    robot(gs, pos=...)          the robot in this world, ready to run: sim.model.Robot with a step() that lets no loose body sink into anything
    robot_xml(gs, pos=...)      MuJoCo string behind it, robot first in qpos, then the loose bodies
    dynamic(gs)                 [dict(name, body, obj)] of the loose bodies (the door leaf is a hinged one)
    height(gs)                  true ground height h(xs, ys) (for scoring only)
    xml(gs, part=...)           parts of the world for the functions above

How a run is recorded:

    import campus, record, worlds, lowlevel
    G = campus.geoms(); h = campus.height(G)
    r = campus.robot(G, pos=(x, y, 0.4))                    # keywords of sim.model.build_xml; seed=
    worlds.place(r, h, x, y, yaw)
    rec = record.Recorder(r, G)                             # samples every body of dynamic() too
    every 2 ms:  r.apply(torques); r.step(); rec.tick(...)
    rec.save("demo/rec/name.json")                          # r.deepest: how deep (m) any loose body ever was in anything; at most 0.2 mm

Pose of a loose body in the film: Blender object `obj` gets location = d.body(body).xpos and rotation_quaternion = d.body(body).xquat, both
as they are (metres, z up; quaternion w x y z, rotation_mode "QUATERNION"); origin and axes of the object are the body frame. The recording
keeps them as dyn[body] = [x y z qw qx qy qz, ...].

Not to be used: sim.model.build_xml(world=campus.xml(gs)). It puts the loose bodies before the robot, whose code reads and writes qpos[0:7]
and would move a chair instead; xml() raises an error for it. sim.model.Robot(robot_xml()) runs, but a cone that falls over then sinks up to
6 mm into the street for a few steps: use robot(). Proof: python3 mk3/demo/world/check_loose.py.

The world has no floor plane (robot_xml sets floor=False): the gutter lies up to 20 mm below z = 0, where a plane would fill it.
"""
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "world"))
import layout as L  # noqa: E402
from layout import (DOOR, GOAL, KERB, NSTEP, PEOPLE, RAMP, RISE, RUN, START, X_KERB, X_RAMP, X_SQ, X_STAIR, X_WALL, Z1, Z2)  # noqa: E402, F401

MAT = dict(table="wood", chair="wood", cone="orange", carton="card", parcel="card", ball="white", crate="orange", board="wood", wetsign="orange", parasol="steel_dark",
           bin="steel_dark", bench="wood", cabinet1="steel_dark", cabinet2="steel_dark", car="carpaint", bike="steel_dark", stand="steel", sign="steel", trashbag="rubber",
           tubplant="corten", tree="bark", armchair="wood", coffeetable="wood", extinguisher="orange")

# Contact of the loose bodies. SOFT: time constant in s; MuJoCo never goes below two time steps, so it is 4 ms at 2 ms and falls with the step.
# A hit at v m/s sinks in by about v x step before the solver first sees it (cone falling on its rim: 3 mm at 2 ms, 0.15 mm at 0.5 ms), hence
# the short steps of robot() when something hits. MARGIN: distance at which the force begins.
SOFT, MARGIN = 0.0004, 0.0004
# The football, while it moves: a real spring and damper, 52 N/mm for its 0.43 kg (-K/m, -c/m), so a kick lasts 9 ms, presses it in by 2.2 mm for every
# m/s and gives back 0.78 of the speed at a hard wall. The impedance is low on purpose. MuJoCo's stiffness grows with the mass behind a contact:
# with 0.99 a ball caught between robot and ground kicked the robot over (47 Ns out of nothing); with 0.05 the force stays that of the ball. Low
# impedance creeps, so at rest the ball has the hard contact of all other things. ROLLS: m/s, above it the ball counts as moving.
BOUNCE, REST, ROLLS = ((-120900.0, -54.8), (0.05, 0.05, 0.001)), ((SOFT, 1.0), (0.998, 0.9999, 0.0005)), 0.15
SINK = 0.0002                                               # m, deeper than this no loose body may be at the end of a step


def _q(roll=0.0, pitch=0.0, yaw=0.0):
    """w x y z of Rz(yaw) Ry(pitch) Rx(roll)"""
    (a, b), (c, d), (e, f) = [(math.cos(v / 2), math.sin(v / 2)) for v in (roll, pitch, yaw)]
    return [e * c * a + f * d * b, e * c * b - f * d * a, e * d * a + f * c * b, f * c * a - e * d * b]


def _mul(p, q):
    a, b, c, d = p
    e, f, g, h = q
    return [a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g, a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e]


def _turn(q, v):
    w, x, y, z = q
    t = [2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])]
    return [v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2], v[2] + w * t[2] + x * t[1] - y * t[0]]


def _along(p, q):
    """Pose of a capsule whose axis runs from p to q: centre, half length, quaternion turning z into the axis."""
    d = [b - a for a, b in zip(p, q)]
    n = math.sqrt(sum(c * c for c in d))
    u = [c / n for c in d]
    h = math.acos(max(-1.0, min(1.0, u[2]))) / 2
    s = math.hypot(u[0], u[1])
    ax = (-u[1] / s, u[0] / s) if s > 1e-9 else (1.0, 0.0)
    return [(a + b) / 2 for a, b in zip(p, q)], n / 2, [math.cos(h), ax[0] * math.sin(h), ax[1] * math.sin(h), 0.0]


def geoms(loose=False):
    """loose: all furniture as free bodies (only settle() wants that)."""
    G = []

    def add(name, type, size, pos, mat, solid=True, **k):
        G.append(dict(name=name, type=type, size=[float(s) for s in size], pos=[float(p) for p in pos], mat=mat, solid=solid, **k))

    def box(name, x0, x1, y0, y1, z0, z1, mat, solid=True, **k):
        add(name, "box", [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], mat, solid, **k)

    def cyl(name, x, y, z0, z1, r, mat, solid=True, **k):
        add(name, "cylinder", [r, (z1 - z0) / 2], [x, y, (z0 + z1) / 2], mat, solid, **k)

    def cap(name, p, q, r, mat, **k):
        c, h, quat_ = _along(p, q)
        add(name, "capsule", [r, h], c, mat, quat=quat_, **k)

    def edge(name, x, y0, y1, z, r, x1, z0, mat):
        """A block with a rounded front edge: lower part, upper part set back by the radius, a bar in the edge."""
        box(name, x, x1, y0, y1, z0, z - r, mat)
        box(name + "_t", x + r, x1, y0, y1, z - r - 0.002, z, mat)
        add(name + "_e", "cylinder", [r, (y1 - y0) / 2], [x + r, (y0 + y1) / 2, z - r], mat, quat=[math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0])

    def solid(n, kind, at, bq, mv):
        S = L.SHAPES[kind]
        W = sum(s[4] for s in S)
        for i, (ty, c, size, q, w_) in enumerate(S):
            w = _turn(bq, c)
            k_ = dict(dyn=True, body=n, obj=n, mass=L.MASS.get(kind, 25.0) * w_ / W, kind=kind, body_pos=list(at), body_quat=list(bq)) if mv else {}
            add(f"{n}_{i}", {"box": "box", "cyl": "cylinder", "ball": "sphere"}[ty], size, [a + b for a, b in zip(at, w)], MAT.get(kind, "steel_dark"), quat=_mul(bq, q or [1.0, 0.0, 0.0, 0.0]), **k_)
        m, B = L.WORN.get(n, (0.0, ()))
        for i, (c, size, a) in enumerate(B, len(S)):           # what hangs over it
            k_ = dict(dyn=True, body=n, obj=n, mass=m / len(B), kind=kind, body_pos=list(at), body_quat=list(bq)) if mv else {}
            add(f"{n}_{i}", "box", list(size), [p + q for p, q in zip(at, _turn(bq, c))], "white", quat=_mul(bq, [math.cos(a / 2), 0.0, math.sin(a / 2), 0.0]), **k_)

    # ---- street
    box("street", -20.0, L.GUT_X, -48.0, 48.0, -0.5, 0.0, "asphalt")
    box("kerb_opp", -20.0, L.X_OPP, -48.0, 48.0, -0.4, Z1, "granite")
    a = math.atan2(L.GUT_D, 0.22)
    t = 0.10
    add("gutter", "box", [0.11 / math.cos(a), 48.0, t], [L.GUT_X + 0.11 - t * math.sin(a), 0.0, -L.GUT_D / 2 - t * math.cos(a)], "granite", pitch=a)
    box("gutter_low", L.GUT_X + 0.22, X_KERB + 0.01, -48.0, 48.0, -0.5, -L.GUT_D, "granite")
    # ---- kerb, setts, slabs
    near = [k for k in L.kerbs() if k["phys"]]
    lo, hi = near[0]["y0"], near[-1]["y1"]
    for i, k in enumerate(near):
        edge(f"kerb{i}", X_KERB + k["dx"], k["y0"] + 0.003, k["y1"] - 0.003, k["z"], L.KERB_R, X_KERB + L.KERB_W, -0.5, "granite")
    edge("kerb_s", X_KERB, -48.0, lo, Z1, L.KERB_R, X_KERB + L.KERB_W, -0.5, "granite")
    edge("kerb_n", X_KERB, hi, 48.0, Z1, L.KERB_R, X_KERB + L.KERB_W, -0.5, "granite")
    stones = L.setts() + [s for s in L.slabs() if s["phys"]]
    count = {}
    for s in stones:                                      # stones near the route, one box each
        n = count[s["region"]] = count.get(s["region"], -1) + 1
        q = _q(s["rx"], s["ry"])
        h = 0.05
        c = _turn(q, (0, 0, -h))
        add(f"{s['region']}{n}", "box", [s["lx"] / 2, s["ly"] / 2, h], [s["x"] + c[0], s["y"] + c[1], s["z"] + c[2]], "paving2" if s["region"] == "square" else "paving",
            quat=q)
    for i, s in enumerate(c for c in L.sett_chunks() if c["phys"]):              # filling of the joints between the setts, half-metre patches
        q = _q(s["rx"], s["ry"])
        c = _turn(q, (0, 0, -0.02))
        add(f"settjoint{i}", "box", [s["lx"] / 2, s["ly"] / 2, 0.02], [s["x"] + c[0], s["y"] + c[1], s["z"] - 0.0045 + c[2]], "paving", quat=q)
    x1 = X_KERB + L.KERB_W
    ya, yb = min(s["y"] - s["ly"] / 2 for s in stones if s["region"] != "square"), max(s["y"] + s["ly"] / 2 for s in stones if s["region"] != "square")
    box("pavement", L.X_BAND, X_WALL + 10, -48.0, 48.0, -0.5, Z1 - 0.012, "paving")     # bed under the stones; flat paving elsewhere
    box("sett_bed", x1, L.X_BAND, -48.0, 48.0, -0.5, Z1 - 0.014, "paving")
    box("pavement_s", x1, X_SQ, -48.0, ya, -0.4, Z1, "paving")
    box("pavement_n", x1, X_SQ, yb, 48.0, -0.4, Z1, "paving")
    for i, (y0, y1) in enumerate(((ya, L.STAIR_Y[0]), (L.STAIR_Y[1], RAMP["y0"]), (RAMP["y1"], yb))):
        box(f"pavement_t{i}", X_RAMP, X_SQ, y0, y1, -0.4, Z1, "paving")
    # ---- stairs
    y0, y1 = L.STAIR_Y
    for i in range(NSTEP):
        edge(f"stair{i}", X_STAIR + i * RUN, y0, y1, Z1 + (i + 1) * RISE, L.STEP_R, L.X_NOSE if i == NSTEP - 1 else X_STAIR + (i + 1) * RUN + 0.02, Z1 - 0.1, "granite")
    # ---- square: the ramp is cut into it
    sq = [s for s in stones if s["region"] == "square"]
    ya, yb = min(s["y"] - s["ly"] / 2 for s in sq if s["y"] < 0), max(s["y"] + s["ly"] / 2 for s in sq)
    run = L.RAMP_RUN
    E = X_WALL + 10
    box("square_a", X_SQ, E, L.Y_S, RAMP["y0"], Z1, Z2 - 0.012, "paving2")
    box("square_b", X_SQ, E, RAMP["y1"], L.Y_N, Z1, Z2 - 0.012, "paving2")
    box("square_c", X_RAMP + run, E, RAMP["y0"], RAMP["y1"], Z1, Z2 - 0.012, "paving2")
    box("square_s", X_SQ, L.X_DRAIN[0], L.Y_S, ya, Z1, Z2, "paving2")
    box("square_n", X_SQ, L.X_DRAIN[0], yb, L.Y_N, Z1, Z2, "paving2")
    rows = sorted({round(q["x"], 4) for q in sq if q["lx"] > 0.5})
    for i, xc in enumerate(rows):                         # level ground up to the first and from the last single stone of every row
        r = [q for q in sq if abs(q["x"] - xc) < 0.01]
        a, b = min(q["y"] - q["ly"] / 2 for q in r), max(q["y"] + q["ly"] / 2 for q in r)
        if a - ya > 0.01:
            box(f"square_s{i}", xc - r[0]["lx"] / 2, xc + r[0]["lx"] / 2, ya, a, Z1, Z2, "paving2")
        if yb - b > 0.01:
            box(f"square_n{i}", xc - r[0]["lx"] / 2, xc + r[0]["lx"] / 2, b, yb, Z1, Z2, "paving2")
    box("square_d", L.X_DRAIN[0], L.X_DRAIN[1], L.Y_S, L.Y_N, Z2 - 0.2, Z2 - 0.003, "steel_dark")    # drain channel, grating 3 mm low
    box("square_t", L.X_THR, E, L.Y_S, L.Y_N, Z2 - 0.2, Z2, "granite")                             # threshold stones and lobby floor
    for i, (c, d) in enumerate(((L.Y_S, y0), (y1, RAMP["y0"] - L.RWALL), (RAMP["y1"] + L.RWALL, L.Y_N))):
        box(f"square_e{i}", X_SQ, L.X_NOSE, c, d, Z2 - 0.2, Z2, "paving2")
    a = math.radians(RAMP["deg"])
    t, ln = 0.30, (Z2 - Z1) / math.sin(a)
    add("ramp", "box", [ln / 2, (RAMP["y1"] - RAMP["y0"]) / 2, t / 2],
        [X_RAMP + run / 2 + t / 2 * math.sin(a), (RAMP["y0"] + RAMP["y1"]) / 2, (Z1 + Z2) / 2 - t / 2 * math.cos(a)], "paving", pitch=-a)
    # ---- walls, cheeks beside the stairs, rails
    g_, h_ = L.WALL_IN, L.COPING
    for n, xa, xb, c, d, za, zb in L.WALLS:
        box(n, xa + g_, xb - g_, c, d, za, zb - h_, "concrete")
        box(n + "_t", xa, xb, c, d, zb - h_, zb, "concrete")
    C = L.CHEEKS
    s = math.atan2(C["z1"] - C["z0"], X_SQ - C["x0"])
    ln = (X_SQ - C["x0"]) / math.cos(s)
    for j, (c, d) in enumerate(C["y"]):
        n = 10
        for i in range(n):                                # core in slices under the sloping coping
            xa, xb = C["x0"] + g_ + (X_SQ - C["x0"] - g_) * i / n, C["x0"] + g_ + (X_SQ - C["x0"] - g_) * (i + 1) / n
            box(f"stairside{j}{i}", xa, xb, c + g_, d - g_, Z1 - 0.1, C["z0"] + (xa - C["x0"]) * math.tan(s) - h_, "concrete")
        t = 0.11                                          # the coping and the wedges of the slices below it
        add(f"stairside{j}c", "box", [ln / 2, (d - c) / 2, h_ / 2], [(C["x0"] + X_SQ) / 2 + h_ / 2 * math.sin(s), (c + d) / 2, (C["z0"] + C["z1"]) / 2 - h_ / 2 * math.cos(s)], "concrete", pitch=-s)
        add(f"stairside{j}w", "box", [ln / 2 - 0.03, (d - c) / 2 - g_, t / 2], [(C["x0"] + X_SQ) / 2 + (h_ + t / 2) * math.sin(s), (c + d) / 2, (C["z0"] + C["z1"]) / 2 - (h_ + t / 2) * math.cos(s)], "concrete", pitch=-s)
        box(f"stairside{j}s", X_SQ, C["x1"] - g_, c + g_, d - g_, Z1, C["z1"] - h_, "concrete")
        box(f"stairside{j}t", X_SQ, C["x1"], c, d, C["z1"] - h_, C["z1"], "concrete")
    for i, r in enumerate(L.rails()):
        for j, (p, q) in enumerate(zip(r["line"][:-1], r["line"][1:])):
            cap(f"rail{i}{j}", p, q, L.RAIL_R, "steel")
        for j, (x, y, za, zb) in enumerate(r["posts"]):
            cyl(f"railpost{i}{j}", x, y, za, zb, 0.018, "steel")
            a = -s if len(r["posts"]) == 3 and j == 0 else 0.0                                                # the first foot lies on the sloping coping
            add(f"railfoot{i}{j}", "cylinder", [0.045, 0.003], [x - 0.003 * math.sin(-a), y, za + 0.003 * math.cos(a)], "steel", pitch=a)
    # ---- street furniture
    for i, (x, y) in enumerate(L.BOLLARDS):
        r, h = L.BOLLARD["r"], L.BOLLARD["h"]
        cyl(f"bollard{i}", x, y, Z1 - 0.05, Z1 + 0.900, r, "steel_dark")
        cyl(f"bollard{i}_a", x, y, Z1 + 0.900, Z1 + 0.925, r - 0.004, "steel_dark")
        cyl(f"bollard{i}_b", x, y, Z1 + 0.925, Z1 + h, r - 0.018, "steel_dark")
    P = L.PLANTER
    for i, (x, y) in enumerate(L.PLANTERS):
        z = L.planter_z(i)
        a, w, zt = P["half"], 0.051, z + P["h"]           # box up to the soil, folded rim round it, soil banked up at the stem
        box(f"planter{i}", x - a, x + a, y - a, y + a, z, zt - 0.062, "corten")
        for k, v, zb in (("w", P["t"], zt - 0.064), ("l", w, zt - P["t"])):                                  # sheet walls, lip
            for n, xa, xb, c, d in (("a", -a, -a + v, -a, a), ("b", a - v, a, -a, a), ("c", -a + v, a - v, -a, -a + v), ("d", -a + v, a - v, a - v, a)):
                box(f"planter{i}_{k}{n}", x + xa, x + xb, y + c, y + d, zb, zt, "corten")
        for k, r, q in ((0, 0.31, 0.050), (1, 0.20, 0.037), (2, 0.10, 0.026)):
            cyl(f"planter{i}_s{k}", x, y, zt - 0.064, zt - q, r, "corten")
        for k, (dx, dy, dz, rr) in enumerate(((0, 0, 3.2, 1.1), (.6, .3, 2.9, .7), (-.5, .4, 3.0, .7))):
            add(f"leaf{i}_{k}", "sphere", [rr], [x + dx, y + dy, z + dz], "leaf", False)
    for i, (x, y) in enumerate(((L.HATCH["x"], L.HATCH["y"]),)):   # the repaired patch stands 5 mm proud of the old asphalt
        box(f"patch{i}", x - L.HATCH["sx"] / 2, x + L.HATCH["sx"] / 2, y - L.HATCH["sy"] / 2, y + L.HATCH["sy"] / 2, -0.1, 0.005, "asphalt")
    # ---- furniture, clutter, loose things (movable ones start where they came to rest: settle())
    rest = L.settled()
    for n, k, x, y, z, yaw, mv in L.THINGS:
        bq = _q(yaw=math.radians(yaw))
        if n in rest:
            (x, y, z), bq = rest[n]
        elif k in L.FIXED:
            z = L.rest_z(n, k, x, y, yaw)
        solid(n, k, (x, y, z), bq, mv or (loose and k not in L.FIXED))
    for i, (x, y) in enumerate(L.LAMPS):
        solid(f"lamp{i}", "lamp", (x, y, L.lamp_z(x, y)), [1.0, 0.0, 0.0, 0.0], 0)
    for n, ty, size, c, q in L.dressing():                 # crockery, things on the desk, tree stems: measured from the picture
        add(n, ty, size, c, "bark" if n.startswith("trunk") else "white", quat=q)
    # ---- building: stone front with a glazed entrance, lobby behind it, neighbours
    y0, y1 = DOOR["y"] - DOOR["w"] / 2, DOOR["y"] + DOOR["w"] / 2
    H, B = Z2 + 11.4, L.LOBBY
    for n, xa, xb, c, d, za, h in L.BLOCKS:
        box(n, xa + (0.25 if n.startswith("block_main") else 0.0), xb, c, d, za, za + h, "facade")
    P, F0, F1 = L.PORTAL, X_WALL + 0.04, X_WALL + 0.14       # stone front, glazed entrance set back in it (bronze frame 40 .. 140 mm behind the front)
    zt, zh = Z2 + P["h"], Z2 + DOOR["h"]
    box("facade_a", X_WALL, X_WALL + 0.25, L.Y_S, P["y0"], Z2, H, "facade")
    box("facade_b", X_WALL, X_WALL + 0.25, P["y1"], L.Y_N, Z2, H, "facade")
    box("facade_t", X_WALL, X_WALL + 0.25, P["y0"], P["y1"], zt, H, "facade")
    box("frame_a", F0, F1, y0 - 0.05, y0, Z2, zt, "steel_dark")
    box("frame_b", F0, F1, y1, y1 + 0.05, Z2, zt, "steel_dark")
    box("lintel", F0, F1, y0, y1, zh, zt, "steel_dark")
    for n, c, d in (("side_a", P["y0"], y0 - 0.05), ("side_b", y1 + 0.05, P["y1"])):                           # panes between posts and rails
        m_ = (c + d) / 2 + (0.025 if n == "side_a" else -0.025)
        box(n, X_WALL + 0.085, X_WALL + 0.095, c, d, Z2, zt, "glass")
        box(n + "_s", F0, F1, c, d, Z2, Z2 + 0.12, "steel_dark")
        box(n + "_r", F0, F1, c, d, zh, zh + 0.08, "steel_dark")
        box(n + "_m", F0, F1, m_ - 0.02, m_ + 0.02, Z2, zh, "steel_dark")
        e = c if n == "side_a" else d - 0.05
        box(n + "_p", F0, F1, e, e + 0.05, Z2, zt, "steel_dark")
    box("jamb_a", X_WALL - 0.022, X_WALL, P["y0"] - 0.24, P["y0"], Z2, zt, "facade")
    box("jamb_b", X_WALL - 0.022, X_WALL, P["y1"], P["y1"] + 0.24, Z2, zt, "facade")
    for i, (a, b) in enumerate(L.SILLS):                    # window sills with the stone below them
        box(f"sill{i}", X_WALL - 0.105, X_WALL, a, b, Z2 + 0.655, Z2 + 0.696, "facade")
        box(f"sill{i}_a", X_WALL - 0.065, X_WALL, a + 0.026, b - 0.026, Z2 + 0.535, Z2 + 0.655, "facade")
    box("lobby_l", B["x0"], B["x1"], B["y0"] - 0.15, B["y0"], Z2, Z2 + B["h"], "facade")
    box("lobby_r", B["x0"], B["x1"], B["y1"], B["y1"] + 0.15, Z2, Z2 + B["h"], "facade")
    box("lobby_e", B["x1"], B["x1"] + 0.15, B["y0"], B["y1"], Z2, Z2 + B["h"], "facade")
    for n, xa, xb, c, d in (("skirt_a", B["x0"], B["x0"] + 0.012, B["y0"], P["y0"] - 0.001), ("skirt_b", B["x0"], B["x0"] + 0.012, P["y1"] + 0.001, B["y1"]),
                            ("skirt_n", B["x0"], B["x1"], B["y1"] - 0.012, B["y1"]), ("skirt_s", B["x0"], B["x1"], B["y0"], B["y0"] + 0.012)):
        box(n, xa, xb, c, d, Z2, Z2 + 0.101, "wood")
    box("lobby_c", B["x0"], B["x1"], B["y0"], B["y1"], Z2 + B["h"], Z2 + B["h"] + 0.2, "facade")
    box("lobby_slats", B["x1"] - 0.042, B["x1"], B["y0"] + 0.02, B["y1"] - 2.85, Z2 + 0.02, Z2 + 2.72, "wood")
    for n, c, d, za, zb, t in (("lift_a", 0.76, 0.85, 0, 2.16, 0.045), ("lift_b", 1.85, 1.94, 0, 2.16, 0.045), ("lift_t", 0.76, 1.94, 2.16, 2.26, 0.045), ("lift_d", 0.85, 1.85, 0, 2.16, 0.018), ("lift_k", 0.55, 0.63, 1.0, 1.22, 0.016)):
        box(n, B["x1"] - t, B["x1"], c, d, Z2 + za, Z2 + zb, "steel")
    Q = L.SHELF
    box("bookshelf", Q["x0"], Q["x1"], B["y0"] + 0.013, B["y0"] + Q["d"], Z2, Z2 + Q["h"], "wood")
    D = L.DESK
    box("desk_top", D["x0"], D["x1"], D["y0"], D["y1"], Z2 + D["h"] - 0.04, Z2 + D["h"], "wood")
    box("desk_a", D["x0"] + 0.015, D["x0"] + 0.035, D["y0"] + 0.015, D["y1"] - 0.015, Z2 + 0.08, Z2 + D["h"] - 0.04, "wood")                      # front and sides, open behind
    box("desk_b", D["x0"] + 0.035, D["x1"] - 0.015, D["y0"] + 0.015, D["y0"] + 0.035, Z2 + 0.08, Z2 + D["h"] - 0.04, "wood")
    box("desk_c", D["x0"] + 0.035, D["x1"] - 0.015, D["y1"] - 0.035, D["y1"] - 0.015, Z2 + 0.08, Z2 + D["h"] - 0.04, "wood")
    box("desk_foot", D["x0"] + 0.045, D["x1"] - 0.02, D["y0"] + 0.045, D["y1"] - 0.045, Z2, Z2 + 0.08, "wood")
    D = L.DOOR_LEAF
    q = _q(yaw=math.radians(D["open"] - 90))
    w_, h_, z_ = D["w"], D["h"], 0.008
    for n, xa, xb, za, zb, t, m in (("door_leaf", 0.0, 0.075, z_, z_ + h_, D["t"], 0.13), ("door_leaf_b", w_ - 0.075, w_, z_, z_ + h_, D["t"], 0.13), ("door_leaf_c", 0.075, w_ - 0.075, z_, z_ + 0.16, D["t"], 0.09),
                                    ("door_leaf_d", 0.075, w_ - 0.075, z_ + h_ - 0.09, z_ + h_, D["t"], 0.05), ("door_leaf_e", 0.075, w_ - 0.075, z_ + 0.16, z_ + h_ - 0.09, 0.010, 0.60)):       # stiles, rails, pane
        w = _turn(q, ((xa + xb) / 2, 0, (za + zb) / 2))
        add(n, "box", [(xb - xa) / 2, t / 2, (zb - za) / 2], [D["x"] + w[0], D["y"] + w[1], Z2 + w[2]], "glass", quat=q, dyn=True, body="door_leaf", obj="door_leaf",
            mass=D["mass"] * m, kind="door", body_pos=[D["x"], D["y"], Z2], body_quat=q, hinge=(D["lo"], D["hi"]))
    for i, z in enumerate(L.HINGES):
        box(f"hinge{i}", X_WALL + 0.14, D["x"] - 0.0123, D["y"] - 0.009, D["y"] + 0.009, Z2 + z - 0.054, Z2 + z + 0.054, "steel")
    A = L.HANDLE
    for i, e in enumerate((-1, 1)):
        w = _turn(q, (D["w"] - 0.04, e * A["d"], (A["z0"] + A["z1"]) / 2))
        add(f"door_handle{i}", "cylinder", [A["r"], (A["z1"] - A["z0"]) / 2], [D["x"] + w[0], D["y"] + w[1], Z2 + w[2]], "steel", quat=q, dyn=True, body="door_leaf", obj="door_leaf", mass=0.6, kind="door",
            body_pos=[D["x"], D["y"], Z2], body_quat=q, hinge=(D["lo"], D["hi"]))
    return G


def quat(g):
    return g["quat"] if "quat" in g else _q(g.get("roll", 0.0), g.get("pitch", 0.0), g.get("yaw", 0.0))


def _fmt(v, p=5):
    return " ".join(f"{float(c):.{p}f}" for c in v)


def xml(G, mu=0.8, part=None):
    """part: "fixed", "loose" (the movable bodies) or "all" (a world without a robot)."""
    if part not in ("fixed", "loose", "all"):
        raise ValueError("campus.xml(G) as `world` of build_xml puts the loose bodies before the robot in qpos, and the robot's code would drive a chair: "
                         "use campus.robot(G, pos=...) or campus.robot_xml(G, pos=...). For a world without a robot: campus.xml(G, part='all')")
    out, bodies = [], {}
    if part == "all" and any(g.get("dyn") for g in G):
        out.append('<site name="imu"/>')                    # the robot has a site of this name: together they do not compile
    for g in G:
        if not g["solid"]:
            continue
        if g.get("dyn"):
            if part != "fixed":
                bodies.setdefault(g["body"], []).append(g)
        elif part != "loose":
            out.append(f'<geom name="{g["name"]}" type="{g["type"]}" size="{_fmt(g["size"])}" pos="{_fmt(g["pos"])}" quat="{_fmt(quat(g), 7)}" '
                       f'friction="{mu} 0.012 0.0006" condim="6"/>')
    for b, S in bodies.items():
        g0 = S[0]
        bq = g0["body_quat"]
        inv = [bq[0], -bq[1], -bq[2], -bq[3]]
        if "hinge" in g0:
            lo, hi = (math.radians(a) for a in g0["hinge"])
            joint = f'<joint name="{b}" type="hinge" axis="0 0 1" range="{lo:.4f} {hi:.4f}" damping="1.5" frictionloss="1.2"/>'
        else:
            joint = f'<freejoint name="{b}"/>'
        out.append(f'<body name="{b}" pos="{_fmt(g0["body_pos"])}" quat="{_fmt(bq, 7)}">{joint}')
        ball = g0["kind"] == "ball"
        for g in S:
            p = _turn(inv, [u - v for u, v in zip(g["pos"], g0["body_pos"])])
            f = L.FRICTION.get(g0["kind"], 0.5)
            fr = f'friction="{f} 0.01 0.003" condim="6" solimp="0.998 0.9999 0.0005" shellinertia="true"' if ball else f'friction="{f}" condim="3" solimp="0.95 0.99 0.001"'
            out.append(f'  <geom name="{g["name"]}" type="{g["type"]}" size="{_fmt(g["size"])}" pos="{_fmt(p)}" quat="{_fmt(_mul(inv, quat(g)), 7)}" '
                       f'mass="{g["mass"]:.4f}" {fr} priority="2" solref="{SOFT} 1" margin="{MARGIN}"/>')
        out.append("</body>")
    return "\n".join(out)


def robot_xml(G=None, mu=0.8, **kw):
    """The whole model: sim.model.build_xml in this world. The robot stays the first body in qpos / qvel, as its state code expects (it reads
    qpos[0:7])."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))
    import model
    G = G if G is not None else geoms()
    s = model.build_xml(world=xml(G, mu, "fixed"), floor=False, **kw)
    i = s.rindex("</worldbody>")
    s = s[:i] + xml(G, mu, "loose") + "\n" + s[i:]
    i = s.rindex("</mujoco>")                               # things at rest sleep until something touches them: a third of the time per step
    return s[:i] + '<option><flag sleep="enable"/></option>\n' + s[i:]


def robot(G=None, mu=0.8, seed=0, **kw):
    """sim.model.Robot in this world, with a step() that lets nothing sink into anything: use this one for every run that is filmed."""
    import mujoco
    G = G if G is not None else geoms()
    s = robot_xml(G, mu, **kw)
    import model
    names = {g["body"] for g in G if g.get("dyn")}
    STATE = mujoco.mjtState.mjSTATE_INTEGRATION

    class Waking(model.Tread):
        """What is touched wakes up: MuJoCo does that inside mj_fwdPosition, and model.Tread makes its steps out of smaller pieces that leave it out.
        The law of the tread is one for ground that does not give way: against a thing of 1 to 7 kg it would let the wheel in by a centimetre.
        Contacts of a wheel with a loose thing keep the hard contact that the thing brings along: the motion is right (nothing sinks
        in), the forces of such a contact are those of a hard wheel and too high; they are not loads to calculate parts with."""
        watch, first, balls = True, 1 << 30, ()

        def law(self):
            g = self.d.contact.geom
            i = np.flatnonzero(np.maximum(g[:, 0], g[:, 1]) >= self.first)
            keep = g[i].copy()
            g[i] = self.first                               # not a wheel: tread_law() passes over it
            super().law()
            self.d.contact.geom[i] = keep

        def step(self, n=1):
            for _ in range(n):
                if self.watch and (self.d.tree_asleep >= 0).any():
                    mujoco.mj_fwdPosition(self.m, self.d)
                q = [q for q in self.balls if abs(self.d.qvel[q[2] + 3:q[2] + 6]).max() > 1.0]
                for b in q:
                    self.origin(*b, -1.0)
                super().step(1)
                for b in q:
                    self.origin(*b, 1.0)

        def origin(self, b, p, v, g, o, s):
            """The origin of a ball's body lies on its skin, where it touches the ground at first. MuJoCo solves contacts and makes its steps for the
            motion of that point: on a circle of 82 rad/s for a ball that rolls at 9 m/s, 740 m/s2 that no contact force belongs to. In steps of 2 ms the
            centre then swung by 8 % of the speed even in free flight. So a ball that spins is stepped with its origin in the centre (s = -1) and gets the
            old one back (s = 1); for everybody outside nothing changes."""
            m, d, r, w = self.m, self.d, np.zeros(3), np.zeros(3)
            mujoco.mju_rotVecQuat(r, -s * o, d.qpos[p + 3:p + 7])
            mujoco.mju_rotVecQuat(w, d.qvel[v + 3:v + 6], d.qpos[p + 3:p + 7])
            d.qpos[p:p + 3] += r
            d.qvel[v:v + 3] += np.cross(w, r)
            m.geom_pos[g] = m.body_ipos[b] = o if s > 0 else 0.0
            if s > 0:                                       # as MuJoCo leaves it: the place at the start of the step
                mujoco.mju_rotVecQuat(r, -o, d.xquat[b])
                d.xpos[b] += r

    class CampusRobot(model.Robot):
        """Steps of 2 ms. Where one would end with a loose body deeper than SINK in something, it is taken back and made again in as many short
        steps as the depth asks for. (Only steps with a thing awake or within reach of the robot are looked at; things at rest sleep.)"""

        def __init__(self, xml_, seed=0):
            super().__init__(xml_, seed)
            m = self.m
            self.tread = Waking(m, self.d)
            things = np.array([i for i in range(m.nbody) if m.body(i).name in names])
            if self.jq["root"] != 0 or things.min() < max(self.bid.values()):
                raise ValueError("the loose bodies must come after the robot: build the model with campus.robot_xml()")
            self._things, self._tree = things, m.body_treeid[things]
            self._first = int(m.body_geomadr[things].min())                                                       # geoms: world, robot, things
            self.tread.first = self._first
            self._balls = [(int(m.body_geomadr[b]), int(m.body_dofadr[b]), [False]) for b in things if m.body(b).name.startswith("ball")]
            self.tread.balls = [(int(m.geom_bodyid[g]), int(m.jnt_qposadr[m.body_jntadr[m.geom_bodyid[g]]]), v, g, m.geom_pos[g].copy()) for g, v, _ in self._balls]
            self._reach = 0.75 + np.array([max(np.linalg.norm(m.geom_pos[g]) + m.geom_rbound[g] for g in np.flatnonzero(m.geom_bodyid == b)) for b in things])
            self._next, self._asleep = mujoco.MjData(m), None                                                      # the state after the step, to look at
            self._x = np.empty(mujoco.mj_stateSize(m, STATE))
            self._near = True
            self.steps = self.refined = 0
            self.sample_contacts = None   # optional read-only observer (Recorder)
            self.refined_samples = []
            self._dent = 0.0                                # m, so far a football is pressed in now
            self.deepest = 0.0                              # m, of the whole run so far

        def _depth(self):
            """How deep the deepest loose body is in anything at the end of the step just made."""
            m, d, e = self.m, self.d, self._next
            a = d.tree_asleep >= 0
            if self._asleep is None or (a != self._asleep).any():
                mujoco.mj_copyData(e, m, d)
                self._asleep = a
            e.qpos[:] = d.qpos
            mujoco.mj_kinematics(m, e)
            mujoco.mj_collision(m, e)
            self._dent = 0.0
            if not e.ncon:
                return 0.0
            g = e.contact.geom
            hard = np.maximum(g[:, 0], g[:, 1]) >= self._first
            for b, _, moving in self._balls:
                its = (g == b).any(1)
                if moving[0] and its.any():                 # a football that bounces is pressed in, nothing else is
                    self._dent = max(self._dent, -float(e.contact.dist[its].min()))
                    hard &= ~its
            return max(0.0, -float(np.where(hard, e.contact.dist, 0.0).min()))

        def _bounce(self):
            """Contact of the footballs, for the speed they have now."""
            m, d = self.m, self.d
            for g, v, moving in self._balls:
                u = max(np.linalg.norm(d.qvel[v:v + 3]), m.geom_size[g][0] * np.linalg.norm(d.qvel[v + 3:v + 6]))      # (rolling, the origin stands still where it touches the ground)
                moving[0] = bool(u > ROLLS or (moving[0] and self._dent > SINK))
                m.geom_solref[g], m.geom_solimp[g, :3] = BOUNCE if moving[0] else REST

        def step(self, n=1):
            m, d, h = self.m, self.d, self.m.opt.timestep
            for _ in range(n):
                self.refined_samples.clear()
                if self.steps % 5 == 0:
                    e = d.xpos[self._things] - d.qpos[:3]
                    self._near = bool(((e * e).sum(1) < self._reach ** 2).any())
                self.steps += 1
                self.tread.watch = self._near or not (d.tree_asleep[self._tree] >= 0).all()
                if not self.tread.watch:
                    super().step(1)
                    continue
                mujoco.mj_getState(m, d, self._x, STATE)
                used, was = self.energy, self._dent
                self._bounce()
                super().step(1)
                k, deep = 1, self._depth()
                while deep > SINK and k < 64 or k < 8 and max(was, self._dent) > SINK:                             # (a bounce is made in steps of 0.25 ms)
                    k = min(64, max(2 * k, math.ceil(deep / SINK) + 1, 8 if max(was, self._dent) > SINK else 1))
                    mujoco.mj_setState(m, d, self._x, STATE)
                    self.energy = used
                    m.opt.timestep = h / k
                    # A further refinement rolls back the entire trial. Only expose
                    # the accepted substeps, in order, to the recorder's filters.
                    self.refined_samples.clear()
                    try:
                        if self.sample_contacts is None:
                            super().step(k)
                        else:
                            for _ in range(k):
                                super().step(1)
                                self.refined_samples.append(self.sample_contacts())
                    finally:
                        m.opt.timestep = h
                    self.refined += k
                    deep = self._depth()
                self.deepest = max(self.deepest, deep)

    return CampusRobot(s, seed)


def dynamic(G=None):
    seen = {}
    for g in G if G is not None else geoms():
        if g.get("dyn"):
            seen.setdefault(g["body"], dict(name=g["body"], body=g["body"], obj=g["obj"]))
    return list(seen.values())


def settle(t=2.5):
    """Set all furniture and all loose things down on the uneven stones and store where they come to rest (world/settled.json). Picture and
    physics start there: legs stand on the stones they touch, nothing hovers and nothing is pushed into the ground."""
    import json

    import mujoco
    if os.path.exists(L.SETTLED):
        os.remove(L.SETTLED)
    things = {t[0] for t in L.THINGS}
    G = [g for g in geoms(True) if not (g["name"] not in things and g["name"].split("_")[0] in things and g["name"] in {q[0] for q in L.dressing()})]      # a table comes to rest first, then it is laid
    x = re.sub(r' solimp="[^"]*"', "", xml(G, part="all")).replace(f'solref="{SOFT} 1"', 'solref="0.001 1" solimp="0.99 0.999 0.0005"')
    m = mujoco.MjModel.from_xml_string(f"<mujoco><size memory='400M'/><option timestep='0.0005' integrator='implicitfast' cone='elliptic' impratio='10'/><worldbody>{x}</worldbody></mujoco>")
    d = mujoco.MjData(m)
    names = [b["body"] for b in dynamic(G) if b["body"] != "door_leaf"]
    mujoco.mj_forward(m, d)
    owner = lambda g: m.geom(g).name.rsplit("_", 1)[0]
    hit = {tuple(sorted((owner(c.geom1), owner(c.geom2)))) for c in d.contact if c.dist < -0.002}
    hit = [h for h in hit if all(q in {t[0] for t in L.THINGS} for q in h)]
    if hit:
        print("things that overlap as laid out:", hit)
    for n in names:
        d.qpos[m.jnt_qposadr[m.joint(n).id] + 2] += 0.010
    n = int(t / m.opt.timestep)
    for i in range(n):
        mujoco.mj_step(m, d)
        d.qvel[:] *= 0.98
    move = {q: float(np.linalg.norm(d.body(q).xpos[:2] - m.body(q).pos[:2])) for q in names}
    far = {q: round(v, 3) for q, v in move.items() if v > 0.02}
    json.dump({q: [[round(float(c), 6) for c in d.body(q).xpos], [round(float(c), 6) for c in d.body(q).xquat]] for q in names}, open(L.SETTLED, "w"), indent=0)
    print("largest speed left", float(abs(d.qvel).max()), "moved more than 20 mm:", far)


def height(G=None):
    """True walkable height of street, kerb, pavement, stairs, ramp and square (furniture is not ground)."""
    run = L.RAMP_RUN
    k = math.tan(math.radians(RAMP["deg"]))

    def h(xs, ys):
        xs, ys = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        z = L.ground(xs, ys)
        b = (xs > X_KERB + L.KERB_W) & (xs < L.X_BAND) & (ys > L.CORRIDOR[0]) & (ys < L.CORRIDOR[1])
        z = np.where(b, L.sett_z(xs, ys), z)
        m = (ys > RAMP["y0"]) & (ys < RAMP["y1"]) & (xs > X_RAMP) & (xs < X_RAMP + run)
        return np.where(m, Z1 + (xs - X_RAMP) * k, z)
    return h


if __name__ == "__main__":
    settle()
