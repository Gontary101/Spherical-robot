"""
Demo world: a street, a 120 mm kerb, a pavement with bollards, six 150 x 300 mm stairs (or an 8 deg ramp) up to a square with
cafe tables, planters and people, and a building with a 1.0 m doorway. Physics and picture come from the same list of solids.

    geoms()                     [dict(name, type, size, pos, yaw/pitch, mat, solid)]
    xml(gs), height(gs)         MuJoCo string for sim.model.build_xml(world=...), true ground height (for scoring only)
"""
import math

import numpy as np

KERB, RISE, RUN, NSTEP = 0.12, 0.15, 0.30, 6
X_KERB, X_STAIR = 3.0, 8.0
Z1 = KERB
Z2 = KERB + NSTEP * RISE                                 # square: 1.02 m
X_SQ = X_STAIR + NSTEP * RUN                             # 9.8
X_WALL = 20.0
RAMP = dict(y0=2.6, y1=4.8, deg=8.0)
DOOR = dict(y=-1.2, w=1.0, h=2.15)


def geoms():
    G = []

    def box(name, x0, x1, y0, y1, z0, z1, mat, solid=True, **k):
        G.append(dict(name=name, type="box", size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2],
                      pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], mat=mat, solid=solid, **k))

    def cyl(name, x, y, z0, z1, r, mat, solid=True):
        G.append(dict(name=name, type="cylinder", size=[r, (z1 - z0) / 2], pos=[x, y, (z0 + z1) / 2], mat=mat, solid=solid))

    def ball(name, x, y, z, r, mat, solid=False):
        G.append(dict(name=name, type="sphere", size=[r], pos=[x, y, z], mat=mat, solid=solid))
    Y = 11.0
    L = Z2 - Z1
    run = L / math.tan(math.radians(RAMP["deg"]))
    # pavement and square; the ramp is cut into the square
    box("pavement", X_KERB, X_WALL + 9, -Y, Y, -0.5, Z1, "paving")
    box("kerbstone", X_KERB - 0.001, X_KERB + 0.14, -Y, Y, -0.5, Z1 + 0.0005, "granite", solid=False)
    for i in range(NSTEP - 1):
        box(f"stair{i}", X_STAIR + i * RUN, X_SQ + 0.02, -3.2, 0.6, Z1, Z1 + (i + 1) * RISE, "granite")
    box("squareA", X_SQ, X_WALL + 9, -Y, RAMP["y0"] - 0.0, Z1, Z2, "paving2")
    box("squareB", X_SQ, X_WALL + 9, RAMP["y1"], Y, Z1, Z2, "paving2")
    box("squareC", X_STAIR + run, X_WALL + 9, RAMP["y0"], RAMP["y1"], Z1, Z2, "paving2")
    a = math.radians(RAMP["deg"])
    t, ln = 0.30, L / math.sin(a)
    cx, cz = X_STAIR + run / 2, Z1 + L / 2
    G.append(dict(name="ramp", type="box", size=[ln / 2, (RAMP["y1"] - RAMP["y0"]) / 2, t / 2],
                  pos=[cx + t / 2 * math.sin(a), (RAMP["y0"] + RAMP["y1"]) / 2, cz - t / 2 * math.cos(a)], pitch=-a, mat="paving", solid=True))
    for y in (RAMP["y0"], RAMP["y1"]):                    # walls along the ramp and the terrace
        box(f"rampwall{y:.0f}", X_SQ, X_STAIR + run, y - 0.06, y + 0.06, Z2, Z2 + 0.45, "concrete")
    box("terrace_wall1", X_SQ, X_SQ + 0.12, -Y, -3.2, Z2, Z2 + 0.45, "concrete")
    box("terrace_wall2", X_SQ, X_SQ + 0.12, 0.6, RAMP["y0"], Z2, Z2 + 0.45, "concrete")
    box("terrace_wall3", X_SQ, X_SQ + 0.12, RAMP["y1"], Y, Z2, Z2 + 0.45, "concrete")
    box("stairside1", X_STAIR, X_SQ, -3.4, -3.2, Z1, Z2 + 0.25, "concrete")
    box("stairside2", X_STAIR, X_SQ, 0.6, 0.8, Z1, Z2 + 0.25, "concrete")
    # street furniture on the pavement
    for i, y in enumerate((-6.4, -4.8, -3.2, -1.6, 1.6, 3.2, 4.8, 6.4)):
        cyl(f"bollard{i}", X_KERB + 0.55, y, Z1, Z1 + 0.95, 0.06, "steel_dark")
    for i, (x, y) in enumerate(((5.6, -5.2), (5.8, 7.2), (12.2, -5.8), (17.6, -5.2), (17.8, 1.6))):
        z = Z1 if x < X_STAIR else Z2
        box(f"planter{i}", x - 0.45, x + 0.45, y - 0.45, y + 0.45, z, z + 0.55, "corten")
        cyl(f"trunk{i}", x, y, z + 0.5, z + 2.3, 0.055, "bark")
        for k, (dx, dy, dz, r) in enumerate(((0, 0, 2.7, .72), (.42, .2, 2.45, .5), (-.35, .3, 2.55, .52), (.05, -.42, 2.45, .5), (0, .05, 3.2, .5))):
            ball(f"leaf{i}_{k}", x + dx, y + dy, z + dz, r, "leaf")
    # cafe tables (top at 0.74 m) and stools on the square
    for i, (x, y) in enumerate(((12.6, -2.9), (13.9, 0.5), (15.4, -3.4), (16.1, -0.4))):
        cyl(f"tablefoot{i}", x, y, Z2, Z2 + 0.03, 0.24, "steel_dark")
        cyl(f"tableleg{i}", x, y, Z2 + 0.03, Z2 + 0.72, 0.03, "steel_dark")
        cyl(f"tabletop{i}", x, y, Z2 + 0.72, Z2 + 0.75, 0.36, "wood")
        for k in range(2):
            b = 1.0 + 2.4 * i + math.pi * k
            sx, sy = x + 0.62 * math.cos(b), y + 0.62 * math.sin(b)
            cyl(f"stool{i}{k}", sx, sy, Z2, Z2 + 0.44, 0.045, "steel_dark")
            cyl(f"stooltop{i}{k}", sx, sy, Z2 + 0.44, Z2 + 0.48, 0.17, "wood")
    box("bench", 11.2, 11.65, -9.0, -7.2, Z2, Z2 + 0.45, "wood")
    # building: facade with a doorway, a lobby behind it
    d0, d1 = DOOR["y"] - DOOR["w"] / 2, DOOR["y"] + DOOR["w"] / 2
    H = Z2 + 4.2
    box("facadeA", X_WALL, X_WALL + 0.25, -Y, d0, Z2, H, "facade")
    box("facadeB", X_WALL, X_WALL + 0.25, d1, Y, Z2, H, "facade")
    box("lintel", X_WALL, X_WALL + 0.25, d0, d1, Z2 + DOOR["h"], H, "facade")
    box("frameA", X_WALL - 0.03, X_WALL + 0.28, d0 - 0.05, d0, Z2, Z2 + DOOR["h"] + 0.05, "orange", solid=False)
    box("frameB", X_WALL - 0.03, X_WALL + 0.28, d1, d1 + 0.05, Z2, Z2 + DOOR["h"] + 0.05, "orange", solid=False)
    box("frameC", X_WALL - 0.03, X_WALL + 0.28, d0 - 0.05, d1 + 0.05, Z2 + DOOR["h"], Z2 + DOOR["h"] + 0.05, "orange", solid=False)
    for i, y in enumerate((-9, -6.6, -4.2, 1.4, 3.8, 6.2, 8.6)):
        box(f"window{i}", X_WALL - 0.015, X_WALL + 0.01, y - 0.8, y + 0.8, Z2 + 0.9, Z2 + 2.6, "window", solid=False)
    box("lobbyL", X_WALL + 0.25, X_WALL + 6, -5.0, -4.85, Z2, Z2 + 3, "facade")
    box("lobbyR", X_WALL + 0.25, X_WALL + 6, 2.6, 2.75, Z2, Z2 + 3, "facade")
    box("lobbyE", X_WALL + 6, X_WALL + 6.15, -5.0, 2.75, Z2, Z2 + 3, "facade")
    box("desk", X_WALL + 4.6, X_WALL + 5.3, -3.2, -0.6, Z2, Z2 + 1.05, "wood")
    # a parked car on the street (boxes), far from the route
    box("car_body", -3.4, -1.6, 5.2, 9.4, 0.28, 0.82, "carpaint")
    box("car_cabin", -3.25, -1.75, 6.1, 8.5, 0.82, 1.42, "window")
    for i, (x, y) in enumerate(((-3.3, 6.1), (-1.7, 6.1), (-3.3, 8.5), (-1.7, 8.5))):
        G.append(dict(name=f"car_wheel{i}", type="cylinder", size=[0.32, 0.11], pos=[x, y, 0.32], pitch=math.pi / 2, mat="rubber", solid=True))
    return G


def quat(g):
    p, y = g.get("pitch", 0.0) / 2, g.get("yaw", 0.0) / 2
    return [math.cos(y) * math.cos(p), -math.sin(y) * math.sin(p), math.cos(y) * math.sin(p), math.sin(y) * math.cos(p)]


def xml(G, mu=0.8):
    out = []
    for g in G:
        if g["solid"]:
            out.append(f'<geom name="{g["name"]}" type="{g["type"]}" size="{" ".join(f"{s:.4f}" for s in g["size"])}" pos="{g["pos"][0]:.4f} {g["pos"][1]:.4f} '
                       f'{g["pos"][2]:.4f}" quat="{" ".join(f"{q:.6f}" for q in quat(g))}" friction="{mu} 0.012 0.0006" condim="6"/>')
    return "\n".join(out)


def height(G):
    """True walkable height: the highest solid below head height that is part of the ground."""
    ground = [g for g in G if g["name"].startswith(("pavement", "stair", "square")) and not g["name"].startswith("stairside")]
    run = (Z2 - Z1) / math.tan(math.radians(RAMP["deg"]))

    def h(xs, ys):
        xs, ys = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        z = np.zeros(xs.shape)
        for g in ground:
            m = (abs(xs - g["pos"][0]) <= g["size"][0]) & (abs(ys - g["pos"][1]) <= g["size"][1])
            z = np.where(m, np.maximum(z, g["pos"][2] + g["size"][2]), z)
        m = (ys > RAMP["y0"]) & (ys < RAMP["y1"]) & (xs > X_STAIR) & (xs < X_STAIR + run)
        return np.where(m, Z1 + (xs - X_STAIR) * math.tan(math.radians(RAMP["deg"])), z)
    return h


START = (-1.0, -0.6, 0.0)
GOAL = (23.0, -1.2)
# people: waypoint loops (x, y), walking speed
PEOPLE = [dict(path=[(4.6, -8.5), (4.7, 9.0)], v=1.25, start=0.45), dict(path=[(6.3, 9.0), (6.4, -9.0)], v=1.05, start=0.55),
          dict(path=[(18.6, -8.5), (11.0, -1.6), (11.3, -8.5)], v=1.15, start=0.2), dict(path=[(14.8, 9.0), (14.7, -1.4), (18.9, -7.5)], v=1.2, start=0.35),
          dict(path=[(19.0, 8.0), (18.7, -9.0)], v=1.3, start=0.5)]
