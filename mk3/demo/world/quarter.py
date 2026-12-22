"""
The quarter around the square: plan of the larger world, for longer missions in the film and for a game later.
Same frame and units as layout.py (metres, x forward, y left, z up). The square (layout.py) stays as it is, in the middle of a closed round:

    home in the yard -> passage under the houses -> street, pavement, zebra crossing -> square with stairs or ramp -> library, back door
    -> park with brook, bridge and hill -> market lane -> street -> passage -> home

    python3 mk3/demo/world/quarter.py          # checks every place of missions.json for reachability; writes quarter.json and out/quarter_map.png

What is here is the block-out: ground, solids, places. How it looks is up to the modules of the picture; they take positions from here.
quarter.json holds everything as plain data (boxes, cylinders, one height field, places, zones), so that a game engine needs no Python.
"""
import heapq
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import layout as L  # noqa: E402

X0, X1, Y0, Y1 = -20.0, 62.0, -48.0, 48.0                   # outline of the quarter
Z_YARD, Z_LANE = 0.05, 0.62                                 # yard; east end of the market lane
LANE = dict(x0=8.6, x1=30.0, y0=24.0, y1=27.2)              # market lane, open to the sky
PASS = dict(x0=8.6, x1=30.0, y0=-27.2, y1=-24.0, h=3.1)     # passage under the houses
PARK = dict(x0=30.0, x1=62.0, y0=-12.0, y1=30.0)
YARD = dict(x0=30.0, x1=62.0, y0=-48.0, y1=-12.24)
GATE = dict(x0=46.6, x1=48.6)                               # between park and yard
BACK = dict(y=1.45, w=1.1, x0=26.0, x1=30.0)                # back door of the library and the corridor to it
ZEBRA = dict(y=-18.0, w=3.6, drop=0.03)                     # lowered kerb, 30 mm
DOCK = dict(x0=50.0, x1=62.0, y0=-48.0, y1=-38.0, z=1.05)   # loading dock: an edge of 1.0 m
DOCK_RAMP = dict(x0=58.0, x1=60.6, y0=-38.0, deg=8.0)
HOME = dict(x0=30.0, x1=40.0, y0=-48.0, y1=-38.0, h=4.6, door=(-44.4, -42.0))      # workshop, roller door to the east
HILL = dict(x=52.5, y=11.0, h=1.6, s=4.6)                   # steepest 12 deg
BROOK = dict(x=44.0, a=1.4, k=0.21, half=0.8, z=-0.50, fall=0.002, water=0.12)       # middle line x + a sin(k y); bed at z in the south, rising northwards; depth of water
BRIDGE = dict(y=-0.6, w=1.8, l=3.4)                         # planks across the brook
CULVERT = dict(y=21.5, w=2.6, l=2.8)                        # slab across the brook
# gravel paths of the park: middle lines and half width (looks only, the ground is the same height field)
PATHS = (((29.9, 1.45), (33.0, 1.35), (37.0, 0.6), (40.0, -0.3), (42.1, -0.6), (45.6, -0.6), (47.4, 0.1), (48.9, 2.2), (49.4, 5.0), (50.5, 8.0), (52.0, 10.3), (52.6, 11.6), (52.0, 14.2), (50.6, 17.6), (48.3, 20.7), (46.3, 21.5),
          (44.1, 21.5), (41.2, 21.5), (38.2, 22.4), (35.0, 24.3), (32.5, 25.4), (29.9, 25.6)), 0.95), (((47.6, -12.1), (47.4, -8.0), (46.9, -3.6), (46.2, -0.7)), 1.10)
BLOCK_STEP = 0.155                                          # highest step the robot is expected to take
STEEP = 14.5                                                # deg
HALF = 0.40                                                 # half of the free width the robot needs

smooth = lambda t: (lambda u: u * u * (3 - 2 * u))(np.clip(t, 0.0, 1.0))
brook_x = lambda y: BROOK["x"] + BROOK["a"] * np.sin(BROOK["k"] * np.asarray(y, float))
brook_z = lambda y: BROOK["z"] + BROOK["fall"] * (np.asarray(y, float) - PARK["y0"])


def park_z(x, y, brook=True):
    """Ground of the park: terrace at the library, lawn, hill, bed of the brook, up to the lane in the north-west."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    z = Z_YARD + (L.Z2 - Z_YARD) * smooth((43.0 - x) / 9.0) * smooth((9.5 - np.abs(y + 0.5)) / 5.5)
    z = z + (Z_LANE - Z_YARD) * smooth((y - 13.0) / 8.0) * smooth((43.0 - x) / 9.0)
    z = z + HILL["h"] * np.exp(-((x - HILL["x"]) ** 2 + (y - HILL["y"]) ** 2) / (2 * HILL["s"] ** 2))
    if brook:
        d = np.abs(x - brook_x(y))
        w = smooth((BROOK["half"] + 0.45 - d) / 0.6)
        z = z * (1 - w) + brook_z(y) * w                      # the bed falls evenly from north to south, whatever the banks do
    return z


def box(name, x0, x1, y0, y1, z0, z1, kind="solid", mat="facade", **k):
    return dict(name=name, type="box", pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2], kind=kind, mat=mat, **k)


def slope(name, x, y0, y1, z0, z1, half, mat="concrete", t=0.2):
    """Ramp plate along y from (y0, z0) to (y1, z1); its upper face passes through both."""
    run, rise = y1 - y0, z1 - z0
    a, n = math.atan2(rise, run), math.hypot(run, rise)
    return dict(name=name, type="box", kind="ground", mat=mat, roll=a, size=[half, n / 2, t / 2],
                pos=[x, (y0 + y1) / 2 + t / 2 * math.sin(a), (z0 + z1) / 2 - t / 2 * math.cos(a)])


FEET = (17.42, 18.58, 19.42, 20.58, 21.42, 22.58)             # building site in the passage: x of the fence's posts, two per board of 2 m
FOOT = dict(half=0.14, y0=-26.02, y1=-25.205, h=0.105)        # their rubber plates lie behind the boards, inside the site


def solids():
    """New ground and solids around the square. Blocks named like in layout.BLOCKS replace those there."""
    B, h = [], L.KERB
    # houses that make room for lane and passage
    B += [box("block_north2", 8.6, 18.6, LANE["y1"], 47.0, 0, 9.6), box("block_north3", 18.6, 30.0, LANE["y1"], 47.0, 0, 10.2),
          box("block_south2", 8.6, 20.6, -47.0, PASS["y0"], 0, 9.0), box("block_south3", 20.6, 29.9, -47.0, PASS["y0"], 0, 8.4),
          box("passage_roof", 13.52, 30.0, PASS["y0"], PASS["y1"], PASS["h"], 9.0), box("passage_wall_n", 8.6, 13.52, PASS["y1"] - 0.3, PASS["y1"], 0, 9.0)]
    # ground of lane and passage, each in one slight slope (plates along x: drawn as steps of 2 mm per 0.5 m would be a lie, so real slopes)
    for n, q, z in (("lane", LANE, Z_LANE), ("passage", PASS, Z_YARD)):
        a, l = math.atan2(z - h, q["x1"] - q["x0"]), math.hypot(z - h, q["x1"] - q["x0"])
        B.append(dict(name=n, type="box", kind="ground", mat="setts", pitch=-a, size=[l / 2, (q["y1"] - q["y0"]) / 2, 0.1],
                      pos=[(q["x0"] + q["x1"]) / 2 + 0.1 * math.sin(a), (q["y0"] + q["y1"]) / 2, (h + z) / 2 - 0.1 * math.cos(a)]))
    # library: corridor to the back door
    y, w = BACK["y"], BACK["w"] / 2
    B += [box("corridor", BACK["x0"], BACK["x1"], y - w - 0.25, y + w + 0.25, L.Z2 - 0.2, L.Z2, "ground", "terrazzo"),
          box("back_s", 26.0, 30.0, L.LOBBY["y0"] - 0.15, y - w, L.Z2, 12.0), box("back_n", 26.0, 30.0, y + w, L.LOBBY["y1"] + 0.15, L.Z2, 12.0),
          box("back_top", 26.0, 30.0, y - w, y + w, L.Z2 + 2.2, 12.0)]
    # yard
    B += [box("yard", YARD["x0"], YARD["x1"], YARD["y0"], YARD["y1"] + 0.24, -0.3, Z_YARD, "ground", "asphalt"),
          box("dock", DOCK["x0"], DOCK["x1"], DOCK["y0"], DOCK["y1"], 0, DOCK["z"], "ground", "concrete"),
          box("gate_wall_w", 30.0, GATE["x0"], -12.24, -12.0, 0, 2.2, mat="brick"), box("gate_wall_e", GATE["x1"], 62.0, -12.24, -12.0, 0, 2.2, mat="brick")]
    run = (DOCK["z"] - Z_YARD) / math.tan(math.radians(DOCK_RAMP["deg"]))
    B.append(slope("dock_ramp", (DOCK_RAMP["x0"] + DOCK_RAMP["x1"]) / 2, DOCK_RAMP["y0"], DOCK_RAMP["y0"] + run, DOCK["z"], Z_YARD, (DOCK_RAMP["x1"] - DOCK_RAMP["x0"]) / 2))
    k = math.ceil(run / 0.5)                                 # solid concrete: under the plate down to the yard; the blocks end inside the plate, so it stays the only surface
    for i in range(k):
        y0, y1 = DOCK_RAMP["y0"] + run * i / k, DOCK_RAMP["y0"] + run * (i + 1) / k
        z1 = DOCK["z"] - (y1 - DOCK_RAMP["y0"]) * math.tan(math.radians(DOCK_RAMP["deg"])) - 0.02
        if DOCK["z"] - (y0 - DOCK_RAMP["y0"]) * math.tan(math.radians(DOCK_RAMP["deg"])) - 0.202 > Z_YARD - 0.01:
            B.append(box(f"dock_ramp_core{i}", DOCK_RAMP["x0"], DOCK_RAMP["x1"], y0, y1, Z_YARD - 0.2, z1, "ground", "concrete"))
    q, (a, b), t = HOME, HOME["door"], 0.25
    B += [box("home_n", q["x0"], q["x1"], q["y1"] - t, q["y1"], 0, q["h"], mat="brick"), box("home_w", q["x0"], q["x0"] + t, q["y0"], q["y1"], 0, q["h"], mat="brick"),
          box("home_s", q["x0"], q["x1"], q["y0"], q["y0"] + t, 0, q["h"], mat="brick"), box("home_e1", q["x1"] - t, q["x1"], q["y0"], a, 0, q["h"], mat="brick"),
          box("home_e2", q["x1"] - t, q["x1"], b, q["y1"], 0, q["h"], mat="brick"), box("home_e3", q["x1"] - t, q["x1"], a, b, 2.8, q["h"], mat="brick"),
          box("workbench", 31.0, 33.4, -39.2, -38.3, Z_YARD, 0.95, mat="wood"), box("charger", 30.3, 30.7, -43.6, -42.8, Z_YARD, 0.9, mat="steel"),
          box("container1", 33.0, 39.06, -17.4, -14.96, Z_YARD, 2.64, mat="corten"), box("container2", 41.0, 43.44, -21.6, -15.54, Z_YARD, 2.64, mat="corten"),
          box("pallets1", 47.0, 48.2, -36.4, -35.6, Z_YARD, 1.1, mat="wood"), box("pallets2", 45.4, 46.6, -36.6, -35.8, Z_YARD, 0.65, mat="wood"),
          box("van", 52.0, 57.4, -21.0, -19.0, Z_YARD + 0.25, 2.5, mat="carpaint")]
    # passage: building site that leaves 1.2 m; a cable bridge of 45 mm
    _floor = h + (Z_YARD - h) * (25.9 - PASS["x0"]) / (PASS["x1"] - PASS["x0"])
    B += [box("site_fence", 17.0, 23.0, -25.3, -25.2, 0.05, 1.2, mat="orange"), box("cable_bridge", 25.75, 26.05, PASS["y0"], PASS["y1"], 0.02, _floor + 0.045, "ground", "rubber")]
    for n, x, s in (("cable_bridge_w", 25.75, 1), ("cable_bridge_e", 26.05, -1)):                                 # its sloping flanks, 0.15 m each
        a = math.atan2(0.045, 0.15)
        B.append(dict(name=n, type="box", kind="ground", mat="rubber", pitch=-s * a, size=[0.15 / math.cos(a) / 2, (PASS["y1"] - PASS["y0"]) / 2, 0.02],
                      pos=[x - s * (0.075 - 0.02 * math.sin(a)), (PASS["y0"] + PASS["y1"]) / 2, _floor + 0.0225 - 0.02 * math.cos(a)]))
    for i, x in enumerate(FEET):                                                                                 # behind the fence: its feet (stalls.py), heaps of setts and sand
        zf = h + (Z_YARD - h) * (x - PASS["x0"]) / (PASS["x1"] - PASS["x0"])
        B.append(box(f"site_foot{i}", x - FOOT["half"], x + FOOT["half"], FOOT["y0"], FOOT["y1"], zf, zf + FOOT["h"] + 0.004, mat="rubber"))
    B += [box("site_heap_setts", 18.08, 19.37, -27.14, -26.03, 0.05, 0.34, mat="stone")]
    B += [dict(name=f"site_heap_sand{i}", type="cylinder", kind="solid", mat="earth", size=[r, (z - 0.05) / 2], pos=[20.62, -26.55, (z + 0.05) / 2]) for i, (r, z) in enumerate(((0.69, 0.20), (0.40, 0.37)))]
    # lane: plinths and frames stand out of the wall planes by up to 14 mm below 1.2 m over the ground
    B += [box("lane_foot_s", 8.6, 30.0, LANE["y0"] - 0.05, LANE["y0"] + 0.014, 0.05, 1.8), box("lane_foot_n", 8.6, 30.0, LANE["y1"] - 0.014, LANE["y1"] + 0.05, 0.05, 1.8)]
    # lane: market stalls (the tables; their places are read by stalls.py) and the goods on them
    B += [box("stall1", 12.0, 14.2, 26.0, 27.15, 0.1, 0.95, mat="wood"), box("stall2", 17.0, 19.2, 24.05, 25.1, 0.2, 1.05, mat="wood"),
          box("stall3", 23.0, 25.2, 26.1, 27.15, 0.3, 1.15, mat="wood")]
    B += [box("stall1_goods", 12.0, 14.2, 26.0, 27.15, 0.95, 1.35, mat="wood"), box("stall2_goods", 17.0, 19.2, 24.05, 25.1, 1.05, 1.45, mat="wood"),
          box("stall3_goods", 23.0, 25.2, 26.1, 27.15, 1.15, 1.75, mat="wood")]
    # park: bridge, culvert, benches, trees, pavilion, outer fence
    zb = float(park_z(brook_x(BRIDGE["y"]) + 2.2, BRIDGE["y"], False)) + 0.03
    for n, q, m in (("bridge", BRIDGE, "wood"), ("culvert", CULVERT, "concrete")):
        c = float(brook_x(q["y"]))
        za, ze = (float(park_z(c + s * q["l"] / 2, q["y"], False)) + 0.025 for s in (-1, 1))
        p = math.atan2(ze - za, q["l"])
        B.append(dict(name=n, type="box", kind="ground", mat=m, pitch=-p, pos=[c, q["y"], (za + ze) / 2 - 0.05], size=[q["l"] / 2 / math.cos(p), q["w"] / 2, 0.05]))
    for i, (x, y) in enumerate(((37.0, -9.0), (39.5, 9.0), (48.5, -7.5), (56.5, -6.0), (59.0, 3.0), (47.6, 6.2), (57.5, 17.5), (49.0, 25.5), (38.0, 14.0), (34.0, 10.2), (55.0, 26.5))):
        B.append(dict(name=f"park_tree{i}", type="cylinder", kind="solid", mat="bark", pos=[x, y, float(park_z(x, y)) + 2.0], size=[0.19, 2.4]))
    B += [box("bench1", 36.0, 37.8, 4.9, 5.4, 0.3, 1.35, mat="wood"), box("bench2", 50.2, 52.0, 3.6, 4.1, 0.05, 0.75, mat="wood"),
          box("fence_e", 61.8, 62.0, -48.0, 30.0, 0, 1.9, mat="steel"), box("fence_n", 30.0, 62.0, 29.8, 30.0, 0, 1.9, mat="steel"),
          box("garden_wall1", 30.0, 30.24, 2.75, LANE["y0"], 0, 2.6, mat="brick"), box("garden_wall2", 30.0, 30.24, -12.0, L.LOBBY["y0"] - 0.15, 0, 2.6, mat="brick"),
          box("garden_wall3", 30.0, 30.24, LANE["y1"], 30.0, 0, 2.6, mat="brick")]
    # zebra crossing: pavements sunk to 30 mm at the kerb over 0.8 m, the gutter filled up to the level of the street
    ya, yb = ZEBRA["y"] - ZEBRA["w"] / 2, ZEBRA["y"] + ZEBRA["w"] / 2
    a, n, t = math.atan2(h - ZEBRA["drop"], 0.8), math.hypot(h - ZEBRA["drop"], 0.8), 0.3
    for m, x, s in (("zebra_e", L.X_KERB, 1), ("zebra_w", L.X_OPP, -1)):
        B.append(dict(name=m, type="box", kind="ground", mat="granite", pitch=-s * a, size=[n / 2, ZEBRA["w"] / 2, t / 2],
                      pos=[x + s * (0.4 + t / 2 * math.sin(a)), ZEBRA["y"], (h + ZEBRA["drop"]) / 2 - t / 2 * math.cos(a)]))
    B.append(box("zebra_gutter", L.GUT_X, L.X_KERB, ya, yb, -0.3, 0.0, "ground", "granite"))
    # street: cars parked on both sides
    for i, (x, y) in enumerate(((1.75, -34.0), (1.75, 21.0), (1.75, 34.0), (-3.1, -30.0), (-3.1, 12.0), (-3.1, 27.0))):
        B.append(box(f"parked{i}", x - 0.9, x + 0.9, y - 2.15, y + 2.15, 0.18, 1.45, mat="carpaint"))
    return B


def cuts():
    """Where the ways of the quarter go through solids of the square (campus.geoms()): what lies inside the box is taken away from every solid
    whose name matches. The lift of the film's lobby gives way to the back door: same place, same planes."""
    ya, yb = ZEBRA["y"] - ZEBRA["w"] / 2, ZEBRA["y"] + ZEBRA["w"] / 2
    w = BACK["w"] / 2
    return [dict(what="back door of the library", x=[25.9, 26.2], y=[BACK["y"] - w, BACK["y"] + w], z=[L.Z2 + 0.001, L.Z2 + 2.2], names=r"^(lobby_e|lift_|lobby_slats)"),
            dict(what="passage", x=[PASS["x0"], PASS["x1"]], y=[PASS["y0"], PASS["y1"]], z=[-0.2, 0.3], names=r"^pavement"),
            dict(what="lowered kerb, square side", x=[L.X_KERB, L.X_KERB + 0.8], y=[ya, yb], z=[-0.3, 0.5], names=r"^(kerb|sett_bed|pavement)"),
            dict(what="lowered kerb, far side", x=[L.X_OPP - 0.8, L.X_OPP], y=[ya, yb], z=[-0.3, 0.5], names=r"^(kerb|pavement)"),
            dict(what="gutter at the crossing", x=[L.GUT_X, L.X_KERB], y=[ya, yb], z=[-0.3, 0.01], names=r"^gutter")]


ZONES = [dict(id="square", name="Market square", x=[3.0, 20.0], y=[-12.5, 13.0], tests="kerb, stairs, ramp, people, chairs"),
         dict(id="library", name="Library", x=[20.0, 30.0], y=[-5.15, 2.75], tests="doors, narrow corridor, smooth floor"),
         dict(id="park", name="Library park", x=[30.0, 62.0], y=[-12.0, 30.0], tests="gravel, grass, 12 deg hill, bridge, brook edge"),
         dict(id="lane", name="Market lane", x=[8.6, 30.0], y=[24.0, 27.2], tests="crowd, stalls, setts"),
         dict(id="street", name="Main street", x=[-15.0, 8.6], y=[-48.0, 48.0], tests="traffic, zebra crossing, parked cars"),
         dict(id="passage", name="Passage", x=[8.6, 30.0], y=[-27.2, -24.0], tests="dark, building site, cable bridge"),
         dict(id="yard", name="Yard and workshop", x=[30.0, 62.0], y=[-48.0, -12.24], tests="home, charger, 1 m dock edge, van"),
         ]

PLACES = {                                                   # x, y, yaw (deg)
    "home": (32.6, -43.2, 0), "yard": (43.5, -34.0, 90), "dock": (55.0, -41.0, 180), "passage_east": (31.5, -25.8, 180), "passage_west": (7.4, -25.8, 90),
    "crossing_east": (4.6, -18.0, 180), "crossing_west": (-5.3, -18.0, 0), "bakery": (-5.4, -9.0, 180), "bookshop": (6.9, 13.2, 90), "stairs": (6.6, -1.3, 0), "cafe": (13.2, 0.4, 0),
    "library_door": (18.4, -1.2, 0), "library_desk": (23.2, -1.2, 0), "back_door": (31.6, 1.45, 0), "bridge": (41.4, -0.6, 0), "hill": (52.5, 11.0, 90),
    "culvert": (46.4, 21.5, 180), "lane_east": (31.4, 25.6, 180), "market": (21.2, 25.7, 180), "lane_west": (7.4, 25.6, -90), "gate": (47.6, -10.6, -90), "bench": (50.8, 5.2, 90)}


# ------------------------------------------------------------------ is every place reachable?
def _foot(g, X, Y):
    """(inside, top height) of a solid at points."""
    x, y, z = g["pos"]
    if g["type"] in ("cylinder", "sphere", "capsule"):
        r = g["size"][0]
        return (X - x) ** 2 + (Y - y) ** 2 <= r * r, z + (g["size"][1] if g["type"] == "cylinder" else r), z - (g["size"][1] if g["type"] == "cylinder" else r)
    c, s = math.cos(g.get("yaw") or 0.0), math.sin(g.get("yaw") or 0.0)
    u, v = c * (X - x) + s * (Y - y), -s * (X - x) + c * (Y - y)
    a, b, t = g["size"]
    p, r = g.get("pitch") or 0.0, g.get("roll") or 0.0
    top = z + t / max(math.cos(p) * math.cos(r), 0.2) - u * math.tan(p) + v * math.tan(r)
    return (np.abs(u) <= a * math.cos(p) + 1e-9) & (np.abs(v) <= b * math.cos(r) + 1e-9), top, top - 2 * t


def raster(d=0.1, under=0.66):
    """Ground height and free space (half width HALF) on a grid, from the square's collision shapes and the solids above that begin less than "under" over the ground."""
    sys.path.insert(0, os.path.dirname(HERE))
    import campus
    from scipy.ndimage import distance_transform_edt as edt
    xs, ys = np.arange(X0 + d / 2, X1, d), np.arange(Y0 + d / 2, Y1, d)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    own = solids()
    names = {g["name"] for g in own}
    old = [g for g in campus.geoms() if g["name"] not in names]
    H = np.full(X.shape, -1.0)
    m = X < 30.0
    H[m] = campus.height(campus.geoms())(X[m], Y[m])
    m = (X >= 30.0) & (Y > -12.0) & (Y < 30.0)
    H[m] = park_z(X[m], Y[m])
    for q in (LANE, PASS):                                   # there the old houses stood
        H[(X > q["x0"]) & (X < q["x1"]) & (Y > q["y0"]) & (Y < q["y1"])] = 0.0
    H[(X > 26.0) & (X < 30.0) & (np.abs(Y - BACK["y"]) < BACK["w"] / 2)] = L.Z2
    z = np.abs(Y - ZEBRA["y"]) < ZEBRA["w"] / 2                              # lowered kerbs: the pavement falls to 30 mm over 0.8 m
    for s, k in ((1, L.X_KERB), (-1, L.X_OPP)):
        t = (X - k) * s
        n = z & (t >= 0) & (t < 0.8)
        H[n] = ZEBRA["drop"] + (L.KERB - ZEBRA["drop"]) * t[n] / 0.8
    def window(g):                                           # only the cells near a solid
        r = g["size"][0] if g["type"] != "box" else math.hypot(*g["size"])
        w = tuple(slice(max(int((p - r - o) / d), 0), max(int((p + r - o) / d) + 2, 0)) for p, o in ((g["pos"][0], X0), (g["pos"][1], Y0)))
        return w, X[w], Y[w]
    for g in own:
        if g["kind"] == "ground":
            w, x, y = window(g)
            i, top, _ = _foot(g, x, y)
            H[w] = np.where(i, np.maximum(H[w], top), H[w])
    occ = H < -0.5
    for g in own + [dict(g, kind="solid") for g in old if g.get("solid", True)]:
        if g["kind"] == "ground":
            continue
        w, x, y = window(g)
        i, top, low = _foot(g, x, y)
        for c in cuts():
            if re.match(c["names"], g["name"]):
                i = i & ~((x > c["x"][0]) & (x < c["x"][1]) & (y > c["y"][0]) & (y < c["y"][1]))
        occ[w] |= i & (top > H[w] + BLOCK_STEP) & (low < H[w] + under)
    return xs, ys, H, occ, edt(~occ) * d


class Ways:
    """Shortest ways on the grid. Up to BLOCK_STEP a step may be climbed; stairs=False: 60 mm and no steeper than STEEP."""

    def __init__(self, d=0.1, k=2):
        self.xs, self.ys, self.H, self.occ, self.free = raster(d)
        self.k = k                                           # search on every k-th cell, look at every cell between
        self.open = self.free > HALF

    def cell(self, x, y):
        k = self.k
        return int(round((np.abs(self.xs - x).argmin()) / k)) * k, int(round((np.abs(self.ys - y).argmin()) / k)) * k

    def way(self, a, b, stairs=True):
        H, O, k, d = self.H, self.open, self.k, self.xs[1] - self.xs[0]
        lim, tan = BLOCK_STEP if stairs else 0.060, math.tan(math.radians(STEEP))
        s, e = self.cell(*a), self.cell(*b)
        if not (O[s] and O[e]):
            return None
        D, P, Q = {s: 0.0}, {}, [(0.0, 0.0, s)]
        while Q:
            _, g, c = heapq.heappop(Q)
            if c == e:
                w = [c]
                while c in P:
                    c = P[c]
                    w.append(c)
                return g, [(float(self.xs[i]), float(self.ys[j])) for i, j in w[::-1]]
            if g > D[c]:
                continue
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                n = (c[0] + k * di, c[1] + k * dj)
                if not (0 <= n[0] < H.shape[0] and 0 <= n[1] < H.shape[1]) or not O[n]:
                    continue
                h = [H[c[0] + q * di, c[1] + q * dj] for q in range(k + 1)]
                st = max(abs(h[q + 1] - h[q]) for q in range(k))
                l = k * d * math.hypot(di, dj)
                if st > lim or (abs(h[-1] - h[0]) > tan * l and (st < 0.05 or not stairs)):
                    continue
                v = g + l * (1.0 + 0.35 * max(0.0, 1.0 - self.free[n] / 0.8)) + (0.6 if st > 0.06 else 0.0)
                if v < D.get(n, 1e9):
                    D[n], P[n] = v, c
                    heapq.heappush(Q, (v + d * math.hypot(n[0] - e[0], n[1] - e[1]), v, n))
        return None


def missions():
    return json.load(open(os.path.join(HERE, "missions.json")))


def check(W):
    """Every leg of every mission: exists, length, climbs; also whether it exists without stairs."""
    bad, legs = 0, []
    for m in missions()["missions"]:
        at, total, ok = m["start"], 0.0, True
        for o in m["steps"]:
            if "place" not in o or o["place"] == at:
                continue
            w = W.way(PLACES[at][:2], PLACES[o["place"]][:2])
            f = W.way(PLACES[at][:2], PLACES[o["place"]][:2], stairs=False)
            if w is None:
                print(f"  {m['id']}: NO WAY from {at} to {o['place']}")
                ok = False
            else:
                total += w[0]
                legs.append((m["id"], at, o["place"], round(w[0], 1), None if f is None else round(f[0], 1), w[1]))
            at = o["place"]
        bad += not ok
        print(f"{'ok  ' if ok else 'FAIL'} {m['id']:18s} {total:6.0f} m  {len(m['steps'])} steps")
    return bad, legs


def main():
    W = Ways()
    for n, (x, y, _) in PLACES.items():
        i = W.cell(x, y)
        if not W.open[i]:
            print(f"  place {n}: not free, {W.free[i]:.2f} m to the next solid, ground {W.H[i]:.2f}")
    bad, legs = check(W)
    hx, hy = np.arange(PARK["x0"], PARK["x1"] + 1e-6, 0.2), np.arange(PARK["y0"], PARK["y1"] + 1e-6, 0.2)
    data = dict(note="block-out of the quarter; metres, z up; frame of layout.py; made by quarter.py", outline=[X0, X1, Y0, Y1], zones=ZONES,
                places={k: list(v) for k, v in PLACES.items()}, solids=solids(), cuts=cuts(), zebra=ZEBRA,
                replaces=[b[0] for b in L.BLOCKS if b[0] in {g["name"] for g in solids()}],
                heightfield=dict(x0=PARK["x0"], y0=PARK["y0"], d=0.2, nx=len(hx), ny=len(hy), order="x major",
                                 z=[round(float(v), 4) for v in park_z(*np.meshgrid(hx, hy, indexing="ij")).ravel()]))
    json.dump(data, open(os.path.join(HERE, "quarter.json"), "w"), separators=(",", ":"))
    draw(W, legs)
    print("quarter.json,", len(data["solids"]), "solids,", "all missions possible" if not bad else f"{bad} missions NOT possible")
    return bad


def draw(W, legs, out=os.path.join(HERE, "out", "quarter_map.png")):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager as fm
    fd = os.path.join(os.path.dirname(HERE), "film", "fonts")
    for r, _, fs in os.walk(fd):
        for f in fs:
            if f.lower().endswith((".ttf", ".otf")):
                fm.fontManager.addfont(os.path.join(r, f))
    plt.rcParams["font.family"] = ["Poppins", "DejaVu Sans"]
    ink, mut = "#22262b", "#6b7280"
    col = dict(street="#c9ccd1", square="#e9dfcc", library="#f3e6d8", park="#cfe0bd", lane="#e6d6c0", passage="#d5d0c8", yard="#d6d9dc")
    fig, ax = plt.subplots(figsize=(11.5, 12.6), dpi=130)
    fig.patch.set_facecolor("#fbfaf7")
    ax.set_facecolor("#efece5")
    from matplotlib.patches import Rectangle
    for z in ZONES:
        ax.add_patch(Rectangle((-z["y"][1], z["x"][0]), z["y"][1] - z["y"][0], z["x"][1] - z["x"][0], color=col[z["id"]], lw=0))
    img = np.zeros(W.occ.shape + (4,))                       # north is left in the frame of the world: drawn with x up, y to the left
    img[W.occ] = (0.36, 0.38, 0.41, 1.0)
    ax.imshow(img[:, ::-1], origin="lower", extent=(-Y1, -Y0, X0, X1), interpolation="nearest")
    y = np.linspace(PARK["y0"], PARK["y1"], 200)
    ax.plot(-y, brook_x(y), color="#7fb0cf", lw=9, solid_capstyle="butt", zorder=1.5)
    X, Y = np.meshgrid(np.linspace(30, 62, 120), np.linspace(-12, 30, 120), indexing="ij")
    ax.contour(-Y, X, park_z(X, Y, False), levels=np.arange(0.2, 2.0, 0.2), colors="#7f9a68", linewidths=0.6)
    for m, _, _, _, _, w in legs:
        if m == "daily_round":
            w = np.array(w)
            ax.plot(-w[:, 1], w[:, 0], color="#e0602a", lw=2.6, solid_joinstyle="round", zorder=4)
    label = dict(home="Home", bookshop="Bookshop", library_desk="Library desk", hill="Hill", bridge="Bridge", market="Market", bakery="Bakery", dock="Loading dock", crossing_east="Crossing",
                 stairs="Stairs", passage_east="Passage")
    for n, t in label.items():
        px, py, _ = PLACES[n]
        ax.plot(-py, px, "o", ms=7, mfc="#ffffff", mec=ink, mew=1.6, zorder=6)
        ax.annotate(t, (-py, px), xytext=(8, 7), textcoords="offset points", fontsize=10.5, color=ink, zorder=7,
                    bbox=dict(boxstyle="round,pad=0.22", fc="#ffffff", ec="none", alpha=0.86))
    ax.plot([-46, -36], [-12.5, -12.5], color=ink, lw=2.5)
    ax.text(-41, -11.7, "10 m", ha="center", fontsize=10, color=ink)
    ax.add_patch(Rectangle((-13.0, -6.5), 25.5, 32.5, fill=False, ec=ink, lw=1.4, ls=(0, (5, 4)), zorder=5))
    ax.text(-12.4, -5.6, "world until today", fontsize=10, color=ink, zorder=7, bbox=dict(boxstyle="round,pad=0.2", fc="#ffffff", ec="none", alpha=0.86))
    L_ = sum(q[3] for q in legs if q[0] == "daily_round")
    ax.set_title(f"The quarter: {X1 - X0:.0f} x {Y1 - Y0:.0f} m, daily round of {L_:.0f} m", loc="left", fontsize=17, color=ink, pad=14)
    ax.set_xlim(-Y1 + 1, -Y0)
    ax.set_ylim(-15.2, X1)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)
    ax.text(0.0, -0.02, "Orange: way of the main mission, found by the planner. Dark: houses and solid things.\nA plan that has been checked for drivable ways, not yet the finished look.", transform=ax.transAxes, va="top", fontsize=10.5, color=mut, linespacing=1.5)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, bbox_inches="tight", facecolor=fig.get_facecolor())


if __name__ == "__main__":
    sys.exit(main())
