"""
MuJoCo model of GYRA Mk3, generated from spec.py and the mass table below (or one that the caller gives).

Bodies: base (free), wheelL / wheelR (hinge y), armF / armR (hinge y at the pivots), tipF / tipR (skate wheels on
one-way clutch bearings: they roll forward and lock backward, so an arm can both trail and push).
"""
import json
import math
import os
import sys

import mujoco
import numpy as np

try:
    from numba import njit
except ImportError:                       # the same code in plain Python, slower
    def njit(**_):
        return lambda f: f

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import spec as S  # noqa: E402

MM = 1e-3

# The masses every run uses (cad/to_sim.py: kg, m, kg m^2 about each body's own centre of mass, in that body's frame, arms stowed, mast down). A fixed
# table: a new state of the CAD changes nothing here by itself, its freeze run compares itself with this one. MASSES belongs to every result.
MASSES = "cad 22 Dec 35.52"             # the wheels, arms and tips of the 35.23 kg robot; its base scaled by 1.0132, ahead of the CAD file of the 35.52 kg one
MASS = {
    "base": dict(mass=22.3700, com=[0.000314, 0.003016, -0.044897], I=[[0.406933, 0.00202044, -9.7997e-05], [0.00202044, 0.626429, -0.00779975], [-9.7997e-05, -0.00779975, 0.456709]]),
    "wheelL": dict(mass=5.4888, com=[-0, 0.152328, 0], I=[[0.140532, 0, 0], [0, 0.242158, -1e-08], [0, -1e-08, 0.140532]]),
    "wheelR": dict(mass=5.4888, com=[-0, -0.152328, -0], I=[[0.140532, -0, -0], [-0, 0.242158, -1e-08], [-0, -1e-08, 0.140532]]),
    "armF": dict(mass=0.6170, com=[-0.164801, -0.005372, 0.079045], I=[[0.00265567, -0.00065902, 0.00514768], [-0.00065902, 0.0133274, 0.00031547], [0.00514768, 0.00031547, 0.0109191]]),
    "armR": dict(mass=0.6170, com=[0.164801, 0.005372, 0.079045], I=[[0.00265567, -0.00065902, -0.00514768], [-0.00065902, 0.0133274, -0.00031547], [-0.00514768, -0.00031547, 0.0109191]]),
    "tip": dict(mass=0.4834, com=[-0, -0.032853, 0], I=[[0.00040321, 0, 0], [0, 0.00018861, 0], [0, 0, 0.00040321]]),
    "tipR": dict(mass=0.4529, com=[0, 0.033, -0], I=[[0.00038178, 0, -0], [0, 0.00014163, -0], [-0, -0, 0.00038178]]),
}


# Tread of the wheel, crown and side pads together (outer 12 mm of the side pads closed by a rib), version 2 of the wheel's finite elements
# (calculated, not measured): load of one main wheel (N) against its compression (mm below the free crown) on flat ground and on a straight
# convex edge (nosing or kerb, radius 4 mm). Soft until the side pads touch at about 1.8 mm, then steadily stiffer. The band low / best /
# high is the uncertainty of the calculation: TREAD=low or set_tread("low"). tread_law() below gives every contact of the main wheels this
# law, whatever the number of contact points.
TREAD_LAW = "2.4"                         # write tread_name() into every result file. 1: interim table; 2.0: table below, straight line before the edge; 2.1: OVER calculated; 2.2: like 2.1, stiffer above 2 kN on the shoulder (SHOULDER); 2.3: like 2.2, beyond HARD_Y hard (geoms capL, capR); 2.4: where both touch the wheel carries what the stronger one does, not the sum
TREADS = dict(
    low=(((0, 0), (1, 27), (1.5, 43), (2, 94), (2.5, 202), (3, 335), (3.5, 492), (4, 666), (4.5, 855), (5, 1053), (5.5, 1263), (6, 1476), (6.5, 1701), (7, 1936)),
         ((0, 0), (1, 21), (1.5, 30), (2, 45), (2.5, 73), (3, 113), (3.5, 165), (4, 226), (4.5, 298), (5, 378), (5.5, 470), (6, 573), (6.5, 694), (7, 832))),
    best=(((0, 0), (1, 30), (1.5, 47), (2, 106), (2.5, 231), (3, 375), (3.5, 541), (4, 725), (4.5, 923), (5, 1129), (5.5, 1342), (6, 1566), (6.5, 1791), (7, 2024)),
          ((0, 0), (1, 23), (1.5, 33), (2, 51), (2.5, 86), (3, 134), (3.5, 196), (4, 269), (4.5, 353), (5, 447), (5.5, 550), (6, 664), (6.5, 791), (7, 931))),
    high=(((0, 0), (1, 38), (1.5, 60), (2, 130), (2.5, 270), (3, 428), (3.5, 606), (4, 801), (4.5, 1004), (5, 1220), (5.5, 1442), (6, 1668), (6.5, 1903), (7, 2140)),
          ((0, 0), (1, 29), (1.5, 43), (2, 65), (2.5, 109), (3, 169), (3.5, 243), (4, 330), (4.5, 428), (5, 536), (5.5, 652), (6, 777), (6.5, 913), (7, 1059))))
# where the load of a wheel acts, |y| (m) against the compression (m): the crown (71 to 107 mm) first, the side pads take more and more
LOAD_Y = np.array([[0.0, 1e-3, 2e-3, 3e-3, 5e-3], [0.089, 0.089, 0.098, 0.106, 0.108], [0.089, 0.089, 0.093, 0.099, 0.106]])     # compression, flat, edge
MESH_Y = 0.1025                           # where the collision mesh puts it by itself
# From the law of an edge (0: the wheel hangs on the nosing) to the one of flat ground (1), against how far the axle stands behind the edge
# (m), all five points from the finite elements.
OVER = np.array([[-0.025, -0.012, 0.0, 0.015, 0.030], [0.0, 0.07, 0.5, 0.85, 1.0]])
EDGE_ZONE = OVER[0, -1]
EDGE_LIMIT = (600.0, 820.0)                 # N of one main wheel on an edge, tyre law 2 with the closed rib: in every climb (20,000 steps), and once. Until 22 Dec, 14 h UTC, it was 540
EDGE_BAR = 0.030                          # a fixed cylinder up to this radius is an edge (the rounded nosings of worlds.stairs)
FE_LOSS = 0.5                             # share of the energy an impact loses
# The law's own contacts: MuJoCo's soft constraint with a small impedance d is a true spring, f = d / (1 - d) K d / dmax^2 x / A (A: inverse
# mass of the wheel in the model); K is set for the force wanted. The damping is B per contact with four contacts of K and goes with the
# square root of the stiffness, so the share lost stays the same. IMPRATIO keeps friction stiff beside this soft normal direction.
LAW = dict(D0=0.0347, D1=0.0535, K=17600.0, B=50.0)
# What the wheel's geoms carry themselves, for programs that call mj_step: a fit of "best" on flat ground for four contact points, within 5 %.
TYRE = dict(D0=0.04006, D1=0.12, W=0.012, MID=0.1625, POW=5.285, K=60266.0, B=80.0)
SOLIMP = f'{TYRE["D0"]} {TYRE["D1"]} {TYRE["W"]} {TYRE["MID"]} {TYRE["POW"]}'
IMPRATIO = 100


def tread_name():
    """The tyre and the masses a result belongs to, for example "tyre law 2.4 best, masses cad 22 Dec 35.23"."""
    return f"tyre law {TREAD_LAW} {TREAD}, masses {MASSES}"


def set_tread(name):
    """Chooses the law of the tread: "low", "best" or "high"."""
    global TREAD, FLAT_X, FLAT_F, EDGE_X, EDGE_F
    TREAD = name
    (FLAT_X, FLAT_F), (EDGE_X, EDGE_F) = [(a[:, 0] * 1e-3, a[:, 1].copy()) for a in (np.array(t, float) for t in TREADS[name])]


set_tread(os.environ.get("TREAD", "best"))

# A hard landing on the wheel's shoulder (leaning more than about 15 deg): the thin side pads take it, not the tread. Above 2 kN the load then goes
# on with the pads (2,920 N/mm^2 x d^2, linear from 2.5 mm), the shell with its straps (1,480 N/mm) and snout and frame (8,000 to 12,000 N/mm)
# in series, says the wheel calculation of 22 Dec. Below 2 kN nothing differs from the upright wheel.
SHOULDER = dict(F0=2000.0, PAD=2920.0, D=2.5, SHELL=1480.0, FRAME=10000.0, LEAN=(12.0, 18.0))


# Beyond this |y| (mm) the outside of a wheel is no tyre but side cap, ring and shell: a geom of its own (capL, capR) with the stiffness that
# the wheel calculation gives the shell, all contact points with one thing together. It touches from 24 deg of lean on. The impedance is
# constant and small, so it is a true spring; it loses the same share of an impact's energy as the tyre (assumed, like its friction).
HARD_Y = 128.0
CAP = dict(K=SHOULDER["SHELL"] * 1e3, D=0.05, M=25.0)                         # N/m, impedance, kg behind an impact for which the damping is right
CAP["B"] = 2 * -math.log(1 - FE_LOSS) / math.hypot(2 * math.pi, math.log(1 - FE_LOSS)) * math.sqrt(CAP["K"] * CAP["M"])


def cap_sink(load):
    """How far a hard part of a wheel gives way under a load (m)."""
    return max(load, 0.0) / CAP["K"]


def shoulder_load(x):
    """Load of one main wheel (N) that lands leaning, compressed by x (m), on the points X, F of a table."""
    s, F = SHOULDER, np.linspace(SHOULDER["F0"], 40000.0, 400)
    pad = lambda f: math.sqrt(f / s["PAD"]) if f < s["PAD"] * s["D"] ** 2 else s["D"] + (f / s["PAD"] - s["D"] ** 2) / (2 * s["D"])
    way = np.array([pad(f) + f / s["SHELL"] + f / s["FRAME"] for f in F]) * 1e-3
    return np.interp(x, tyre_sink(s["F0"]) + way - way[0], F)


def _load(x, X, F):
    return float(np.interp(x, X, F) + (F[-1] - F[-2]) / (X[-1] - X[-2]) * max(x - X[-1], 0.0))


def tyre_load(x):
    """Load of one main wheel on flat ground (N) that compresses it by x (m)."""
    return _load(x, FLAT_X, FLAT_F)


def tyre_sink(load):
    """Real compression of one main wheel on flat ground (m) under a normal load (N)."""
    return _load(max(load, 0.0), FLAT_F, FLAT_X)


def edge_load(x):
    """Load of one main wheel standing on an edge (N) that compresses it by x (m)."""
    return _load(x, EDGE_X, EDGE_F)


def edge_sink(load, over=0.0):
    """Compression of one main wheel on an edge (m) under a normal load (N); over: 0 on the edge ... 1 on the flat ground behind it."""
    if over <= 0:
        return _load(max(load, 0.0), EDGE_F, EDGE_X)
    x = np.linspace(0.0, 0.02, 401)
    return float(np.interp(load, [(1 - over) * edge_load(u) + over * tyre_load(u) for u in x], x))


@njit(cache=True)
def _press(i, w, x, xm, part, t, u, pos, solref, solreff, solimp, axle, A, X, F, FX, FF, LY, my, K, B, D0, D1):
    """Contact i of wheel w, pressed in by x, carries the share `part` of the load at the wheel's compression xm; t: 0 on an edge ... 1 on
    flat ground."""
    d, e = D0 + (D1 - D0) * min(x / 0.012, 1.0), D0 + (D1 - D0) * min(xm / 0.012, 1.0)
    unit, um = d * d / (1 - d) * x / (D1 * D1), e * e / (1 - e) * xm / (D1 * D1)       # force of a contact with stiffness 1
    fe = np.interp(xm, X, F) + (F[-1] - F[-2]) / (X[-1] - X[-2]) * max(xm - X[-1], 0.0)
    ff = np.interp(xm, FX, FF) + (FF[-1] - FF[-2]) / (FX[-1] - FX[-2]) * max(xm - FX[-1], 0.0)
    f = (1 - t) * fe + t * ff
    solref[i, 0], solref[i, 1] = -A[w] * part * f / unit, -A[w] * part * 4 * B * math.sqrt(f / (4 * K * um))
    solreff[i, 0], solreff[i, 1] = 0.0, -A[w] * B * 4 * part
    solimp[i, 0], solimp[i, 1], solimp[i, 2], solimp[i, 3], solimp[i, 4] = D0, D1, 0.012, 0.5, 1.0
    out = ((1 - t) * np.interp(xm, LY[0], LY[2]) + t * np.interp(xm, LY[0], LY[1]) - my) * (1.0 if u >= 0 else -1.0)
    for k in range(3):
        pos[i, k] += out * axle[w, k]


@njit(cache=True)
def tread_law(nc, geom, dist, pos, solref, solreff, solimp, exclude, kind, wheel, centre, axle, A, gtype, gsize, gpos, gmat, gbody, X, F, OV, bar, K, B, D0, D1, FX, FS, LY, my, frame, sl):
    """Gives the contacts of the two main wheels the law of the tread, between MuJoCo's collision and its constraints. All contacts of a wheel
    on one edge, or in one direction on flat ground, share the load at the deepest one's compression. An edge is a corner of a fixed box or a thin fixed cylinder (a rounded nosing: the cylinder and the boxes it lies in are
    one edge). What counts is where the wheel's centre stands, in the plane of the tread that touches: before the face of the box, the wheel
    stands on the edge; from a little before it to 30 mm behind it the law changes over to the one of flat ground (table OV; kind 1 + how
    far, 0..1, 1.5 where the edge begins); everything else is flat ground (kind 0). Contacts that only repeat another one are dropped.
    Returns how many contacts were changed."""
    ii, oo, kk, gg, ax, ss, uu, dd = np.zeros(64, np.int64), np.zeros(64, np.int64), np.zeros(64, np.int64), np.zeros(64, np.int64), np.zeros(64, np.int64), np.zeros(64), np.zeros(64), np.zeros((64, 3))
    changed, zone = 0, OV[0, -1]                          # FS: load on flat ground, upright and on the shoulder; sl: sine of the lean between which it changes
    FF = FS[0]
    for w in range(2):
        n = 0
        for i in range(nc):
            kind[i] = 0.0 if w == 0 else kind[i]
            a, b = geom[i, 0], geom[i, 1]
            o = b if a == wheel[w] else a if b == wheel[w] else -1
            if o < 0 or dist[i] >= 0 or n >= 64:
                continue
            ii[n], oo[n], kk[n], gg[n], ax[n], ss[n] = i, o, 0, o, -1, 0.0
            u, r = 0.0, 0.0
            for j in range(3):
                u += (pos[i, j] - centre[w, j]) * axle[w, j]
            for j in range(3):
                dd[n, j] = pos[i, j] - centre[w, j] - u * axle[w, j]
                r += dd[n, j] ** 2
            uu[n] = u
            for j in range(3):                           # the direction in which the wheel touches, seen from its axle
                dd[n, j] /= max(math.sqrt(r), 1e-9)
            if gbody[o] != 0 or (gtype[o] != 6 and gtype[o] != 5):
                pass                                     # moving things, planes, meshes: no edges
            elif gtype[o] == 5:
                kk[n] = 1 if gsize[o, 0] <= bar else 0
                s = 1e9                                  # how far the axle still is before the faces that begin at the bar
                for k in range(2):
                    q = 0.0
                    for j in range(3):
                        q += gmat[o, 3 * j + k] * (centre[w, j] + u * axle[w, j] - gpos[o, j])
                    s = min(s, abs(q))
                ss[n] = -s
            else:
                out, s, e = 0, 1e9, 1e9
                for k in range(3):                       # centre of the circle that touches, in the box's frame
                    q = 0.0
                    for j in range(3):
                        q += gmat[o, 3 * j + k] * (centre[w, j] + u * axle[w, j] - gpos[o, j])
                    m = gsize[o, k] - abs(q)
                    if m < 0:
                        out, ax[n], e = out + 1, k, min(e, -m)
                    else:
                        s = min(s, m)
                kk[n] = 1 if out > 1 else 2 if out == 1 and s < zone else 0
                ss[n] = -e if out > 1 else s
            n += 1
        for a in range(n):                               # which boxes belong to which bar
            if gtype[oo[a]] == 6:
                o, near = oo[a], False
                for b in range(n):
                    c = oo[b]
                    if gtype[c] == 5 and kk[b] == 1:
                        inside, skin = True, 0.0
                        for k in range(3):
                            q = 0.0
                            for j in range(3):
                                q += gmat[o, 3 * j + k] * (gpos[c, j] - gpos[o, j])
                            inside = inside and abs(q) < gsize[o, k] + 1e-3
                            if k == ax[a]:
                                skin = gsize[o, k] - abs(q)
                        if inside:
                            if kk[a] != 1 and abs(skin - gsize[c, 0]) > 1e-3:      # a face inside the nosing, not its surface
                                gg[a], kk[a], ss[a], near = c, 1, ss[b], True
                            elif kk[a]:
                                gg[a], near = c, True
                            else:                        # the wheel stands on the face well behind this nosing
                                gg[a] = -2 - c
                            break
                if kk[a] == 2 and not near:              # the ground goes on beyond the edge (foot of a ramp, a joint): no edge
                    for i in range(nc):
                        c = geom[i, 1] if geom[i, 0] == wheel[w] else geom[i, 0] if geom[i, 1] == wheel[w] else -1
                        if c < 0 or c == o or gtype[c] == 5 or gbody[c] != 0 or dist[i] >= 0:
                            continue
                        over = False
                        for k in range(3):
                            q = 0.0
                            for j in range(3):
                                q += gmat[o, 3 * j + k] * (pos[i, j] - gpos[o, j])
                            over = over or abs(q) > gsize[o, k] + 2e-3
                        if over:
                            kk[a] = 0
        for a in range(n):
            if gg[a] < -1:
                for b in range(n):
                    if gg[b] == -2 - gg[a] and kk[b] == 1:
                        kk[b], exclude[ii[b]], kind[ii[b]] = 0, 1, -1.0
                        changed += 1
        for a in range(n):                               # edge by edge
            if kk[a] == 0 or gg[a] < 0:
                continue
            g, face, xm, tot, s = gg[a], False, 0.0, 0.0, 0.0
            for b in range(n):
                face = face or (gg[b] == g and kk[b] == 2)
            for b in range(n):
                if gg[b] == g and kk[b] == (2 if face else 1):
                    xm = max(xm, -dist[ii[b]])
            for b in range(n):
                if gg[b] == g and kk[b] == (2 if face else 1):
                    tot += max(-dist[ii[b]] - 0.8 * xm, 0.0)
            for b in range(n):
                if gg[b] != g or kk[b] == 0:
                    continue
                i, x = ii[b], -dist[ii[b]]
                gg[b] = -1 if b != a else g
                part = max(x - 0.8 * xm, 0.0) / tot
                changed += 1
                if kk[b] != (2 if face else 1) or part <= 0.0:
                    exclude[i] = 1
                    kind[i] = -1.0
                    continue
                t = np.interp(ss[b], OV[0], OV[1])
                _press(i, w, x, xm, part, t, uu[b], pos, solref, solreff, solimp, axle, A, X, F, FX, FF, LY, my, K, B, D0, D1)
                kind[i] = 1.0 + t
            gg[a] = -1
        for a in range(n):                               # flat ground, one direction after the other (the floor, a riser)
            if kk[a] != 0 or kind[ii[a]] != 0:
                continue
            xm, tot = 0.0, 0.0
            y = 0.0
            for j in range(3):
                y += frame[ii[a], j] * axle[w, j]
            y = min(max((abs(y) - sl[0]) / (sl[1] - sl[0]), 0.0), 1.0)
            FL = (1 - y) * FS[0] + y * FS[1]
            for q in range(2):
                for b in range(n):
                    if kk[b] == 0 and kind[ii[b]] == 0 and dd[a, 0] * dd[b, 0] + dd[a, 1] * dd[b, 1] + dd[a, 2] * dd[b, 2] > 0.98:
                        if q == 0:
                            xm = max(xm, -dist[ii[b]])
                        else:
                            tot += max(-dist[ii[b]] - 0.8 * xm, 0.0)
            for b in range(n):
                i, x = ii[b], -dist[ii[b]]
                if b == a or not (kk[b] == 0 and kind[i] == 0 and dd[a, 0] * dd[b, 0] + dd[a, 1] * dd[b, 1] + dd[a, 2] * dd[b, 2] > 0.98):
                    continue
                kk[b], part = 3, max(x - 0.8 * xm, 0.0) / tot
                changed += 1
                if part <= 0.0:
                    exclude[i], kind[i] = 1, -1.0
                else:
                    _press(i, w, x, xm, part, 1.0, uu[b], pos, solref, solreff, solimp, axle, A, X, F, FX, FL, LY, my, K, B, D0, D1)
            i, x, kk[a] = ii[a], -dist[ii[a]], 3
            part = max(x - 0.8 * xm, 0.0) / tot
            changed += 1
            if part <= 0.0:
                exclude[i], kind[i] = 1, -1.0
            else:
                _press(i, w, x, xm, part, 1.0, uu[a], pos, solref, solreff, solimp, axle, A, X, F, FX, FL, LY, my, K, B, D0, D1)
    return changed


@njit(cache=True)
def cap_law(nc, geom, dist, solref, solreff, exclude, kind, cap, wheel, A, K, B, D, BF, D0, D1):
    """The contacts of a wheel's hard part with one thing are one spring K with the damping B, pressed in as far as the deepest one. Where
    the tyre beside it touches the same thing (24 deg of lean), it carries only what it could beyond that: both rest on the same shell.
    After tread_law."""
    for w in range(2):
        for a in range(nc):
            o = geom[a, 1] if geom[a, 0] == cap[w] else geom[a, 0] if geom[a, 1] == cap[w] else -1
            if o < 0 or dist[a] >= 0:
                continue
            tot, xm, F, first = 0.0, 0.0, 0.0, True
            for b in range(nc):
                if dist[b] < 0 and (geom[b, 0] == cap[w] and geom[b, 1] == o or geom[b, 1] == cap[w] and geom[b, 0] == o):
                    tot, xm, first = tot - dist[b], max(xm, -dist[b]), first and b >= a
                elif dist[b] < 0 and kind[b] >= 0 and (geom[b, 0] == wheel[w] and geom[b, 1] == o or geom[b, 1] == wheel[w] and geom[b, 0] == o):
                    d = D0 + (D1 - D0) * min(-dist[b] / 0.012, 1.0)
                    F -= solref[b, 0] / A[w] * d * d / (1 - d) * -dist[b] / (D1 * D1)
            if first and F > 0:
                for b in range(nc):
                    if dist[b] < 0 and kind[b] >= 0 and (geom[b, 0] == wheel[w] and geom[b, 1] == o or geom[b, 1] == wheel[w] and geom[b, 0] == o):
                        left = max(1 - K * xm / F, 0.0)
                        solref[b, 0], solref[b, 1], solreff[b, 1] = left * solref[b, 0], left * solref[b, 1], left * solreff[b, 1]
                        if left < 1e-3:
                            exclude[b], kind[b] = 1, -1.0
            k = A[w] * (1 - D) * xm / tot
            solref[a, 0], solref[a, 1] = -k * K, -k * B
            solreff[a, 0], solreff[a, 1] = 0.0, -A[w] * BF * 4 * -dist[a] / tot


class Tread:
    """Steps a model with the tread's law: Tread(model, data).step() instead of mujoco.mj_step(). `kind` of every contact after a
    step: 1 a main wheel on an edge, 1 to 2 changing over behind it, 0 flat ground and anything else, -1 dropped."""

    def __init__(self, m, d, wheels=("wheelL", "wheelR")):
        self.m, self.d = m, d
        self.g = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in wheels] * 2)[:2]
        self.cap = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "cap" + n[5:]) if n[5:] else -1 for n in wheels] * 2)[:2]
        self.b = m.geom_bodyid[self.g]
        self.kind, self.name = np.zeros(4000), None
        self.euler = m.opt.integrator == mujoco.mjtIntegrator.mjINT_EULER

    def law(self):
        m, d, n = self.m, self.d, self.d.ncon
        c, g = d.contact, m.geom_solref[self.g]
        if self.name != TREAD:                                 # both tables on the same points
            self.name, x = TREAD, np.unique(np.concatenate([FLAT_X, [tyre_sink(SHOULDER["F0"])], np.linspace(FLAT_X[-1], 0.05, 80)]))
            up = np.array([tyre_load(u) for u in x])
            self.flat = x, np.stack([up, np.where(up <= SHOULDER["F0"] + 1e-6, up, shoulder_load(x))])
        A = -g[:, 0] / TYRE["K"]
        k = tread_law(n, c.geom, c.dist, c.pos, c.solref, c.solreffriction, c.solimp, c.exclude, self.kind, self.g, d.xpos[self.b], d.xmat[self.b][:, 1::3].copy(),
                         A, m.geom_type, m.geom_size, d.geom_xpos, d.geom_xmat, m.geom_bodyid, EDGE_X, EDGE_F, OVER, EDGE_BAR,
                         LAW["K"], LAW["B"], LAW["D0"], LAW["D1"], *self.flat, LOAD_Y, MESH_Y, c.frame, np.sin(np.radians(SHOULDER["LEAN"])))
        if self.cap[0] >= 0:
            cap_law(n, c.geom, c.dist, c.solref, c.solreffriction, c.exclude, self.kind, self.cap, self.g, A, CAP["K"], CAP["B"], CAP["D"], LAW["B"], LAW["D0"], LAW["D1"])
        return k

    def step(self, n=1):
        m, d = self.m, self.d
        for _ in range(n):
            mujoco.mj_checkPos(m, d)              # mj_step with one more line after its collision
            mujoco.mj_checkVel(m, d)
            mujoco.mj_fwdKinematics(m, d)
            mujoco.mj_makeM(m, d)
            mujoco.mj_factorM(m, d)
            mujoco.mj_collision(m, d)
            if d.ncon:
                self.law()
            mujoco.mj_makeConstraint(m, d)
            mujoco.mj_island(m, d)
            mujoco.mj_projectConstraint(m, d)
            mujoco.mj_transmission(m, d)
            mujoco.mj_sensorPos(m, d)
            mujoco.mj_forwardSkip(m, d, mujoco.mjtStage.mjSTAGE_POS, 0)
            mujoco.mj_checkAcc(m, d)
            (mujoco.mj_Euler if self.euler else mujoco.mj_implicit)(m, d)


def tip_sink(load, v=0.0, m=0.0):
    """Compression of a tip's wheel on flat ground (m; Hertz, polyurethane 86 A, tread radius 12 mm); 1.3 times as much on an edge.
    v, m: for a landing, the speed it came down with (m/s) and the mass behind it (kg)."""
    a, b = 1.7e-3 * (max(load, 0.0) / 383.0) ** (2 / 3), 0.92e-3 * (m / 0.45) ** 0.4 * (v / 0.5) ** 0.8
    return (a ** 2.5 + b ** 2.5) ** 0.4


def load_masses(path=None):
    """The fixed table, or another one of the same form from a file."""
    return json.load(open(path)) if path else MASS


def _inertial(m, com, I):
    """full inertia (ixx iyy izz ixy ixz iyz) or diagonal"""
    I = np.array(I, float)
    if I.shape == (3,):
        return f'<inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m:.4f}" diaginertia="{I[0]:.6f} {I[1]:.6f} {I[2]:.6f}"/>'
    return (f'<inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m:.4f}" fullinertia="{I[0, 0]:.6f} {I[1, 1]:.6f} '
            f'{I[2, 2]:.6f} {I[0, 1]:.6f} {I[0, 2]:.6f} {I[1, 2]:.6f}"/>')


def wheel_mesh_vertices(side, n=128, hard=False):
    """Vertices of the wheel's convex outside about the wheel body frame (origin on the axle, y = 0): the tyre up to HARD_Y, or
    (hard) cap, ring and shell beyond it."""
    v, cut = [], (math.sqrt(S.R_SPHERE ** 2 - HARD_Y ** 2), HARD_Y)
    for r, y in [cut] + [q for q in S.wheel_profile() if (q[1] > HARD_Y) == hard]:       # fine rings: with 6, the dome's flats held the robot at 41, 50, 59 deg
        if r < 1:
            v.append((0.0, side * y, 0.0))
            continue
        for k in range(n):
            a = 2 * math.pi * k / n
            v.append((r * math.cos(a), side * y, r * math.sin(a)))
    return " ".join(f"{c * MM:.5f}" for p in v for c in p)


def body_mesh_vertices():
    """Outline of the stationary body between the wheels: round from 36 deg below the horizontal upwards, open and flat below."""
    r = (S.BELT_R - 1) * MM
    p = [(r * math.cos(a), r * math.sin(a)) for a in np.radians(np.arange(-36, 217, 6))] + [(x, S.BELLY_Z * MM) for x in (0.183, -0.183)]
    return " ".join(f"{x:.5f} {y:.4f} {z:.5f}" for x, z in p for y in (-0.062, 0.062))


FRONT = "skate"
# LiDAR and rods on the mast: up (S.MAST_TRAVEL) while the robot stands, drives and climbs, down as a ball, unfolding and getting up. kg that
# move, m/s of its servo (cad/calc_body.py), the outside while it is up.
MAST = dict(M=0.5, V=0.049, UP=S.MAST_TRAVEL * MM, GEOM='<geom name="mast" type="capsule" fromto="0 0 0.24 0 0 0.375" size="0.033" group="3" friction="0.3" rgba=".2 .2 .2 1"/>')


def arm_shapes():
    """What of one arm can meet the other one while they pass, in convex pieces by the CAD (arm_shapes.json, made by bench/tools/clearance.py): meshes, geoms of
    an arm, contact pairs. They touch the other arm and the mast (its head stands in both arms' way between 0.36 and 0.9 rad as soon as it is 20 mm up),
    nothing else: with the ground it is the simpler arm and the tips' wheels that count. No other pair of moving groups can meet at any angle its joints allow
    (clearance.py: arms and tips to the frame at least 1 mm, to the wheels 9; the wheels to the frame, the mast to the frame 1; the drawers and the rear bay open only
    while it stands). What touches there are joints, stops, detents and the mast's rack on its pinion."""
    q = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_shapes.json")))
    hull, tip = ("hub", "tube", "strip", "boss"), (S.ARM_L * MM * math.cos(math.radians(S.STOW_DEG)), S.ARM_L * MM * math.sin(math.radians(S.STOW_DEG)))
    f, r = q["round"], q["round_R"]                             # (y from, y to, radius) of the wheels on each side and of what lies between them
    rounds = dict(F=dict(wheel0=f["skate_tread_F0"], wheel1=f["skate_tread_F1"], axle=[f["skate_boss_F1"][0], f["tip_shaft_F"][1], f["tip_shaft_F"][2]]),
                  R=dict(wheel0=r["omni_rollers_R0"], wheel1=r["omni_rollers_R1"], axle=[r["omni_boss_R0"][0], r["omni_boss_R1"][1], r["omni_boss_R0"][2]]))
    mesh = "".join(f'<mesh name="arm_{n}" vertex="{" ".join(f"{c:.5f}" for v in q[n] for c in v)}"/>' for n in hull)
    look = 'contype="0" conaffinity="0" group="4" rgba="0.95 0.45 0.1 1"'

    def geoms(k, y):
        """arm k (F, R), its body y (m) beside the robot's middle"""
        s = 1 if k == "F" else -1
        return "".join(f'<geom name="pass{k}_{n}" type="mesh" mesh="arm_{n}" pos="0 {-y:.5f} 0" euler="0 0 {0 if s > 0 else math.pi}" {look}/>' for n in hull) + "".join(
            f'<geom name="pass{k}_{n}" type="cylinder" zaxis="0 1 0" pos="{s * tip[0]:.5f} {(a + b) / 2 - y:.5f} {tip[1]:.5f}" size="{c:.4f} {(b - a) / 2:.5f}" {look}/>' for n, (a, b, c) in rounds[k].items())
    names = [*hull, "wheel0", "wheel1", "axle"]
    return mesh, geoms, "".join(f'<pair geom1="passF_{a}" geom2="passR_{b}" condim="3" friction="0.3 0.3 0.005 0.0001 0.0001"/>' for a in names for b in names) + "".join(
        f'<pair geom1="mast" geom2="pass{k}_{a}" condim="3" friction="0.3 0.3 0.005 0.0001 0.0001"/>' for k in "FR" for a in names)


def build_xml(world="", assets="", mu=0.9, masses=None, payload=0.0, gravity=(0, 0, -9.81), timestep=0.002, visual="",
              pos=(0, 0, 0.297), floor=True, com_shift=(0, 0, 0), scale=1.0, front=None):
    """front: "skate" (two skate wheels) or "omni" (two omni-wheels on the same one-way clutches), default FRONT. payload: kg on top, or a list of
    (kg, (x, y, z)) in the body; com_shift: error of the body's centre of mass (m); scale: factor on every mass and inertia."""
    M = masses or load_masses()

    def _inertial(m, com, I, f=globals()["_inertial"]):
        return f(m * scale, com, np.array(I, float) * scale)
    px, pz, L, tr = S.PIVOT_X * MM, S.PIVOT_Z * MM, S.ARM_L * MM, S.TIP_R * MM
    ya = (S.ARM_Y[0] + S.ARM_Y[1]) / 2 * MM
    st = math.radians(S.STOW_DEG)
    pass_mesh, passing, pass_pairs = arm_shapes()
    g = lambda k: _inertial(M[k]["mass"], np.add(M[k]["com"], com_shift if k == "base" else 0.0), M[k]["I"])
    base_in, wl_in, wr_in, aF, aR, tip_in = g("base"), g("wheelL"), g("wheelR"), g("armF"), g("armR"), g("tip")
    tx, tz = L * math.cos(st), L * math.sin(st)
    lo, hi = 0.0, math.radians(S.STOW_DEG - S.MIN_DEG)
    a = math.sqrt(2 * S.R * MM * tyre_sink(155.0))                                # half length of the contact; what the rubber keeps of
    roll = 2 * FE_LOSS / (3 * math.pi) * a / (S.R * MM) * S.R * MM                # its deformation energy is the rolling resistance
    tyre = f'friction="{mu} 0.012 {roll:.5f}" condim="6" solref="{-TYRE["K"] * 0.046:.6g} {-TYRE["B"] * 0.046:.6g}" solimp="{SOLIMP}" priority="1"'
    capf = f'friction="{mu} 0.012 {roll * math.sqrt(cap_sink(155.0) / tyre_sink(155.0)):.5f}" condim="6" solref="{-CAP["K"] * 0.046 / 2:.6g} {-CAP["B"] * 0.046 / 2:.6g}" solimp="{CAP["D"]} {CAP["D"]} 0.001" priority="1"'
    tipf = f'friction="{min(mu, 0.85)} 0.005 0.0001" condim="4" solref="0.006 1" priority="1"'
    pay = "".join(f'<geom type="box" pos="{x} {y} {z}" size="0.05 0.05 0.03" mass="{k}" contype="0" conaffinity="0" rgba="0.3 0.3 0.35 1"/>'
                  for k, (x, y, z) in (payload if isinstance(payload, (list, tuple)) else [(payload, (0, 0, 0.24))] if payload > 0 else []))
    pay = pay and f'<body name="payload">{pay}</body>'
    fl = f'<geom name="floor" type="plane" size="60 60 0.1" friction="{mu} 0.012 0.0006" condim="6" material="ground"/>' if floor else ""

    def arm(name, s, inert):
        # body frame at the pivot, stowed pose = zero; positive joint angle deploys (front: over the top to the front)
        y = s * ya
        # front: skate wheels (grip; one-way clutches). rear: omni-wheels, free along and across: two balls on their own
        # ball joints carry the same load without resisting any direction
        if s > 0 and (front or FRONT) == "skate":
            tip_joint = f'<joint name="tip{name}" type="hinge" axis="0 1 0" damping="0.0005" frictionloss="0.01"/>'
            shape, size = "ellipsoid", f"{tr:.4f} 0.0120 {tr:.4f}"
        else:
            half = f'<inertial pos="0 0 0" mass="{M["tipR" if s < 0 else "tip"]["mass"] * scale / 2:.4f}" diaginertia="1e-4 1e-4 1e-4"/>'
            return f"""
      <body name="arm{name}" pos="{s * px:.5f} {y:.5f} {pz:.5f}">
        {inert}
        <joint name="arm{name}" type="hinge" axis="0 {s} 0" range="{lo:.4f} {hi:.4f}" armature="0.030" damping="0.15" frictionloss="0.8"/>
        <geom name="arm{name}" type="capsule" fromto="0 0 0 {s * tx * 0.93:.5f} 0 {tz * 0.93:.5f}" size="0.014" rgba="0.95 0.45 0.1 1" friction="0.5"/>
        {passing(name, y)}
        <body name="tip{name}" pos="{s * tx:.5f} 0 {tz:.5f}">{half}<joint name="tip{name}" type="ball" damping="0.0008" frictionloss="0.006"/>
          <geom name="tip{name}" type="sphere" size="{tr:.4f}" rgba="0.2 0.2 0.24 1" {tipf}/></body>
        <body name="tip{name}i" pos="{s * tx:.5f} {s * (S.TIP_Y[1] - S.TIP_Y[0]) * MM:.4f} {tz:.5f}">{half}<joint name="tip{name}i" type="ball" damping="0.0008" frictionloss="0.006"/>
          <geom name="tip{name}i" type="sphere" size="{tr:.4f}" rgba="0.2 0.2 0.24 1" {tipf}/></body>
      </body>"""
        return f"""
      <body name="arm{name}" pos="{s * px:.5f} {y:.5f} {pz:.5f}">
        {inert}
        <joint name="arm{name}" type="hinge" axis="0 {s} 0" range="{lo:.4f} {hi:.4f}" armature="0.030" damping="0.15" frictionloss="0.8"/>
        <geom name="arm{name}" type="capsule" fromto="0 0 0 {s * tx * 0.93:.5f} 0 {tz * 0.93:.5f}" size="0.014" rgba="0.95 0.45 0.1 1" friction="0.5"/>
        {passing(name, y)}
        <body name="tip{name}" pos="{s * tx:.5f} 0 {tz:.5f}">
          {tip_in}
          {tip_joint}
          <geom name="tip{name}" type="{shape}" size="{size}" rgba="0.12 0.12 0.12 1" {tipf}/>
          <geom name="tip{name}i" type="{shape}" pos="0 {s * (S.TIP_Y[1] - S.TIP_Y[0]) * MM:.4f} 0" size="{size}" rgba="0.12 0.12 0.12 1" {tipf}/>
        </body>
      </body>"""
    more = "".join(f'<exclude body1="tipFi" body2="{b}"/>' for b in ("base", "wheelL", "wheelR", "armR", "tipF", "tipR", "tipRi")) if (front or FRONT) == "omni" else ""
    return f"""
<mujoco model="gyra_mk3">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="{IMPRATIO}" gravity="{gravity[0]:.5f} {gravity[1]:.5f} {gravity[2]:.5f}"/>
  <size memory="64M"/>
  <asset>
    <mesh name="wheelL" vertex="{wheel_mesh_vertices(1)}"/>
    <mesh name="wheelR" vertex="{wheel_mesh_vertices(-1)}"/>
    <mesh name="capL" vertex="{wheel_mesh_vertices(1, hard=True)}"/>
    <mesh name="capR" vertex="{wheel_mesh_vertices(-1, hard=True)}"/>
    <mesh name="body" vertex="{body_mesh_vertices()}"/>
    {pass_mesh}
    <texture name="grid" type="2d" builtin="checker" width="512" height="512" rgb1="0.36 0.38 0.40" rgb2="0.30 0.32 0.34"/>
    <material name="ground" texture="grid" texrepeat="60 60"/>
    {assets}
  </asset>
  <worldbody>
    <light pos="0 0 6" dir="0 0 -1" diffuse="0.7 0.7 0.7"/>
    {fl}
    {world}
    <body name="base" pos="{pos[0]} {pos[1]} {pos[2]}">
      <freejoint name="root"/>
      {base_in}
      <geom name="belly" type="mesh" mesh="body" rgba="0.75 0.77 0.8 1" friction="0.3"/>
      <geom name="core" type="cylinder" zaxis="0 1 0" size="0.18 0.034" rgba="0.6 0.62 0.66 1" friction="0.3"/>
      <site name="imu" pos="0 0 0"/>
      {pay}
      {visual if 'name="mast"' in visual else visual + MAST["GEOM"]}
      <body name="wheelL">
        {wl_in}
        <joint name="wheelL" type="hinge" axis="0 1 0" armature="0.030" damping="0.02" frictionloss="1.0"/>
        <geom name="wheelL" type="mesh" mesh="wheelL" rgba="0.13 0.13 0.14 1" {tyre}/>
        <geom name="capL" type="mesh" mesh="capL" rgba="0.13 0.13 0.14 1" {capf}/>
      </body>
      <body name="wheelR">
        {wr_in}
        <joint name="wheelR" type="hinge" axis="0 1 0" armature="0.030" damping="0.02" frictionloss="1.0"/>
        <geom name="wheelR" type="mesh" mesh="wheelR" rgba="0.13 0.13 0.14 1" {tyre}/>
        <geom name="capR" type="mesh" mesh="capR" rgba="0.13 0.13 0.14 1" {capf}/>
      </body>
      {arm("F", 1, aF)}
      {arm("R", -1, aR)}
    </body>
  </worldbody>
  <contact>
    <exclude body1="base" body2="wheelL"/><exclude body1="base" body2="wheelR"/>
    <exclude body1="base" body2="armF"/><exclude body1="base" body2="armR"/>
    <exclude body1="base" body2="tipF"/><exclude body1="base" body2="tipR"/>
    <exclude body1="armF" body2="wheelL"/><exclude body1="armF" body2="wheelR"/><exclude body1="armR" body2="wheelL"/><exclude body1="armR" body2="wheelR"/>
    <exclude body1="tipF" body2="wheelL"/><exclude body1="tipF" body2="wheelR"/><exclude body1="tipR" body2="wheelL"/><exclude body1="tipR" body2="wheelR"/>
    <exclude body1="armF" body2="armR"/><exclude body1="tipF" body2="tipR"/><exclude body1="armF" body2="tipR"/><exclude body1="armR" body2="tipF"/>
    <exclude body1="wheelL" body2="wheelR"/>
    <exclude body1="tipRi" body2="base"/><exclude body1="tipRi" body2="wheelL"/><exclude body1="tipRi" body2="wheelR"/><exclude body1="tipRi" body2="armF"/>
    <exclude body1="tipRi" body2="tipF"/><exclude body1="tipRi" body2="tipR"/>
    {more}
    {pass_pairs}
  </contact>
  <actuator>
    <motor name="wheelL" joint="wheelL" ctrlrange="-120 120"/>
    <motor name="wheelR" joint="wheelR" ctrlrange="-120 120"/>
    <motor name="armF" joint="armF" ctrlrange="-120 120"/>
    <motor name="armR" joint="armR" ctrlrange="-120 120"/>
  </actuator>
  <sensor><gyro name="gyro" site="imu"/><accelerometer name="acc" site="imu"/></sensor>
</mujoco>"""


BATTERY = {2: (0.065, 100.0), 1: (0.13, 55.0)}     # packs (13S3P) side by side: Ohm, A at most; 54 V full, 48 half, 40 empty (Robot.voc)


class Robot:
    """Simulation wrapper: applies the actuators' voltage / current limits and the tips' one-way clutches, and exposes
    the state the controller needs."""

    def __init__(self, xml, seed=0):
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.jq = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in
                   ("root", "wheelL", "wheelR", "armF", "armR", "tipF", "tipR")}
        self.jv = {n: m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in self.jq}
        self.bid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n) for n in ("base", "wheelL", "wheelR", "armF", "armR", "tipF", "tipR", "tipRi", "tipFi")}
        self.aid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in ("wheelL", "wheelR", "armF", "armR")}
        self.gid = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, n) for n in ("wheelL", "wheelR", "tipF", "tipR", "tipFi", "tipRi", "belly", "core", "armF", "armR", "capL", "capR", "mast")}
        for n in ("wheelL", "wheelR"):            # the tread's own stiffness, whatever the wheel weighs
            A = m.body_invweight0[self.bid[n], 0]
            m.geom_solref[self.gid[n]] = -TYRE["K"] * A, -TYRE["B"] * A
        self.omni = [j for j in (mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ("tipF", "tipFi")) if j >= 0 and m.jnt_type[j] == mujoco.mjtJoint.mjJNT_BALL]
        self.mass = float(sum(m.body_mass[b] for b in self.bid.values() if b >= 0)) + (
            float(m.body_mass[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "payload")]) if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "payload") >= 0 else 0.0)
        self.tau = np.zeros(4)
        self.energy = 0.0                         # electrical, J (copper loss + mechanical power, no regeneration credit)
        self.voc, self.rpack, self.amps, self.amps_max, self.vbus = S.VBUS, BATTERY[2], 0.0, 0.0, S.VBUS
        self.tread = Tread(m, self.d)             # the tyres' law on edges, see tread_law()
        self.load, self.sink = np.zeros((2, 2)), 0.0
        self.land = {}                            # for tip_sink()
        self.cap, self.cap_load, self.cap_max = np.zeros(2), np.zeros(2), np.zeros(2)
        self.passing = np.array([(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")[:4] == "pass" for g in range(m.ngeom)])
        self.part = np.full(m.ngeom, -1)          # for depth(): 0 tyres, 1 tips, 2 the body and its arms, 3 the wheels' hard parts, -1 the world
        self.carrier = np.full(m.ngeom, -1)       # for loads(): wheels, tips
        for n, g in self.gid.items():
            self.carrier[g] = {"wheelL": 0, "wheelR": 1, "capL": 0, "capR": 1, "tipF": 2, "tipFi": 2, "tipR": 3, "tipRi": 3}.get(n, -1)
            self.part[g] = 0 if n[:5] == "wheel" else 1 if n[:3] == "tip" else 3 if n[:3] == "cap" else 2

        b, g = self.bid["base"], self.gid["mast"]
        self.mast0 = float(m.body_ipos[b, 2]), float(m.geom_pos[g, 2]) - MAST["UP"], MAST["M"] / m.body_mass[b]
        self.mast_goal = 1.0                      # apply(tau, mast) sets it: 1 up, 0 down
        self.set_mast(MAST["UP"])

    def set_mast(self, x):
        """Puts the mast to x (m) above its lowest place, with its mass."""
        self.mast = x
        self.m.body_ipos[self.bid["base"], 2] = self.mast0[0] + self.mast0[2] * x
        self.m.geom_pos[self.gid["mast"], 2] = self.mast0[1] + x

    def q(self, n):
        return float(self.d.qpos[self.jq[n]])

    def qd(self, n):
        return float(self.d.qvel[self.jv[n]])

    def apply(self, tau, mast=None):
        """tau: wheelL, wheelR, armF, armR (N m at the output), limited to what the RS04 can give at its speed. mast: 1 up, 0 down."""
        self.mast_goal = self.mast_goal if mast is None else mast
        for k, n in enumerate(("wheelL", "wheelR", "armF", "armR")):
            w = self.qd(n)
            lim = S.torque_limit(w * 60 / (2 * math.pi), self.vbus) if tau[k] * w > 0 else S.RS04["T_peak"]
            self.tau[k] = float(np.clip(tau[k], -lim, lim))
        # the battery: what all four motors draw, limited, and the voltage it leaves
        w = np.array([self.qd(k) for k in ("wheelL", "wheelR", "armF", "armR")])
        cu, mech = 1.5 * S.RS04["R_line"] * (self.tau / S.RS04["kt"]) ** 2, self.tau * w
        out = mech > 0
        a, b, c = cu[out].sum(), mech[out].sum(), self.rpack[1] * self.vbus - cu[~out].sum()
        k = 1.0 if a + b <= c else (-b + math.sqrt(b * b + 4 * a * max(c, 0.0))) / (2 * a)
        self.tau[out] *= k
        self.amps = (a * k * k + b * k + cu[~out].sum()) / self.vbus
        self.amps_max = max(self.amps, self.amps_max)
        self.vbus = self.voc - self.rpack[0] * self.amps
        for k, n in enumerate(("wheelL", "wheelR", "armF", "armR")):
            self.d.ctrl[self.aid[n]] = self.tau[k]

    def step(self, n=1):
        m, d = self.m, self.d
        for _ in range(n):
            t = self.jv["tipF"]                   # CSK8 one-way bearings: free forward (+y rotation), locked backward
            m.dof_damping[t] = 3.0 if d.qvel[t] < 0 else 0.0005
            for j in self.omni:                   # the same with omni-wheels: turn each ball's own axes back to the arm's (a sphere
                a, t = m.jnt_qposadr[j], m.jnt_dofadr[j]                           # does not notice), y is then the wheel's axle
                w = np.zeros(3)
                mujoco.mju_rotVecQuat(w, d.qvel[t:t + 3], d.qpos[a:a + 4])
                d.qvel[t:t + 3], d.qpos[a:a + 4] = w, (1, 0, 0, 0)
                m.dof_damping[t:t + 3] = 0.0008, 3.0 if w[1] < 0 else 0.0008, 0.0008
            x = self.mast_goal * MAST["UP"]
            if x != self.mast:
                self.set_mast(self.mast + max(-MAST["V"] * m.opt.timestep, min(MAST["V"] * m.opt.timestep, x - self.mast)))
            self.tread.step()
            i = np.abs(self.tau) / S.RS04["kt"]                                    # phase current, A rms
            cu = 3.0 * i ** 2 * S.RS04["R_line"] / 2
            mech = np.maximum(self.tau * np.array([self.qd(k) for k in ("wheelL", "wheelR", "armF", "armR")]), 0.0)
            self.energy += float((cu + mech).sum()) * m.opt.timestep

    def state(self):
        d = self.d
        R = d.xmat[self.bid["base"]].reshape(3, 3)
        yaw = math.atan2(R[1, 0], R[0, 0])
        pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
        roll = math.atan2(R[2, 1], R[2, 2])
        v = d.qvel[0:3]
        w = d.qvel[3:6]                           # body frame
        f = np.array([math.cos(yaw), math.sin(yaw)])
        return dict(lean=math.asin(max(-1.0, min(1.0, -R[2, 1]))), swing=math.atan2(-R[2, 0], R[2, 2]),
                    pos=d.qpos[0:3].copy(), yaw=yaw, pitch=pitch, roll=roll, v=float(v[0] * f[0] + v[1] * f[1]),
                    vy=float(-v[0] * f[1] + v[1] * f[0]), vz=float(v[2]), w=float((R @ w)[2]), pitch_rate=float(w[1]), roll_rate=float(w[0]),
                    acc=float(np.linalg.norm(d.sensor("acc").data)), force=d.sensor("acc").data.copy(), R=R.copy(), wl=self.qd("wheelL"), wr=self.qd("wheelR"), qF=self.q("armF"), qR=self.q("armR"),
                    dF=self.qd("armF"), dR=self.qd("armR"), mast=self.mast, t=d.time)

    def contact_force(self, name):
        """Normal force on a geom (a wheel: with its hard part) from everything it touches (N, world z component of the contact force)."""
        g, f, F = (self.gid[name], self.gid.get(name + "i", self.gid.get(name.replace("wheel", "cap")))), np.zeros(6), 0.0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if c.geom1 in g or c.geom2 in g:
                mujoco.mj_contactForce(self.m, self.d, i, f)
                w = c.frame.reshape(3, 3).T @ f[:3]
                F += abs(w[2])
        return F

    def loads(self):
        """What the wheels carry now (N): larger of the two main wheels, front tip, rear tip (each both wheels together, in the arm's
        plane), and the larger side force of a tip."""
        F, f, d = np.zeros((4, 3)), np.zeros(6), self.d
        k = self.carrier[d.contact.geom].max(1) if d.ncon else ()
        for i in np.flatnonzero(np.asarray(k) >= 0):
            mujoco.mj_contactForce(self.m, d, i, f)
            F[k[i]] += d.contact.frame[i].reshape(3, 3).T @ f[:3] * (1.0 if self.carrier[d.contact.geom[i, 1]] >= 0 else -1.0)
        R = d.xmat[self.bid["base"]].reshape(3, 3)
        F = F @ R
        p = np.hypot(F[:, 0], F[:, 2])
        return float(max(p[0], p[1])), float(p[2]), float(p[3]), float(max(abs(F[2, 1]), abs(F[3, 1])))

    def tip_sink(self):
        """The tip wheel that is deepest beyond what its load compresses a real one (tip_sink above): (excess, overlap (m), force (N))
        of the same moment, then the largest excess if the first 50 ms after a touch-down are judged as a landing, the speed (m/s) of
        a touch-down in this step and the mass behind it (kg). Every new contact is a landing: after the shortest hop, and also of a
        wheel that comes against something else while it stands. Call it once per step."""
        W, f, v, d, land = {}, np.zeros(6), np.zeros(6), self.d, (0.0, 0.0)
        for i in np.flatnonzero(self.part[d.contact.geom].max(1) == 1) if d.ncon else ():
            c = d.contact[i]
            g, o = (c.geom1, c.geom2) if self.part[c.geom1] == 1 else (c.geom2, c.geom1)
            mujoco.mj_contactForce(self.m, d, i, f)
            n = np.abs(d.geom_xmat[o].reshape(3, 3).T @ c.frame[:3]).max()
            e = self.m.geom_type[o] == mujoco.mjtGeom.mjGEOM_BOX and n < 0.999                      # on an edge
            w = W.setdefault((g, o), [0.0, 0.0, 1.0])
            w[0], w[1], w[2] = max(w[0], -c.dist), w[1] + f[0], max(w[2], 1.3 if e else 1.0)
            t = self.land.setdefault((g, o), [-1.0, -1.0, 0.0, 0.0])                                      # last contact, touch-down, speed, mass
            if t[0] < d.time - 1.5 * self.m.opt.timestep:
                b, J, x = self.m.geom_bodyid[g], np.zeros((3, self.m.nv)), np.zeros((1, self.m.nv))
                mujoco.mj_jac(self.m, d, J, None, c.pos, b)
                Jn = c.frame[None, :3] @ J
                mujoco.mj_solveM(self.m, d, x, Jn)
                mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, b, v, 0)                # (before this contact's first force)
                t[1:] = d.time, abs(float(v[3:] @ c.frame[:3])), 1.0 / max(float((x @ Jn.T)[0, 0]), 1e-6)
                land = max(land, (t[2], t[3]))
            t[0] = d.time
        new = max((x - tip_sink(F, *(self.land[g][2:] if d.time - self.land[g][1] < 0.050 else ())) * e for g, (x, F, e) in W.items()), default=0.0)
        return *max(((x - tip_sink(F) * e, x, F) for x, F, e in W.values()), default=(0.0, 0.0, 0.0)), new, *land

    def depth(self):
        """Penetration into whatever is touched now (m): tyres, tips, body with the arms. A tyre really is compressed by its load
        (tyre_sink, on an edge edge_sink), so for the tyres only what goes beyond that counts; `sink` is the whole compression. The load is
        the largest of the last 30 ms, because rubber gives back more slowly than it takes. A wheel in a notch stands on a tread and on an
        edge at once: each is judged by its own load. `cap`: the same for the wheels' hard parts, (how far pressed in, how far beyond
        cap_sink of the load), and `cap_max` the largest so far."""
        out, d, sink, on = np.zeros(3), self.d, np.zeros((2, 2)), np.zeros(2)
        self.cap = np.zeros(2)
        load, f = np.zeros((2, 2)), np.zeros(6)
        gl = self.gid["wheelL"]
        if d.ncon:
            geom, dist, kind = d.contact.geom, d.contact.dist, self.tread.kind
            k = self.part[geom].max(1)
            for i in (1, 2):
                out[i] = max(0.0, -dist[k == i].min(initial=0.0))
            x, F = np.zeros(2), np.zeros(2)
            for i in np.flatnonzero(k == 3):
                mujoco.mj_contactForce(self.m, d, i, f)
                w = self.carrier[geom[i]].max()
                x[w], F[w] = max(x[w], -dist[i]), F[w] + f[0]
            self.cap_load = np.maximum(F, self.cap_load * (1 - self.m.opt.timestep / 0.030))
            self.cap = np.array([x.max(), max(0.0, (x - self.cap_load / CAP["K"]).max())])
            self.cap_max = np.maximum(self.cap_max, self.cap)
            for i in np.flatnonzero(k == 0):
                w, e = 0 if gl in geom[i] else 1, int(kind[i] >= 1)
                if kind[i] < 0:
                    continue
                mujoco.mj_contactForce(self.m, d, i, f)
                load[w, e] += f[0]
                sink[w, e] = max(sink[w, e], -dist[i])
                if e:
                    on[w] = kind[i] - 1
        self.load = np.maximum(load, self.load * (1 - self.m.opt.timestep / 0.030))
        self.sink = float(sink.max())
        out[0] = max(0.0, max(sink[w, 0] - tyre_sink(self.load[w, 0]) for w in (0, 1)),
                     max(sink[w, 1] - edge_sink(self.load[w, 1], on[w]) for w in (0, 1)))
        return out

    def edge_loads(self):
        """What the left and the right main wheel press on an edge now (N, normal force), 0 when a wheel stands on none. Limits: EDGE_LIMIT, in
        every climb, 820 N once. An edge: Tread.kind from 1 to 1.5, that is with the axle not yet behind the corner. Call it after step()."""
        out, f, d = np.zeros(2), np.zeros(6), self.d
        for i in np.flatnonzero((self.tread.kind[:d.ncon] >= 1) & (self.tread.kind[:d.ncon] < 1.5)):
            mujoco.mj_contactForce(self.m, d, i, f)
            out[0 if self.gid["wheelL"] in d.contact.geom[i] else 1] += f[0]
        return out

    def arms_meet(self):
        """How deep an arm is in the other one or in the mast now (m), 0 when they do not touch. A run in which they touch is a failed run."""
        c = self.d.contact
        k = self.passing[c.geom[:self.d.ncon]].any(1)
        return max(0.0, -float(c.dist[:self.d.ncon][k].min(initial=0.0)))

    def tip_gap(self):
        """Distance between the axles of the two tips in the arms' plane (m). Their wheels interleave across the robot, so what must
        never touch is one tip's axle and the other one's wheel: keep it above the wheel's radius plus the axle's."""
        a, b = self.d.xpos[self.bid["tipF"]], self.d.xpos[self.bid["tipR"]]
        R = self.d.xmat[self.bid["base"]].reshape(3, 3)
        e = R.T @ (a - b)
        return float(math.hypot(e[0], e[2]))


class Sensors:
    """What the robot's own electronics report, for control/estimator.py: encoders, IMU (gyro noise, a constant attitude
    bias) after a transport delay, and at a lower rate the pose from the LiDAR localisation, later still."""

    def __init__(self, robot, seed=0, att_bias_deg=0.3, gyro=0.01, acc=0.06, vel=0.02, delay=0.005, fix_hz=20.0, fix_pos=0.006,
                 fix_yaw_deg=0.2, fix_delay=0.05):
        self.r, self.rng = robot, np.random.default_rng(seed)
        self.sd = (gyro, acc, vel, fix_pos, math.radians(fix_yaw_deg))
        b = self.rng.normal(size=3) * [1, 1, 0.0]
        b *= math.radians(att_bias_deg) / max(np.linalg.norm(b), 1e-9)
        self.B = np.eye(3) + np.array([[0, -b[2], b[1]], [b[2], 0, -b[0]], [-b[1], b[0], 0]])
        self.delay, self.fix_delay, self.fix_dt = delay, fix_delay, 1.0 / fix_hz
        self.q, self.fixes, self.t_fix = [], [], -1.0

    def read(self):
        """Newest sample that has arrived: gyro and acc (body frame), R (attitude), wl wr qF qR dF dR, t; "fix": None or
        (time it was taken, position, yaw)."""
        r, n, (sg, sa, sv, sp, sy) = self.r, self.rng.normal, self.sd
        d, t = r.d, r.d.time
        R = d.xmat[r.bid["base"]].reshape(3, 3)
        S_ = dict(t=t, gyro=d.sensor("gyro").data + n(0, sg, 3), acc=d.sensor("acc").data + n(0, sa, 3), R=R @ self.B, fix=None)
        for k, j in (("wl", "wheelL"), ("wr", "wheelR"), ("dF", "armF"), ("dR", "armR")):
            S_[k] = r.qd(j) + n(0, sv)
        S_["qF"], S_["qR"], S_["mast"] = r.q("armF"), r.q("armR"), r.mast
        self.q.append(S_)
        if t - self.t_fix >= self.fix_dt - 1e-9:
            self.t_fix = t
            self.fixes.append((t, d.qpos[0:3] + n(0, sp, 3), math.atan2(R[1, 0], R[0, 0]) + n(0, sy)))
        while len(self.q) > 1 and self.q[1]["t"] <= t - self.delay + 1e-9:
            self.q.pop(0)
        out = dict(self.q[0])
        if self.fixes and self.fixes[0][0] <= t - self.fix_delay:
            out["fix"] = self.fixes.pop(0)
        return out


def one_wheel(kg, z, turn=0.0, lean=0.0):
    """One wheel alone on a vertical guide, loaded with a mass: the test bench of the tread. turn: the wheel's angle, lean (degrees)."""
    m = mujoco.MjModel.from_xml_string(f'''<mujoco><option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="{IMPRATIO}"/>
      <asset><mesh name="wheel" vertex="{wheel_mesh_vertices(1)}"/></asset><worldbody><geom type="plane" size="2 2 0.1"/>
      <body pos="0 0 {S.R_FREE * MM + z:.5f}"><joint type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="{kg}" diaginertia="0.1 0.1 0.1"/>
      <geom name="wheel" type="mesh" mesh="wheel" condim="6" euler="{lean} {turn} 0" solimp="{SOLIMP}" priority="1"/></body></worldbody></mujoco>''')
    m.geom_solref[1] = -TYRE["K"] / kg, -TYRE["B"] / kg
    return m, mujoco.MjData(m)


def wheel_on_edge(load, deg, nose=0.009, behind=None, yaw=0.0, step=0.0005):
    """One wheel pressed without friction on the edge of a step 0.13 m high, on a guide `deg` from the vertical (behind: metres behind
    the edge instead, pressed vertically). Returns the model and its data; qpos[0] = -compression."""
    from worlds import Terrain
    kg, a, r = load / 9.81, math.radians(deg if behind is None else 0.0), S.R_FREE * MM
    x, z = -(r + nose) * math.sin(a), 0.13 - nose + (r + nose) * math.cos(a)
    m = mujoco.MjModel.from_xml_string(f'''<mujoco><option timestep="{step}" integrator="implicitfast" cone="elliptic" impratio="{IMPRATIO}" gravity="{9.81 * math.sin(a)} 0 {-9.81 * math.cos(a)}"/>
      <asset><mesh name="wheel" vertex="{wheel_mesh_vertices(1)}"/></asset><worldbody>{Terrain().box(1.0 - nose, 0, 1.0, 1.0, 0.13, 0.0, nose=nose).out()[0]}
      <body name="wheelL" pos="{x + (behind or 0.0):.6f} 0 {z:.6f}" euler="0 0 {yaw}"><joint type="slide" axis="{-math.sin(a):.8f} 0 {math.cos(a):.8f}" damping="1"/><inertial pos="0 0 0" mass="{kg}" diaginertia="0.1 0.1 0.1"/>
      <geom name="wheelL" type="mesh" mesh="wheel" condim="1" friction="0 0 0" solimp="{SOLIMP}" priority="1"/></body></worldbody></mujoco>''')
    A = m.body_invweight0[1, 0]            # what MuJoCo takes for the inverse mass; on a tilted guide not 1 / kg
    m.geom_solref[-1] = -TYRE["K"] * A, -TYRE["B"] * A
    d = mujoco.MjData(m)
    d.qpos[0] = -edge_sink(load)
    return m, d


def check_edge():
    """Press test of one wheel on a rounded and on a sharp edge against the table, then with the axle behind the edge against the finite
    elements, then the whole crossing without jumps. Returns the largest error."""
    worst = 0.0
    for f in (30, 60, 172, 362, 764):
        out = []
        for nose, deg in ((0.009, 6), (0.009, 20), (0.009, 40), (0.0, 6), (0.0, 20), (0.0, 40)):
            m, d = wheel_on_edge(f, deg, nose)
            Tread(m, d, ("wheelL",)).step(1500)
            out.append(edge_load(-d.contact.dist[:d.ncon].min(initial=0.0)))
        worst = max(worst, max(abs(q / f - 1) for q in out))
        print(f"edge {f:4.0f} N ({edge_sink(f) * 1e3:.2f} mm): the compression reached belongs to, rounded 9 mm, 6 20 40 deg: {out[0]:.0f} {out[1]:.0f} {out[2]:.0f} N; sharp: {out[3]:.0f} {out[4]:.0f} {out[5]:.0f} N")
    for f, fe in ((172, (2.63, 2.35, 2.28, 2.27)), (400, (3.55, 3.19, 3.09, 3.08))):
        out = []
        for nose in (0.009, 0.0):
            for s in (0.0005, 0.015, 0.030, 0.050):
                m, d = wheel_on_edge(f, 0, nose, s)
                Tread(m, d, ("wheelL",)).step(1500)
                out.append(-d.contact.dist[:d.ncon].min(initial=0.0) * 1e3)
        print(f"{f} N, axle 0 15 30 50 mm behind the edge: rounded " + " ".join(f"{z:.2f}" for z in out[:4]) + " mm, sharp " + " ".join(f"{z:.2f}" for z in out[4:]) + " mm; finite elements " + " ".join(f"{z:.2f}" for z in fe))
    for nose in (0.009, 0.0):                 # from 40 mm before the edge to 40 mm behind it
        for f in (60.0, 172.0, 540.0):
            z = []
            for s in np.arange(-0.040, 0.0405, 0.001):
                m, d = wheel_on_edge(f, math.degrees(math.asin(-s / (S.R_FREE * MM + nose))) if s < 0 else 0, nose, s if s >= 0 else None)
                d.qpos[0] = -edge_sink(f, float(np.interp(s, *OVER)))
                Tread(m, d, ("wheelL",)).step(500)
                z.append(-d.contact.dist[:d.ncon].min(initial=0.0) * 1e3)
            z = np.array(z)
            print(f"nose {nose * 1e3:.0f} mm, {f:.0f} N: 40 mm before the edge {z[0]:.2f} mm (edge {edge_sink(f) * 1e3:.2f}), 40 mm behind {z[-1]:.2f} "
                  f"(flat {tyre_sink(f) * 1e3:.2f}), largest step from one mm to the next {abs(np.diff(z)).max():.2f} mm")
    return worst


def check_tyre():
    """Press test and drop test of one wheel on flat ground against the table, then the whole robot standing. Returns the largest error."""
    worst = 0.0
    for f in (30, 130, 172, 400, 1148):
        out, native = [], []
        for turn, lean in ((0, 0), (0.7, 0), (1.4, 0), (2.0, 0), (0, 2), (0, -2)):
            m, d = one_wheel(f / 9.81, -tyre_sink(f), turn, lean)
            z0 = -tyre_sink(f)
            Tread(m, d, ("wheel",)).step(2500)
            out.append(tyre_load(-d.contact.dist[:d.ncon].min(initial=0.0)))
            m, d = one_wheel(f / 9.81, z0, turn, lean)
            mujoco.mj_step(m, d, 1000)
            native.append(tyre_load(-d.contact.dist[:d.ncon].min(initial=0.0)))
        worst = max(worst, max(abs(q / f - 1) for q in out))
        print(f"flat {f:4d} N ({tyre_sink(f) * 1e3:.2f} mm): turned 0 0.7 1.4 2 deg, leaning 2 -2 deg: " + " ".join(f"{q:.0f}" for q in out) + " N; plain mj_step: " + " ".join(f"{q:.0f}" for q in native))
    for h in (0.01, 0.02, 0.05):
        m, d = one_wheel(16.0, h)
        z, t = [], Tread(m, d, ("wheel",))
        for _ in range(400):
            t.step()
            z.append(d.qpos[0] + h)
        k = int(np.argmin(z))
        print(f"drop {h * 1e3:.0f} mm with 16 kg: compressed {-min(z) * 1e3:.1f} mm, {100 * max(z[k:]) / h:.0f} % of the height comes back, wanted {100 * (1 - FE_LOSS):.0f} %")
    r = Robot(build_xml(pos=(0, 0, 0.294)))
    r.step(2500)
    r.depth()
    n = 0.5 * (r.contact_force("wheelL") + r.contact_force("wheelR"))
    y = [abs(r.d.contact.pos[i, 1]) for i in range(r.d.ncon) if r.gid["wheelL"] in r.d.contact.geom[i] and r.tread.kind[i] >= 0]
    print(f"robot standing, {n:.0f} N per wheel: {r.sink * 1e3:.2f} mm, table {tyre_sink(n) * 1e3:.2f} mm; its contact points at |y| {min(y) * 1e3:.0f} to {max(y) * 1e3:.0f} mm")
    return worst


if __name__ == "__main__":
    for _t in sys.argv[1:] or ("low", "best", "high"):
        set_tread(_t)
        print(tread_name())
        print(f"largest error of the load: flat {100 * check_tyre():.1f} %, edge {100 * check_edge():.1f} %")
