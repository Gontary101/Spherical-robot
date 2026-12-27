"""
Hand calculations of the wheel module for iface.LOADS.   python3 mk3/cad/calc_wheel.py
Prints case, part, value, allowable, safety factor; exits non-zero if a factor is below its minimum. fea_cases() hands the
machined parts to fea.py; the hemisphere is solved here with wheel_fe.py. Units N, mm, MPa; moments N m where stated.
Beside the load cases: 1500 N on any point of the outline, and a drop of DROP on any point (nothing of metal may yield: factor 1).
"""
import functools
import sys

import numpy as np
from scipy.integrate import solve_ivp

import iface as I
from snout_joint import HOUSING_SHEAR, OUTPUT_SHEAR, TIGHTENING_FACTOR
import tyre
import wheel as W
import wheel_fe
from base import *

G, MU = 9.81, 0.15
SY = dict(al=276.0, al7075=503.0, pc=62.0, pa12=W.SY_PA12, pa11=W.SY_SH)
AS = {4: 8.78, 5: 14.2, 6: 20.1}                                    # stress areas
PROOF = {"8.8": 580.0, "10.9": 830.0, "A2-70": 450.0}
BREAK = 25.0                                                        # %, MJF PA11 across the layers (HP data sheet; 40 in the layers)
yw, R = S.WHEEL_Y, S.R
M_FULL = I.M_ROBOT + I.CARGO                                         # the normal state: life, daily load
DAILY = 415.0                                                       # N, peak on one wheel in every turn: 350 N was found with 33 kg, now 39 (191 N standing)
yb = [W.Y_B1 + W.BRG["B"], W.Y_B2 + W.BRG["B"] / 2]                 # centres of the inner pair and of the outer bearing
SHARE = (0.55, 1.0)                                                 # the pair does not share quite evenly
DAY_V = 5.8                                                         # m/s, top speed
LAND = 452.0                                                        # MPa, 0 to max: 7075-T6 sheet lasts 10,000 times on average (NACA TN 3631, table IV); taken for 1,000 landings
DROP, DROP_FULL = 0.22, 0.20                                        # m on any point without yield in the load path, no cargo and 4 kg: the inner bearings' static rating sets it
K_HUB = 35e3                                                        # N/mm at the point of contact: snout and bearings alone (16,600 ... 35,000 for |y| 107 ... 250, the stiffest), the frame
                                                                    # rigid: the hardest landing. First yield, 35 / 39 kg: 0.242 / 0.219 m with 15,000, 0.297 / 0.255 m with 4,000
ONCE, OFTEN = 900.0, 600.0                                           # N, one wheel on a straight edge; the limit of use is 820, 900 shows the reserve
ROWS, say = [], []


def row(case, part, what, val, allow, unit="MPa", need=1.5, inverse=False):
    sf = allow / max(abs(val), 1e-9) if not inverse else val / allow
    ROWS.append((case, part, what, val, allow, unit, sf, need))


def preload(d, grade):
    return kernel.TORQUE[grade][d] * 1e3 / (0.2 * d)                 # tightening torque, nut factor 0.2


# hub loads of each case: force on the wheel (Fx, Fy, Fz) and moment (Mx, Mz) at (0, WHEEL_Y, 0); left wheel, outside = +y
F1, F2, F3 = I.LOADS["LC1 drop, one wheel, 3 g"]["F"], I.LOADS["LC2 kerb strike"]["F"], I.LOADS["LC3 side load"]["F"]
T_PEAK, F_FALL = I.LOADS["LC4 drive torque"]["T"], I.LOADS["LC6 fall on the side"]["F"]
T_RATED = S.RS04["T_rated"]
HUB = {"1 g, one wheel": ((0, 0, M_FULL * G), (0, 0)), "LC1": (F1, (0, 0)), "LC2": (F2, (0, 0)),
       "LC3 out": ((0, F3[1], F3[2]), (R * F3[1], 0)), "LC3 in": ((0, -F3[1], F3[2]), (-R * F3[1], 0)), "LC6": ((0, -F_FALL, 0), (0, 0))}


def bearings(F, M):
    """Radial force on each bearing (vector x, z) and the axial force. The hub's moment about x: Mx = z-force x lever."""
    a, L = yw - yb[0], yb[1] - yb[0]
    r2 = ((F[0] * a) / L, (F[2] * a + M[0]) / L)
    r1 = (F[0] - r2[0], F[2] - r2[1])
    return r1, r2, F[1]


def snout_moment(F, M, y):
    r1, r2, _ = bearings(F, M)
    return math.hypot(*[sum(r[k] * max(yy - y, 0) for r, yy in ((r1, yb[0]), (r2, yb[1]))) for k in (0, 1)])


def ring_I(D, d):
    return math.pi / 64 * (D ** 4 - d ** 4)


def core():
    C, C0 = W.BRG["C"], W.BRG["C0"]
    P1 = []
    for c, (F, M) in HUB.items():
        r1, r2, A = bearings(F, M)
        for k, r in enumerate((r1, r2)):
            if math.hypot(*r) + abs(A) < 1:
                continue
            Fr, Fa = SHARE[k] * math.hypot(*r), SHARE[k] * abs(A) if (A <= 0) == (k == 0) else 0.0     # inward thrust: inner pair, outward: outer bearing
            P1.append((c, k, Fr, Fa))
            if Fr + Fa > 1:
                row(c, ("inner bearings", "outer bearing")[k], "static load P0", max(Fr, 0.6 * Fr + 0.5 * Fa), C0, "N")
    # life at 2 m/s: 80 % straight with half the robot, 15 % on one wheel, 5 % at the side load
    n = 2.0 / (2 * math.pi * R / 1e3) * 60
    for k in (0, 1):
        Q = {c: max(Fr, 0.56 * Fr + 1.6 * Fa) * 1.5 for c, kk, Fr, Fa in P1 if kk == k}    # 1.5: shocks
        P = (0.8 * (Q["1 g, one wheel"] / 2) ** 3 + 0.15 * Q["1 g, one wheel"] ** 3 + 0.05 * max(Q["LC3 out"], Q["LC3 in"]) ** 3) ** (1 / 3)
        row("2 m/s", ("inner bearings", "outer bearing")[k], f"L10 at P = {P:.0f} N", (C / P) ** 3 * 1e6 / 60 / n, 5000.0, "h", 1.0, inverse=True)

    D, d = W.BRG["d"], 2 * W.R_BORE
    Z = ring_I(D, d) / (D / 2)
    for c, (F, M) in HUB.items():
        m = snout_moment(F, M, W.Y_SH)
        s = m / Z * 2.2 + abs(F[1]) / (math.pi / 4 * (D * D - d * d))            # Kt 2.2: r 0.6 fillet at the shoulder
        row(c, "snout", f"seat root, M = {m / 1e3:.0f} N m, Kt 2.2", s, SY["al7075"])
    m = snout_moment(*HUB["1 g, one wheel"], W.Y_SH)
    row("1 g fatigue", "snout", "pulsating at the seat root, Kt 2.2", m / Z * 2.2, 100.0)
    row("LC3 out", "snout", "circlip groove, axial over the 1 mm wall", F3[1] / (math.pi * (47 ** 2 - d ** 2) / 4) * 3.0, SY["al7075"])
    row("LC3 out", "circlip", "thrust on ring and groove", F3[1], math.pi * 48.5 * 1.5 * SY["al7075"] / 3, "N")   # groove side in bearing / 3
    a = W.Y_HUB - W.Y_OUT
    J = math.pi / 32 * (W.SH_D ** 4 - W.SH_BORE ** 4)
    tau = lambda T: T * 1e3 * W.SH_D / 2 / J
    row("LC4", "drive shaft", "torsion, von Mises, Kt 1.2", tau(T_PEAK) * math.sqrt(3) * 1.2, SY["al7075"])
    # fatigue: rated torque fully reversed + rotating bending from 0.05 mm offset between actuator and hub axes (fixed-fixed beam)
    E, e = 71.7e3, 0.05
    Is = ring_I(W.SH_D, W.SH_BORE)
    Fo = 12 * E * Is * e / a ** 3
    sb = Fo * a / 2 * W.SH_D / 2 / Is * 1.5
    row("fatigue", "drive shaft", f"40 N m reversed + 0.05 mm offset ({Fo:.0f} N)", math.sqrt(sb ** 2 + 3 * (tau(T_RATED) * 1.2) ** 2), 140.0)  # 7075-T6 at 5e8 cycles 159 MPa, surface 0.9
    w, t, h = 2 * 18.0 * math.sin(math.radians(30.0)) - W.SLOT_W, W.SH_FO, W.SLOT_W
    Fl = T_PEAK * 1e3 / 3 / 18.0
    row("LC4", "shaft flange", "3 webs between the slots, shear + in-plane bending", math.sqrt((6 * Fl * h / 2 / (t * w * w)) ** 2 + 3 * (Fl / t / w) ** 2), SY["al7075"])

    # bolted joints, dry friction 0.15
    p4, p5 = preload(4, "8.8"), preload(5, "10.9")
    ps = W.SNOUT.preload()
    row("LC4", "actuator on plate", "slip torque of 10 x M4 on PCD 106 (N m)", 5 * (p4 + ps) * MU * 53e-3, T_PEAK, "N m", inverse=True)
    row("LC4", "shaft on output", "slip torque of 9 x M5 10.9 on PCD 36 (+ 3 dowels) (N m)", 9 * p5 * MU * 18e-3, T_PEAK, "N m", inverse=True)
    row("LC4", "shaft on output", "3 dowels d6 alone, shear", T_PEAK * 1e3 / 17.93 / 3 / (math.pi * 9), 400.0)
    row("LC4", "shaft on hub", "slip torque of 6 x M5 10.9 on PCD 81 (N m)", 6 * p5 * MU * W.R_PCD_HUB * 1e-3, T_PEAK, "N m", inverse=True)
    for c, (F, M) in HUB.items():
        m = snout_moment(F, M, I.PL_OUT)
        ft = 2 * m / (5 * 53.0) + max(F[1], 0) / 5
        if ft > 1:
            row(c, "snout on plate", "5 x M4: gapping at the most loaded screw", ft, ps, "N")
        q = math.hypot(F[0], F[2])
        if q > 1:
            row(c, "snout on plate", "5 x M4: slip", q, MU * (5 * ps - max(F[1], 0)), "N")
    # The five shank screws (W5) and the five countersunk screws (W1)
    # enter the same housing. The rotating M5 output has a different material.
    row("tightening", "M4 snout in RS04", f"thread shear, {W.SNOUT.engagement:g} mm nominal",
        ps / W.SNOUT.area(), HOUSING_SHEAR, need=TIGHTENING_FACTOR)
    row("tightening", "M4 snout 10.9", "preload / proof", ps / AS[4] / PROOF[W.SNOUT.grade],
        1.0, "-", 1.2)
    for d_, eng, name, sh, F in (
            (4, 5.0, "M4 FHCS in RS04", HOUSING_SHEAR, p4),
            (5, 6.0, "M5 in RS04 output", OUTPUT_SHEAR, p5),
            (5, 6.5, "M5 in the hub", 0.6 * SY["al7075"], p5)):
        row("tightening", name, f"thread shear, {eng} mm", F / (math.pi * d_ * 0.75 * eng), sh,
            need=TIGHTENING_FACTOR)
    row("tightening", "M4 8.8 / M5 10.9", "preload / proof", max(p4 / AS[4] / PROOF["8.8"], p5 / AS[5] / PROOF["10.9"]), 1.0, "-", 1.2)
    return dict(windup=math.degrees(T_PEAK * 1e3 * a / (26.9e3 * J)), GJ=26.9e3 * J / a / 1e3)


# ------------------------------------------------------------------------------------------------ hemisphere
def normal(y):
    """Inward unit vector (radial, axial) at |y| on the outline."""
    if y < W.Y_STEP:
        return -1.0, 0.0
    return -math.sqrt(1 - (y / W.RS) ** 2), -y / W.RS


RIB = 109.0                                                          # |y| of the ground's force on the side pads of an upright wheel
POINTS = (90.0, 107.5, 130.0, 155.0, 170.0, 217.0, 250.0, 262.0)     # |y| of contact, crown to white ring


@functools.lru_cache
def hemi():
    return wheel_fe.Hemisphere(W)


@functools.lru_cache
def ground():
    """The upright wheel on flat ground: crown, side pads, skin and the shell under them (tyre.py)."""
    return tyre.Tyre(W.shapes())


@functools.lru_cache
def flat_law():
    d = (0, .5, 1, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 14)
    return d, tuple(ground().press(x, "flat")["F"] if x else 0.0 for x in d)


def pads(y, flat=False):
    """Force of the tread on the ground at a deflection: upright wheel, or the side blocks on a sphere (Winkler, E/h x 60 % contact)."""
    if flat:
        d, F = flat_law()
        return lambda x: float(np.interp(x, d, F)) + max(x - d[-1], 0.0) * (F[-1] - F[-2]) / (d[-1] - d[-2])
    c = math.pi * W.RO * W.E_TPU * .6 * 1.6 / 6.5
    return lambda x: c * max(x, 0.0) ** 2 if x < 2.5 else c * (6.25 + 5 * (x - 2.5))


def stretch(o, flat):
    """mm/N between the ground's force and the hub, from a load of F_FALL: upright without the shell, whose bending the law of the tread (tyre.py) already holds."""
    return (np.abs(o["rim"][:, 0]).max() if flat else o["give"]) / F_FALL


def impact(y, give, h, M=I.M_ROBOT, flat=False, curve=None):
    """Drop from h (m): ground, tread, rim (3.9 kg), wheel (give, mm/N), robot, far wheel; returns the largest force in disc and star (N) and in the
    tread. Flat on both wheels each stops half the robot; anywhere else the contact normal goes through the centre and one wheel stops all.
    curve: (way of the contact, force) of wheel, snout and plate where it is no straight line."""
    m1, m2, m3 = np.array([3.9, M / 2 - 3.9, 1e-3] if flat else [3.9, M - 9.4, 5.5]) * 1e-3          # t, N, mm, s
    v, k, pad, z = math.sqrt(2 * G * h) * 1e3, 1 / (give + 1 / K_HUB), pads(y, flat), 0.05
    c, cf = 2 * z * math.sqrt(k * m2), 2 * z * math.sqrt(k * m3)
    path = lambda q: (k * (q[1] - q[0]) if curve is None else np.interp(q[1] - q[0], *curve)) + c * (q[4] - q[3])

    def f(t, q):
        a, b = path(q), k * (q[2] - q[1]) + cf * (q[5] - q[4])
        return [*q[3:], (a - pad(q[0])) / m1, (b - a) / m2, -b / m3]
    q = solve_ivp(f, (0, .035), [0, 0, 0, v, v, v], max_step=5e-5, rtol=1e-6).y
    return max(path(q[:, i]) for i in range(q.shape[1])), max(pad(x) for x in q[0])


RIM_K = ((W.R_DISC - W.R_IN) / (W.R_DISC - W.R_IN + 4.0)) ** 2 * 1.1                                         # the rim is 4 mm deeper between the straps than in the model


def pa11(e):
    """Turns to failure of MJF PA11, best estimate: Blakis, Kajtaz 2024, 9 smooth bars in reversed bending: 31 MPa for 1e6 turns (3 of 3), slope 0.10 through
    the worst bars at 33 and 36 MPa; mean stress by Goodman with 54 MPa."""
    return 1e6 * (31.0 * max(1 / (e / 2) - 1 / SY["pa11"], 1e-9)) ** 10


def pa11_e(N):
    a = 31.0 * (1e6 / N) ** .1
    return 2 / (1 / a + 1 / SY["pa11"])


# few bars: sqrt(1.84) = 1.36 on stress, from the mean to the lower 90 % limit of MJF PA12 (Avanzini, Battini, Pandini, Int. J. Fatigue 162 (2022) 106912); 1.05 moisture;
# 1.1 surface (assumed: the bars were as printed too). No notch factor, e is the peak. PA12's own line for a sharp notch, 43 N^-0.060, is printed to compare
BAD = 1.36 * 1.05 * 1.1


def snout_drop(radial, axial, lever):
    """Positive inward thrust reduces the opening moment on the five screws."""
    moment = abs(radial * (I.PL_OUT - lever))
    opening = max(2 * moment / (5 * 53.0) - axial / 5, 0)
    return W.SNOUT.evaluate(opening)


def hemisphere():
    H, HEIGHTS = hemi(), np.array([.05, .1, .15, .2, .25, .3, .35, .4, .5, .6])
    strap = lambda o, f, **q: [max((H.pair.stress(o["rim"][k] * f, **q)[i] for k in (0, 1, 4, 5, 9)), key=lambda v: v[0]) for i in (0, 1)]      # disc, star: (MPa, r); nearest to the contact and opposite
    p5, rad = preload(5, "10.9"), lambda e: abs((e[:, 0] * np.cos(np.radians(36.0 * np.arange(10)))).sum())
    cases = [("LC1", 90.0, (-F1[2], 0.0), 0.0), ("LC2", 90.0, (F2[0], 0.0), 18.0), ("LC3 in", 90.0, (-F3[2], -F3[1]), 0.0), ("LC3 out", 90.0, (-F3[2], F3[1]), 0.0)]
    cases += [(f"1500 N |y| {y:.0f}", y, tuple(F_FALL * c for c in normal(y)), off) for y in POINTS for off in (0.0, 18.0)]
    # an upright wheel stands on its crown and on both side pads' ribs: the load is somewhere between the crown's seat and the shell's shoulder, so both ends are checked
    cases += [(f"{n}, shoulder", RIB, F, off) for n, F, off in (("LC1", (-F1[2], 0.0), 0.0), ("LC2", (F2[0], 0.0), 18.0), ("LC3 in", (-F3[2], -F3[1]), 0.0), ("LC3 out", (-F3[2], F3[1]), 0.0), ("1500 N flat", (-F_FALL, 0.0), 0.0), ("1500 N flat", (-F_FALL, 0.0), 18.0))]
    thread_key = f"snout M4 thread, {W.SNOUT.engagement:g} mm nominal in RS04 housing"
    max_opening = 0.
    worst, soft, drop, h1, inner = {}, 1e9, {}, {}, {}

    def note(what, val, allow, case, unit="MPa", need=1.5, part="hemisphere", inverse=False):
        sf = val / allow if inverse else allow / max(val, 1e-9)
        if (part, what) not in worst or sf < worst[part, what][0]:
            worst[part, what] = (sf, case, val, allow, unit, need, inverse)
    for case, y, F, off in cases:
        o = H.load(y, F, off, crown=y < W.Y_STEP)
        m = H.m
        v = np.array([m.stress(a) for a in (0.0, .1, .2, math.radians(18.0), math.radians(36.0))]).max(0)
        if y < W.Y_STEP:                                                                                  # elsewhere wheel_fe.Dent: the ground's own contact patch
            note("printed shell, von Mises", v[m.reg == 0].max(), SY["pa11"], case)
        note("edge ring", v[m.reg == 1].max(), SY["al"], case)
        note("rim of the disc", v[m.reg == 2].max() * RIM_K, SY["al7075"], case)
        for n, (val, at) in zip(("disc", "star"), strap(o, 1.0)):
            note(f"{n} straps, true shape, 2nd order", val, SY["al7075"], case)
        note("pairs of straps, buckling", o["pair"], 1.0, case, "-", 2.0, inverse=True)
        note("seam bond, all hoop stress in the lap", H.seam() / 4700.0, 3.7, case)                        # 3M: DP8910NS on nylon 6, 24 h
        note("star feet bonded to the rim (screws not counted)", o["ends"][1][:, 0].max() / 552.0, 5.0, case)
        note("star on hub: slip, 6 x M5 10.9", rad(o["ends"][1]), 6 * p5 * MU * 2, case, "N")
        note("disc on hub: slip, 5 x M5 10.9", rad(o["ends"][0]), 5 * p5 * MU, case, "N", 1.0)             # beyond that its bore bears on the hub's pilot
        # bowl: elastic, + rigid motion of the hub on the snout, + 0.05 mm slip and play at the disc's pilot
        give = hub_tilt(-F[0], y)
        lean = give + (0.05 if o["ends"] is not None else 0)
        note("smallest gap to the bowl's equipment (at least 4.0), less hub and slip", H.gap(I.POD_R1) - lean, I.BOWL_GAP, case, "mm", 1.0, inverse=True)
        if case.startswith("1500"):
            soft = min(soft, F_FALL / o["give"])
            note("stiffness at the contact", F_FALL / o["give"], 100.0, case, "N/mm", 1.0, inverse=True)
            flat = F[1] == 0.0
            P, Pt = impact(y, stretch(o, flat), DROP, flat=flat)
            f = P / F_FALL
            d = f"{DROP} m {'upright ' if flat else ''}|y| {y:.0f}"
            if y != RIB:
                drop[y, off] = (P, f, v, o)
            top = strap(o, f)
            U = H.m.U
            H.m.U = U * f
            inner[d] = H.gap(I.POD_R1)
            H.m.U = U
            for n, (val, at) in zip(("disc", "star"), top):
                note(f"{n} straps, true shape, 2nd order", val, SY["al7075"], d, need=1.0, part="drop")
            note("pairs of straps, buckling", o["pair"] / f, 1.0, d, "-", 1.0, "drop", True)
            Fr, Fa = -P * normal(y)[0], -P * normal(y)[1]
            lever = y if flat else 0.0                                                                   # where the force line meets the axle
            r2 = Fr * (lever - yb[0]) / (yb[1] - yb[0])
            r1 = Fr - r2
            it = {"rim of the disc": (v[m.reg == 2].max() * RIM_K * f, SY["al7075"], "MPa")}
            for k, r in enumerate((abs(r1), abs(r2))):
                a_ = SHARE[k] * Fa if k == 0 else 0.0
                it[("inner bearings", "outer bearing")[k] + ", static load"] = max(SHARE[k] * r, .6 * SHARE[k] * r + .5 * a_), W.BRG["C0"], "N"
            M = lambda yy: abs(Fr * (yy - lever))
            D_, d_ = W.BRG["d"], 2 * W.R_BORE
            it["snout, seat root, Kt 2.2"] = M(W.Y_SH) / (ring_I(D_, d_) / (D_ / 2)) * 2.2 + Fa / (math.pi / 4 * (D_ ** 2 - d_ ** 2)), SY["al7075"], "MPa"
            thread = snout_drop(Fr, Fa, lever)
            max_opening = max(max_opening, thread.opening)
            t, q = thread.opening, max(Fr - MU * Fa, 0) / 5
            it["5 snout screws M4 10.9, tension and shear"] = math.sqrt((t / AS[4]) ** 2 + 3 * (q / AS[4]) ** 2), 900.0, "MPa"
            it[thread_key] = thread.load, thread.capacity, "N"
            for n, (val, allow, unit) in it.items():
                note(n, val, allow, d, unit, 1.0, "drop")
            note("1,000 landings: straps, rim, snout", max(*(v_ for v_, _ in top), *(it[n][0] for n in it if n.startswith(("rim", "snout, seat")))), LAND, d, need=1.0, part="drop")
            # height at which each of them begins to yield, without and with cargo; force and stress go together except in the straps
            curve = {M_: np.array([impact(y, stretch(o, flat), h, M_, flat)[0] for h in HEIGHTS]) for M_ in (I.M_ROBOT, M_FULL)}
            lim = {n: P * allow / val for n, (val, allow, _) in it.items() if n != thread_key}
            # Preload does not scale with the ground impulse. Omit a non-loading case.
            threshold = thread.impact_limit(P)
            if math.isfinite(threshold):
                lim[thread_key] = threshold
            for i, n in enumerate(("straps of the disc", "straps of the star")):
                lo, hi = 0.0, 3 * f
                for _ in range(9):
                    c = (lo + hi) / 2
                    try:
                        ok = strap(o, c)[i][0] < SY["al7075"]
                    except RuntimeError:
                        ok = False
                    lo, hi = (c, hi) if ok else (lo, c)
                lim[n] = lo * F_FALL
            for M_, c in curve.items():
                for n, p in lim.items():
                    h1[M_, n] = min(h1.get((M_, n), (9, 0)), (float(np.interp(p, c, HEIGHTS)), y))
            Q = rad(o["ends"][1]) * f
            note("hub tube between disc and star, shear", 2 * Q / (math.pi * (36.7 ** 2 - 34.2 ** 2)) * math.sqrt(3), SY["al7075"], d, need=1.0, part="drop")
            note("star on the shaft's pilot, bearing", max(Q - 12 * p5 * MU, 0) / (2 * 36.0 * W.SPIG), 1.5 * SY["al7075"], d, need=1.0, part="drop")
    if max_opening > 0:
        ref = W.SNOUT.evaluate(max_opening)
        min_mm = W.SNOUT.engagement * max(ref.load, TIGHTENING_FACTOR * ref.preload) / ref.capacity
        share = (ref.capacity - ref.preload) / max_opening
        say.append(f"Snout M4 necessary screen only, peak opening {max_opening:.1f} N. "
                   f"At least {min_mm:.3f} mm effective for tightening and drop at C=0. "
                   f"At nominal engagement require C <= {share:.3f} before separation. "
                   "Verify housing material, engagement, preload and joint stiffness.")
    # torque: strap ends in the plane of the disc, seat of the crown pad
    row("LC4", "disc straps", "in-plane bending at the hub", .632 * T_PEAK * 1e3 / 10 * .7 / (W.T_DISC * (2 * W.PL_D[0][1]) ** 2 / 6), SY["al7075"])
    T, N = ground(), M_FULL * G / 2
    x = T.sink(N, "flat")
    row("half the robot", "tread, flat", "compression", x, 5.0, "mm", 1.0)
    e = .084 * x / 6.0
    row("1e6 loads", "crown pads", f"tearing energy of a 0.1 mm flaw at {100 * e:.1f} % strain (J/m2)", 2 * math.pi * .5 * W.E_TPU * e * e * .1 * 1e3, 50.0, "J/m2", 1.5)    # threshold of rubber, assumed for TPU
    row("LC1", "tread, flat", f"rubber left between ground and skin at {T.sink(F1[2], 'flat'):.1f} mm", T.press(T.sink(F1[2], "flat"), "flat")["left"], W.T_PAD, "mm", 1.0, inverse=True)
    row("LC1", "printed shell", "flat ground, corner beside the crown", T.stress(), SY["pa11"])
    row("half the robot", "tread, edge", "compression; 540 N may take 5.5 mm", T.sink(N, "edge"), 5.5, "mm")
    P, Pt = impact(90.0, stretch(drop[90.0, 0.0][3], True), DROP, flat=True)          # the shell bears the tread's force; rim, pads and shell slow down with it, the hub gets less
    T.sink(Pt, "flat")
    row(f"{DROP} m upright", "printed shell", f"corner beside the crown at {Pt / 1e3:.1f} kN on each tread ({P / 1e3:.1f} at each hub), strain (Neuber)", 100 * T.stress() ** 2 / W.E_SH / SY["pa11"], BREAK, "%", 1.0)
    for load, what, allow, need in ((ONCE, "once, elastic peak against strength", SY["pa11"], 1.3), (OFTEN, "20,000 steps, elastic peak", pa11_e(2e4) / BAD, 1.15)):
        left = T.press(T.sink(load, "edge"), "edge")["left"]             # the skin bends away under the load, so its free position says nothing
        row(f"edge {load:.0f} N", "tread, edge", f"rubber left between edge and skin at {T.sink(load, 'edge'):.1f} mm; the pad's base alone is {W.T_PAD} mm", left, W.T_PAD, "mm", 1.0, inverse=True)
        row(f"edge {load:.0f} N", "printed shell", what, T.stress(), allow, need=need)
    e = float(np.interp(T.press(T.sink(OFTEN, "edge"), "edge")["pressed"], *zip(*tyre.TENSION))) / 100
    row(f"edge {OFTEN:.0f} N", "side pads", f"tearing energy of a 0.1 mm flaw at {100 * e:.0f} % tension (J/m2)", 2 * math.pi * .5 * W.E_TPU * e * e * .1 * 1e3, 1000.0, "J/m2", 1.0)    # moulded TPU: below 1 nm per load (Scetta 2021); printed: bench test
    sim, at = tyre.sim_law()                                            # the simulation and the parts must not differ
    q = np.linspace(1.0, 7.0, 13)
    for k, (kind, top) in enumerate((("flat", 1200.0), ("edge", 900.0))):
        for band, sc in tyre.BAND.items():
            o = [T.press(x, kind, *sc) for x in q]
            F = np.array([a["F"] for a in o])
            on = (F > 40) & (F < top)
            off = 100 * abs(np.interp(q, *sim[band][kind]) / F - 1)[on].max() if band in sim else 100.0
            row("sim/model.py", f"tread, {kind}", f"law '{band}' of the simulation against the solids, largest difference, 40 ... {top:.0f} N (%)", off, 10.0, "%", 1.0)
        off = max(abs(np.interp(x, at[0], at[1 + k]) - T.press(x, kind)["at"]) for x in (2.0, 3.0, 4.0, 5.0, 6.0)) if at is not None else 99.0
        row("sim/model.py", f"tread, {kind}", "|y| where the simulation puts the load against the solids", off, 4.0, "mm", 1.0)
    D = wheel_fe.Dent(W, W.E_TPU * .6 * 1.6 / (W.RO - W.RS))
    notch = math.sqrt(W.E_SH * .05 / SY["pa11"])                       # FKM guideline: elastic peak allowed at a notch of a ductile material, 5 % strain
    dent = []
    for y in (107.5, 118.0, 130.0, 142.0, 170.0, 185.0, 195.0, 205.0, 217.0, 240.0, 263.0):
        q = D.press(y, F_FALL)
        e, case = q["v"][D.m.reg == 0].max(), f"1500 N |y| {y:.0f}"
        note("printed shell, elastic peak at a fillet, strength", e, SY["pa11"], case, need=1.0)
        note(f"printed shell, the same against {notch:.2f} x strength", e, notch * SY["pa11"], case)
        P = np.interp(y, [k for k, off in drop if off == 0], [v[0] for (k, off), v in drop.items() if off == 0])
        q = D.press(y, P)
        e = q["v"][D.m.reg == 0].max()
        note("printed shell, tension across the wall's widest span", q["z"], SY["pa11"], f"{DROP} m |y| {y:.0f}", need=1.0)
        note("printed shell, strain at the worst fillet (Neuber)", 100 * e * e / W.E_SH / SY["pa11"], BREAK, f"{DROP} m |y| {y:.0f}", "%", 1.0)
        dent.append(f"|y| {y:.0f}: {100 * e * e / W.E_SH / SY['pa11']:.0f} %, {q['z']:.0f} MPa")
    say.append(f"gap to the bowl's line POD_R1 at the lowest point of a {DROP} m drop: " + ", ".join(f"{k.split(' m ')[1]}: {v:.1f} mm" for k, v in inner.items())
               + ". The demand is in calc_room.py: at least 1.0 mm between every solid that stands still and the wheel, at any pitch, side plate and rubber strip apart")
    low = wheel_fe.Hemisphere(W, E=W.E_LOW)
    for off in (0.0, 18.0):
        low.load(90.0, (-F_FALL, 0.0), off, crown=True)
        note(f"smallest gap to the bowl's equipment, softest shell ({W.E_LOW:.0f} MPa: scatter, moisture)", low.gap(I.POD_R1) - hub_tilt(F_FALL, 90.0) - .05, I.BOWL_GAP, "1500 N |y| 90", "mm", 1.0, inverse=True)
    k = wheel_fe.core(W)[0]
    assert abs(k / W.CORE - 1) < .03, k
    say.append(f"core of the root: ribs of {W.T_RIB:g} mm every {W.A_RIB:.0f} deg with their windows have {100 * k:.1f} % of the stiffness of solid material (plane stress FEA of one rib; the ribs' own stress: fea.py, shell segment)")
    # balance: ten segments, wall 1.2 +- 0.1 mm and powder 0 ... 2 %: 10 % between the lightest and the heaviest; worst order is five heavy ones side by side
    m_, om = W.shapes()["m_shell"], DAY_V / R * 1e3
    e_ = .10 * m_ * .262 * om * om
    row(f"{DAY_V} m/s", "shell ring", f"unbalance, five heavy segments ({100 * .10 * m_ * 10:.0f} g in ten) side by side, against 5 % of the wheel's load", e_ * abs(sum(np.exp(1j * math.radians(36 * k)) for k in range(5))), .05 * M_FULL * G / 2, "N", 1.0)
    row(f"{DAY_V} m/s", "shell ring", "unbalance, weighed, heavy ones opposite each other", e_, .01 * M_FULL * G / 2, "N", 1.0)
    for (part, what), (sf, case, val, allow, unit, need, inv) in worst.items():
        row(case, part, what, val, allow, unit, need, inv)
    # Daily load on the printed shell, e = peak at the fillet, once per turn from 0 to e. Rolling is on the crown; 5 % of the way on the shoulder (camber): assumed.
    # 1.15 on stress is a factor of 4 in life.
    tot = 2 * math.pi * R / 1e6
    o = [H.load(y, tuple(DAILY * c for c in normal(y)), 0.0, crown=y < W.Y_STEP) for y in (90.0, 107.5, 155.0)]
    st = max(v for q in o for v, _ in strap(q, 1.0))
    H.load(90.0, (-DAILY, 0.0), 0.0, crown=True)
    peak = lambda ys, **q: max(D.press(y, DAILY, **q)["v"][D.m.reg == 0].max() for y in ys)
    T.sink(DAILY, "flat")                                              # the corner beside the crown carries the robot all its life
    corner = T.stress()
    e = [max(corner, *(H.m.stress(t)[H.m.reg == 0].max() for t in (0, .1, .2))), peak((107.5, 118.0, 130.0, 137.0, 142.0))]
    for km in (5000, 20000):
        for part, v in (("crown, 100 %", e[0]), ("shoulder, 5 %", e[1])):
            N = km / tot * (1.0 if part[0] == "c" else .05)
            row(f"{km} km", "printed shell", f"fatigue, {DAILY:.0f} N on the {part} of the way, {N:.1e} turns", v, pa11_e(N) / BAD, need=1.15)
        row(f"{km} km", "disc and star", f"fatigue of the straps, reversed, {DAILY:.0f} N", st, 80.0)                   # 7075-T6: 159 MPa at 5e8, half for waterjet edges and bends
    say.append(f"upright on flat ground, {DAILY:.0f} N: {corner:.1f} MPa in the shell's corner beside the crown, {e[0]:.1f} MPa anywhere if the crown's seat carried everything")
    life = lambda e: (43.0 / e) ** (1 / .06)

    along, across = (peak((118.0, 130.0, 142.0), **q) for q in (dict(kerb="round", span=40.0, step=4.0), dict(kerb="along", span=40.0, step=6.0, dth=1.0)))
    km = pa11(e[1] * BAD * 1.15) * tot
    say.append(f"shoulder at {DAILY:.0f} N in every turn: {e[1]:.1f} MPa at the fillet, {pa11(e[1] * BAD) * tot:.0f} km (PA11 with {BAD:.2f} on stress), {km:.0f} km with 1.15 more; PA12 line, sharp notch: {life(e[1]) * tot:.0f} km. The filament shell had 16.9 MPa and was judged by the PA12 line (1.18)")
    n = pa11(along), pa11(along * BAD), life(along)
    say.append(f"LIMIT OF USE: do not drive along a kerb edge on the shoulder. {DAILY:.0f} N on an edge of R 10 mm: {along:.1f} MPa at the fillet in every turn (strength {SY['pa11']:.0f}); " + ", ".join(f"{t}: {k:.2g} turns = {k * tot:.2g} km" for t, k in zip(("best estimate (PA11, smooth bars)", f"with {BAD:.2f} on stress for few bars, surface and moisture", "PA12 line, sharp notch"), n)))
    say.append(f"crossing such an edge on the shoulder: {across:.1f} MPa, {life(across):.0f} times on the same spot (PA12 line, sharp notch), {pa11(across * BAD):.1g} (PA11 line with {BAD:.2f} on stress)")
    row(f"kerb, {DAILY:.0f} N", "printed shell", "shoulder rolls across an edge of R 10 mm, strength", across, SY["pa11"])
    # a stud's head (r 3.5) through the pad's mouth (r 2.8, lip about 1.7 mm long, cone of 40 deg): ring pressure E strain ln(ro / ri), ro 5.5
    s_ = 3.5 / 2.8 - 1
    pull = W.E_TPU * s_ * math.log(5.5 / 2.8) * 2 * math.pi * 3.5 * 1.7 * (math.tan(math.radians(40.0)) + .4)
    grip = (.8 - .4) * OFTEN                                             # ground on TPU against TPU on blasted PA11: assumed; the rest goes along the ring of pads into the outer row of studs of two pads
    row(f"edge {OFTEN:.0f} N", "side pads", "traction that friction on the shell cannot hold: studs, shear", grip / 4 / (math.pi * 2.8 ** 2) * math.sqrt(3), SY["pa11"])
    row(f"edge {OFTEN:.0f} N", "side pads", "the same: pressure in the mouths of the pad (allowed: 40 % strain)", grip / 4 / (5.6 * 1.7), .4 * W.E_TPU, need=1.0)
    row("putting on", "side pads", "stretch of the mouth over the stud's head (%), lasting set above about 60", 100 * s_, 60.0, "%")
    row("20 km/h", "side pads", f"11 studs, {pull:.0f} N each to pull off, against its weight and centrifugal force", 11 * pull, .05 * (G + (DAY_V / .297) ** 2 * .3), "N", inverse=True)
    row("1500 N |y| 262", "white ring", "pressed flat between ground and shell: bending strain t / 2R (%)", 50.0 * 4.5 / W.RO, 100 * SY["pa12"] / W.E_PA12, "%")
    print(f"printed shell, drop {DROP} m: strain at the worst fillet (Neuber; breaks at {BREAK:.0f} % across the layers, 40 % in them), largest tension along the ring's meridian (strength {SY['pa11']:.0f}): " + "; ".join(dent))
    # the star's foot is bonded to the disc's strap from the bend to the rim ring; if that bond peels, it is held by the ring only
    loose, (P, f, v, o) = wheel_fe.Pair(W, foot=False), drop[155.0, 0.0]
    say.append(f"{DROP} m |y| 155, bond under the star's foot gone: {loose.stress(o['rim'][0] * f)[1][0]:.0f} MPa in the star beside the rim's ring (bonded {H.pair.stress(o['rim'][0] * f)[1][0]:.0f})")
    return soft, h1, {y: round(P) for (y, off), (P, *_) in drop.items() if off == 0}


def hub_tilt(Fr, y):
    """Radial motion (mm) of the shell's free edge from the bending of the snout, clearance (0.02 mm) and elasticity of the bearings."""
    if abs(Fr) < 1:
        return 0.0
    lever = 0.0 if y > W.Y_STEP else yw
    r2 = Fr * (lever - yb[0]) / (yb[1] - yb[0])
    r1, EI, s = Fr - r2, 71.7e3 * ring_I(W.BRG["d"], 2 * W.R_BORE), np.linspace(I.PL_OUT + W.FL_T, yb[1], 200)
    M = r1 * np.clip(yb[0] - s, 0, None) + r2 * (yb[1] - s)
    ds = s[1] - s[0]
    th = np.cumsum(M) * ds / EI
    w = np.cumsum(th) * ds
    a, b = np.interp(yb[0], s, w) + r1 / 2 / 1.5e5, w[-1] + r2 / 1.0e5                                      # 100 ... 150 N/um per bearing
    return abs(a + (b - a) / (yb[1] - yb[0]) * (W.Y_E - yb[0])) + 0.02


def pole(to=None):
    """Load on the middle of the cap. The foam is crushed from outside by the ground and from inside by hub and straps. At LC6 or at the crush `to`: N, mm, J."""
    eps, sig = (0, .03, .25, .5, .75, .85), (0, .06, .10, .162, .31, .8)                                   # JSP ARPRO 20 g/l
    t = W.RO - W.T_CAP - (W.Y_HUB + W.T_AL + W.SH_FO)
    base = math.pi * 46.0 ** 2 + 10 * 11.0 * (130.0 - 46.0)
    r = np.linspace(0, 130.0, 200)
    x = np.linspace(0, 46.0, 400)
    outer = np.array([(np.interp(np.clip((d - r * r / 2 / W.RO) / (.6 * t), 0, .85), eps, sig) * 2 * math.pi * r).sum() * (r[1] - r[0]) for d in x])
    inner = np.array([np.interp(d / (.4 * t), eps, sig) * base for d in x])
    F = np.linspace(0, min(outer[-1], inner[-1]), 400)
    d = np.interp(F, outer, x) + np.interp(F, inner, x)
    E = np.concatenate([[0], np.cumsum((F[1:] + F[:-1]) / 2 * np.diff(d))]) / 1e3
    if to is None:
        return F_FALL, float(np.interp(F_FALL, F, d)), float(np.interp(F_FALL, F, E))
    return float(np.interp(to, d, F)), to, float(np.interp(to, d, E))


# ------------------------------------------------------------------------------------------------ finite elements
@functools.lru_cache
def shapes():
    """Final left-side shapes with every hole, on stub plates."""
    o = W.build()
    D = {p.name: p for p in o["parts"]}
    for s, y0, y1 in (("L", 60, 65), ("R", -65, -60)):
        D[f"plate_{s}"] = Part(f"plate_{s}", box(-110, 110, y0, y1, -110, 110).cut(*o["cutouts"][f"plate_{s}"]), "base", "alu", rho="al")
    kernel.apply_joints(D, [j for j in o["joints"] if j.members[0].endswith("_L")])
    return {k: solid(p.shape) for k, p in D.items() if k.endswith("_L")}


def fea_cases():
    A = shapes()
    r = lambda x, z: np.hypot(x, z)
    seat = lambda y0: lambda x, y, z: (abs(r(x, z) - 25.0) < 0.05) & (y > y0) & (y < y0 + W.BRG["B"])
    near = lambda x, y, z: y < I.PL_OUT + 0.6
    sn = solid(A["snout_L"].intersect(box(-99, 99, 0, W.Y_CIR - W.SHIM, -99, 99)))       # without the unloaded groove end (its 1 mm wall needs a fine mesh)
    out = []
    for c in ("LC1", "LC2", "LC3 out", "LC3 in"):
        r1, r2, ax = bearings(*HUB[c])
        ld = [(seat(W.Y_B1), (r1[0], 0, r1[1])), (seat(W.Y_B2), (r2[0], 0, r2[1]))]
        if ax < 0:
            ld.append((lambda x, y, z: (abs(y - W.Y_SH) < 0.05) & (r(x, z) < 27.6), (0, ax, 0)))
        out.append(dict(name=f"snout {c}", shape=sn, mat="al7075", fixed=lambda x, y, z: (y < I.PL_OUT + 0.01) & (r(x, z) > 46), loads=ld, h=4.0, skip=near))
    out.append(dict(name="snout LC6 axial", shape=sn, mat="al7075", fixed=lambda x, y, z: (y < I.PL_OUT + 0.01) & (r(x, z) > 46),
                    loads=[(lambda x, y, z: (abs(y - W.Y_SH) < 0.05) & (r(x, z) < 27.6), (0, -F_FALL, 0))], h=4.0, skip=near))
    out.append(dict(name="drive shaft LC4", shape=A["shaft_L"], mat="al7075", fixed=lambda x, y, z: y < W.Y_OUT + 0.01,
                    loads=[(lambda x, y, z: (abs(y - W.Y_HUB) < 0.05) & (r(x, z) > 36.5), ("torque", (0, 0, 0), (0, 1, 0), T_PEAK * 1e3))], h=4.0,
                    skip=lambda x, y, z: (y < W.Y_OUT + 0.6) | (r(x, z) > 35.9)))

    # disc, star and hub with the strap forces that wheel_fe.py finds; contact in the direction of a strap (3 deg)
    H = hemi()
    tab = [("LC3 in", 90.0, (-F3[2], -F3[1]), 1.0, 1.5), ("1500 N |y| 155", 155.0, tuple(F_FALL * c for c in normal(155.0)), 1.0, 1.5)]
    tab.append((f"drop {DROP} m |y| 155", *tab[1][1:3], None, 1.0))
    scr = [W.P3(W.R_PCD_HUB, W.SCREW_A + 60.0 * k, 0) for k in range(6)]
    heads = lambda x, y, z: (y > W.Y_STAR - .1) & np.any([np.hypot(x - q.x, z - q.z) < 4.3 for q in scr], 0)          # the star is held by its screw heads
    both = solid(A["disc_L"].fuse(A["star_L"]))                       # one strap alone is only steady when its end forces balance to the last newton
    vec = lambda rr, y, t, a: tuple((Vector(*unit(W.P3(1.0, a, 0)).toTuple()) * rr + Vector(0, y, 0) + Vector(*unit(W.P3(1.0, a + 90.0, 0)).toTuple()) * t).toTuple())
    for name, y, F, f, need in tab:
        o = H.load(y, F, 0.0, crown=y < W.Y_STEP)
        f = f or impact(y, o["give"] / F_FALL, DROP)[0] / F_FALL
        ld, star = [], lambda yy: yy > W.Y_D + W.T_DISC + .05
        off = lambda x, z, a: abs((np.degrees(np.arctan2(-z, x)) - a + 180) % 360 - 180)
        for k in range(10):                                              # what the rim and the web's struts do to each pair
            a, (fr, fy, mo), st = W.PHASE + 36.0 * k, *H.pair.forces(o["rim"][k] * f)
            rim = lambda r0, r1, a=a: lambda x, yy, z: ~star(yy) & (r(x, z) > r0) & (r(x, z) < r1) & (off(x, z, a) < 3.0)
            ld += [(rim(W.R_IN - .1, 999.0), vec(fr, 0.0, H.pair.Q[2, 2] * o["rim"][k, 2] * f, a)), (rim(W.R_IN - .6, W.R_IN + .6), (0.0, fy - mo / 10.5, 0.0)), (rim(W.R_DISC - 1.6, 999.0), (0.0, mo / 10.5, 0.0))]
            ld += [(lambda x, yy, z, a=a, r0=r0, up=up: (star(yy) == up) & (abs(r(x, z) - r0) < 4.0) & (np.radians(off(x, z, a)) * r0 < 5.0), vec(gr, gy, 0.0, a)) for r0, up, gr, gy in st]
        pull = [W.PHASE + 36.0 * k for k in range(10) if o["ends"][1][k, 0] > 0]                       # a strap in tension presses the star on the shaft's flange, one in compression lifts it
        seated = lambda x, yy, z, pull=pull: (abs(yy - W.Y_STAR) < .05) & (r(x, z) > 43.0) & (r(x, z) < W.R_HUB_END + .1) & np.any([off(x, z, a) < 14.0 for a in pull], 0)
        out.append(dict(name=f"disc + star {name}", shape=both, mat="al7075", fixed=lambda x, yy, z, seated=seated: (r(x, z) < 55.0) & (yy < W.Y_D + 5) | heads(x, yy, z) | seated(x, yy, z), loads=ld, h=6.0,
                        skip=lambda x, yy, z: (r(x, z) < np.where(star(yy), W.R_HUB_END + 1.0, 57.0)) | (r(x, z) > W.R_IN - 1.0), sf=need))
        Q = [sum(np.array(vec(e[0], 0.0, e[2], W.PHASE + 36.0 * k)) for k, e in enumerate(np.array(o["ends"][i]) * f)) for i in (0, 1)]
        pilot = lambda q: lambda x, yy, z: (abs(r(x, z) - W.R_HUB_END) < .05) & (yy > W.Y_D - .01) & (yy < W.Y_D + W.T_DISC + .01) & (q[0] * x + q[2] * z < 0)      # the disc pushes from outside, the shaft's pilot from inside
        spig = lambda q: lambda x, yy, z: (abs(r(x, z) - 36.0) < .05) & (yy > W.Y_HUB - 2.5) & (q[0] * x + q[2] * z > 0)
        bore = lambda x, yy, z: (abs(r(x, z) - 36.0) < .05) & ((yy < W.Y_B1 + 24) | ((yy > W.Y_B2) & (yy < W.Y_B2 + 12)))
        out.append(dict(name=f"hub {name}", shape=A["hub_L"], mat="al7075", fixed=bore, loads=[(pilot(Q[0]), tuple(Q[0])), (spig(Q[1]), tuple(Q[1]))], h=4.5, sf=need,
                        skip=lambda x, yy, z: bore(x, yy, z) | (yy > W.Y_HUB - 3.0)))
    # one printed segment in 3D, with its real ribs, under the ground pressure that wheel_fe.Dent finds, held at its seams, at the edge ring and at the disc's flange
    D, a0 = wheel_fe.Dent(W, W.E_TPU * .6 * 1.6 / (W.RO - W.RS)), math.radians(W.PHASE)
    u = lambda x, z: x * math.cos(a0) - z * math.sin(a0)
    w = lambda x, z: x * math.sin(a0) + z * math.cos(a0)
    cell = lambda b, t: lambda x, y, z: (abs(np.sqrt(x * x + y * y + z * z) - W.RS) < .3) & (abs(np.arccos(np.clip(y / W.RS, -1, 1)) - b) * W.RS < 5.0) & (abs(np.arctan2(-z, x) - a0 - t) * W.RS < 8.0)
    for y_ in (133.0, 175.0, 205.0):                                                   # mat "pa12" has 45 MPa and 1.7 GPa in fea.py
        ld = [(cell(b, t), (W.dirv(math.degrees(b), W.PHASE + math.degrees(t)) * -f).toTuple()) for b, t, f in D.press(y_, F_FALL)["cells"]]
        out.append(dict(name=f"shell segment 1500 N |y| {y_:.0f}", shape=A["shell0_L"], mat="pa12", h=7.0,
                        fixed=lambda x, y, z: (abs(w(x, z)) > u(x, z) * math.tan(math.radians(W.HALF)) - 1.0) | (y < W.Y_S0 + .1) | ((abs(y - W.Y_FL) < .1) & (r(x, z) < W.RI)), loads=ld,
                        skip=lambda x, y, z: (abs(w(x, z)) > u(x, z) * math.tan(math.radians(W.HALF)) - 6.0) | (y < W.Y_S0 + 2) | ((y > W.Y_FL - 1) & (r(x, z) < W.RI + 1)), sf=1.5 / math.sqrt(W.E_SH * .05 / SY["pa11"]) * 45 / SY["pa11"]))
    return out


def cap_joint():
    """Countersunk bearing stress at the high-preload end of T = K F d.

    Only credit the projected annulus of a 90 degree cone over the
    polycarbonate. Reserve 0.05 mm for the recessed head and 0.10 mm for
    wall variation. Use the tighter limit of the two plastics at the seat.
    The assumed lower nut factor requires a tightening trial on real inserts.
    """
    r = kernel.FHCS[4][0] / 2
    t = W.T_CAP - .05 - .10
    if not 0 < t < r - kernel.CLEAR[4]/2:
        raise ValueError("cap thickness is outside the conical seat")
    projected = math.pi * (r**2 - (r - t)**2)
    preload = 1000 * W.CAP_TORQUE / (.15 * 4.)
    return preload, preload / projected


def main():
    x = core()
    force, pressure = cap_joint()
    row("tightening", "pole cover M4", f"{W.CAP_TORQUE:g} N m, K ≥ 0.15, {force:.0f} N, annular pressure",
        pressure, min(SY["pc"], SY["pa12"]), "MPa")
    soft, h1, P = hemisphere()
    F6, d6, _ = pole()
    lip = W.RO * (1 - math.cos(math.radians(W.B_CAP)))
    row("LC6", "plug and cap", "polycarbonate pressed flat: bending strain t / 2R (%)", 50.0 * W.T_CAP / W.RO, 100 * SY["pc"] / 2350.0, "%")
    row("LC6", "plug and cap", "crush at the pole (the ground reaches the white ring)", d6, lip, "mm")
    # 0.3 m on the pole: the foam until the ground is flat on the white ring, then the whole ring of shell and straps
    F3m, _, E3m = pole(to=lip)
    H = hemi()
    o = H.load(264.0, (0.0, -1000.0), ring=True)
    left = max(I.M_ROBOT * G * 0.3 - E3m, 0.0)
    Fl = math.sqrt(2e3 * left * 1000.0 / o["give"])
    v = H.m.stress(0.0) * Fl / 1e3
    row("0.3 m on the pole", "shell", f"foam {E3m:.0f} J, white ring {left:.0f} J at {Fl / 1e3:.1f} kN: skin", np.percentile(v[H.m.reg == 0], 99.5), SY["pa12"], need=1.0)
    row("0.3 m on the pole", "star and disc", "straps, axial + bending", max(v for v, _ in H.pair.stress(o["rim"][0] * Fl / 1e3)), SY["al7075"], need=1.0)
    row("0.3 m on the pole", "inner bearings", "thrust, static", .5 * SHARE[0] * (F3m + Fl), W.BRG["C0"], "N", 1.0)
    print(f"{'case':18s}{'part':18s}{'quantity':64s}{'value':>10s}{'allowable':>11s} unit    SF")
    bad = 0
    for c, p, q, v, a, u, sf, need in ROWS:
        ok = sf >= need
        bad += not ok
        print(f"{c:18s}{p:18s}{q:64s}{v:10.1f}{a:11.1f} {u:5s}{sf:6.2f}{'' if ok else '  < ' + str(need)}")
    print(f"drive shaft: wind-up {x['windup']:.2f} deg at {T_PEAK:.0f} N m, {x['GJ']:.0f} N m/rad")
    print(f"largest force through disc and star, {DROP} m: " + ", ".join(f"|y| {y:.0f}: {v / 1e3:.1f} kN" for y, v in P.items()))
    for M_ in (I.M_ROBOT, M_FULL):
        q = sorted(((h, y, n) for (m, n), (h, y) in h1.items() if m == M_))
        print(f"drop, {M_:.0f} kg{' with cargo (information)' if M_ == M_FULL else ''}: nominal load path screen to {100 * q[0][0]:.1f} cm; first yield: " + ", ".join(f"{n} {100 * h:.0f} cm at |y| {y:.0f}" for h, y, n in q))
    print("\n".join(say))
    print(f"{len(ROWS)} checks, {bad} below their minimum; lowest: " + ", ".join(f"{r[1]} {r[2][:32]} {r[6]:.2f}" for r in sorted(ROWS, key=lambda r: r[6] / r[7])[:4]))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
