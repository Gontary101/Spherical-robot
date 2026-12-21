"""
Hand calculations of the wheel module for iface.LOADS.   python3 mk3/cad/calc_wheel.py
Prints case, part, value, allowable, safety factor; exits non-zero if a factor is below its minimum. fea_cases() hands the
machined parts to fea.py. Units N, mm, MPa; moments N m where stated.
"""
import functools
import sys

import iface as I
import wheel as W
from base import *

G, MU = 9.81, 0.15
SY = dict(al=276.0, al7075=503.0, pc=62.0)
AS = {4: 8.78, 5: 14.2, 6: 20.1}                                    # stress areas
PROOF = {"8.8": 580.0, "10.9": 830.0, "A2-70": 450.0}
yw, R = S.WHEEL_Y, S.R
yb = [W.Y_B1 + W.BRG["B"] / 2, W.Y_B2 + W.BRG["B"] / 2]             # bearing centres
ROWS = []


def row(case, part, what, val, allow, unit="MPa", need=1.5, inverse=False):
    sf = allow / max(abs(val), 1e-9) if not inverse else val / allow
    ROWS.append((case, part, what, val, allow, unit, sf, need))


def preload(d, grade):
    return kernel.TORQUE[grade][d] * 1e3 / (0.2 * d)                 # tightening torque, nut factor 0.2


# hub loads of each case: force on the wheel (Fx, Fy, Fz) and moment (Mx, Mz) at (0, WHEEL_Y, 0); left wheel, outside = +y
F1, F2, F3 = I.LOADS["LC1 drop, one wheel, 3 g"]["F"], I.LOADS["LC2 kerb strike"]["F"], I.LOADS["LC3 side load"]["F"]
T_PEAK, F_FALL = I.LOADS["LC4 drive torque"]["T"], I.LOADS["LC6 fall on the dome"]["F"]
T_RATED = S.RS04["T_rated"]
HUB = {"1 g, one wheel": ((0, 0, I.M_ROBOT * G), (0, 0)), "LC1": (F1, (0, 0)), "LC2": (F2, (0, 0)),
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
            Fr, Fa = math.hypot(*r), abs(A) if (A <= 0) == (k == 0) else 0.0     # inward thrust: inner bearing, outward: outer
            P1.append((c, k, Fr, Fa))
            if Fr + Fa > 1:
                row(c, f"bearing {k}", "static load P0", max(Fr, 0.6 * Fr + 0.5 * Fa), C0, "N")
    # life at 2 m/s: 80 % straight with half the robot, 15 % on one wheel, 5 % at the side load
    n = 2.0 / (2 * math.pi * R / 1e3) * 60
    for k in (0, 1):
        Q = {c: max(Fr, 0.56 * Fr + 1.6 * Fa) * 1.5 for c, kk, Fr, Fa in P1 if kk == k}    # 1.5: shocks
        P = (0.8 * (Q["1 g, one wheel"] / 2) ** 3 + 0.15 * Q["1 g, one wheel"] ** 3 + 0.05 * max(Q["LC3 out"], Q["LC3 in"]) ** 3) ** (1 / 3)
        row("2 m/s", f"bearing {k}", f"L10 at P = {P:.0f} N", (C / P) ** 3 * 1e6 / 60 / n, 5000.0, "h", 1.0, inverse=True)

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
    row("LC4", "actuator on plate", "slip torque of 10 x M4 8.8 on PCD 106 (N m)", 10 * p4 * MU * 53e-3, T_PEAK, "N m", inverse=True)
    row("LC4", "shaft on output", "slip torque of 9 x M5 10.9 on PCD 36 (+ 3 dowels) (N m)", 9 * p5 * MU * 18e-3, T_PEAK, "N m", inverse=True)
    row("LC4", "shaft on output", "3 dowels d6 alone, shear", T_PEAK * 1e3 / 17.93 / 3 / (math.pi * 9), 400.0)
    row("LC4", "shaft on hub", "slip torque of 6 x M5 10.9 on PCD 81 (N m)", 6 * p5 * MU * W.R_PCD_HUB * 1e-3, T_PEAK, "N m", inverse=True)
    for c, (F, M) in HUB.items():
        m = snout_moment(F, M, I.PL_OUT)
        ft = 2 * m / (5 * 53.0) + max(F[1], 0) / 5
        if ft > 1:
            row(c, "snout on plate", "5 x M4: gapping at the most loaded screw", ft, p4, "N")
        q = math.hypot(F[0], F[2])
        if q > 1:
            row(c, "snout on plate", "5 x M4: slip", q, MU * (5 * p4 - max(F[1], 0)), "N")
    for d_, eng, name, sh, F in ((4, 5.0, "M4 in the RS04 housing", 0.6 * 170, p4), (5, 6.0, "M5 in the RS04 output", 0.6 * 276, p5), (5, 6.5, "M5 in the hub", 0.6 * SY["al7075"], p5)):
        row("tightening", name, f"thread shear, {eng} mm", F / (math.pi * d_ * 0.75 * eng), sh, need=1.25)      # housings assumed 170 / 276 MPa yield, vendor gives none
    row("tightening", "M4 8.8 / M5 10.9", "preload / proof", max(p4 / AS[4] / PROOF["8.8"], p5 / AS[5] / PROOF["10.9"]), 1.0, "-", 1.2)
    return dict(windup=math.degrees(T_PEAK * 1e3 * a / (26.9e3 * J)), GJ=26.9e3 * J / a / 1e3)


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
                    loads=[(lambda x, y, z: (abs(y - W.Y_HUB) < 0.05) & (r(x, z) > 36), ("torque", (0, 0, 0), (0, 1, 0), T_PEAK * 1e3))], h=3.5,
                    skip=lambda x, y, z: (y < W.Y_OUT + 0.6) | (r(x, z) > 35.9)))
    return out


import numpy as np  # noqa: E402


def main():
    x = core()
    print(f"{'case':16s}{'part':20s}{'quantity':64s}{'value':>10s}{'allowable':>11s} unit    SF")
    bad = 0
    for c, p, q, v, a, u, sf, need in ROWS:
        ok = sf >= need
        bad += not ok
        print(f"{c:16s}{p:20s}{q:64s}{v:10.1f}{a:11.1f} {u:5s}{sf:6.2f}{'' if ok else '  < ' + str(need)}")
    print(f"drive shaft: wind-up {x['windup']:.2f} deg at {T_PEAK:.0f} N m, {x['GJ']:.0f} N m/rad")
    print(f"{len(ROWS)} checks, {bad} below their minimum; lowest: " + ", ".join(f"{r[1]} {r[2][:32]} {r[6]:.2f}" for r in sorted(ROWS, key=lambda r: r[6] / r[7])[:4]))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
