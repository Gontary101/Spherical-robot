"""
Hand calculations of the body module: strength for iface.LOADS, battery retention, mast, power, wiring, heat.   python3 mk3/cad/calc_body.py
Prints case, part, value, allowable, safety factor; exits non-zero if a factor is below its minimum. fea_cases() hands the final plates (with every hole that wheel,
arm and body drill into them) and sheet parts to fea.py. Units N, mm, MPa unless stated.
"""
import functools
import sys

import numpy as np
import shapely

import body as B
import iface as I
import wiring
from base import *

G = 9.81
SY = dict(al5052=193.0, al=276.0, al7075=503.0, pa12=45.0, pa12fr=42.0)
MU = 0.15
M_R = I.M_ROBOT + I.CARGO                                          # normal state
LC7 = next(v for k, v in I.LOADS.items() if k.startswith("LC7"))
ROWS = []


def row(case, part, what, val, allow, unit="MPa", need=1.5, inverse=False):
    ROWS.append((case, part, what, val, allow, unit, (val / allow if inverse else allow / max(abs(val), 1e-9)), need))


def preload(d, grade):
    return kernel.TORQUE[grade][d] * 1e3 / (0.2 * d)


@functools.lru_cache
def built(mods=("body",)):
    from assemble import build, masses
    P, J, _ = build(list(mods), verbose=False)
    mp, _, _ = masses(P)
    return {p.name: p for p in P}, {j.name: j for j in J}, {k: v["mass"] for k, v in mp.items()}


def unit_mass(name):
    P, _, m = built()
    f = dict(B.UNITS)[name]
    return sum(v for k, v in m.items() if f(k))


# ------------------------------------------------------------------------------------------------ strength
def contact(F, y=90.0, r=S.R, at="down"):
    """Force on the tread -> force and moment on the plate at the axle, on its outer face."""
    p = np.array([0, y - I.PL_OUT, -r]) if at == "down" else np.array([r, y - I.PL_OUT, 0])
    return np.array(F, float), np.cross(p, F)


def frame():
    J = [j for j in B_JOINTS() if j.name.startswith(("pan_screw_L", "deck_screw_L")) and j.seat[1] > 0]
    z = np.array([j.seat[2] for j in J])
    F, M = contact((0, 400.0, 0.7 * M_R * G))
    zc = z.mean()
    t = M[0] * (z - zc) / ((z - zc) ** 2).sum() + F[1] / len(z)
    p4 = preload(4, "8.8")
    row("LC3", "M4 8.8 plate to cross members", f"largest of {len(z)} screw forces (one plate takes it all)", abs(t).max(), p4, "N")
    row("LC2", "M4 8.8 plate to cross members", "slip under 1000 N along x", 1000.0, MU * p4 * len(z), "N")
    row("LC1", "M4 8.8 plate to cross members", "slip under 3 g on one wheel, half goes over", 3 * M_R * G / 2, MU * p4 * len(z), "N")
    # torsion of the belly box: one wheel hits, the other end of the body holds back with half the inertia: Bredt
    T = 3 * M_R * G / 2 * 90.0
    Am = 125.0 * (B.ZD[0] - B.ZB[1])
    row("LC1", "pan and deck", "shear in the closed box, torsion from one wheel (deck windows: a third of the width left)", T / (2 * Am * B.TP) * 3, SY["al5052"] / math.sqrt(3))
    # mast box with bays, mast and 2 kg on the lugs of the ring (landing, blow on the head: calc_drop.py)
    P, _, m = built()
    q = [(v, P[n].shape.Center()) for n, v in m.items() if B._mast(n) or n.startswith(("bay_", "console", "estop", "out_", "usb_port", "eth_switch", "servo_if"))]
    kg = sum(v for v, _ in q) + B.CARGO["bay"]
    zh = (sum(v * (c.z + (S.MAST_TRAVEL if P[n].body == "mast" else 0)) for (v, c), n in zip(q, [n for n in m if B._mast(n) or n.startswith(("bay_", "console", "estop", "out_", "usb_port", "eth_switch", "servo_if"))])) + B.CARGO["bay"] * 90.0) / kg
    row("5 g, mast up", "mast box on the ring, 8 x M4", f"{kg:.1f} kg with cargo, {zh:.0f} mm above the axle: slip", 5 * G * kg * (zh / (2 * B.X_LUG) + .5), 4 * MU * p4, "N")
    # belly on a kerb edge: 5 g on one plate, between the windows
    F5 = 5 * M_R * G
    w, h = 70.0, -157.0 - S.BELLY_Z
    row("belly, 5 g on an edge", "side plate, strip under a window", "bending, 70 wide, ends held", F5 * w / 8 / (5 * h ** 2 / 6), SY["al"])
    row("belly, 5 g on an edge", "side plate", "bearing on 10 mm of edge", F5 / (5 * 10), SY["al"])
    row("belly, 5 g on a stone", "belly pan", "membrane + bending of a 120 mm strip, 60 wide, 5 g on one third of the weight, floor of the drawer ignored", F5 / 3 * 115 / 8 / (60 * B.TP ** 2 / 6) * .35, SY["al5052"], need=1.0)


def climbing():
    """LC7: the loaded robot on one wheel of one tip, force along the arm, 75 N sideways at the ground. The arm's pivot is held by the actuator (output bearing at |y| 27) and by
    the trunnion in the near plate -> largest force on the trunnion's seat, moment that the two plates pass to each other."""
    W, H, L = LC7["F"], LC7["F_lateral"], S.ARM_L + S.TIP_R
    far = max(abs(y) for y in S.TIP_Y) + 27.0                      # wheel plane to the output bearing
    M = W * far + H * L                                            # both about the same axis, across the arm
    Fr = M / (I.PL_OUT - 3.0 - 27.0)
    row("LC7", "side plate at the trunnion", f"bearing pressure on the seat 28 x 5, {Fr:.0f} N", Fr / (28 * 5), SY["al"])
    J = [j for j in B_JOINTS() if j.name.startswith(("pan_screw_L", "deck_screw_L")) and j.seat[1] > 0]
    row("LC7", "M4 8.8 plate to cross members", f"slip of the near plate under {Fr:.0f} N", Fr, MU * preload(4, "8.8") * len(J), "N")
    T = W * (max(abs(y) for y in S.TIP_Y) + I.PL_OUT) + H * L      # the plates pull against each other: torsion between them
    row("LC7", "pan and deck", "shear in the closed box (deck windows: a third of the width left)", T / (2 * 125.0 * (B.ZD[0] - B.ZB[1]) * B.TP) * 3, SY["al5052"] / math.sqrt(3))
    return Fr


def camera_gap():
    """The camera hangs in the belt panel, the panel on the rim of the same plate that carries the arm actuator behind it. Worst case, all in one direction."""
    a, r, _ = B.CAM
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    P = np.array([(u * ca - h * sa, u * sa + h * ca) for u in (r, r + 25.0) for h in np.linspace(B.H_CAM - 45, B.H_CAM + 45, 181)])
    gap = np.hypot(P[:, 0] - S.PIVOT_X, P[:, 1]).min() - S.RS04["od"] / 2
    chain = {"plate, hole to hole, waterjet": .15, "panel on 3 countersunk M4": .10, "panel PA12, 0.3 % of 100 mm": .30, "camera on its 2 screws": .20, "camera housing": .15,
             "actuator on its ring and 10 M4": .25, "actuator, diameter": .10, "panel bends under 5 g on 74 g": .20}
    row("tolerances", "camera to arm actuator, mm", "worst case sum of " + ", ".join(f"{k} {v:g}" for k, v in chain.items()), sum(chain.values()), gap, "mm", need=1.2)


def B_JOINTS():
    return built()[1].values()


def crept(d, head):
    """What is left of a screw's preload when a printed part lies under its head: tightened to P_PRINT, half of it gone by creep."""
    D = {"washer": kernel.WASHER, "SHCS": kernel.SHCS, "BHCS": kernel.BHCS, "FHCS": kernel.FHCS}[head][d][1 if head == "washer" else 0]
    return B.P_PRINT * math.pi / 4 * (D ** 2 - kernel.CLEAR[d] ** 2) / 2


def printed_heads():
    """Joints whose screw clamps a printed part: only half of a preload that the plastic bears."""
    P, J, m = built()
    c4 = crept(4, "BHCS")
    mb = max(m["bay_F"], m["bay_R"] + B.CARGO["bay"])
    row("5 g", "bay on the mast box, 6 x M4", f"{mb:.1f} kg with its cargo: slip", 5 * G * mb, 6 * MU * c4, "N")
    row("35 g, landing", "bay on the mast box, 6 x M4", "pull on one of the lower pair, load at z 20", 35 * G * mb * (81 - 20) / 143 / 2, c4, "N", need=1.15)
    p = 35 * G * B.CARGO["bay"] / (2 * (B.YW - B.T_BAY) * 198)      # hardest landing (calc_drop.py), cargo lies on the whole wall
    row("35 g, landing", f"wall of the bay, PA12 {B.T_BAY:g} mm", "bending between the side walls, 2 kg of cargo against it", .5 * p * (2 * (B.YW - B.T_BAY)) ** 2 / B.T_BAY ** 2, SY["pa12"], need=1.15)
    Fs = 30.0 * 98.07 / B.R_PIN
    row("lift", "rack on the rods, 2 x M4", "down with the servo's full stall force: pull on one screw", Fs / 2, c4, "N")
    row("5 g", "contactor, 2 x M4 countersunk in PA12", "pull on one screw", 5 * .22 * G * (21 / 12.7 + .5), crept(4, "FHCS"), "N")
    row("5 g", "housing of the computer, 2 long M3 alone", "slip", 5 * G * unit_mass("computer"), 2 * MU * crept(3, "SHCS"), "N")


def packs():
    """What hangs on the plates in normal use, 5 g. The battery packs, and everything above 50 g in a hard landing: calc_modules.py."""
    # contactor on its printed tray, the heaviest part of the dial: centre of mass 21 mm off the plate, screws 35 mm apart
    F = 5 * .22 * G
    row("5 g", "contactor tray", "pull on one M3 in the plate: weight 21 mm off it (M3 in 5 mm 6061: 2.5 kN)", F * 21 / 35, 2500.0, "N")
    row("5 g", "contactor tray, PA12 4.5 mm", "bending under the two M4 of the contactor", F * 21 / (40 * 4.5 ** 2 / 6), SY["pa12"], need=3.0)
    # computer: screwed to the plate at its floor, centre of mass 30 mm above it
    mc = unit_mass("computer")
    F = 5 * mc * G
    row("5 g", "housing of the computer", f"{mc:.2f} kg, 30 mm off the plate: pull on one M3 (screws 78 mm apart)", F * 30 / 78 / 2 + F / 4, 2500.0, "N")
    row("5 g", "carrier of the computer, PA12 1.6 mm", "router between its posts: bending, 115 wide", 5 * .13 * G * 57 / 8 / (50 * 1.6 ** 2 / 6), SY["pa12"], need=3.0)


def interconnect(avg):
    """Ladder strips between the groups of cells: three rungs of 8 mm copper 0.3 (the nickel carries a tenth, not counted). Copper at 60 C."""
    A, rho, c = B.W_RUNG * B.T_CU, 2.0e-8, 385.0 * 8960.0
    for case, I, what in (("one pack alone, 60 A", 60.0, "BMS limit"), ("climbing peak", 31.0, "half of the robot's peak"), ("stairs, average", avg / 44.0 / 2, "for minutes")):
        j = I / 3 / A
        q = (j * 1e6) ** 2 * rho * A * 1e-6                        # W per metre of rung
        if "average" in case:                                       # both sides of the rung: 1 mm of silicone or plastic to the floor and the cells, then as warm as the cells
            row(case, "cell interconnect, copper 8 x 0.3", f"rise over the cells at {I:.1f} A, {j:.1f} A/mm2 ({what})", q / (.2 * B.W_RUNG / 1.0), 10.0, "K", need=2.0)
        else:
            row(case, "cell interconnect, copper 8 x 0.3", f"rise in 10 s without any cooling at {j:.1f} A/mm2 ({what})", (j * 1e6) ** 2 * rho / c * 10, 20.0, "K", need=2.0)


def mast():
    P, J, m = built()
    q = [n for n in m if P[n].body == "mast"]
    mm = sum(m[n] for n in q)
    zc = sum(m[n] * P[n].shape.Center().z for n in q if m[n] > .01) / sum(m[n] for n in q if m[n] > .01) + S.MAST_TRAVEL
    F = 5 * mm * G
    zb = (B.GUIDE[0] + 5, B.GUIDE[1] - 5)
    M = F * (zc - zb[1])
    W = math.pi * 10 ** 3 / 32
    row("5 g, mast up", "2 rods 10 mm, 7075-T6", f"bending at the upper bushing: {mm:.2f} kg at z {zc:.0f}", M / 2 / W, SY["al7075"], need=2.5)
    Rb = M / (zb[1] - zb[0]) + F
    row("5 g, mast up", "igus bushings 10 x 10", "pressure", Rb / 2 / 100, 20.0, need=2.0)
    row("5 g, mast up", "4 x M4 in inserts, guide block", "pull-out (M4 insert in PA12 900 N)", M / 22.0 / 2 + F / 4, 900.0, "N", need=2.0)
    E, Iz = 71.7e3, 2 * math.pi * 10 ** 4 / 64
    k = 3 * E * Iz / ((zc - zb[1]) ** 2 * (zc - zb[1] + (zb[1] - zb[0])))
    f = math.sqrt(k * 1e3 / mm) / 2 / math.pi
    row("stiffness", "mast up", "first bending mode of the rods", f, 12.0, "Hz", need=1.5, inverse=True)
    h = 290.0 + S.MAST_TRAVEL - zb[1]                               # top of the cap above the upper bushing
    Fh = 2 * W * SY["al7075"] / h
    print(f"mast up, blow on the top of its cap: comes back up to {Fh:.0f} N and {Fh * h * h * (h + zb[1] - zb[0]) / 3 / E / Iz:.0f} mm ({Fh * Fh * h * h * (h + zb[1] - zb[0]) / 6 / E / Iz / 1e3:.1f} J); beyond that the rods stay bent (change them: two screws each and the rack's)")
    # a blow that bends the rods must not tear out the guide block: moment about the edge of its foot; inserts M4 pull 900 N, inserts M3 (4.2 x 5.7 mm) press on the PA12, all yield before they let go
    (xs, zl, zu), z0 = B.GUIDE_SIDE, B.Z_FOOT
    pull = sorted({z for _, z in B.GUIDE_AT})
    hold = 2 * 900 * sum((z - z0) ** 2 for z in pull) / (pull[-1] - z0) + 2 * 4.2 * 5.7 * SY["pa12"] * (zu - zl)
    row("blow on the head", "guide block in the mast box", f"{Fh:.0f} N bend the rods: moment on its screws, 6 x M4 and 4 x M3", Fh * (290.0 + S.MAST_TRAVEL - z0) / 1e3, hold / 1e3, "N m", need=1.2)
    # servo
    Fl = mm * G + 2.0 * F / 5 * .2 + 6.0 + 3.0                      # weight, friction of the bushings, cable, friction of the sprung shoes
    Fs = 30.0 * 98.07 / B.R_PIN                                    # 30 kg cm at 12 V
    row("lift", "servo", "stall force on the rack against weight + friction", Fs, Fl, "N", need=4.0, inverse=True)
    tooth = 11.5 * 1.5 * .30                                       # width, module, form of 17 teeth
    row("lift", "rack, PA12, m 1.5 x 11.5 wide", "tooth root at half the stall torque (limit set in the servo)", Fs / 2 / tooth, SY["pa12"])
    row("5 g along z", "rack", "holding: tooth root, gear 1:345 does not turn back", (F + Fl) / tooth, SY["pa12"])
    # robot on its back in a hard landing: nothing but teeth and servo hold the lowered mast
    Fd = I.LANDING_G[0] * mm * G - Fl + 3.0
    row("landing, 31 g", "rack and pinion", f"tooth root, the lowered mast pulls with {Fd:.0f} N", Fd / tooth, SY["pa12"], need=1.15)
    row("landing, 31 g", "servo", "the lowered mast's pull on the rack against the stall torque, which its gear has to stand", Fd, Fs, "N", need=1.15)
    row("landing, 37 g", "rubber stops under the lowered mast", "pressure (polyurethane 90 Shore A)", I.LANDING_G[2] * mm * G / 2 / 76.0, 6.0, need=1.5)
    v = 45.0 * 2 * math.pi / 60 * B.R_PIN * .7
    return S.MAST_TRAVEL / v, f


PAYLOAD = B.CARGO["drawer"]                                        # kg in each drawer


def drawers():
    """A loaded drawer in a hard landing (LC-M in iface.py). Its sheet: calc_modules.py."""
    P, _, m = built()
    M, a, d = unit_mass("rear drawer") + PAYLOAD, max(I.LANDING_G), 6.0
    F = .75 * M * a * G                                            # on one bolt when the cargo lies at one side wall (calc_modules.py: evenly spread each has half)
    e, L = (I.PL_IN + 1 + B.Y_TIP - 1.2) / 2 - (B.DY - B.TS / 2), 30.0         # middle of what is in the plate, from the drawer's wall; between its two guides
    row("landing, 37 g", "bolt of a drawer, 7075, 6 mm", f"bending at the drawer's wall, 3/4 of {M:.1f} kg on one bolt: {F:.0f} N", F * e / (math.pi * d ** 3 / 32), SY["al7075"], need=1.15)
    row("landing, 37 g", "wall of the drawer, 1 mm 5052", "pressure of the bolt in its hole", F * (1 + e / L) / (d * B.TS), 1.5 * SY["al5052"], need=1.15)
    row("landing, 37 g", "side plate", "pressure of the bolt in its hole", F / (d * (B.Y_TIP - 1.2 - I.PL_IN)), SY["al"], need=1.15)
    row("landing, 37 g", "guide of the bolt, PA12", "pressure at its inner end", F * e / L / (6.0 * 15.0), SY["pa12"], need=1.15)
    play = 58.0 - B.DY - 1.5                                       # runner to the flange of the pan
    row("landing, 18 g sideways", "bolt of a drawer", "what stays in the plate when the drawer goes to one side", 1.0, B.Y_TIP - 1.2 - I.PL_IN - play, "mm", need=2.0)
    # shut, the bolts stand on the dead centre of the crank. What could turn it all the same: 2 deg of play, a knob 0.2 mm out of balance, the robot thrown into a turn (18 g at the rim)
    r, g = B.R_CRANK * math.sin(math.radians(2)), a * G
    t = g * (m["latch_bolt0_F"] + m["latch_bolt1_F"]) * r + g * .2 * (m["latch_F"] + m["latch_shaft_F"] + m["latch_crank_F"]) + 18 * G / .285 * (m["latch_F"] * 110 + (m["latch_bolt0_F"] + m["latch_bolt1_F"]) * B.R_CRANK ** 2) / 1e3
    row("landing, 37 g", "lock of a drawer", "moment that could turn it, against the ball that holds the knob (6 N, half lost)", t, 6.0 * 12.0 / 2, "N mm", need=3.0)
    out = math.degrees(math.acos(1 - (B.Y_TIP - 1.2 - I.PL_IN) / B.R_CRANK))
    row("lock of a drawer", "crank", "turn at which the first bolt has left its plate; it stands at 0 deg", 10.0, out, "deg", need=3.0)
    f = .2 * M * G + 2 * .3 * 2.0                                   # cargo and drawer on their tape
    row("one hand", "lock of a drawer", "force at the end of the 34 mm wide knob, two fingers; then pull " + f"{f:.0f} N", (6.0 * 12.0 + .3 * 6.0 * 3) / 17.0, 15.0, "N", need=1.5)
    row("push 150 N", "belt panel", "3 x M4 inserts in PA12, pull by the lever 92 / 60", 150 * 92 / 60 / 2, 900.0, "N", need=2.0)


# ------------------------------------------------------------------------------------------------ power
R_PH, KT = S.RS04["R_line"] / 2, S.RS04["kt"]
CAP_WH = 2 * 13 * 3 * 3.6 * 5.0
# consumer: W on the 12 / 24 V side (the last one on the bus): all on | as the software runs today | sleeping while it drives by day | standing, awake | parked
# est = my estimate, to be measured on the bench. "today": nothing is throttled, only the coil driver holds the contactor by itself. The range uses "today";
# "sleeping" needs perception inside 10 W and one camera at 15 Hz, the rear one only for driving backwards and for stairs: not shown yet
LOADS = {
    "Orin NX 16 GB (nvpmodel 15 W | 15 W | 10 W | 10 W, half loaded | suspend, wake by CAN or network)": (15.0, 15.0, 10.0, 6.5, 0.8),
    "J401 carrier, NVMe, 25 mm fan in the housing (est)": (5.0, 5.0, 3.0, 2.6, 0.5),
    "Mid-360 (sampling, parked: standby, est)": (6.5, 6.5, 6.5, 6.5, 2.0),
    "2 x D435i (both 30 Hz | both 30 Hz | front one 15 Hz | front one 6 Hz | off)": (3.8, 3.8, 1.9, 1.5, 0.0),
    "router RUT241, switch (WiFi and LTE | same | idle)": (3.5, 3.5, 2.5, 2.5, 2.0),
    "2 x CAN, IMU, receiver": (1.5, 1.5, 1.5, 1.5, 0.6),
    "light seams (40 % | 40 % | 10 % by day | breathing 5 % | off)": (7.9, 7.9, 2.0, 1.0, 0.0),
    "head and tail lights (50 % | 50 % | off by day)": (6.0, 6.0, 0.0, 0.0, 0.0),
    "contactor coil, relays (no driver | driver holds at 45 % PWM after 0.2 s: 1/5 of 7 W, est)": (7.0, 1.9, 1.9, 1.9, 0.0),
    "mast servo, amplifier (powered | powered | servo torque off, amplifier shut down)": (1.5, 1.5, 0.4, 0.4, 0.0),
    "4 actuators, electronics (est; parked: contactor open)": (12.0, 12.0, 12.0, 12.0, 0.0),
}
EFF = 0.90                                                         # converters


def copper(T):
    """Copper loss of one actuator at the output torque T, N m."""
    return 1.5 * R_PH * (T / KT * math.sqrt(2)) ** 2


def power():
    L = list(LOADS.values())
    full, today, sleep, stand, park = (sum(q[k] for q in L[:-1]) / EFF + L[-1][k] for k in range(5))
    use = CAP_WH * .92
    print(f"battery {CAP_WH:.0f} Wh (2 x 13S3P 5 Ah), usable {use:.0f} Wh")
    print(f"{'consumer, W':97s}{'all on':>8s}{'today':>8s}{'sleeping':>9s}{'awake':>8s}{'parked':>8s}")
    for k, q in LOADS.items():
        print(f"{k:97s}{q[0]:8.1f}{q[1]:8.1f}{q[2]:9.1f}{q[3]:8.1f}{q[4]:8.1f}")
    print(f"{'from the bus (converters 90 %)':97s}{full:8.1f}{today:8.1f}{sleep:9.1f}{stand:8.1f}{park:8.1f}")
    print(f"standing: today {use / today:.0f} h, sleeping {use / stand:.0f} h; parked {use / park / 24:.1f} days")
    for name, idle in (("as the software runs today", today), ("sleeping, not shown yet", sleep)):
        for v in (1.0, 1.5, 2.0):
            Froll = 0.025 * M_R * G + .5 * 1.2 * .6 * .29 * v ** 2 # treaded rubber on asphalt, air
            T = Froll * S.R / 2000 + 1.0                           # per wheel, 1 N m friction in the actuator
            w = v / (S.R / 1000)
            p = idle + 2 * (T * w + copper(T))
            print(f"{name}: {v} m/s {p:.0f} W, {use / p:.1f} h, {use / p * v * 3.6:.0f} km")
    # stairs
    idle = full                                                    # everything on while climbing
    hold = 2 * copper(60) + 2 * copper(40) + 2 * 40 * .5 + 33
    pk = 2 * copper(120) + 2 * copper(80) + 2 * 120 * 1.0 + idle
    print(f"stairs: average {hold + idle:.0f} W, one floor of 18 steps in 80 s: {(hold + idle) * 80 / 3600:.0f} Wh, {use / ((hold + idle) * 80 / 3600):.0f} floors; peak {pk:.0f} W (2 x 120 N m, 2 x 80 N m)")
    Rp = 13 * .022 / 3 + .035                                      # cells 22 mOhm, strips, BMS, fuse, leads
    U0 = 13 * 3.6
    Ibat = (U0 - math.sqrt(U0 ** 2 - 4 * pk * Rp / 2)) / Rp
    row("climbing peak", "both packs", "current of one pack against the BMS", Ibat / 2, 60.0, "A", need=1.5)
    row("climbing peak", "cells 50S", "current per cell, against the 25 A of the data sheet", Ibat / 2 / 3, 25.0, "A", need=1.5)
    row("climbing peak", "contactor SW60B", "current, 80 A continuous", Ibat, 80.0, "A", need=1.2)
    row("stairs, average", "WAGO 221-615, one way", "current of the whole robot through one way, 41 A continuous (peaks of a few seconds are heat, not a limit)", (hold + idle) / 44.0, 41.0, "A", need=1.5)
    row("climbing peak", "10 AWG from the contactor", "current for seconds; 50 A continuous x 2.2", Ibat, 110.0, "A", need=1.2)
    row("climbing peak", "one pack alone, torque limited to 80 N m", "current against the BMS", (4 * copper(80) + 160 + idle) / (U0 - 4), 60.0, "A", need=1.2)
    row("climbing peak", "bus", "voltage under load, empty battery (3.2 V per cell)", 13 * 3.2 - Ibat * Rp / 2, 30.0, "V", need=1.15, inverse=True)
    t2 = S.torque_limit(2.0 / (S.R / 1e3) * 60 / 2 / math.pi, 13 * 3.2 - 3)
    row("2 m/s, empty battery", "drive actuators", "torque that the voltage still allows", t2, 40.0, "N m", need=1.5, inverse=True)
    row("regen", "charge current of one pack", "full stop from 2 m/s in 1 s, all into one pack", .5 * M_R * 1.3 * 4 / 1 / 50, 30.0, "A", need=1.5)
    Es = .5 * M_R * 1.3 * 4
    row("regen, battery full", "HS50 2.2 R", "energy of one stop from 2 m/s, against 5 x 50 W for 5 s", Es, 1250.0, "J", need=2.0)
    row("regen, battery full", "ODrive clamp", "current at 56 V through 2.2 R", 56 / 2.2, 80.0, "A", need=1.5)
    C = 2200e-6 + 4 * 1000e-6                                      # own capacitor + four actuators (assumed)
    row("pre-charge", "HS50 47 R", f"energy per start, {5 * 47 * C:.1f} s", .5 * C * 54.6 ** 2, 1250.0, "J", need=2.0)
    row("12 V", "D42V110F12", "all loads at once, 12 V side", 12 * 6.0 + 12 * 2.0, 12 * 9.0, "W", need=1.1)
    row("fuse", "converters, 15 A", "current at 40 V", (12 * 9 + 24 * 4) / .9 / 40, 15.0, "A", need=1.5)
    for a, b, w in wiring.check():
        row("wiring.py", a[:40], f"too small: {b}, {w}", 2.0, 1.0, "-")
    return hold + idle


HI = 13.0                                                          # W/m2K inside the housing of the computer: a small fan stirs, and radiation


def plate_heat(src, covered, Ta, sheet=None, ts=0.0, step=6.0):
    """Left plate as a sheet that conducts in its plane, with the spreader (sheet, ts mm) screwed onto it: temperatures at the sources. Both sides give heat to the air next to them (h 8 W/m2K: convection and radiation of
    black anodise), outside only where nothing stands on it; the air in the bowl loses it through the wheel (0.53 m2), the air inside the body through pan, belt and faces
    (0.15 m2 per plate) and by draught, as the body is open at the top and along the arms: 2 W/K per plate, a third of what a chimney 0.3 m high with 0.02 m2 gives at 10 K."""
    import scipy.sparse as sp
    from scipy.sparse.linalg import spsolve
    pl = built()[0]["plate_L"].shape
    V, F = pl.tessellate(.3)
    V = np.array([v.toTuple() for v in V])
    T = V[np.array(F)]
    T = T[(abs(T[:, :, 1] - I.PL_OUT) < .01).all(1)][:, :, (0, 2)]
    g = shapely.unary_union([shapely.Polygon(t) for t in T]).buffer(.01)
    xs, zs = np.arange(-279, 280, step), np.arange(-180, 280, step)
    X, Z = np.meshgrid(xs, zs, indexing="ij")
    pl_, sp_ = shapely.contains_xy(g, X, Z), shapely.contains_xy(sheet, X, Z) if ts else np.zeros(X.shape, bool)
    thin = np.any([shapely.contains_xy(shapely.Polygon(p), X, Z) for p in B.POCKETS], axis=0)
    on, tk = pl_ | sp_, (5.0 - B.D_POCKET * thin) * pl_ + ts * sp_
    idx = np.full(X.shape, -1)
    idx[on] = np.arange(on.sum())
    n = on.sum()
    free = ~shapely.contains_xy(covered, X, Z)
    h, a = 8.0, (step / 1000) ** 2
    bowl, room = n, n + 1
    r, c, v, b = [], [], [], np.zeros(n + 2)

    def tie(i, j, G_):
        r.extend((i, j, i, j)); c.extend((i, j, j, i)); v.extend((G_, G_, -G_, -G_))
    for d in ((1, 0), (0, 1)):
        u, w = (slice(0, X.shape[0] - d[0]), slice(0, X.shape[1] - d[1])), (slice(d[0], None), slice(d[1], None))
        for i, j, t in zip(idx[u].ravel(), idx[w].ravel(), np.minimum(tk[u], tk[w]).ravel()):
            if i >= 0 and j >= 0:
                tie(i, j, 160.0 * t / 1000)
    for i, f in zip(idx[on], free[on]):
        tie(i, room, h * a)
        if f:
            tie(i, bowl, h * a)
    for i, UA in ((bowl, .53 / (1 / 6 + 1 / 8)), (room, .15 / (1 / 6 + 1 / 8) + 2.0)):
        r.append(i); c.append(i); v.append(UA); b[i] += UA * Ta
    for (x0, x1, z0, z1), Q, air in src:
        m = on & (X > x0) & (X < x1) & (Z > z0) & (Z < z1)
        b[idx[m]] += Q / m.sum()
        b[bowl] += air
    t = spsolve(sp.csr_matrix((v, (r, c)), shape=(n + 2, n + 2)), b)
    return [t[idx[on & (X > x0) & (X < x1) & (Z > z0) & (Z < z1)]].max() for (x0, x1, z0, z1), _, _ in src], t[bowl], t[room]


def heat(avg):
    """Still air at 40 C, robot standing."""
    sho = B.tile2(*B.SHO_R, *B.SHO)
    pk = shapely.Polygon(B.arc(232, -139, -41) + B.arc(160, -41, -139))
    top, bot = B.tile2(B.R0_, B.RC1, *B.TOP), B.tile2(B.R0_, B.R_BOT, *B.BOT)
    cover = shapely.unary_union([pk, sho, top, bot, shapely.Point(0, 0).buffer(60)])
    z = B.Z_J
    U = 1 / (1 / HI + .0013 / .2 + 1 / 8.0)                         # housing, inside to outside through its plastic
    Aw, Af, qa = .038 + .027, .021, 5.0 + 2.5 + 1.0                # walls and cover toward the bowl, floor beyond the plate toward the body; W of carrier board, router, adapters
    for name, qm, need in (("15 W, as the software runs", 15.0, 1.15), ("25 W for hours", 25.0, 1.0)):
        (tn, _), tb, tr = plate_heat([((-22.5, 22.5, z + 4, z + 44), qm, qa), ((-40, 26, -112, -75), 0.5, 1.5)], cover, 40.0)      # the contactor holds with 2 W
        tj = tn + qm * (.04e-3 / .8 / 1.8e-3 + .008 / 160 / 1.8e-3 + .001 / 3.0 / 1.6e-3 + .131)      # paste, block, gap pad, module (NVIDIA: 0.131 K/W junction to case)
        row("40 C, still air", "Jetson NX, junction", f"{name}: plate {tn:.0f} C, bowl {tb:.0f} C, body {tr:.0f} C; it slows down at 99", tj, 99.0, "C", need=need)
        ti = (qa + U * (Aw * tb + Af * tr)) / (U * (Aw + Af))
        row("40 C, still air", "air in the computer's housing", f"{name}: NVMe 70 C, router 75 C; the 60 C of the J401's data sheet at {40 + 60 - ti:.0f} C outside", ti, 70.0, "C", need=1.0)
    (tn, tc), tb, tr = plate_heat([((-22, 60, 77, 109), 9.0, 1.0), ((-33, 33, -115, -66), 1.5, 0.5)], cover, 40.0)
    row("40 C, still air", "converters on the right plate", f"plate under them, 10 W of losses, bowl {tb:.0f} C", tn, 70.0, "C", need=1.1)
    i = avg / 46.0
    qc = 39 * .022 * (i / 3) ** 2 + 3.0
    row("40 C, stairs, one pack", "cells", f"end temperature after climbing until empty at {i:.0f} A, 40 % of the heat leaves", 40 + .6 * qc * 14.0 / i * 3600 / (2.73 * 1000), 80.0, "C", need=1.2)


def loads_on_top():
    """Centre of mass: empty, with the drawers loaded, with the rear bay full; the robot stands up by itself if it is at least 15 mm below the axle."""
    from assemble import build, masses
    P, _, _ = build(["wheel", "arm", "body"], verbose=False)
    _, b, t = masses(P)
    M, zc = t["mass"], t["com_mm"][2]
    zl, zd = 67.0, -140.0                                          # middle of the loads: rear bay (1.1 l) filled evenly, drawers
    low = lambda *w: -(M * zc + sum(m * z for m, z in w)) / (M + sum(m for m, _ in w))
    m = M * (-15.0 - zc) / (zl + 15.0)
    a, b = B.CARGO["bay"], B.CARGO["drawer"]
    for w, need, q in (("no cargo", 20.0, ()), (f"{a:.0f} kg in the rear bay, drawers empty", 15.0, ((a, zl),)), (f"{a:.0f} kg in the rear bay, {b:.0f} kg in one drawer", 15.0, ((a, zl), (b, zd)))):
        row("limit of use", "centre of mass below the axle", w, low(*q), need, "mm", 1.0, inverse=True)
    print(f"robot {M:.2f} kg, centre of mass below the axle: empty {low():.1f} mm, {PAYLOAD:.0f} kg in each drawer {low((2 * PAYLOAD, zd)):.1f} mm; rear bay: up to {m:.1f} kg keep it 15 mm below, "
          f"1.1 kg (full of things as heavy as water) {low((1.1, zl)):.1f} mm, 2 kg {low((2.0, zl)):.2f} mm")


# ------------------------------------------------------------------------------------------------ finite elements
def fea_cases():
    P, J, _ = built(("wheel", "arm", "body"))
    out = []
    pl = P["plate_L"].shape
    hub = tube(26.0, 58.0, (0, 45, 0), (0, 60, 0))                 # actuator and snout flange clamp the plate between them
    seats = [(j.seat[0], j.seat[2]) for j in J.values() if j.name.startswith(("pan_screw_L", "deck_screw_L")) and j.seat[1] > 0]
    near = lambda x, z, r: np.min([np.hypot(x - a, z - b) for a, b in seats], axis=0) < r
    fixed = lambda x, y, z: near(x, z, 5.5) & (y < 60.01)
    # LC1-LC3 and LC6 leave the plate below 50 MPa: there the tapped M3 holes are closed, for the size of the mesh. The far plate has all of them
    m3 = [cyl(1.51, (j.seat[0], 60, j.seat[2]), (j.seat[0], 65, j.seat[2])) for j in J.values() if j.d == 3 and "plate_L" in j.members]
    s1 = solid(pl.fuse(hub, *m3))
    face = lambda x, y, z: y < 45.01
    skip = lambda x, y, z: near(x, z, 9.0) | (np.hypot(x, z) < 60.0) | (y < 59.9)

    def on_hub(F, M):
        ld = [(face, tuple(F))]
        for a, m in zip(np.eye(3), M + np.cross((0, 20.0, 0), F)):  # loads act on the face at y 45
            if abs(m) > 1:
                ld.append((face, ("torque", (0, 45, 0), tuple(a), float(m))))
        return ld
    for n, F, at in (("LC1", (0, 0, 3 * M_R * G), "down"), ("LC2", (-1000.0, 0, 0), "front"), ("LC3 out", (0, 400.0, .7 * M_R * G), "down"), ("LC3 in", (0, -400.0, .7 * M_R * G), "down")):
        out.append(dict(name=f"side plate {n}", shape=s1, mat="al", fixed=fixed, loads=on_hub(*contact(F, at=at)), h=9.0, skip=skip))
    out.append(dict(name="side plate LC6 axial", shape=s1, mat="al", fixed=fixed, loads=[(face, (0, -I.LOADS["LC6 fall on the side"]["F"], 0))], h=9.0, skip=skip))
    # far plate alone, everything on the actuator's ring as if there were no trunnion, at the worst of all arm angles: calc_plate.py finds it (LC7b: the state of LC7, less severe)
    import calc_plate as CP
    c = (-S.PIVOT_X, 0)
    s2 = solid(pl.intersect(box(-400, 30, 0, 100, -400, 400)).fuse(tube(44.0, 59.0, (c[0], 45, 0), (c[0], 60, 0))))
    top, ft = lambda x, y, z: (y < 45.01) & (np.hypot(x - c[0], z) < 60), lambda x, y, z: fixed(x, y, z) | ((np.hypot(x, z) < 58) & (y < 60.01))
    sk = lambda x, y, z: near(x, z, 9.0) | (np.hypot(x, z) < 62) | (np.hypot(x - c[0], z) < 60.0)
    for n, a, t in (("LC5", -35.0, 1.0), ("LC7", 5.0, 0.0)):
        v = next(CP.on_ring(F, at) for F, at, tag, _ in CP.states(n, [a]) if tag[1:] == (t, -46.0, -1))
        ld = [(top, tuple(v[:3]))] + [(top, ("torque", (c[0], 45, 0), tuple(d), 1000 * m)) for d, m in zip(np.eye(3), v[3:]) if abs(m) > .01]
        out.append(dict(name=f"far plate {n}, arm at {a:.0f} deg, no trunnion", shape=s2, mat="al", fixed=ft, loads=ld, h=7.0, skip=sk))
    # near plate: force on the seat of the trunnion's bearing
    Fr = climbing()
    s0 = solid(pl.fuse(*m3))
    seat = lambda x, y, z: abs(np.hypot(x - S.PIVOT_X, z) - 14.05) < .3
    for n, f in (("x", (Fr, 0, 0)), ("z", (0, 0, Fr))):
        out.append(dict(name=f"side plate LC7 at the trunnion, along {n}", shape=s0, mat="al", fixed=fixed, loads=[(seat, f)], h=9.0, skip=lambda x, y, z: near(x, z, 9.0) | (np.hypot(x - S.PIVOT_X, z) < 15.0)))
    # mast box: the mast up, 5 g sideways (y) and forward (x), as force and moment on the four screws of the guide block
    mb = solid(P["mast_box"].shape.fuse(*[P[f"lug_pad_{n}"].shape for n in ("F0", "F1", "R0", "R1")]))
    g = B.GUIDE_AT
    pick = lambda x, y, z: (x < -B.XB[0] + .1) & (np.min([np.hypot(y - a, z - b) for a, b in g], axis=0) < 5.0)
    hold = lambda x, y, z: (abs(abs(x) - B.X_LUG) < .1) & (np.hypot(abs(y) - B.MAST_AT[0], abs(z) - B.MAST_AT[1]) < 4.5)
    ns = lambda x, y, z: (np.hypot(abs(y) - B.MAST_AT[0], abs(z) - B.MAST_AT[1]) < 6.0) | (np.min([np.hypot(y - a, z - b) for a, b in g], axis=0) < 6.0)
    F, z = 5 * .75 * G, 330.0                                      # moving mass + guide, servo
    for n, f, t in (("x", (F, 0, 0), ((0, 1, 0), F * (z - 198))), ("y", (0, F, 0), ((1, 0, 0), -F * (z - 198)))):
        out.append(dict(name=f"mast box, 5 g along {n}, mast up", shape=mb, mat="al", sf=1.5 * 276 / SY["al5052"], fixed=hold, loads=[(pick, f), (pick, ("torque", (-63, 0, 198), *t))], h=5.0, skip=ns))
    return out


def main():
    frame()
    climbing()
    camera_gap()
    packs()
    up, f = mast()
    printed_heads()
    drawers()
    avg = power()
    interconnect(avg)
    heat(avg)
    loads_on_top()
    print(f"\n{'case':24s}{'part':42s}{'quantity':104s}{'value':>9s}{'allowed':>9s} unit    SF")
    bad = 0
    for c, p, q, v, a, u, sf, need in ROWS:
        ok = sf >= need
        bad += not ok
        print(f"{c:24s}{p:42s}{q[:103]:104s}{v:9.1f}{a:9.1f} {u:5s}{sf:6.2f}{'' if ok else '  < ' + str(need)}")
    print(f"mast up in {up:.1f} s; {len(ROWS)} checks and {len(wiring.W)} wires, {bad} below their minimum; lowest: " + ", ".join(f"{r[1]} {r[6]:.2f} (needs {r[7]})" for r in sorted(ROWS, key=lambda r: r[6] / r[7])[:4]))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
