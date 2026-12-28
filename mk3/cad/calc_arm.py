"""
Hand calculations of the arm module for iface.LOADS.   python3 mk3/cad/calc_arm.py
Prints case, part, value, allowable and safety factor. Exits non-zero for an unaccepted shortfall. fea_cases() hands the made
parts to fea.py. Units N, mm, MPa; moments N mm unless stated. The front arm stands for both (the rear one has the same parts, and
bearings instead of clutches).
"""
import functools
import json
import sys

import numpy as np

import arm as A
import iface as I
from base import *

G, MU = 9.81, 0.15
SY = dict(al=276.0, al7075=503.0, t6060=160.0, c45=340.0)
AS = {4: 8.78, 5: 14.2, 8: 36.6}                                    # stress areas
BOND = 5.0                                                          # MPa, epoxy or retaining compound: about a quarter of the lap shear strength
LC5 = I.LOADS["LC5 arm at peak torque"]
FN, FL, T = LC5["F_normal"], LC5["F_lateral"], LC5["T"] * 1e3
L, RT, YA = S.ARM_L, S.TIP_R, (A.Y0 + A.Y1) / 2                     # arm, tip wheel radius, tube axis |y|
FN = min(FN, T / L)                                                 # the actuator can not push harder than this
MU_TYRE = 0.9                                                       # polyurethane 86A on dry floor, upper end
LC7 = I.LOADS["LC7 whole weight on one wheel of one tip"]
W1, W1L, W1B = LC7["F"], LC7["F_lateral"], 515.0                   # LC7b: see weight()
ACCEPTED = {                                                        # below the minimum by decision of the project
    ("LC7", "one-way clutches", "one alone"): "two clutches share the shaft. Check engagement and torque sharing on the bench",
    ("LC7", "61902 trunnion", "static load"): "simultaneous full weight and side force is a design combination. Check the installed bearing reactions"}
ROWS, BEYOND = [], []


def row(case, part, what, val, allow, unit="MPa", need=1.5, inverse=False):
    sf = val / allow if inverse else allow / max(abs(val), 1e-9)
    ROWS.append((case, part, what, val, allow, unit, sf, need))


def preload(d, grade):
    return kernel.TORQUE[grade][d] * 1e3 / (0.2 * d)                # tightening torque, nut factor 0.2


def tube_section():
    b, h, t = A.Y1 - A.Y0, 2 * A.HW, A.WALL                         # y, z
    bi, hi = b - 2 * t, h - 2 * t
    Am = (b - t) * (h - t)
    return dict(A=b * h - bi * hi, In=(b * h ** 3 - bi * hi ** 3) / 12, Il=(h * b ** 3 - hi * bi ** 3) / 12, Am=Am, J=4 * Am ** 2 * t / (2 * (b + h - 2 * t)), b=b, h=h, t=t)


def twist(yw):
    """Moment about the tube's axis when the ground force is on the wheel at |y| = yw; the lateral force acts one wheel radius below."""
    return FN * abs(YA - yw) + FL * RT


@functools.lru_cache
def moving():
    """First and second mass moments (kg m, kg m2) of the front and rear arm about the pivot, and their mass."""
    P, J, _, _ = (A.build()[k] for k in ("parts", "joints", "links", "cutouts"))
    out = {}
    for sd, t in A.TAG.items():
        q = [p for p in P if p.body in (f"arm{t}", f"tip{t}")]
        mp = [mass_props(p) for p in q]
        d = [(m["mass"], math.hypot(m["com_mm"][0] - sd * S.PIVOT_X, m["com_mm"][2]) / 1e3) for m in mp]
        out[t] = (sum(m for m, _ in d), sum(m * r for m, r in d), sum(m * r * r for m, r in d))
    return out


def link():
    s = tube_section()
    Mt = max(twist(A.TW), twist(A.TW2))
    for x, what in ((A.S_TUBE[0] + A.PLUG, "end of the hub plug"), (A.S_TUBE[0] + 22.0, "plug screws, as if the plug were not there")):
        sb = FN * (L - x) * s["h"] / 2 / s["In"] + FL * (L - x) * s["b"] / 2 / s["Il"]
        tau = Mt / (2 * s["Am"] * s["t"])
        row("LC5", "tube 30 x 20 x 3", f"{what}: bending 2 axes + torsion", math.sqrt(sb ** 2 + 3 * tau ** 2), SY["t6060"])
    x = A.S_TUBE[0] + 22.0
    f = S.RS04["T_rated"] / S.RS04["T_peak"]
    row("fatigue", "tube 30 x 20 x 3", "40 N m reversed at the screw holes, Kt 2.5", f * FN * (L - x) * s["h"] / 2 / s["In"] * 2.5, 65.0, need=1.3)     # 6060-T66 at 1e8 cycles
    for x, l, n in ((A.S_TUBE[0] + A.PLUG, A.PLUG, "hub plug"), (A.S_TUBE[1], A.PLUG_T, "tip plug")):
        a, b = s["b"] - 2 * s["t"], s["h"] - 2 * s["t"]
        row("LC5", n, "bearing pressure on the tube if the bond is broken", 6 * FN * (L - x + l) / (a * l ** 2), SY["t6060"])
        row("LC5", n, "bond, torsion", Mt / (2 * a * b * l), BOND)
    E = 69e3
    x0 = L - A.S_TUBE[0] - A.PLUG
    dn = FN * x0 ** 3 / (3 * E * s["In"])
    dl = FL * x0 ** 3 / (3 * E * s["Il"])
    tw = Mt * (A.S_TUBE[1] - A.S_TUBE[0]) / (26e3 * s["J"])
    return dn, dl, math.degrees(tw)


def hub():
    p5, p8 = preload(5, "10.9"), preload(8, "8.8")
    row("LC5", "hub on the output", "slip torque of 9 x M5 10.9 on PCD 36, dowels ignored", 9 * p5 * MU * 18e-3, T / 1e3, "N m", inverse=True)
    row("LC5", "hub on the output", "3 dowels d6 alone, shear", T / 17.93 / 3 / (math.pi * 9), 400.0)
    row("LC5", "hub", "3 dowels d6 alone, bearing on 2.7 mm", T / 17.93 / 3 / (6 * 2.7), SY["al7075"])
    # the pivot is held by the actuator's output bearing (|y| ~ 27, assumed) and the trunnion
    yb, yt = 27.0, I.PL_OUT - 3.0
    Fr = 0.0
    for yw in (A.TW, A.TW2):
        for sl in (1, -1):                                          # sense of the lateral force
            Fr = max(Fr, math.hypot(FL * L / (yt - yb), (FN * (yw - yb) + sl * FL * RT) / (yt - yb)))
    b = A.COTS["61902"]
    row("LC5", "61902 trunnion", "static load, both forces at once", Fr, b["C0"], "N")
    n = 2.0                                                         # cycles per minute of +-30 deg, all day
    row("5000 h", "61902 trunnion", "revolutions carried at LC5", (b["C"] / Fr) ** 3 * 1e6, 5000 * 60 * n * 2 / 6, "rev", 1.0, inverse=True)
    D, d = 15.0, 9.0
    M = Fr * (yt - A.Y1)
    row("LC5", "journal", "bending at the hub face", 32 * M * D / math.pi / (D ** 4 - d ** 4), SY["c45"])
    row("LC5", "journal screw M8", "gapping: moment that opens the joint", p8 * (D ** 2 + d ** 2) / (8 * D) / 1e3, M / 1e3, "N m", inverse=True)
    return Fr, FL * L / (yt - yb)


def ring():
    p4 = preload(4, "8.8")
    row("LC5", "actuator on its ring", "slip torque of 10 x M4 8.8 on PCD 106", 10 * p4 * MU * 53e-3, T / 1e3, "N m", inverse=True)
    M = math.hypot(FN * (max(A.TW, 0) + I.PL_IN), FL * L)
    row("LC5", "actuator on its ring", "screw tension at the far plate, trunnion ignored", 4 * M / (10 * 106.0), p4, "N")
    row("LC5", "actuator on its ring", "10 x M4 long shanks: slip under the shear force", math.hypot(FN, FL), MU * 10 * p4, "N")
    row("tightening", "M4 in the RS04 housing", "thread shear, 5 mm", p4 / (math.pi * 4 * 0.75 * 5.0), 0.6 * 170, need=1.25)             # housing assumed 170 MPa yield, vendor gives none
    p5 = preload(5, "10.9")
    row("tightening", "M5 in the RS04 output", "thread shear, 6 mm", p5 / (math.pi * 5 * 0.75 * 6.0), 0.6 * 276, need=1.25)
    row("tightening", "ring under 10 x M4", "compression of the bosses", p4 / (math.pi * (A.R_BOSS ** 2 - 2.25 ** 2)), SY["al"])


def tip_threads(overlap=A.BOND_L):
    """Geometric M8 engagement at each tip, outer and inner. All lengths in mm.

    A countersunk length starts at the head face. The inner skate boss
    projects beyond the end of the shaft. Its projection adds to the grip.
    """
    if not math.isfinite(overlap) or not 0 < overlap <= A.INNER_BOSS_L:
        raise ValueError("inner boss overlap")
    outer = A.TIP_M8_L - (A.SKATE_HEAD + A.SKATE_LAND)
    inner = outer - (A.INNER_BOSS_L - overlap)
    rear = A.TIP_M8_L - (A.TW + A.OMNI["t"] / 2 - A.YM - A.SH_L / 2)
    if min(outer, inner, rear) <= 0:
        raise ValueError("no tip thread engagement")
    return dict(F0=outer, F1=inner, R0=rear, R1=rear)


def inner_bond_min(torque_Nm, side_N, factor=1.5, shear_MPa=BOND):
    """Uniform 15 mm cylindrical lap with combined torsion and axial shear."""
    if (not all(math.isfinite(x) for x in (torque_Nm, side_N, factor, shear_MPa))
            or min(factor, shear_MPa) <= 0):
        raise ValueError("inner bond assumptions")
    return factor * math.hypot(torque_Nm * 1000 / 7.5, side_N) / (math.pi * 15 * shear_MPa)


def tip():
    yb = [A.YM + 8.0, A.YM - 8.0]                                   # clutches side by side (rear: 6202 at +-10.5)
    c, o = A.COTS["csk"], A.COTS["6202"]
    for yw in (A.TW,):                                              # the two wheels are symmetric about the housing
        r1 = (FN * (yw - yb[1]) + FL * RT) / (yb[0] - yb[1])
        r2 = r1 - FN
        row("LC5", "CSK15-2RS clutch", "static load, all force on one wheel", 0.6 * r1 + 0.5 * FL, c["C0"], "N") if 0.6 * r1 + 0.5 * FL > r1 else row("LC5", "CSK15-2RS clutch", "static load, all force on one wheel", r1, c["C0"], "N")
        r3 = (FN * (yw - A.YM + 10.5) + FL * RT) / 21.0
        row("LC5", "6202 rear tip", "static load, all force on one wheel", r3, o["C0"], "N")
        n = 2.0 / (2 * math.pi * RT / 1e3) * 60
        f = S.RS04["T_rated"] / S.RS04["T_peak"] * 1.5              # held at the actuator's rated torque, shocks 1.5
        row("2 m/s", "CSK15-2RS clutch", f"L10 at {f * r1:.0f} N, one wheel carries all, {n:.0f} rpm", (c["C"] / f / r1) ** 3 * 1e6 / 60 / n, 5000.0, "h", 1.0, inverse=True)
        row("2 m/s", "6202 rear tip", f"L10 at {f * r3:.0f} N", (o["C"] / f / r3) ** 3 * 1e6 / 60 / n, 5000.0, "h", 1.0, inverse=True)
        M = FN * (yw - A.YM - A.HB) + FL * RT
        D, d = 15.0, 6.8
        row("LC5", "tip shaft", "bending at the bearing, tapped section", 32 * M * D / math.pi / (D ** 4 - d ** 4), SY["c45"])
        row("fatigue", "tip shaft", "rotating bending at the rated load, Kt 1.8", 1.8 * f * 32 * M * D / math.pi / (D ** 4 - d ** 4), 180.0)
    Tw = MU_TYRE * FN * RT / 1e3
    row("LC5", "one-way clutches", f"both, against the friction torque of a mu {MU_TYRE} floor", 2 * c["torque"], Tw, "N m", 2.0, inverse=True)
    row("LC5", "one-way clutches", "one alone", c["torque"], Tw, "N m", 1.3, inverse=True)
    row("LC5", "clutch in the housing", "bond 35 x 32, torque + axial", math.hypot(Tw * 1e3 / 17.5, FL) / (math.pi * 35 * 32), BOND)
    row("LC5", "skate boss on the shaft", f"bond 15 x {A.BOND_L:g}, inner wheel", math.hypot(Tw * 1e3 / 7.5, FL) / (math.pi * 15 * A.BOND_L), BOND)
    p8 = preload(8, "10.9")
    threads = tip_threads()
    front = min(threads["F0"], threads["F1"])
    # Preserve the smaller historical allowance on the rear shaft.
    rear = min(10.5, threads["R0"], threads["R1"])
    row("tightening", "M8 in the tip shaft", f"thread shear, {front:g} mm in C45", p8 / (math.pi * 8 * 0.75 * front), 0.577 * SY["c45"])
    row("tightening", "M8 in the rear tip shaft", f"thread shear, {rear:g} mm credited in CF53", preload(8, "8.8") / (math.pi * 8 * 0.75 * rear), 0.577 * SY["c45"])
    row("tightening", "skate wheel core", "M8 clamp on the web between the bearing seats", p8 / (math.pi * (11 ** 2 - 5.5 ** 2)), 170.0)
    omni("LC5", FN, f"{FN:.0f} N", 1.5)
    p5 = preload(5, "8.8")
    row("LC5", "omni-wheel on its boss", "3 x M5: slip under the lateral force's moment", 3 * p5 * MU, FL * RT / 12.7, "N", inverse=True)


BULGE = ((0, .282, .87, 2.192, 4.692, 7.997, 12.055, 16.803, 22.215, 28.267, 34.978, 42.431), (0, .003, .010, .027, .064, .116, .187, .275, .377, .490, .610, .738))      # finite elements, one roller on flat ground: F / E in mm2 -> mm that the tread's ends move out


def omni(lc, F, word, need):
    """One rear wheel alone, all on one roller: pin in the slots of the middle plate, bronze sleeve over it with play, tread. Two beams that touch only where the sleeve presses; load in the middle, off it and near the end."""
    o, q, (d, l), n, x1 = A.OMNI, A.ROLLER, A.ROLLER["pin"], 61, (A.OMNI["room"] + A.ROLLER["pin"][1] / 2) / 2
    x = np.linspace(-x1, x1, n)
    h, on, play, D = x[1] - x[0], np.abs(x) <= q["sleeve"] + 1e-9, (q["bore"] + .03 - d) / 2, q["od"]
    e = np.array([[12, 6 * h, -12, 6 * h], [6 * h, 4 * h * h, -6 * h, 2 * h * h], [-12, -6 * h, 12, -6 * h], [6 * h, 2 * h * h, -6 * h, 4 * h * h]]) / h ** 3
    EI, Z = (205e3 * math.pi / 64 * d ** 4, 110e3 * math.pi / 64 * (D ** 4 - q["bore"] ** 4)), (math.pi / 32 * d ** 3, math.pi / 32 * (D ** 4 - q["bore"] ** 4) / D)
    K = np.eye(4 * n) * 1e-6
    for i in range(n - 1):
        K[2 * i:2 * i + 4, 2 * i:2 * i + 4] += EI[0] * e
        if on[i] and on[i + 1]:
            K[2 * n + 2 * i:2 * n + 2 * i + 4, 2 * n + 2 * i:2 * n + 2 * i + 4] += EI[1] * e
    K[0, 0] += 1e9
    K[2 * n - 2, 2 * n - 2] += 1e9
    top = [0.0, 0.0, 0.0]
    for off in (0.0, 5.0, 8.0):
        w, act, c = on * np.exp(-((x - off) / 4.0) ** 2), on.copy(), 2e5 * h
        for _ in range(25):
            M, f = K.copy(), np.zeros(4 * n)
            f[2 * n::2] = F * w / w.sum()
            i = 2 * np.flatnonzero(act); j = i + 2 * n
            M[i, i] += c; M[j, j] += c; M[i, j] -= c; M[j, i] -= c
            f[i] -= c * play; f[j] += c * play
            u = np.linalg.solve(M, f)
            new = on & (u[2 * n::2] - u[:2 * n:2] - play > 0)
            if (new == act).all():
                break
            act = new if new.any() else act
        for k in (0, 1):
            v = u[2 * n * k:2 * n * (k + 1)]
            m = [abs(EI[k] * (e[1] @ v[2 * i:2 * i + 4])) for i in range(n - 1) if k == 0 or on[i] and on[i + 1]]
            top[k] = max(top[k], max(m) / Z[k])
        top[2] = max(top[2], 1e9 * abs(u[0]), 1e9 * abs(u[2 * n - 2]))
    row(lc, "omni-wheel, one alone", f"pin 1/8 inch hardened, bending: {word}", top[0], 1250.0, need=need)     # 3,200 lb in double shear -> 1,500 MPa tensile, yield at least 0.85 of it
    row(lc, "omni-wheel, one alone", "roller's sleeve CuSn8, bending", top[1], 280.0, need=need)
    row(lc, "omni-wheel, one alone", "pin in the slot of the middle plate, bearing pressure", top[2] / d / (l / 2 - o["room"]), 195.0, need=need)      # the vendor does not state the alloy: 5052-H32
    row(lc, "omni-wheel, one alone", f"bond of the tread, friction {MU_TYRE} along the roller", MU_TYRE * F / (math.pi * D * 2 * q["pu"]), 5.0, need=need)
    if lc != "LC8":                                                 # the roller must turn: the ends must not reach the plates, with the sleeve against one side; soft end of 86A
        row(lc, "omni-wheel, one alone", "the tread's end moves out, room to the plate", float(np.interp(F / 14.0, *BULGE)), q["sleeve"] - q["pu"], "mm", 1.2)
        row(lc, "omni-wheel, one alone", "pin, fatigue, from zero to full load at each turn", top[0] / 2 / (1 - top[0] / 2 / 1500.0), 400.0, need=need)


def output_bearing():
    """61810 in the vendor's STEP file: C0 4.15 kN (SKF 2RZ), open 5.8 (Timken), 6.8 (SKF). Loads: tilt.json, the worst state that calc_plate.py finds, bearing rigid or with play."""
    from calc_plate import bearing_errors
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "tilt.json")) as f:
        table = json.load(f)
    errors = bearing_errors(table)
    if errors:
        raise ValueError(f"stale or invalid tilt.json for {', '.join(errors)}. Run calc_plate.py again")
    for lc, (P, H, eq, r, a, M) in table.items():
        if H > max(LC7["F_lateral"], 90.0) and lc == "LC5":
            BEYOND.append(f"beyond what is allowed, not judged: 61810 in the RS04, {P:.0f} N and {H:.0f} N sideways on a tip: {eq:.0f} N of 4150 N, factor {4150 / eq:.2f}. The control keeps the side force below 90 N; "
                          f"{H:.0f} N was a guess before any simulation. All other rows of LC5 take it")
            continue
        row(lc, "61810 in the RS04", f"{P:.0f} N and {H:.0f} N sideways on a tip: static load, {r:.0f} N across, {a:.0f} N along, {M:.0f} N m of tilting; C0 of a sealed one, not known which it is", eq, 4150.0, "N", 1.0)


def trunnion_peak(P, H, wheels, yb, yt):
    """Exact radial reaction over all admissible arm-plane angles and both lateral signs.

    About the output bearing, the bending moment in the x,z plane is the sum
    of a fixed vector of length H*L and a rotating vector with signed length
    (yw-yb)*P + sign*H*RT. The triangle bound is attained at the axial load:
    use the lateral sign of yw-yb. The axial load always satisfies |My| <= T.
    """
    if not (math.isfinite(P) and P >= 0 and math.isfinite(H) and H >= 0
            and math.isfinite(yb) and math.isfinite(yt) and yt > yb):
        raise ValueError("load magnitudes or bearing span")
    offsets = [abs(y - yb) for y in wheels]
    if not offsets or not all(map(math.isfinite, offsets)):
        raise ValueError("wheel offsets")
    return (P * max(offsets) + H * (L + RT)) / (yt - yb)


def lc7_limits():
    """One-point LC7 sizing targets. Keep the assumed output bearing centre explicit."""
    yb, yt = 27.0, I.PL_OUT - 3.0
    P, H = W1, W1L
    C0 = A.COTS["61902"]["C0"]
    C = A.COTS["csk"]["torque"]
    reach = max(abs(y - yb) for y in (A.TW, A.TW2))
    torque = MU_TYRE * P * RT / 1e3
    reaction = trunnion_peak(P, H, (A.TW, A.TW2), yb, yt)
    return dict(load_N=P, side_N=H, centre_mm=yb, span_mm=yt-yb, offset_mm=reach,
                trunnion_N=reaction, trunnion_C0_min_N=1.5 * reaction,
                side_at_full_load_N=(C0 * (yt-yb) / 1.5 - P * reach) / (L+RT),
                load_at_full_side_N=(C0 * (yt-yb) / 1.5 - H * (L+RT)) / reach,
                clutch_demand_Nm=torque, single_min_Nm=1.3 * torque,
                mu_at_unit_factor=C * 1e3 / (P * RT), mu_at_target=C * 1e3 / (1.3 * P * RT),
                largest_share_at_pair_target=min(1., C / (2. * torque)))


def weight():
    """LC7: the whole weight on one wheel of one tip, in any direction in the arm's plane that the actuator can hold (T / L across the arm), and the
    side force of iface.py. LC5 alone is what the motor can push; along the arm the weight is not limited by it.
    LC7b: the largest force in simulated climbs, for a moment, at least 1.2: 514 N along the arm (15 Hz low-pass; 100 mm kerb at 20 deg, 4 kg of
    cargo), all of it on the outer wheel; the inner one had 388 N at most, which LC7 covers. 19 kerbs of 80 ... 150 mm, up and down, 0 ... 30 deg
    to either side, gave these numbers and at most 79 N sideways, never together with the largest weight (38 N there). Front tip only: the rear one
    had 231 N at most. Limit of use: the robot climbs forwards only (it turns round first); the rear tip is not designed for LC7b."""
    s, c, o, b = tube_section(), A.COTS["csk"], A.COTS["6202"], A.COTS["61902"]
    yb, yt, x = 27.0, I.PL_OUT - 3.0, A.S_TUBE[0] + 22.0
    p8 = preload(8, "10.9")
    face = lambda r0, r1=11.0: 2 / 3 * (r1 ** 3 - r0 ** 3) / (r1 ** 2 - r0 ** 2) / 1e3               # friction radius of a ring, m
    for lc, P, wheels, need in (("LC7", W1, (A.TW, A.TW2), 1.5), ("LC7b", W1B, (A.TW,), 1.2)):
        tube = (0.0,)
        trun = trunnion_peak(P, W1L, wheels, yb, yt)
        for a in np.linspace(math.acos(min(1.0, T / L / P)), math.pi / 2, 40):
            f = np.array([-math.sin(a), 0, math.cos(a)])            # x along the arm, y the axle, z across the arm
            for yw in wheels:
                for sl in (1, -1):
                    F, p = P * f + (0, sl * W1L, 0), np.array([L, yw, 0]) - RT * f
                    Mx, My, Mz = np.cross(p - (x, YA, 0), F)
                    sig = abs(My) * s["h"] / 2 / s["In"] + abs(Mz) * s["b"] / 2 / s["Il"] + abs(F[0]) / s["A"]
                    tube = max(tube, (math.sqrt(sig ** 2 + 3 * (Mx / (2 * s["Am"] * s["t"])) ** 2), math.degrees(a)))
        row(lc, "tube 30 x 20 x 3", f"plug screws, plug ignored, weight {90 - tube[1]:.0f} deg off the arm's axis", tube[0], SY["t6060"], need=need)
        row(lc, "61902 trunnion", "static load, weight 0 deg off the arm's axis", trun, b["C0"], "N", need)
        row(lc, "actuator on its ring", "10 x M4 long shanks: slip under the shear force", math.hypot(P, W1L), MU * 10 * preload(4, "8.8"), "N", need)
        r1 = (P * (A.TW - A.YM + 8.0) + W1L * RT) / 16.0
        row(lc, "CSK15-2RS clutch", "static load, one wheel carries all", max(r1, 0.6 * r1 + 0.5 * W1L), c["C0"], "N", need)
        if lc == "LC7":
            row(lc, "6202 rear tip", "static load, one wheel carries all", (P * (A.TW - A.YM + 10.5) + W1L * RT) / 21.0, o["C0"], "N", need)
        row(lc, "tip shaft", "bending at the bearing, tapped section", 32 * (P * (A.TW - A.YM - A.HB) + W1L * RT) * 15.0 / math.pi / (15.0 ** 4 - 6.8 ** 4), SY["c45"], need=need)
        Tw = MU_TYRE * P * RT / 1e3
        row(lc, "one-way clutches", f"both, against the friction torque of a mu {MU_TYRE} floor", 2 * c["torque"], Tw, "N m", 2.0 if lc == "LC7" else need, inverse=True)
        if lc == "LC7":
            row(lc, "one-way clutches", "one alone", c["torque"], Tw, "N m", 1.3, inverse=True)
        row(lc, "clutch in the housing", "bond 35 x 32, torque + axial", math.hypot(Tw * 1e3 / 17.5, W1L) / (math.pi * 35 * 32), BOND, need=need)
        if A.TW2 in wheels:
            row(lc, "skate boss on the shaft", f"bond 15 x {A.BOND_L:g}, inner wheel (the outer one's boss is the shaft's head)", math.hypot(Tw * 1e3 / 7.5, W1L) / (math.pi * 15 * A.BOND_L), BOND, need=need)
            # Distinct manufacturing check. A geometrically complete bore
            # does not establish how much effective bond the process leaves.
            row(lc, "inner boss process", "minimum effective bond length", min(A.BOND_L, A.INNER_BOND_MIN),
                inner_bond_min(Tw, W1L, 1.0), "mm", need, inverse=True)
        row(lc, "skate wheel on its boss", "slip torque of the M8 clamp on one ring face, no bond", MU * p8 * face(5.5), Tw, "N m", need, inverse=True)
        if lc == "LC7":
            omni(lc, P, f"{P:.0f} N", need)


def landed(w, at, root, a):
    """One instant of a tip's landing: forces on the two wheels (N, outer first), their points from the wheels' middles (mm), wrench of the arm on the body at the pivot (N, N m), arm F or R;
    axes: x along the arm, y outward, z across. -> {row: (value, allowed, need)}. Bearings against their static rating with 1.0: a blow of 5 ms that comes once in a thousand landings."""
    s, w, at, root = tube_section(), np.asarray(w), np.asarray(at), np.asarray(root)
    F, M, yb, yt, o = -root[:3], -root[3:] * 1e3, 27.0, I.PL_OUT - 3.0, {}
    m = M - np.cross((A.S_TUBE[0] + 22.0, 0, 0), F)
    sig = abs(m[1]) * s["h"] / 2 / s["In"] + abs(m[2]) * s["b"] / 2 / s["Il"] + abs(F[0]) / s["A"]
    o["tube 30 x 20 x 3", "plug screws, plug ignored"] = math.sqrt(sig ** 2 + 3 * (m[0] / (2 * s["Am"] * s["t"])) ** 2), SY["t6060"], 1.2
    c = (s["b"] - 2 * s["t"], s["h"] - 2 * s["t"], min(A.PLUG, A.PLUG_T))
    o["plugs in the tube", "bond: force along the arm and twist"] = math.hypot(F[0] / (2 * (c[0] + c[1]) * c[2]), m[0] / (2 * c[0] * c[1] * c[2])), BOND, 1.2
    q = M + np.cross((0, YA - yb, 0), F); R = math.hypot(q[0], q[2]) / (yt - yb)
    o["61902 trunnion", "static load"] = R, A.COTS["61902"]["C0"], 1.0
    o["journal", "bending at the hub face"] = 32 * R * (yt - A.Y1) * 15 / math.pi / (15 ** 4 - 9 ** 4), SY["c45"], 1.2
    o["journal screw M8", "gapping: moment that opens the joint"] = R * (yt - A.Y1), preload(8, "8.8") * (15 ** 2 + 9 ** 2) / (8 * 15), 1.2
    o["actuator on its ring", "10 x M4 long shanks: slip under the shear force"] = math.hypot(F[0], F[2]), MU * 10 * preload(4, "8.8"), 1.2
    o["hub on the output", "slip torque of 9 x M5 10.9 on PCD 36, dowels ignored"] = abs(M[1]), 9 * preload(5, "10.9") * MU * 18, 1.2
    o["hub on the output", "3 dowels d6 alone, shear"] = abs(M[1]) / 17.93 / 3 / (math.pi * 9), 400.0, 1.2
    p = [np.array((L, y, 0.0)) + x for y, x in zip((A.TW, A.TW2), at)]
    about = lambda y: sum(np.cross(x - (L, y, 0), f) for x, f in zip(p, w))
    ax = abs(w[:, 1].sum())
    n, b, c = ("CSK15-2RS clutch", 8.0, "csk") if a == "F" else ("6202 rear tip", 10.5, "6202")
    r = max(math.hypot(*about(A.YM + e * b)[[0, 2]]) / 2 / b for e in (1, -1))
    o[n, "static load"] = max(r, 0.6 * r + 0.5 * ax), A.COTS[c]["C0"], 1.0
    b = [np.cross(p[k] - (L, A.YM + e * A.HB, 0), w[k]) for k, e in ((0, 1), (1, -1))]
    o["tip shaft", "bending at the bearing, tapped section"] = max(32 * math.hypot(q[0], q[2]) * 15 / math.pi / (15 ** 4 - 6.8 ** 4) for q in b), SY["c45"], 1.2
    if a == "F":
        t = [abs(np.cross(q - (L, 0, 0), f)[1]) for q, f in zip(p, w)]; both = abs(about(0)[1])
        o["one-way clutches", "both, torque of the friction"] = both, 2e3 * A.COTS["csk"]["torque"], 1.2
        o["clutch in the housing", "bond 35 x 32, torque + axial"] = math.hypot(both / 17.5, ax) / (math.pi * 35 * 32), BOND, 1.2
        o["skate boss on the shaft", f"bond 15 x {A.BOND_L:g}, inner wheel"] = math.hypot(t[1] / 7.5, abs(w[1, 1])) / (math.pi * 15 * A.BOND_L), BOND, 1.2
        o["skate wheel on its boss", "slip torque of the M8 clamp on one ring face, no bond"] = max(t), MU * preload(8, "10.9") * 2 / 3 * (11 ** 3 - 5.5 ** 3) / (11 ** 2 - 5.5 ** 2), 1.2
    return o


BLOWS = dict(F=5000, R=40000)                                       # 1,000 flights of 7 steps: blows above 100 N, counted in 16 simulated climbs (5 and 37 in each)


@functools.lru_cache
def landings():
    return json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "land.json")))


def landing():
    """LC8: a tip lands on a stair; land.json holds the hardest landings of the simulated climbs with the real give of tread and arm (calc_land.py). A landing that some row does not stand is not judged
    but set as a limit for the controller. An omni-wheel that stands on the gap between two rollers leaves all to the other one: three cases for each landing of the rear tip. Force against speed at the touch: the tread takes up m v2 / 2, F ~ v^1.3. -> {arm: [m/s towards the stair, N along at 100 Hz in the simulation]}, allowed"""
    worst, lim, most, tube = {}, {}, {}, {}
    for n, q in landings().items():
        a, W = n.split("_")[1], {}
        for i in q["states"]:
            for k, v in landed(i["wheel"], i["at"], i["root"], a).items():
                W[k] = max(W.get(k, (0.0, 1.0, 1.0)), v)
        k, (v, al, need) = max(W.items(), key=lambda x: x[1][0] / x[1][1] * x[1][2])
        g = (al / v / need) ** (1 / 1.3)
        u = lim.setdefault(a, [(1e9,), (1e9,)])
        lim[a] = [min(u[0], (g * q["speed"], k[0], n)), min(u[1], (g * q["sim100"], k[0], n))]
        if g < 1:
            BEYOND.append(f"beyond what is allowed, not judged: LC8 landing {n}, {q['wheels'][0]:.0f} N on the outer and {q['wheels'][1]:.0f} N on the inner wheel, {q['speed']:.2f} m/s: {k[0]}, {k[1]}: {v:.0f} of {al:.0f}, factor {al / v:.2f}")
            continue
        tube[a] = max(tube.get(a, 0), W["tube 30 x 20 x 3", "plug screws, plug ignored"][0])
        most[a] = max(most.get(a, 0), max(q["wheels"]))
        for k, v in W.items():
            worst[k] = max(worst.get(k, (0.0, 1.0, 1.0, "")), (*v, n))
    unit = {"trunnion": "N", "static": "N", "slip under": "N", "moment": "N mm", "torque": "N mm"}
    for (p, what), (v, al, need, n) in worst.items():
        u = "MPa" if "bond" in what and "slip" not in what else next((u for k, u in unit.items() if k in what), "MPa")
        row("LC8", p, f"{what}: landing {n}", v, al, u, need)
    for a, n in BLOWS.items():                                      # pulsating from zero, Goodman with 215 MPa; 6060-T66 as Baeumel and Seeger: 1.67 Rm (2 N)^-0.095
        st = tube[a]
        row("LC8", "tube 30 x 20 x 3", f"fatigue, {n} blows on the {'front' if a == 'F' else 'rear'} arm, all as hard as the hardest, holes Kt 2.5", 2.5 * st / 2 / (1 - st / 2 / 215.0), 1.67 * 215 * (2 * n) ** -0.095, need=1.3)
    row("LC8", "tip shaft", "fatigue, Kt 1.8, all blows as hard as the hardest, against the endless limit", 1.8 * worst["tip shaft", "bending at the bearing, tapped section"][0], 180.0, need=1.3)
    row("LC8", "61902 trunnion", "blows carried, all as hard as the hardest and at the same angle", (A.COTS["61902"]["C"] / worst["61902 trunnion", "static load"][0]) ** 3 * 1e6, BLOWS["R"], "", 10.0, inverse=True)
    omni("LC8", most["R"], "the hardest landing that the arm stands", 1.2)
    BEYOND.append("not calculated: the rear rollers' wear, and a load on the very end of a roller (on the edge of a stair). Before the first use: one wheel 1,000 N once, then 350 N while it rolls sideways, then some km")
    return lim


def cup(F, l, r=A.STOP_R, t=A.STOP_R - A.PIN_R):
    """TPU sleeve pressed by a flat of length l: compression and mean pressure (Hertz line contact while thin compared with the radius, E 45 MPa for 95A)."""
    d = 0.1
    while True:
        w = 2 * math.sqrt(2 * r * d - d * d)                        # chord of the flat pressed into the round
        shape = 1 + (w / 2 / t) ** 2                                # a flat pad much wider than thick hardly bulges
        if 45.0 * shape * (0.6 * d / t) * w * l >= F or d > t * 0.8:
            return d, F / (w * l), w
        d += 0.005


def stops():
    k = {}
    for name, sg in (("STOW", 1), ("MIN", -1)):
        F, y0 = T / A.STOP_S[sg], A.CUP_Y[sg]
        d, p, w = cup(F, A.Y1 - y0 - (2 * (A.TONGUE[0] + A.REST_GAP) if sg > 0 else 0))
        k[sg] = (F, d, math.degrees(d / A.STOP_S[sg]))
        M = F * (I.PL_IN - (y0 + A.Y1) / 2)
        if sg > 0:
            p6 = 0.8 * preload(6, "8.8")                            # countersunk head
            row("stall", "rest of the folded arm", "gapping of the post's M6", p6 * (4 * A.PIN_R ** 2 + 6.0 ** 2) / (16 * A.PIN_R) / 1e3, M / 1e3, "N m", inverse=True)
            row("stall", "rest of the folded arm", "post on the plate, slip", MU * p6, F, "N", inverse=True)
            row("stall", "rest of the folded arm", "side plate under the post, bending of a strip as wide as its pad, 26", M * 6 / (26 * S.PLATE_T ** 2), SY["al"])
            row("stall", "rest of the folded arm", "post at its groove 17, tapped M6", 32 * F * (A.YT - y0) * 17 / math.pi / (17 ** 4 - 6 ** 4), SY["al7075"])
        else:
            p8 = preload(8, "8.8")
            row("stall", f"stop {name}", "gapping of the post's M8", p8 * (4 * A.PIN_R ** 2 + 10.1 ** 2) / (16 * A.PIN_R) / 1e3, M / 1e3, "N m", inverse=True)
            row("stall", f"stop {name}", "spigot 10, shear without friction and without the screw", F / (math.pi / 4 * (10 ** 2 - 8 ** 2)), 0.577 * SY["al7075"])
            row("stall", f"stop {name}", "spigot 10 on the plate, bearing", F / (10.0 * 4), SY["al"])
        row("stall", f"stop {name}", "TPU cup, mean pressure", p, 25.0)
        assert A.S_TUBE[0] < A.STOP_S[sg] - w / 2 and (A.STOP_S[sg] + w / 2 < A.S_TUBE[0] + A.PLUG or A.STOP_S[sg] - w / 2 > A.S_TUBE[1] - A.PLUG_T)       # a plug backs the tube's wall there
    return k


def rest():
    """Folded arm on its rest, 5 g sideways on all of it: the tongue in the slot takes it, not the actuator's bearing. -> stiffness sideways (N/mm), calc_plate.py counts with less."""
    (a, _, h), G_ = A.TONGUE, 45.0 / 3
    chord = 2 * math.sqrt((A.STOP_R + h) ** 2 - A.STOP_R ** 2)
    F = 5 * G * max(moving()[t][1] for t in "FR") * 1e3 / A.STOP_S[1]
    c = 1.2 * 1.5 / (G_ * chord * 2 * a) + a / (45.0 * chord * 1.0) + math.log(A.STOP_R / A.PIN_R) / (G_ * 2 * math.pi * (I.PL_IN - A.CUP_Y[1] - 6.0))      # shear of the tongue, its flank pressed in 1 mm high, sleeve sheared along the post
    row("5 g bump", "rest of the folded arm", f"tongue in the slot, sideways: gives {F * c:.2f} mm, shear at its foot", F / (chord * 2 * a), 8.0, need=3.0)
    row("5 g bump", "rest of the folded arm", "bead of the cup in the post's groove, shear", F / (math.pi * 17 * 3), 8.0, need=3.0)
    return 1 / c


def detent():
    c = A.COTS["plunger"]
    m, M1, M2 = moving()["F"]
    R = c["ball"] / 2
    h = A.DET_Y - (A.PLG_Y + 19.0 + c["stroke"] - R)                # ball's centre to the pin's edge, axially
    lat = max((c["F1"] + (c["F2"] - c["F1"]) * u / c["stroke"]) * math.sqrt(R * R - (h + u) ** 2) / (h + u) for u in np.arange(0, R - h, 0.05))
    hold = lat * sum(A.DET_S) / 1e3
    row("5 g bump", "stow detent", "holding torque of 2 plungers, no friction, against 5 g across the arm", hold + 0.8, 5 * G * M1, "N m", 1.0, inverse=True)
    mu = 0.12
    th = math.atan2(h, math.sqrt(R * R - h * h))
    rel = hold * (math.cos(th) + mu * math.sin(th)) / (math.sin(th) - mu * math.cos(th)) / (math.cos(th) / math.sin(th))
    row("release", "stow detent", "motor's rated torque against the torque that opens it, friction 0.12", S.RS04["T_rated"], rel, "N m", 1.5, inverse=True)
    return hold, rel, m, M1, M2


def folding(mu=0.12, mu_t=0.5):
    """Last degrees of folding, the robot stands still: torque that the plungers and the tongue of the rest ask for, against what the controller gives there (control/lowlevel.py:
    90 N m per rad that is missing, 40 at most; it carries the arm's weight besides). Plungers: ball on the pin's edge as in detent(): they resist, slide over the pin, then
    push the arm home. Tongue: from where its crest is level with the tube, the arm leaning sideways with 1 g, as if the robot lay on its side."""
    c = A.COTS["plunger"]
    R, off, (a, b, H), x = c["ball"] / 2, A.detent_offset(), A.TONGUE, A.STOP_S[1]
    h = A.DET_Y - (A.PLG_Y + 19.0 + c["stroke"] - R)
    Fl = G * max(moving()[t][1] for t in "FR") * 1e3 / x
    side = 0.25 + 3e-3 * x + Fl / 150.0                              # mm: tolerance of the arm's place, play of the actuator's bearing as in calc_plate.py, spring of bearing and tube
    row("folding", "rest of the folded arm", "tongue finds the slot: room beside its crest against the arm's offset", a + A.REST_GAP - b, side, "mm", inverse=True)
    slope, out = (a - b) / (H - 1), []
    for e in np.radians(np.linspace(0, 2, 41)):                     # seen from the tube, the rest comes along this path: the tongue stays inside the slot's straight sides and above its floor
        u, v = x * math.cos(e) - (A.HW + A.STOP_R) * math.sin(e) - x, x * math.sin(e) + (A.HW + A.STOP_R) * math.cos(e) - A.HW - 0.5      # 0.5: rubber pressed in at 120 N m
        chord = math.sqrt(max(0.0, (A.STOP_R + H) ** 2 - v * v))
        assert abs(u) + chord < A.SLOT[0] - a - A.REST_GAP and v - A.STOP_R - H > -A.SLOT[1]
    for e in np.arange(12.0, 0.1, -0.02):                           # 0.1 deg short of the end the balls are past the pins and 3.5 of the tongue's 4 mm are in: home
        t = 0.0
        for d in A.DET_S:
            z = off - math.radians(e) * d                           # ball's centre from the pin's axis, + is home
            r = max(0.0, abs(z) - 3.7)
            if r * r < R * R - h * h:
                g = math.sqrt(R * R - r * r)
                F, tan = c["F1"] + (c["F2"] - c["F1"]) * min(1.0, (g - h) / c["stroke"]), r / g
                t += F * ((tan + mu) / (1 - mu * tan) if z < 0 else (mu - tan) / (1 + mu * tan)) * d / 1e3
        rest_ = Fl * (slope + mu_t) / (1 - mu_t * slope) * x / 1e3 if math.radians(e) * x < H else 0.0
        out.append((e, t, rest_, min(40.0, 90.0 * math.radians(e))))
    e, t, r_, have = min((q for q in out if q[1] + q[2] > 0.3), key=lambda q: q[3] / (q[1] + q[2]))
    row("folding", "stow detent and rest", f"controller's torque against what they ask for, least {e:.1f} deg before the end", have, t + r_, "N m", 1.1, inverse=True)
    return out


def core():
    d = link()
    Fr, _ = hub()
    ring()
    tip()
    weight()
    lim = landing()
    output_bearing()
    k = stops()
    return dict(defl=d, Fr=Fr, stops=k, det=detent(), rest=rest(), fold=folding(), land=lim)


# ------------------------------------------------------------------------------------------------ finite elements
@functools.lru_cache
def shapes():
    """Final shapes with every hole, on stub plates, back in the arm's own frame (origin at the pivot, x along the arm)."""
    o = A.build()
    D = {p.name: p for p in o["parts"]}
    for s, y0, y1 in (("L", 60, 65), ("R", -65, -60)):
        D[f"plate_{s}"] = Part(f"plate_{s}", box(-280, 280, y0, y1, -120, 280).cut(*o["cutouts"].get(f"plate_{s}", [])), "base", "alu", rho="al")
    js = [j for j in o["joints"] if all(m in D for m in j.members) and not any(m.endswith("_R") for m in j.members if not m.startswith("plate"))]
    kernel.apply_joints(D, js)
    inv = A.at(1).inverse
    return {n: solid(D[n].shape.moved(inv)) for n in ("arm_hub_F", "arm_tube_F", "arm_tip_F", "arm_ring_F", "tip_shaft_F")} | {"post": solid(D["arm_stop_post_F1"].shape.moved(A.at(1, A.STOP_Q[-1]).inverse))}


def fea_cases():
    Q = shapes()
    w = A.WALL
    # link as one solid: the bond gaps are filled (metal instead of glue: stiffness only)
    fill = box(A.S_TUBE[0], A.S_TUBE[0] + A.PLUG, A.Y0 + w - .05, A.Y1 - w + .05, -A.HW + w - .05, A.HW - w + .05).fuse(box(A.S_TUBE[1] - A.PLUG_T, A.S_TUBE[1], A.Y0 + w - .05, A.Y1 - w + .05, -A.HW + w - .05, A.HW - w + .05))
    hubs = Q["arm_hub_F"].fuse(Q["arm_tip_F"])
    link_ = solid(Q["arm_tube_F"].fuse(fill, hubs).cut(A.rest_slot()))
    # the ground force on the inner wheel, the lateral one at the ground, senses that add up; as resultant at a point c
    a7 = math.acos(min(1.0, T / L / W1))                                        # LC7: as far across the arm as the actuator can hold
    f7 = np.array([-math.sin(a7), 0, math.cos(a7)])
    LC = dict(LC5=[(np.array([0, FL, FN]), np.array([L, A.TW2, RT]))], LC7=[(W1 * f7 - (0, W1L, 0), np.array([L, A.TW2, 0]) - RT * f7)])
    ok = [q for n, q in landings().items() if max(q["wheels"]) < 1500]          # LC8: the landing (of those the arm stands) and the instant that bend the tip's housing most
    LC["LC8"] = max(([(np.array(f), np.array(p) + (L, y, 0)) for f, p, y in zip(i["wheel"], i["at"], (A.TW, A.TW2))] for q in ok for i in q["states"]),
                    key=lambda l: np.linalg.norm(sum(np.cross(p - (A.S_TUBE[1], YA, 0), f) for f, p in l)))
    def at(sel, c, lc="LC5"):
        F, M = sum(f for f, _ in LC[lc]), sum(np.cross(p - c, f) for f, p in LC[lc])
        return [(sel, tuple(F))] + [(sel, ("torque", c, tuple(e), M @ e)) for e in np.eye(3) if abs(M @ e) > 1]
    xh, xt = 150.0, A.S_TUBE[1] - 62                                            # hub half and tip half of the link, cut where the tube is plain
    root, end_ = solid(link_.intersect(box(-60, xh, 0, 90, -60, 60))), solid(link_.intersect(box(xt, 500, -60, 90, -60, 60)))
    out = []
    for lc in LC:
        need = 1.2 if lc == "LC8" else 1.5
        rl = dict(shape=root, fixed=lambda x, y, z: (y < A.YF + 0.01) & (np.hypot(x, z) < 24.1), loads=at(lambda x, y, z: x > xh - 0.01, (xh, YA, 0), lc), h=5.0)
        out += [dict(rl, name=f"link {lc}, tube (6060-T66: 160 MPa)", mat="al", sf=need * 276 / SY["t6060"], skip=lambda x, y, z: (x < A.S_TUBE[0] + 1) | (x > xh - 15)),
                dict(rl, name=f"link {lc}, hub", mat="al7075", sf=need, skip=lambda x, y, z: (x > A.S_TUBE[0] - 0.5) | (y < A.YF + 1.0)),
                dict(name=f"link {lc}, tip housing (7075)", **(tl := dict(shape=end_, mat="al7075", sf=need, fixed=lambda x, y, z: x < xt + 0.01, h=5.0, loads=at(lambda x, y, z: abs(np.hypot(x - L, z) - 17.5) < 0.05, (L, A.YM, 0), lc))),
                     skip=lambda x, y, z: (x < A.S_TUBE[1] + 1) | (x > L + 5)),
                dict(tl | dict(mat="al"), name=f"link {lc}, tube at the slot for the rest", sf=need * 276 / SY["t6060"], skip=lambda x, y, z: (x < xt + 5) | (x > A.S_TUBE[1] - 1))]
    ye = A.TWO - 5.0
    end = lambda x, y, z: abs(y - ye) < 0.01
    held = lambda x, y, z: (y < A.YM + A.HB) & (y > A.YM - A.HB) & (np.hypot(x - L, z) > 7.4)
    out.append(dict(name="tip shaft LC5, wheel on the end", shape=Q["tip_shaft_F"], mat="steel", sf=1.5 * 640 / SY["c45"], fixed=held, h=2.5,
                    loads=[(end, (0, 0, FN)), (end, ("torque", (L, ye, 0), (1, 0, 0), FN * (A.TW - ye) + FL * RT))], skip=lambda x, y, z: (y < A.YM + A.HB + 0.05) | (y > ye - 1)))
    yp, ya = -I.PL_IN, I.ARM_O - 14.0
    top = lambda x, y, z: y > ya - 0.01
    out.append(dict(name="stand-off ring LC5, no trunnion", shape=Q["arm_ring_F"], mat="al", fixed=lambda x, y, z: y < yp + 0.01, h=5.0,
                    loads=[(top, (0, FL, FN)), (top, ("torque", (0, ya, 0), (0, 1, 0), T)), (top, ("torque", (0, ya, 0), (0, 0, 1), FL * L)), (top, ("torque", (0, ya, 0), (1, 0, 0), FN * (A.TW - ya)))],
                    skip=lambda x, y, z: (y < yp + 2) | (y > ya - 2)))
    F = T / A.STOP_S[-1]
    x0, z0 = A.STOP_S[-1], -(A.HW + A.STOP_R)
    out.append(dict(name="stop post at 120 N m (MIN)", shape=Q["post"], mat="al7075", fixed=lambda x, y, z: (y > I.PL_IN - 0.01), h=2.5,
                    loads=[(lambda x, y, z: (np.hypot(x - x0, z - z0) > A.PIN_R - .05) & (z > z0 + A.PIN_R / 2) & (y < A.Y1), (0, 0, -F))], skip=lambda x, y, z: y > I.PL_IN - 0.6))
    return out


def main():
    x = core()
    print(f"{'case':12s}{'part':24s}{'quantity':72s}{'value':>11s}{'allowable':>11s} unit    SF")
    bad = 0
    for c, p, q, v, a, u, sf, need in ROWS:
        ok, why = sf >= need, ACCEPTED.get((c, p, q.split(",")[0]))
        bad += not ok and not why
        print(f"{c:12s}{p:24s}{q:72s}{v:11.1f}{a:11.1f} {u:5s}{sf:6.2f}{'' if ok else '  < ' + str(need) + (': accepted, ' + why if why else '')}")
    print("\n".join(BEYOND))
    target = lc7_limits()
    print(f"LC7 at {target['load_N']:.3f} N and {target['side_N']:g} N sideways. "
          f"Minimum static rating {target['trunnion_C0_min_N']:.2f} N at SF 1.50. "
          f"At full load the existing rating permits {target['side_at_full_load_N']:.3f} N sideways at that factor.")
    print(f"LC7 torque {target['clutch_demand_Nm']:.5f} N m. One clutch needs {target['single_min_Nm']:.5f} N m at SF 1.30. "
          f"At SF 2.00 for the pair, each share must stay below {100 * target['largest_share_at_pair_target']:.3f}%.")
    required = inner_bond_min(target["clutch_demand_Nm"], W1L)
    print(f"LC7 inner boss effective bond >= {required:.5f} mm at {BOND:g} MPa and SF 1.50. "
          f"Shaft recess at most {A.INNER_BOSS_L - required:.5f} mm with perfect coverage.")
    dn, dl, tw = x["defl"]
    print(f"tip deflection at LC5: {dn:.1f} mm normal, {dl:.1f} mm sideways, {tw:.2f} deg twist (tube only)")
    print("stops at 120 N m: " + ", ".join(f"{n} {k[0]:.0f} N, cup {k[1]:.1f} mm = {k[2]:.1f} deg over-travel" for n, k in (("STOW", x["stops"][1]), ("MIN", x["stops"][-1]))))
    f = min(x["fold"], key=lambda q: q[1] + q[2])
    print(f"folding: the tongue asks for at most {max(q[2] for q in x['fold']):.1f} N m in the last {max([q[0] for q in x['fold'] if q[2]]):.1f} deg; there the plungers push the arm home, all together up to {-f[1] - f[2]:.1f} N m")
    print(f"rest of the folded arm, sideways: {x['rest']:.0f} N/mm")
    for a, (v, f) in sorted(x["land"].items()):
        print(f"landing of the {'front' if a == 'F' else 'rear'} tip, limits for the controller: {v[0]:.2f} m/s towards the stair at the touch ({v[1]}, from {v[2]}), {f[0]:.0f} N along the arm at 100 Hz in the simulation ({f[1]}, from {f[2]})")
    h, r, m, M1, M2 = x["det"]
    print(f"detent: holds {h:.1f} N m without friction, opens at about {r:.0f} N m; front arm {m:.2f} kg without screws, {M1:.3f} kg m, {M2:.3f} kg m2 about the pivot")
    below = sum(sf < need for *_, sf, need in ROWS)
    print(f"{len(ROWS)} checks, {below} below their minimum ({below-bad} accepted exceptions, {bad} unresolved), {len(BEYOND)} outside scope. Five lowest factors by fraction of requirement  " + ", ".join(f"{r[1]} {r[2][:32]} {r[6]:.2f}" for r in sorted(ROWS, key=lambda r: r[6] / r[7])[:5]))
    return bad


if __name__ == "__main__":
    sys.exit(1 if main() else 0)
