"""
Arm module: the rear arm is the front one turned 180 deg about z, with the same parts except the wheels on its tip.

    actuator    RS04 on a prismatic stand-off ring on the far plate: one set of 10 x M4 x 65 from outside goes through plate and ring into
                its rear threads. Plate, ring and actuator come apart, or off as one piece with the arm, from the outside
    link        7075 hub (9 x M5 + the actuator's 3 dowels), 30 x 20 x 3 extruded tube, 6061 tip housing: bonded plugs, each with
                M4 countersunk screws that hold on their own if a bond fails. A closed tube, because the inner tip wheel twists the arm
    trunnion    steel journal on the hub in a 61902 in the near plate. The plate's hole is 0.1 mm larger: the bearing is glued in with the
                arm in place, so plate tolerances do not load the actuator's output bearing
    tip         live axle: both wheels are clamped on one shaft by an M8 at each end, the shaft runs in the housing between them. Front: two
                CSK15-2RS clutches bonded in the housing. LC7 needs both to share the load at the design factor. Rear: two 6202 on the same seats
    stops       posts with a printed TPU cup on the near plate, against the side of the tube. The one for the folded arm stands far out, below the arm's centre of
                mass, and its cup has a tongue that enters a slot in the tube: while the robot rolls the arm lies on it and can not swing sideways either, so that
                bumps do not work on the actuator's output bearing
    stow detent two spring plungers in the arm snap behind two dowel pins in the near plate: gravity and friction (0.8 N m) do not hold an arm
                against bumps

Local frame of an arm: x along the arm from its pivot, y as the robot's (front arm), z toward "beyond stow"; `at(side, q)` places it.
"""
from base import *
import iface as I

Y0, Y1 = 36.0, 56.0                    # tube, |y|: 1 mm inside the strip on both sides
YF = I.ARM_O + 25.5                    # 34.5 actuator output face
HW = 15.0                              # tube half width (z)
WALL = 3.0
S_TUBE = (30.0, S.ARM_L - 78.0)
PLUG = 72.0                            # length of the hub's plug: it backs the tube wall at the lower stop
PLUG_T = 46.0                          # of the tip's: it lies under all of the slot for the rest
TW, TW2 = 46.0, -20.0                  # wheel planes, |y|
TWO = TW - 1.0                         # the outer skate wheel, 24 wide, stands 1 mm further in: 3 mm to the plate and the light line, past which it swings
YM = (TW + TW2) / 2                    # 13: middle of the tip
HB = 16.0                              # half width of the bearing housing: y -3 ... 29
SH_L = 53.0                            # rear tip shaft
BOND_L = 11.95                         # nominal overlap on the inner front boss, 0.05 mm proud
TIP_M8_L = 25                          # FHCS, measured from the flush head face
SKATE_HEAD = 9.0                       # cap end from the centre of the wheel
SKATE_LAND = 5.0                       # half width of the wheel web between the seats
INNER_BOSS_L = TW - SKATE_LAND - (YM + HB)
# Measured effective bond length at the LC7 design point. See calc_arm.inner_bond_min.
INNER_BOND_MIN = 11.92
R_KEEP = S.ARM_L - S.TIP_R - 1.2       # inside this radius from the pivot only the strip |y| > 35 is free (body modules own the rest)
STOP_S = {1: 300.0, -1: 57.0}          # stops, distance along the arm: stow (where the plug of the tip backs the tube), and minimum (closer in: it stays above the deck)
CUP_Y = {1: 37.0, -1: 43.0}            # inner end of the stops' rubber cups
STOP_R, PIN_R = 14.0, 10.0             # rubber cup, post in it
TONGUE = (4.0, 2.5, 4.0)               # ridge around the cup of the rest: half its width at the foot and at the crest, height
REST_GAP, SLOT = 0.4, (17.0, 5.0)      # play of the tongue in the slot, each side; half length and depth of the slot
YT = (Y0 + Y1) / 2
STOP_Q = {1: S.STOW_DEG, -1: S.MIN_DEG - 2.0}      # deg at first contact: MIN_DEG itself stays free
DET_PIN_R, DET_CHAMFER = 4.0, 0.30      # turned pin, 45 degree chamfer in the process sheet
DET_S, DET_Y = (64.0, 76.0), 57.2      # detents: distances from the pivot, inner end of the pins
PLG_Y = DET_Y - 0.4 - 19.0             # rear end of the plungers (set with a 0.4 mm feeler: their bodies must not reach the pins)
FAR = {1: "plate_R", -1: "plate_L"}
NEAR = {1: "plate_L", -1: "plate_R"}
TAG = {1: "F", -1: "R"}

TAP10 = {8.5: "M10, tapped through tube and hub in one go, after they are joined"}
SLOT_ = f"slot {2 * (TONGUE[0] + REST_GAP):.1f} x {2 * SLOT[0]:.0f}, {SLOT[1]:.0f} deep through the tube into the tip's plug, milled after they are joined, edges 0.5 x 45 deg"
PLUG_FIT = "plug 0.2 mm smaller than the inside of the real tube (24 x 14 nominal): 0.1 mm of epoxy all round"
SPEC = {
    "arm_hub": dict(material="7075-T6", process="CNC mill, 2 setups (block 26 x 50 x 130)", finish="hard anodise black, plug masked", price=52.0, tap=TAP10, fit="3 x 6 H7 dowel holes, journal seat 15 H7; " + PLUG_FIT),
    "arm_tube": dict(material="EN AW-6060 T66 rectangular tube 30 x 20 x 3", process=f"saw to {S_TUBE[1] - S_TUBE[0]:.0f}, drill, countersink; " + SLOT_, finish="anodise black, ends masked", price=8.0, tap=TAP10,
                     note="any 30 x 20 x 3 with Rp0.2 >= 160 MPa; 6082-T6 is better"),
    "arm_tip": dict(material="7075-T6", process="CNC mill, 3 setups (block 45 x 60 x 150)", finish="hard anodise black, bore and plug masked", price=80.0, fit="bore 35 H7; " + PLUG_FIT),
    "arm_ring": dict(material="6061-T6", process="CNC mill, 2 setups, prismatic (or waterjet from 55 mm plate, faced)", finish="clear anodise", price=58.0),
    "arm_journal": dict(material="precision shaft 15 h6, C45", process="cut to 14.7, drill 9", finish="oiled", price=5.0),
    "tip_shaft": dict(material="precision shaft 15 h6, CF53, both ends tapped M8", process="bought to length (e.g. MISUMI SFJW15-53-M8) or turned", finish="chrome or oiled", price=12.0),
    "tip_shaft_head": dict(material="C45 bar 22", process="CNC turn: 15 h6 with a head 22 h7 x 11, both ends tapped M8", finish="oiled", price=20.0, fit="15 h6 in the clutches, head 22 h7 in the wheel's bearing seat",
                           note="the head is the outer wheel's boss: in one piece, because that wheel can carry 515 N alone (LC7b)"),
    "skate_boss": dict(material="7075-T6 bar 22", process="CNC turn", finish="none (bonded on the shaft)", price=8.0, fit="22 h7 in the wheel's bearing seat, bore 15 H7",
                       note=f"inner wheel only. Stand 0.05 to 0.08 mm proud of the shaft end. Verify at least {INNER_BOND_MIN:g} mm of effective bond."),
    "skate_cap": dict(material="steel S235 4 mm", process="laser cut 21.8 / 9, countersink 90 deg", finish="zinc", price=1.5),
    "omni_boss": dict(material="7075-T6 bar 36", process="CNC turn, 3 x M5", finish="clear anodise", price=13.0, fit="bore 15 H7"),
    "omni_roller": dict(material="sleeve CuSn8 (CW453K), tread polyether polyurethane (PTMEG), cast, 86 Shore A +-3", process="turn the sleeve, blast it, primer, cast the polyurethane, turn the barrel", finish="none", price=21.0,
                        fit="bore 3.2 +0.03 / 0, runs on a pin of 3.175; sleeve 6.0 outside, 19.0 0 / -0.1 long; barrel 18.72 0 / -0.1, round to 0.1 about the bore; tread 17.6 +-0.1 long, crown radius 37.8, corners 0.8 x 45 deg", qty=7, set=6,
                        note="make 14: 12 in the two rear wheels, 2 spare. Bond: sleeve blasted to Ra 3 ... 6, primer for cast polyurethane, at least 5 MPa in shear; test one spare: press the sleeve out with 1,650 N, "
                             "it must hold. Bore clean, one drop of oil. Price is a guess. Run on hardened dowel pins that "
                             "are ordered separately (Kent / Lawson 93009), not on those of the kit: their hardness is not stated",
                        also=dict(pn="hardened ground dowel pin 1/8 x 1 inch, ASME B18.8.2, no. 93009, pack of 25 (12 needed)", supplier="Kent Automotive / Lawson Products", price=15.0, verified=False,
                                  url="https://www.kent-automotive.com/products/ansi-b18-8-2-dowel-pin-alloy-steel-1-8-x-1-93009", source="vendor page: alloy steel, core HRC 47-58, case HRC 60, pack of 25; price not read, a guess",
                                  note="axles of the rear omni-wheels' rollers")),
    "tip_spacer": dict(material="steel or aluminium tube 20 x 15", process="turn, 10 long", finish="none", price=3.0),
    "arm_stop_post": dict(material="7075-T6 bar 20", process="turn with a 10 h9 x 4 spigot, tap M8 from the spigot", finish="none", price=6.0),
    "arm_detent_pin": dict(material="silver steel 8 h6 (115CrV3)", process="turn to length, 0.3 x 45 deg, harden the end", finish="oiled", price=2.0, fit="pressed into 8 N7 in the plate, retaining compound"),
    "arm_stop_cup": dict(material="TPU 95A", process="FDM print, 100 % infill", finish="none", price=1.0),
    "arm_rest_post": dict(material="7075-T6 bar 20", process="turn with a groove 17 x 3, tap M6", finish="none", price=6.0),
    "arm_rest_cup": dict(material="TPU 95A", process="FDM print, 100 % infill, axis upright", finish="none", price=1.5, fit="its bead snaps into the groove of the post",
                         note="0.4 mm of play on both sides of the tongue: if a 0.2 mm feeler does not pass on one side, a shim 6 x 12 x 0.2 under the post or 0.2 mm less post"),
}
COTS = {
    "csk": dict(pn="CSK15-2RS one-way bearing 15 x 35 x 16", supplier="VXB / Stieber CSK 15-2RS", price=39.99, verified=True, url="https://vxb.com/products/csk15-2rs-one-way-bearing-sealed-sprag-freewheel-c",
                source="VXB: 15 x 35 x 16 sealed. Stieber catalogue, size 15: 17 N m, C 7.4 kN, C0 3.42 kN, 0.06 kg open; 2RS is 5 mm wider with lip seals. Size 8: only 2.5 N m",
                note="mount both the same way round: the shaft turns freely when the robot rolls forward", torque=17.0, C=7400.0, C0=3420.0),
    "6202": dict(pn="6202-2RS (15 x 35 x 11)", supplier="bearing trade", price=4.0, verified=False, source="ISO 15 dimensions; C 7.8 kN, C0 3.75 kN from memory of the SKF catalogue", C=7800.0, C0=3750.0),
    "61902": dict(pn="61902-2RS (15 x 28 x 7)", supplier="RS 144-0863 / bearing trade", price=7.0, verified=True, url="https://uk.rs-online.com/web/p/ball-bearings/1440863",
                  source="SKF via distributors: C 4.36 kN, C0 2.24 kN, 0.016 kg", C=4360.0, C0=2240.0),
    "skate": dict(pn="Famus Alu Core 80 mm 86A (pack of 4, aluminium hub, 608 seats)", supplier="inlinewarehouse.com", price=11.25, verified=False,
                  url="https://www.inlinewarehouse.com/Famus_Alu_Core_80mm/descpage-FS80.html",
                  source="vendor page: 80 mm, 86A, aluminium core, 128 g with 2 bearings and spacer, US$ 44.97 per 4. Not stated: width (24 assumed, as every 608 inline wheel) and tread profile"),
    "omni": dict(pn="AndyMark am-4967 3 in aluminium omni-wheel", supplier="AndyMark", price=28.0, verified=True, url="https://www.andymark.com/products/3-in-aluminum-omni-wheel-with-3-8-hex-bore",
                 source="vendor page and STEP: 76.2 mm, 50 lb (22.7 kg) rating, 0.27 lb, plates 12.7 thick, bore 10.92, 6 x 5.1 on 25.4, rollers 18.7 wide, SBR 85A. Its hex hub is not used",
                 process="assembled on the bench: its plates apart, our rollers laid in on their pins", note="countersink the bore 90 deg to 16.5 on the outer face for the flush M8. Its rubber rollers, brass sleeves and pins are not used: above 50 lb they do not turn (vendor)"),
    "plunger": dict(pn="Halder 22050.0210 spring plunger M10, ball, heavy", supplier="Halder / Bossard", price=5.0, verified=True, url="https://halder.com/file-download/object_file_dsag_eh22050_1_en",
                    source="Halder data sheet: M10 x 19, ball 6, stroke 2.0, 57 ... 104 N, 6.7 g", F1=57.0, F2=104.0, stroke=2.0, ball=6.0),
}


# ------------------------------------------------------------------------------------------------ frames
def at(side, q=S.STOW_DEG):
    """Location of an arm's local frame at arm angle q (deg above the horizontal, outward)."""
    L = cq.Location(Vector(S.PIVOT_X, 0, S.PIVOT_Z)) * cq.Location(Vector(0, 0, 0), Vector(0, 1, 0), -q)
    return L if side > 0 else cq.Location(Vector(0, 0, 0), Vector(0, 0, 1), 180) * L


def pt(loc, p):
    v = cq.Vertex.makeVertex(*(p.toTuple() if isinstance(p, Vector) else p)).moved(loc)
    return Vector(*v.toTuple())


def vec(loc, d):
    return pt(loc, d) - pt(loc, (0, 0, 0))


def pose(parts, qF, qR):
    """Copies of `parts` (CAD pose: stowed) with the arms at qF, qR (deg)."""
    M = {"F": at(1, qF) * at(1).inverse, "R": at(-1, qR) * at(-1).inverse}
    return [p.copy(p.shape.moved(M[p.body[-1]])) if p.body in ("armF", "tipF", "armR", "tipR") else p for p in parts]


def pol(r, deg, y):
    """Point at radius r about the pivot in the arm's frame, angle measured like base.rs04_* from the direction of dowel 135 deg (= along the arm)."""
    return polar((0, y, 0), (0, 1, 0), (1, 0, 0), r, deg - 135.0)


def turn(pts, x=S.ARM_L):
    """Closed (r, y) profile revolved about the axis parallel to y at x."""
    return cq.Workplane("XY").polyline([(x + r, y) for r, y in pts]).close().revolve(360, (x, 0, 0), (x, 1, 0)).val()


def flip(s):
    """Outer wheel's parts -> inner wheel's: half a turn about the middle of the tip."""
    return s.rotate(Vector(0, YM, 0), Vector(1, YM, 0), 180)


def actuator(side):
    """Placement of the RS04: a dowel lies along the stowed arm, so the hub is symmetric; of the three ways to do that, the one whose
    connector points outward and down, away from the body's boxes."""
    a = Vector(0, side, 0)
    d = vec(at(side), (1, 0, 0))
    t = math.radians(105.0)
    x = d * math.cos(t) + a.cross(d) * math.sin(t)
    return I.ARM_C[side], a, x


# ------------------------------------------------------------------------------------------------ made parts, arm frame
def hub():
    s = fuse(cyl(24.0, (0, YF, 0), (0, YF + 6, 0)), cyl(12.6, (0, YF, 0), (0, Y1, 0)), box(0, S_TUBE[0], YF + 1, Y1, -HW, HW),     # 1.5 mm from the actuator's fixed face
             box(S_TUBE[0] - 1, S_TUBE[0] + PLUG, Y0 + WALL + .1, Y1 - WALL - .1, -HW + WALL + .1, HW - WALL - .1))
    cut = [cyl(4.9, pol(18, d, YF + 6), pol(18, d, Y1 + 1)) for d in RS04_OUT]
    cut += [cyl(3.01, pol(17.93, d, YF - 1), pol(17.93, d, YF + 3.2)) for d in RS04_PINS]
    cut.append(cyl(7.5, (0, Y1 - 6.5, 0), (0, Y1 + 1, 0)))
    cut += [cyl(4.25, (d, PLG_Y - 0.2, 0), (d, Y1 + 1, 0)) for d in DET_S]
    return solid(s.cut(*cut))


def rest_slot():
    w, (l, d) = TONGUE[0] + REST_GAP, SLOT
    x, z = STOP_S[1], HW - d
    return fuse(box(x - l + w, x + l - w, YT - w, YT + w, z, HW + 1), *[cyl(w, (x + k * (l - w), YT, z), (x + k * (l - w), YT, HW + 1)) for k in (1, -1)])


def link_tube():
    a, b = S_TUBE
    s = box(a, b, Y0, Y1, -HW, HW).cut(box(a - 1, b + 1, Y0 + WALL, Y1 - WALL, -HW + WALL, HW - WALL))
    return solid(s.cut(rest_slot(), *[cyl(4.25, (d, PLG_Y - 0.2, 0), (d, Y1 + 1, 0)) for d in DET_S]))


def wheel_clear(c=1.5, r=S.TIP_R, w=12.0, y=TWO):
    """Space of a skate wheel (rounded tread: a half circle of its own width) grown by c, about the tip axle; open to the outside, where the wheel leaves."""
    q = [(0, y - w - c), (r - w, y - w - c)] + [(r - w + (w + c) * math.sin(t), y - (w + c) * math.cos(t)) for t in [math.pi * k / 16 for k in range(1, 9)]] + [(r + c, y + w + c), (0, y + w + c)]
    return turn(q)


def tip_housing():
    L, a, top, bot = S.ARM_L, S_TUBE[1], YM + HB, YM - HB
    s = box(a - PLUG_T, a + 1, Y0 + WALL + .1, Y1 - WALL - .1, -HW + WALL + .1, HW - WALL - .1)                      # plug
    s = s.fuse(extrude_xz([(a, -HW), (a, HW), (L - 44, 16), (L - 30, 16), (L - 30, -16), (L - 44, -16)], 30.0, Y1))             # flush with the tube
    rim = [(22 * math.cos(math.radians(t)), 22 * math.sin(math.radians(t))) for t in range(-100, 101, 4)]
    web = hull2d([(L - 44, -16), (L - 44, 16)] + [(L + x, z) for x, z in rim])                                  # tangent to the bearing housing
    side = [(L - 45, 32.5), (L - 45, YM + 6), (L - 20, bot), (L + 1, bot), (L + 1, top), (L - 19, top), (L - 25, 32.5)]
    s = s.fuse(extrude_xz(web, bot - 1, 40).intersect(cq.Workplane("XY").polyline(side).close().extrude(30, both=True).val()))
    s = s.fuse(cyl(22.0, (L, bot, 0), (L, top, 0)))
    s = s.cut(cyl(R_KEEP, (0, -30, 0), (0, Y0, 0))).cut(wheel_clear())                                          # as far from the centre box as the tube: 3 mm, the arm swings 1.7 mm at 5 g
    s = s.cut(cyl(17.5, (L, bot - 1, 0), (L, top + 1, 0)))
    x0, x1 = a + 5, L - 50                                                                                      # weight relief
    return solid(s.cut(rest_slot(), cq.Workplane("XZ", origin=((x0 + x1) / 2, Y1 + 1, 0)).rect(x1 - x0, 23).extrude(Y1 - Y0 - 3).edges("|Y").fillet(4).val()))


def rest():
    """Stop of the folded arm: post and cup, about the post's axis (arm frame)."""
    x, z, y0, y1 = STOP_S[1], HW + STOP_R, CUP_Y[1], I.PL_IN
    rv = lambda q: cq.Workplane("XY").polyline([(r, y) for r, y in q]).close().revolve(360, (0, 0, 0), (0, 1, 0)).val().moved(cq.Location(Vector(x, 0, z)))
    a, b, h = TONGUE
    g = [(8.5, y0 + 6.0), (8.5, y0 + 3.0)]                                                                      # groove, bead of the cup
    post = rv([(0, y0 + 1.5), (PIN_R, y0 + 1.5), (PIN_R, y0 + 3.0), g[1], g[0], (PIN_R, y0 + 6.0), (PIN_R, y1), (0, y1)])
    cup = rv([(0, y0), (STOP_R, y0), (STOP_R, YT - a), (STOP_R + 1, YT - a), (STOP_R + h, YT - b), (STOP_R + h, YT + b), (STOP_R + 1, YT + a), (STOP_R, YT + a), (STOP_R, y1 - .3), (PIN_R, y1 - .3), (PIN_R, y0 + 6.0), *g,
              (PIN_R, y0 + 3.0), (PIN_R, y0 + 1.5), (0, y0 + 1.5)])
    return solid(post), solid(cup)


R_BOSS = 4.0                           # posts of the ring round the ten M4


def ring():
    """Stand-off ring, modelled about the actuator's axis (its local z), z -69 ... -14."""
    z0, z1 = -(I.PL_IN + I.ARM_O), -14.0
    s = tube(57.4, 59.0, (0, 0, z0), (0, 0, z1))
    for d in RS04_FRONT:
        p = polar((0, 0, 0), (0, 0, 1), (1, 0, 0), 53.0, d)
        s = s.fuse(cyl(R_BOSS, p + Vector(0, 0, z0), p + Vector(0, 0, z1)), cq.Workplane("XY", origin=(0, 0, z0)).center(0, 0).transformed(rotate=(0, 0, d)).center(55.6, 0).rect(3.4, 7.5).extrude(z1 - z0).val())
    s = s.intersect(tube(48.6, 59.0, (0, 0, z0), (0, 0, z1)))
    return solid(s.cut(box(1.9, 23.6, 20, 70, -34.0, z1 + 1)))                    # the connector and its cable leave here


def outer_tread():
    """Keep the original inner shoulder, 80 mm crown and outer arc to about 27 degrees.
    The outboard side then clears the rim. Retain the r=26.5 cylindrical bond.
    Coordinates below are radius and axial offset from the y=45 wheel plane, mm.
    """
    if TWO != 45 or S.TIP_R != 40:
        raise ValueError("the reference wheel changed")
    arc = [(28 + 12 * math.sin(t), -12 * math.cos(t))
           for t in (math.pi * i / 24 for i in range(1, 17))]
    p = [(24, -9), (24.6, -11), (27, -12), (28, -12)] + arc
    # Match the tangent of the last chord of the original crown, then
    # run flat between 37.5 and 31.5. A second cubic ends on a 0.6 mm
    # bead land, tangent to it. Do not cut into the cylindrical bond.
    X = S.ARM_L
    xy = lambda r, y: (X + r, TWO + y)
    # Start on the chord. The original 30-degree vertex is a control
    # point, so the curve lies inside the stock polygon even at tangency.
    p[-1] = tuple(.4 * a + .6 * b for a, b in zip(arc[-2], arc[-1]))
    form = cq.Workplane("XY").polyline([xy(*q) for q in p])
    form = form.bezier([xy(*arc[-1]), xy(37.8, 6.6),
                        xy(37.5, 6.6)], includeCurrent=True)
    form = form.lineTo(*xy(31.5, 6.6)).bezier(
        [xy(30, 6.6), xy(28.6, 9), xy(27.1, 9)], includeCurrent=True)
    form = form.lineTo(*xy(26.5, 9)).lineTo(*xy(26.5, -9)).close()
    return form.revolve(360, (X, 0, 0), (X, 1, 0)).val()


def skate_parts(tw=TWO):
    """Outer skate wheel: aluminium core (608 seats 22 x 7), polyurethane tread; boss (stays on the shaft) in the inner seat, cap in the outer one. About the tip axle."""
    L = S.ARM_L
    rv = lambda q: turn([(r, tw + y) for r, y in q])
    core = rv([(5.5, -5), (11, -5), (11, -12), (14, -12), (15.5, -8), (22, -7), (24, -9), (26.5, -9), (26.5, 9), (24, 9), (22, 7), (15.5, 8), (14, 12), (11, 12), (11, 5), (5.5, 5)])
    core = core.cut(*[cyl(3.6, (L + 18.6 * math.cos(t), 30, 18.6 * math.sin(t)), (L + 18.6 * math.cos(t), 60, 18.6 * math.sin(t))) for t in [2 * math.pi * k / 10 for k in range(10)]])
    c = S.TIP_R - 12.0
    tread = rv([(24, -9), (24.6, -11), (27, -12), (c, -12)] + [(c + 12 * math.sin(t), -12 * math.cos(t)) for t in [math.pi * k / 24 for k in range(1, 24)]] + [(c, 12), (27, 12), (24.6, 11), (24, 9), (26.5, 9), (26.5, -9)])
    y0, y1 = YM + HB, tw - SKATE_LAND
    boss = rv([(7.5, y0 - tw), (10.0, y0 - tw), (10.0, y0 + 1 - tw), (11.0, y0 + 1 - tw), (11.0, y1 - tw), (7.5, y1 - tw)])
    cap = cyl(10.9, (L, tw + SKATE_LAND, 0), (L, tw + SKATE_HEAD, 0))
    return core, tread, boss, cap


OMNI = dict(R=37.8, plate=33.02, t=12.7, w=18.72, rc=28.445, bc=12.7, room=9.66)      # room: free half length of a roller's pocket
ROLLER = dict(pu=8.8, edge=0.8, sleeve=9.5, od=6.0, bore=3.2, pin=(3.175, 25.4))      # half lengths; the sleeve guides the ends: the tread bulges by 0.5 under load and must not reach the plates


def omni_roller():
    """One roller, its axis along z: polyurethane barrel on a bronze sleeve."""
    L, o = ROLLER, OMNI
    u, r = L["pu"] - L["edge"], lambda z: math.sqrt(o["R"] ** 2 - z * z) - o["rc"]
    s = cq.Workplane("XZ").moveTo(0, -L["pu"]).lineTo(r(u) - L["edge"], -L["pu"]).lineTo(r(u), -u).threePointArc((r(0), 0), (r(u), u)).lineTo(r(u) - L["edge"], L["pu"]).lineTo(0, L["pu"]).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()
    return solid(s.fuse(cyl(L["od"] / 2, (0, 0, -L["sleeve"]), (0, 0, L["sleeve"]))).cut(cyl(L["bore"] / 2, (0, 0, -10), (0, 0, 10))))


def omni_parts(phase=0.0):
    """Outer omni-wheel (vendor's plates, from his STEP; six rollers of our own on hardened pins) and the boss that replaces its hex hub."""
    L, o = S.ARM_L, OMNI
    c = Vector(L, TW, 0)
    plates = tube(5.46, o["plate"], (L, TW - o["t"] / 2, 0), (L, TW + o["t"] / 2, 0))
    rollers = []
    for k in range(6):
        t = math.radians(60 * k + phase)
        er, et = Vector(math.cos(t), 0, math.sin(t)), Vector(-math.sin(t), 0, math.cos(t))
        rollers.append(omni_roller().moved(cq.Location(cq.Plane(c + er * o["rc"], er, et))))
        pocket = cyl(o["w"] / 2 + 0.6, c + er * o["rc"] - et * o["room"], c + er * o["rc"] + et * o["room"])
        plates = plates.cut(pocket).fuse(cyl(ROLLER["pin"][0] / 2, c + er * o["rc"] - et * ROLLER["pin"][1] / 2, c + er * o["rc"] + et * ROLLER["pin"][1] / 2))
        plates = plates.cut(cyl(2.55, c + (er * math.cos(math.pi / 6) + et * math.sin(math.pi / 6)) * o["bc"] - Vector(0, 9, 0), c + (er * math.cos(math.pi / 6) + et * math.sin(math.pi / 6)) * o["bc"] + Vector(0, 9, 0)))
    y0, y1 = YM + HB, TW - o["t"] / 2
    boss = tube(7.5, 18.0, (L, y0 + 1, 0), (L, y1, 0)).fuse(tube(7.5, 10.0, (L, y0, 0), (L, y0 + 1.01, 0)))
    return solid(plates), compound(rollers), boss


def omni_screw_pts(phase=0.0):
    return [Vector(S.ARM_L + OMNI["bc"] * math.cos(t), TW + OMNI["t"] / 2, OMNI["bc"] * math.sin(t)) for t in [math.radians(phase + 30 + 120 * k) for k in range(3)]]


def bearing(d, D, B, y, x=S.ARM_L):
    r0, r1 = d / 2, D / 2
    a, b = r0 + (r1 - r0) * 0.27, r1 - (r1 - r0) * 0.27
    return turn([(r0, y), (a, y), (a, y + .4), (b, y + .4), (b, y), (r1, y), (r1, y + B), (b, y + B), (b, y + B - .4), (a, y + B - .4), (a, y + B), (r0, y + B)], x)


def plunger(d):
    c = COTS["plunger"]
    ye = PLG_Y + 19.0                                                      # end of the body; the ball stands `stroke` proud
    return fuse(cyl(5.0, (d, PLG_Y, 0), (d, ye, 0)), sphere(c["ball"] / 2, (d, ye + c["stroke"] - c["ball"] / 2, 0)))


def detent_offset():
    """Tangential axis offset at stow. The chamfer produces a small initial lift."""
    c = COTS["plunger"]
    yc = PLG_Y + 19.0 + c["stroke"] - c["ball"] / 2
    return DET_PIN_R - DET_CHAMFER + math.sqrt((c["ball"] / 2) ** 2 - (DET_Y - yc) ** 2) + 0.1


# ------------------------------------------------------------------------------------------------ assembly
def build():
    P, J, K, cut = [], [], [], {}
    for sd in (1, -1):
        s, A, T0 = TAG[sd], f"arm{TAG[sd]}", f"tip{TAG[sd]}"
        far, near = FAR[sd], NEAR[sd]
        loc = at(sd)
        W = lambda q, l=loc: q.moved(l)
        w = lambda p, l=loc: tuple(pt(l, p).toTuple())
        up, dn = tuple(vec(loc, (0, 1, 0)).toTuple()), tuple(vec(loc, (0, -1, 0)).toTuple())

        def add(name, shape, body, key=None, render="alu_dark", rho=None, mass=None, kind="custom", **kw):
            P.append(Part(name, shape, body, render, rho=rho, mass=mass, kind=kind, spec={**(COTS if kind == "cots" else SPEC).get(key or name.rsplit("_", 1)[0], {}), **kw}))
            return P[-1]

        # ---- actuator on its ring
        o, a, x = actuator(sd)
        act = rs04(f"arm_act_{s}", o, a, x)
        P.append(act)
        seat = I.belt_sector(sd, True)
        pad = add(f"arm_saddle_{s}", seat, "base", render="rubber", kind="consumable", mass=seat.Volume()*I.BELT_RHO,
                  pn="Belt stator bedding, one 160 degree sector", material="two-part elastomeric polyurethane, qualified on PA12 and the fixed RS04 case",
                  process="Prime and cast in place, nominal 2.3 mm. Lot test and cut wire per BELT.md", price=3.0, verified=False)
        for part in (act.name, f"belt_panel_{s}"):
            K.append((pad.name, part, "PU bonded in place, cut out through the bottom after removing the drawer. Renew per BELT.md"))
        rg = f"arm_ring_{s}"
        add(rg, place(ring(), o, a, x), "base", render="alu", rho="al")
        for k, p in enumerate(rs04_rear_holes(o, a, x)):
            J.append(Joint(f"arm_act_screw_{s}{k}", 4, tuple((p - a * (I.PL_IN + I.ARM_O - 14 + S.PLATE_T)).toTuple()), tuple(a.toTuple()), [far, rg, act.name], grade="8.8", max_engage=6.0, L=65,
                           step="A5 arm unit to the far plate"))
        # ---- link
        hb, tb, tp = f"arm_hub_{s}", f"arm_tube_{s}", f"arm_tip_{s}"
        add(hb, W(hub()), A, rho="al7075")
        add(tb, W(link_tube()), A, rho="al6082")
        add(tp, W(tip_housing()), A, rho="al7075")
        for k, d in enumerate(RS04_OUT):
            J.append(Joint(f"arm_hub_screw_{s}{k}", 5, w(pol(18, d, YF + 6)), dn, [hb, act.name], grade="10.9", max_engage=6.5, L=12, step="A4 arm to actuator"))
        a0, b0 = S_TUBE
        for k, (sx, yy) in enumerate(((a0 + 10, Y1), (a0 + 22, Y0))):            # on the neutral line: a hole there costs least
            J.append(Joint(f"arm_plug_screw_{s}{k}", 4, w((sx, yy, 0)), dn if yy == Y1 else up, [tb, hb], head="FHCS", grade="10.9", L=10, step="A1 bond and screw the arm"))
        for k, (sx, yy) in enumerate(((b0 - 12, Y1), (b0 - 24, Y0))):
            J.append(Joint(f"arm_tipplug_screw_{s}{k}", 4, w((sx, yy, 0)), dn if yy == Y1 else up, [tb, tp], head="FHCS", grade="10.9", L=10, step="A1 bond and screw the arm"))
        K += [(tb, hb, "epoxy bond (0.1 mm gap)"), (tb, tp, "epoxy bond (0.1 mm gap)")]
        # ---- trunnion
        jn, bg = f"arm_journal_{s}", f"arm_trunnion_{s}"
        add(jn, W(cyl(7.49, (0, Y1 - 6.5, 0), (0, I.PL_OUT - 0.8, 0))), A, render="steel", rho="steel")
        J.append(Joint(f"arm_journal_screw_{s}", 8, w((0, I.PL_OUT - 0.8, 0)), dn, [jn, hb], head="BHCS", grade="8.8", L=25, step="A7 journals, after the near plate"))
        add(bg, W(bearing(15, 28, 7, 58.5, 0)), A, key="61902", render="steel", mass=0.016, kind="cots")
        K += [(bg, near, "bonded in place (retaining compound, 0.1 mm gap)"), (bg, jn, "inner ring on the journal, slide fit"), (jn, hb, "seat 15 H7/h6")]
        cut.setdefault(near, []).append(W(cyl(14.1, (0, I.PL_IN - 1, 0), (0, I.PL_OUT + 1, 0))))
        # ---- stops and detent
        for k, (sg, q) in enumerate(STOP_Q.items()):
            l2 = at(sd, q)
            z, ds = sg * (HW + STOP_R), STOP_S[sg]
            po, cu = f"arm_stop_post_{s}{k}", f"arm_stop_cup_{s}{k}"
            if sg > 0:
                post, cup = rest()
                add(po, W(post), "base", key="arm_rest_post", render="alu", rho="al7075")
                add(cu, W(cup), "base", key="arm_rest_cup", render="tpu", rho="tpu")
                J.append(Joint(f"arm_stop_screw_{s}{k}", 6, w((ds, I.PL_OUT, z)), dn, [near, po], head="FHCS", grade="8.8", L=16, step="A6 stops on the near plate"))      # flush: fuses and wires lie on it
            else:
                add(po, W(cyl(PIN_R, (ds, CUP_Y[sg] + 1.5, z), (ds, I.PL_IN, z)).fuse(cyl(5.0, (ds, 50, z), (ds, I.PL_OUT - 1, z))), l2), "base", key="arm_stop_post", render="alu", rho="al7075")
                add(cu, W(cyl(STOP_R, (ds, CUP_Y[sg], z), (ds, I.PL_IN - 0.3, z)).cut(cyl(PIN_R, (ds, CUP_Y[sg] + 1.5, z), (ds, 61, z))), l2), "base", key="arm_stop_cup", render="tpu", rho="tpu")
                J.append(Joint(f"arm_stop_screw_{s}{k}", 8, w((ds, I.PL_OUT, z), l2), dn, [near, po], head="BHCS", grade="8.8", L=16, precut=(near,), step="A6 stops on the near plate"))
                cut[near].append(W(cyl(5.05, (ds, I.PL_IN - 1, z), (ds, I.PL_OUT + 1, z)), l2))       # a spigot takes the stop force, not friction
            K += [(cu, po, "bead of the cup snaps over 4.6 mm into the post's groove" if sg > 0 else "stretched over the post"), (po, act.name, "both on the body plates (module body)")]
        for k, d in enumerate(DET_S):
            pg, dp = f"arm_detent_plunger_{s}{k}", f"arm_detent_pin_{s}{k}"
            add(pg, W(plunger(d)), A, key="plunger", render="steel", mass=0.0067, kind="cots")
            add(dp, W(cyl(DET_PIN_R, (d, DET_Y, -detent_offset()), (d, I.PL_OUT - 0.1, -detent_offset()))), "base", key="arm_detent_pin", render="steel", rho="steel")
            K += [(pg, hb, "thread M10, tapped through tube and hub in one go"), (pg, tb, "thread M10, tapped through tube and hub in one go"), (dp, near, "press fit"), (dp, act.name, "both on the body plates (module body)")]
            cut[near].append(P[-1].shape.copy())
        # ---- tip
        sh = f"tip_shaft_{s}"
        if sd > 0:
            add(sh, W(solid(skate_parts()[2].fuse(cyl(7.5, (S.ARM_L, YM - HB - BOND_L, 0), (S.ARM_L, TWO - SKATE_LAND, 0))))), T0, key="tip_shaft_head", render="steel", rho="steel")
        else:
            add(sh, W(cyl(7.5, (S.ARM_L, YM - SH_L / 2, 0), (S.ARM_L, YM + SH_L / 2, 0))), T0, render="steel", rho="steel")
        for k, F in ((0, lambda q: q), (1, flip)):
            fw = lambda p, F=F: tuple(pt(loc, F(cq.Vertex.makeVertex(*p)).toTuple()).toTuple())
            nd = dn if k == 0 else up
            if sd > 0:
                tw = TW if k else TWO
                core, tread, boss, cap = skate_parts(tw)
                c0, bs, cp = f"skate_core_{s}{k}", f"skate_boss_{s}{k}", f"skate_cap_{s}{k}"
                spec = {} if k else dict(process="Turn the outboard PU shoulder to the model profile. Keep the 80 mm crown and r26.5 bond intact.",
                                         note="Measure actual moulded stock, bond, runout and residual wall before machining. Tread mass estimated from the volume ratio.")
                add(c0, W(F(core)), T0, key="skate", render="alu", mass=0.045, kind="cots", **spec)
                mass = .057
                if not k:
                    new = outer_tread()
                    mass *= new.Volume() / tread.Volume()
                    tread = new
                add(f"skate_tread_{s}{k}", W(F(tread)), T0, key="skate", render="tyre", mass=mass, kind="cots", qty=0, **spec)
                if k:
                    add(bs, W(F(boss)), T0, key="skate_boss", render="alu", rho="al7075")
                add(cp, W(F(cap)), T0, key="skate_cap", render="steel", rho="steel")
                J.append(Joint(f"tip_end_screw_{s}{k}", 8, fw((S.ARM_L, tw + SKATE_HEAD, 0)), nd, [cp, c0, sh], head="FHCS", grade="10.9", L=TIP_M8_L, precut=(c0,), step="A2 tip wheels"))       # flush: the plates and the light line are near
                K += [(f"skate_tread_{s}{k}", c0, "moulded on"), (bs if k else sh, c0, "slide fit 22 H7/h7, clamped by the M8")] + ([(bs, sh, "bonded on the shaft")] if k else [])
                bn = f"tip_clutch_{s}{k}"
                add(bn, W(F(bearing(15, 35, 16, YM))), T0, key="csk", render="steel", mass=0.075, kind="cots")
                if k:
                    K.append((bn, f"tip_clutch_{s}0", "side by side"))
            else:
                plates, rollers, boss = omni_parts(30.0 * k)
                c0, bs = f"omni_plates_{s}{k}", f"omni_boss_{s}{k}"
                add(c0, W(F(plates)), T0, key="omni", render="alu", mass=0.064, kind="cots")
                add(f"omni_rollers_{s}{k}", W(F(rollers)), T0, key="omni_roller", render="tyre", mass=0.047)                 # six in one: see `set` in release.py
                add(bs, W(F(boss)), T0, key="omni_boss", render="alu", rho="al7075")
                for m, p in enumerate(omni_screw_pts(30.0 * k)):
                    J.append(Joint(f"omni_screw_{s}{k}{m}", 5, fw(p.toTuple()), nd, [c0, bs], head="BHCS", L=20, precut=(c0,), step="A2 tip wheels"))
                J.append(Joint(f"tip_end_screw_{s}{k}", 8, fw((S.ARM_L, TW + OMNI["t"] / 2, 0)), nd, [c0, sh], head="FHCS", grade="8.8", L=TIP_M8_L, precut=(c0,), step="A2 tip wheels"))
                K += [(f"omni_rollers_{s}{k}", c0, "each on its hardened pin, running fit; laid in while the wheel's three plates are apart"), (bs, sh, "slide fit 15 H7/h6")]
                bn = f"tip_bearing_{s}{k}"
                add(bn, W(F(bearing(15, 35, 11, YM + HB - 11))), T0, key="6202", render="steel", mass=0.045, kind="cots")
            K += [(bn, tp, "bonded in the housing (removable retaining compound)"), (bn, sh, "slide fit, clamped between the bosses")]
        if sd < 0:
            add(f"tip_spacer_{s}", W(tube(7.55, 10.0, (S.ARM_L, YM - 5, 0), (S.ARM_L, YM + 5, 0))), T0, render="steel", rho="steel")
    return dict(parts=P, joints=J, links=K, cutouts=cut)


def _unit(s):
    own = (f"arm_hub_{s}", f"arm_tube_{s}", f"arm_tip_{s}", f"arm_detent_plunger_{s}0", f"arm_detent_plunger_{s}1")
    return lambda n: n in own or n.startswith((f"arm_plug_screw_{s}", f"arm_tipplug_screw_{s}", "skate_" if s == "F" else "omni_", f"tip_clutch_{s}", f"tip_bearing_{s}", f"tip_shaft_{s}",
                                               f"tip_spacer_{s}", f"tip_end_screw_{s}"))


UNITS = [("arm F with its tip", _unit("F")), ("arm R with its tip", _unit("R"))]
