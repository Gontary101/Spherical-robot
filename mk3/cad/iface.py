"""
Interfaces between the Mk3 CAD modules. Only these numbers cross a module boundary; everything else is a module's own
business. Frame: x forward, y left, z up, origin on the wheel axle. mm. Pose of the CAD: arms STOWED, LiDAR mast DOWN.

Plates (module body): plate_L at y = +60 ... +65, plate_R at y = -65 ... -60. 7075-T651 with integral arches to |y| = 80
and M4 battery lands to |y| = 58. The actuator mounting faces remain at |y| = 60.
Any module may bolt to a plate by naming it in a Joint (the joint drills it) and may open it through cutouts().
"""
from base import *

PL_IN, PL_OUT = S.PLATE_IN, S.PLATE_IN + S.PLATE_T          # 60, 65

# wheel-drive actuators (module wheel): output toward +-y, front face on the inner face of the side plate
DRIVE_O = PL_IN - 25.0                                       # |y| of the RS04 local origin: 35 -> front face 60, output 60.5
DRIVE_X = {1: (1, 0, 0), -1: (1, 0, 0)}                      # local x of the drive actuators
# arm actuators (module arm): front one outputs toward +y, rear one toward -y
ARM_O = 9.0                                                  # |y| of the origin: body y -18.2 ... 34, output face 34.5
ARM_C = {1: (S.PIVOT_X, ARM_O, S.PIVOT_Z), -1: (-S.PIVOT_X, -ARM_O, S.PIVOT_Z)}       # side +1 = front arm, -1 = rear arm

# Only the fixed cylindrical stator supports the removable belt. The drive
# disc, shaft and moving arm remain outside this load path.
BELT_RADII = (60.0, 62.3, 66.0)       # case, bond face on PA12, outside shoulder
BELT_Y = (18.5, 31.4, 33.0)           # adhesive edges and outside of the wall
BELT_HALF = 80.0                      # symmetric about the outward radial line
BELT_RHO = 1.10e-6                    # kg/mm3 of qualified cured compounds


def belt_sector(side, adhesive):
    """Cylindrical seat on the front (+1) or rear (-1) fixed actuator."""
    r, e, b = BELT_RADII
    y0, y1, y2 = BELT_Y
    lo, hi, end = (r, e, y1) if adhesive else (e, b, y2)
    profile = [(lo, y0), (hi, y0), (hi, end), (lo, end)]
    s = cq.Workplane("XY").polyline(profile).close().revolve(2 * BELT_HALF, (0, 0, 0), (0, 1, 0)).val()
    s = rot_y(s, -BELT_HALF).translate(Vector(S.PIVOT_X, 0, S.PIVOT_Z))
    return s if side == 1 else rot_z(s, 180)


R_BODY = 288.0             # nothing of the stationary body outside this radius (x-z; the covers are its surface), nor below z = S.BELLY_Z
Y_BODY = 65.0              # nor outside |y| = 65 except the snout and what is inside pod_envelope()
Y_TYRE = S.WHEEL_IN                                           # 68: inner side of the tread; 3 mm static clearance minimum to it


# ---- the bowls: each wheel hangs on one disc at the outer end of its hub, so the hemisphere is an open bowl around stationary equipment
# that is bolted to the outer face of the side plate. The wheel leaves as one piece (cap, shaft and snout screws: service.py proves it and counts them): then everything in the bowl is open.
POD_R0 = 62.0                      # stationary equipment stays outside the hub and the snout flange,
POD_Y = (65.0, 146.0)              # between the plate and this plane; the wheel's disc stays at |y| >= 150 outside r 62
POD_R1 = ((65.0, 245.0), (110.0, 245.0), (146.0, 232.0))        # (|y|, r): outer limit; only ever smaller outward, so the wheel slides off
BOWL_GAP = 4.0                     # the wheel's inner surface stays this far outside that limit, deflected under the load cases


def pod_envelope(side, grow=0.0):
    """Stationary space inside a wheel (side +1 left, -1 right); with grow, what the rotating parts must keep out of."""
    y0, y1 = POD_Y[0], POD_Y[1] + grow
    pts = [(POD_R0 - grow, y0)] + [(r + grow, y) for y, r in POD_R1[:-1]] + [(POD_R1[-1][1] + grow, y1), (POD_R0 - grow, y1)]
    return revolve_y([(r, side * y) for r, y in pts])


def arm_sweep(side, margin=2.0):
    """Volume swept by an arm (strip + tip wheels) over its whole travel, for keep-out checks."""
    sg = side
    px = sg * S.PIVOT_X
    hw, L, tr = 16.0 + margin, S.ARM_L, S.TIP_R + margin         # arm at most 32 mm wide where it passes the drive actuator
    a0, a1 = S.MIN_DEG, S.STOW_DEG
    def sector(r0, r1, y0, y1, n=60):
        pts = [(px + sg * r1 * math.cos(math.radians(a0 + (a1 - a0) * k / n)), r1 * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]
        q = [(px + sg * r0 * math.cos(math.radians(a1 + (a0 - a1) * k / n)), r0 * math.sin(math.radians(a1 + (a0 - a1) * k / n))) for k in range(n + 1)]
        return extrude_xz(pts + q, min(y0, y1), max(y0, y1))
    ys = [sg * S.ARM_Y[0], sg * S.ARM_Y[1]]
    parts = [sector(5.0, L - 1, ys[0] - sg * margin * 0, ys[1])]
    for a in (a0, a1):                                       # the arm's own half width beyond the end angles
        d = V(sg * math.cos(math.radians(a)), 0, math.sin(math.radians(a)))
        n = V(-d.z, 0, d.x)
        p = [V(px, 0, 0) + n * hw, V(px, 0, 0) - n * hw, V(px, 0, 0) + d * L - n * hw, V(px, 0, 0) + d * L + n * hw]
        parts.append(extrude_xz([(q.x, q.z) for q in p], min(ys), max(ys)))
        c = V(px, 0, 0) + d * L
        parts.append(cyl(tr, (c.x, sg * (S.TIP_Y[1] - 14), c.z), (c.x, sg * 60.0, c.z)))
    parts.append(sector(L - tr, L + tr, sg * (S.TIP_Y[1] - 14), sg * 60.0))
    return parts


# keep-outs other modules must respect (x0, x1, y0, y1, z0, z1) or solids; see README.md
def keepouts():
    return {
        "drive actuators": cyl(62, (0, -60, 0), (0, 60, 0)),
        "arm actuator F": cyl(62, (S.PIVOT_X, -60, 0), (S.PIVOT_X, 34.5, 0)),
        "arm actuator R": cyl(62, (-S.PIVOT_X, -34.5, 0), (-S.PIVOT_X, 60, 0)),
        "arm sweep F": arm_sweep(1), "arm sweep R": arm_sweep(-1),
    }


# LC-M, every module in a landing: no one figure. calc_landing.py follows one wheel and both wheels from 0.22 m (with 4 kg from 0.20 m) in time, at every pitch, and keeps in landing.npz how the
# frame gives; calc_modules.py loads each module with what it feels there at its own frequency, 40 ... 60 g and more. Factor 1.5 against yield for the battery, 1.15 for the rest

# load cases every structural part is sized for (safety factor on yield >= 1.5, bolts by VDI-style slip/proof checks)
M_ROBOT, CARGO = 35.7, 4.0                 # kg; LC1, LC3, LC7 with cargo: that is the normal state. Drops: calc_wheel.py (0.22 m, with cargo 0.20 m)
LOADS = {
    "LC1 drop, one wheel, 3 g": dict(where="tread contact (0, +-90, -295)", F=(0, 0, 3 * (M_ROBOT + CARGO) * 9.81)),
    "LC2 kerb strike": dict(where="tread contact, front (295, +-90, 0)", F=(-1000.0, 0, 0)),
    "LC3 side load": dict(where="tread contact (0, +-90, -295)", F=(0, 400.0, 0.7 * (M_ROBOT + CARGO) * 9.81)),
    "LC4 drive torque": dict(where="wheel, about y", T=120.0),
    "LC5 arm at peak torque": dict(where="tip, normal to the arm", F_normal=300.0, F_lateral=120.0, T=120.0),
    "LC6 fall on the side": dict(where="pole of the cap, inward", F=1500.0),
    # climbing: the weight goes along the arm, not across it (LC5). Sideways: the largest low-passed force in 19 simulated kerbs is 79 N
    # (150 mm, -30 deg); in the runs it does not coincide with the largest weight (38 N at the 514 N peak), here both act at once
    "LC7 whole weight on one wheel of one tip": dict(where="tip, any direction in the arm's plane the motor can hold", F=(M_ROBOT + CARGO) * 9.81, F_lateral=80.0),
}
