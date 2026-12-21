"""
Interfaces between the Mk3 CAD modules. Only these numbers cross a module boundary; everything else is a module's own
business. Frame: x forward, y left, z up, origin on the wheel axle. mm. Pose of the CAD: arms STOWED, LiDAR mast DOWN.

Plates (module body): plate_L at y = +60 ... +65, plate_R at y = -65 ... -60, 6061-T6.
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

R_BODY = 288.0             # nothing of the stationary body outside this radius (x-z; the covers are its surface), nor below z = S.BELLY_Z
Y_BODY = 65.0              # nor outside |y| = 65 except the wheel module's snout (fasteners on the plates: <= 70)
Y_TYRE = S.WHEEL_IN                                           # 68: inner side of the tread; 3 mm static clearance minimum to it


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


# load cases every structural part is sized for (safety factor on yield >= 1.5, bolts by VDI-style slip/proof checks)
M_ROBOT = 27.0
LOADS = {
    "LC1 drop, one wheel, 3 g": dict(where="tyre contact (0, +-122, -295)", F=(0, 0, 3 * M_ROBOT * 9.81)),
    "LC2 kerb strike": dict(where="tyre contact, front (295, +-122, 0)", F=(-1000.0, 0, 0)),
    "LC3 side load": dict(where="tyre contact (0, +-122, -295)", F=(0, 400.0, 0.7 * M_ROBOT * 9.81)),
    "LC4 drive torque": dict(where="wheel, about y", T=120.0),
    "LC5 arm at peak torque": dict(where="tip, normal to the arm", F_normal=300.0, F_lateral=120.0, T=120.0),
    "LC6 fall on the dome": dict(where="dome pole, inward", F=1500.0),
}
