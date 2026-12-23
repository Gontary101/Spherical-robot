"""
GYRA Mk3 specification: every governing dimension, in millimetres, in one place (CAD, simulation and control read it).

Frame: x forward, y left, z up, origin at the axle centre between the wheels.

Architecture: a split sphere. Two hemispheres covered with chevron rubber tread turn on a stationary body 130 mm wide. Four identical RobStride 04 actuators: two drive the wheels, two swing the arms. The
arms fold inside the sphere; deployed, their tips stand on the ground fore and aft, so drive and brake torque react
on the ground through a 0.49 m lever instead of on a hanging mass (Mk2: m g L = 39.7 N m, and a lever shorter than
the wheel radius, which made every brake command first push the robot the wrong way).
"""
import math

# ---- wheels: two treaded hemispheres. The robot is a ball
# Leaning by phi about its shoulder, the axle height is the outline's support function h(phi); the robot stands up by itself where
# h(phi) - l cos(phi) only grows from upright (l: centre of mass below the axle). For a wheel that stands on a crown at |y| = CROWN_Y,
# the narrowest outline that satisfies this is a sphere about the robot's centre through that crown: so the best shape is a ball,
# R_SPHERE = sqrt(CROWN_Y^2 + R_FREE^2) = 314.7 mm, its equator shaved by 17.7 mm so that it stands on two tread rings.
R_FREE = 297.0                    # crown radius
R = 295.0                         # rolling radius under load (tread compression)
WHEEL_IN = 68.0                   # inner edge of the tread, |y| (3 mm from the side plates)
CROWN_Y = 104.0                   # outer edge of the crown; outside it the outline is the sphere
WHEEL_Y = 90.0                    # effective contact plane, |y| (middle of the crown)
R_SPHERE = math.hypot(CROWN_Y, R_FREE)
WIDTH = 2 * R_SPHERE              # 629 mm
BELT_R = 287.0                    # surface of the stationary belt between the hemispheres
CAP_R = 165.0                     # smooth end cap inside this radius, chevron tread outside it
COM_BELOW_MIN = 12.0              # centre of mass of the whole robot below the axle, arms stowed

# ---- body
PLATE_IN = 60.0                   # inner face of the side plates, |y|
PLATE_T = 5.0
PIVOT_X = 185.0                   # arm pivots at (+-185, 0)
PIVOT_Z = 0.0
ARM_L = 400.0                     # pivot to tip-wheel axle
ARM_Y = (35.0, 57.0)              # arm strip |y| (front arm at +y, rear arm at -y)
TIP_R = 40.0                      # 80 mm x 24 mm inline-skate wheels, two per tip on one axle:
TIP_Y = (46.0, -20.0)             # front tip's wheel planes, y (rear tip mirrored). Two, because with one wheel per tip
                                  # the robot balanced on a line whenever the arms carried it, and fell over sideways;
                                  # at these offsets the arms still pass each other while they unfold
STOW_DEG = 154.4                  # arm direction when stowed, from +x toward +z (front arm; the rear is mirrored)
MIN_DEG = -90.0                   # straight down: on stairs the rear tip reaches the lower tread 10 to 20 mm longer than at -75; more gives nothing
BELLY_Z = -181.0

# ---- actuator: RobStride 04 (Seeed 100049824). Geometry measured from the vendor STEP RS04.stp (z along output axis)
RS04 = dict(
    od=120.0, face=25.0, rear_mount=-14.0, back=-27.2, back_r=47.0, out_face=25.5, out_r=24.0,
    front_holes=(10, 106.0, 4.0, 6.0),      # n, PCD, M, depth
    rear_holes=(10, 106.0, 4.0, 6.0),
    out_holes=(9, 36.0, 5.0, 8.0), dowels=(3, 35.86, 6.0, 2.7),   # dowel protrusion above the output face
    mass=1.420, T_rated=40.0, T_peak=120.0, rpm0=200.0, ratio=9.0, kt=2.1, R_line=0.16, L_line=0.211e-3,
    ke_line_rms_krpm=16.9, pole_pairs=21, I_peak=90.0, I_rated=27.0, V=(15.0, 60.0), price=255.0)

VBUS = 48.0                       # 13S pack, nominal
VBUS_MAX = 54.6

# ---- periscope
MAST_TRAVEL = 120.0
LIDAR_Z0 = 256.0                  # optical centre stowed (upside-down Mid-360: -52 ... +7 deg)


def torque_limit(rpm, vbus=VBUS, a=RS04):
    """Peak output torque (N m) at an output speed from the vendor's motor constants: voltage circle with back-EMF,
    resistance and synchronous reactance, and the peak phase current."""
    w = abs(rpm) * a["ratio"]                                 # motor rpm
    emf = a["ke_line_rms_krpm"] / math.sqrt(3) * math.sqrt(2) * w / 1000.0
    vph = vbus / math.sqrt(3)
    if emf >= vph:
        return 0.0
    Rp, Lp = a["R_line"] / 2, a["L_line"] / 2
    X = a["pole_pairs"] * w * 2 * math.pi / 60 * Lp
    A, B, C = Rp * Rp + X * X, 2 * emf * Rp, emf * emf - vph * vph
    i = (-B + math.sqrt(B * B - 4 * A * C)) / (2 * A) if A > 0 else 1e9
    i = min(i, a["I_peak"])
    return min(a["kt"] * i / math.sqrt(2), a["T_peak"])


def wheel_profile(n_crown=4, n_sphere=22):
    """(r, |y|) outline of a wheel over the tread tops: inner edge, crown (1.5 mm of taper), sphere to the pole."""
    pts = [(R_FREE - 22.0, WHEEL_IN), (R_FREE - 4.0, WHEEL_IN), (R_FREE - 1.5, WHEEL_IN + 3.0)]
    for k in range(1, n_crown + 1):
        y = WHEEL_IN + 3.0 + (CROWN_Y - WHEEL_IN - 3.0) * k / n_crown
        pts.append((R_FREE - 1.5 * max(0.0, 1 - (y - WHEEL_IN) / 20.0), y))
    a0 = math.asin(CROWN_Y / R_SPHERE)
    for k in range(1, n_sphere + 1):
        a = a0 + (math.pi / 2 - a0) * k / n_sphere
        pts.append((R_SPHERE * math.cos(a), R_SPHERE * math.sin(a)))
    pts[-1] = (0.0, R_SPHERE)
    return pts


if __name__ == "__main__":
    for rpm in (0, 60, 100, 140, 160, 180, 190, 200, 210):
        print(f"{rpm:4d} rpm = {rpm * 2 * math.pi / 60 * R / 1000:4.2f} m/s: {torque_limit(rpm):6.1f} N m")
