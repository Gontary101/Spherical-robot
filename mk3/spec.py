"""
GYRA Mk3 specification: every governing dimension, in millimetres, in one place (CAD, simulation and control read it).

Frame: x forward, y left, z up, origin at the axle centre between the wheels.

Architecture: a split sphere. Two 20 x 4.0 in fat-bike tyres (each closed by a clear dome, so the outside is a ball)
on a stationary body 130 mm wide. Four identical RobStride 04 actuators: two drive the wheels, two swing the arms. The
arms fold inside the sphere; deployed, their tips stand on the ground fore and aft, so drive and brake torque react
on the ground through a 0.49 m lever instead of on a hanging mass (Mk2: m g L = 39.7 N m, and a lever shorter than
the wheel radius, which made every brake command first push the robot the wrong way).
"""
import math

# ---- wheels: 20 x 4.0 fat-bike tyre (ETRTO 98-406) on an 80 mm rim
BSD = 406.0                       # bead seat diameter
TYRE_W = 98.0                     # section width on the 80 mm rim
R = 295.0                         # rolling radius under load (free OD ~ 594)
R_FREE = 297.0
WHEEL_Y = 122.0                   # tyre centre plane, |y|
R_LAT = 49.0                      # section radius
# The dome makes the pair of tyres a ball that rights itself. Leaning by phi about one tyre's shoulder, the axle height is
# the outline's support function h(phi), and the robot stands up by itself where h(phi) - l cos(phi) only grows from upright
# (l: centre of mass below the axle). Two tyres 244 mm apart have a hump of 27 mm at 26 deg, so a dome INSIDE the tyre (base
# radius 226, pole 290) left a stable rest at ~60 deg lean (49 of 60 drops ended there). Flared just outside the sidewall,
# base radius 275 and pole 320, the well is 0.15 mm deep with l = 18 mm and 1.3 mm with l = 10 mm: l >= 18 mm is therefore a
# requirement on the CAD. The dome turns with its wheel, so its edge, 20 mm above the ground, rolls over what it touches.
DOME_POLE = 320.0                 # |y| of the dome's pole: overall width 640 mm
DOME_R0 = 275.0                   # dome base radius
DOME_Y0 = 176.0
COM_BELOW_MIN = 18.0              # centre of mass of the whole robot below the axle, arms stowed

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
MIN_DEG = -75.0                   # steepest: arm clears the battery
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


def wheel_profile(n_tyre=14, n_dome=10):
    """(r, |y|) outline of the outside of a wheel: tyre section from its inner side to the dome, then the dome cap."""
    c = R_FREE - R_LAT
    pts = []
    for k in range(n_tyre + 1):
        a = math.radians(-95 + (95 + 62) * k / n_tyre)       # -95 deg: inner side; 0: crown; +62: outer shoulder
        pts.append((c + R_LAT * math.cos(a), WHEEL_Y + R_LAT * math.sin(a)))
    h, r0 = DOME_POLE - DOME_Y0, DOME_R0
    rho = (r0 * r0 + h * h) / (2 * h)
    yc = DOME_POLE - rho
    a0 = math.asin(r0 / rho)
    for k in range(n_dome + 1):
        a = a0 * (1 - k / n_dome)
        pts.append((rho * math.sin(a), yc + rho * math.cos(a)))
    return pts


if __name__ == "__main__":
    for rpm in (0, 60, 100, 140, 160, 180, 190, 200, 210):
        print(f"{rpm:4d} rpm = {rpm * 2 * math.pi / 60 * R / 1000:4.2f} m/s: {torque_limit(rpm):6.1f} N m")
    h, r0 = DOME_POLE - DOME_Y0, DOME_R0
    print("dome sphere radius", (r0 * r0 + h * h) / (2 * h))
