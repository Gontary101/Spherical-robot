"""
The robot's colour camera: where it sits, what it covers, and what its sensor makes of the light. numpy only.

Lens position and tilt come from autonomy/simworld.py (CAM_X, CAM_Z, CAM_TILT: the left imager, origin of the depth picture). The colour lens of
the D435i lies 15 mm beside the left imager along the housing; the camera stands upright with the colour lens at the bottom (cad/body.py), so it is 15 mm lower.
Pictures here are already turned upright: 720 wide, 1280 high (the D435i's 1280 x 720 mode), 69.4 deg over the long side.

Axes of the camera: x right, y down, z forward. World: z up. Base frame of the robot: origin on the axle, x forward, y left.
"""
import math

import numpy as np

W, H = 720, 1280
F = (H / 2) / math.tan(math.radians(69.4 / 2))              # pixels: 924
R_WHEEL = 0.295                                             # axle over the ground
TILT = math.radians(20)
LENS = np.array([0.2629 - 0.015 * math.sin(TILT), 0.0, -0.0414 - 0.015 * math.cos(TILT)])       # colour lens in the base frame
LIDAR = np.array([0.0, 0.0, 0.376])                         # optical centre with the mast up (simworld.LIDAR_Z)
MOUNTS = dict(built=(LENS, TILT, W, H, F))
# two others, only to compare (README.md): the same camera looking level; a small extra colour camera with a wide lens (100 x 67 deg) on the mast, looking 12 deg up
MOUNTS["level"] = (np.array([0.2629, 0.0, -0.0414 - 0.015]), 0.0, W, H, F)
MOUNTS["mast"] = (np.array([0.05, 0.0, 0.376]), math.radians(-12), 1280, 712, 640 / math.tan(math.radians(50)))


def mount(name):
    return MOUNTS[name]


def rot(yaw, pitch=0.0):
    """Base to world; pitch > 0: nose down."""
    c, s, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])


def lens_axes(tilt=TILT):
    """Columns: right, down, forward of the camera in the base frame."""
    c, s = math.cos(tilt), math.sin(tilt)
    return np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]], float)


def pose(x, y, ground, yaw, pitch=0.0, m="built"):
    """(R, o): camera axes and lens position in the world for a robot standing at x, y on ground height `ground`."""
    lens, tilt = mount(m)[:2]
    B = rot(yaw, pitch)
    return B @ lens_axes(tilt), np.array([x, y, ground + R_WHEEL]) + B @ lens


def project(P, R, o, m="built"):
    """World points -> u, v (pixels), depth along the axis (m)."""
    _, _, w, h, f = mount(m)
    q = (np.asarray(P, float) - o) @ R
    z = np.where(np.abs(q[..., 2]) < 1e-9, 1e-9, q[..., 2])
    return w / 2 + f * q[..., 0] / z, h / 2 + f * q[..., 1] / z, q[..., 2]


def ray(u, v, m="built"):
    """Directions in camera axes with z = 1."""
    _, _, w, h, f = mount(m)
    u, v = np.asarray(u, float), np.asarray(v, float)
    return np.stack([(u - w / 2) / f, (v - h / 2) / f, np.ones(np.broadcast(u, v).shape)], -1)


def highest_seen(d, m="built", pitch=0.0):
    """Height above the ground of the upper edge of the picture, d metres in front of the lens."""
    lens, tilt, _, h, f = mount(m)
    return R_WHEEL + lens[2] + d * math.tan(math.atan(h / 2 / f) - tilt - pitch)


# ---------------------------------------------------------------------------------------------- sensor
LUX = dict(sun=20000.0, shade=5000.0, dusk=10.0, night=2.0)     # light on the ground, assumed
E_PER_LUX_S = 1e16 * (1.4e-6) ** 2 * 0.17 * 0.18 * 0.85 / 16      # electrons per pixel, lux and second for a mid grey: 1.4 um pixels, f/2.0, QE x colour filter 0.17 (assumed)
T_MAX, N_AIM, N_FULL, READ = 1 / 30, 700.0, 4500.0, 2.5           # s, electrons for mid grey by day, full well, read noise


def expose(lin, light, yaw_rate=0.0, pitch_rate=0.0, seed=0, f=F):
    """Scene-linear RGB -> 8-bit picture of the camera: automatic exposure, blur of the turning robot, shot and read noise, the camera's own
    smoothing, sRGB curve. Returns (picture, exposure time in s, electrons of a mid grey)."""
    from scipy.ndimage import gaussian_filter, uniform_filter1d
    r = np.random.default_rng([seed, 9])
    lin = np.clip(lin, 0, None).astype(np.float32)
    lum = lin @ np.array([0.2126, 0.7152, 0.0722], np.float32)
    grey = float(np.exp(np.log(np.clip(lum, 1e-5, None)).mean())) * 1.15          # metering: geometric mean of the whole picture
    rate = E_PER_LUX_S * LUX[light]
    t = min(T_MAX, N_AIM / rate)
    n = rate * t
    x = lin / grey
    for ax, w in ((1, yaw_rate), (0, pitch_rate)):
        k = int(round(abs(w) * t * f))
        if k > 1:
            x = uniform_filter1d(x, k, axis=ax, mode="nearest")
    e = np.minimum(r.poisson(np.minimum(x * n, 1e6)) + r.normal(0, READ, x.shape), N_FULL * max(1.0, 1.0)).astype(np.float32)
    sig = 0.55 if n > 200 else 0.9 if n > 6 else 1.3                               # demosaicing and, in the dark, stronger smoothing
    e = np.stack([gaussian_filter(e[..., i], sig) for i in range(3)], -1)
    y = np.clip(e / n * 0.18, 0, None)
    y = np.where(y < 0.6, y, 0.6 + 0.4 * (1 - np.exp(-(y - 0.6) / 0.4)))             # soft shoulder
    s = np.where(y <= 0.0031308, 12.92 * y, 1.055 * np.power(np.maximum(y, 1e-9), 1 / 2.4) - 0.055)
    return (np.clip(s, 0, 1) * 255 + 0.5).astype(np.uint8), t, n


LOG0, LOG1 = -10.0, 5.0                                                          # range of the stored linear pictures, powers of two


def pack(lin):
    return (np.clip((np.log2(np.maximum(lin, 2.0 ** LOG0)) - LOG0) / (LOG1 - LOG0), 0, 1) * 255 + 0.5).astype(np.uint8)


def unpack(im):
    return np.exp2(im.astype(np.float32) / 255 * (LOG1 - LOG0) + LOG0)
