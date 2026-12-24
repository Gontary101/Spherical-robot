"""
Test worlds shared by the benches, autonomy and the demo. Every function returns (xml, height): the string for
model.build_xml(world=...) and height(xs, ys) -> ground heights (m, vectorised, world coordinates) of the same terrain. The flat
floor at z = 0 is build_xml's. Friction belongs to the robot's tyres and tips (build_xml(mu=...)), not to the world.
"""
import functools
import math
import os
import sys

import numpy as np

COL = (".62 .54 .43 1", ".55 .57 .60 1", ".50 .55 .48 1")


class Terrain:
    """Boxes standing on the floor (yawed), infinite ramps (tilted planes) and finite wedges."""

    def __init__(self):
        self.boxes, self.ramps, self.xml = [], [], []

    def box(self, x, y, hx, hy, top, yaw=0.0, col=0, nose=0.0):
        """nose: radius of the two edges across its x (a block with its upper part set back and a bar in either edge)."""
        c, s = math.cos(yaw), math.sin(yaw)
        self.boxes.append((x, y, hx, hy, top, c, s, nose))
        look = f'euler="0 0 {yaw:.6f}" rgba="{COL[col % 3]}" friction="0.9 0.01 0.001"/>'
        t = (top - nose) / 2
        self.xml.append(f'<geom type="box" pos="{x:.5f} {y:.5f} {t:.5f}" size="{hx:.5f} {hy:.5f} {t:.5f}" {look}')
        if nose:
            self.xml.append(f'<geom type="box" pos="{x:.5f} {y:.5f} {top / 2:.5f}" size="{hx - nose:.5f} {hy:.5f} {top / 2:.5f}" {look}')
            for k in (1, -1):
                u = k * (hx - nose)
                self.xml.append(f'<geom type="cylinder" pos="{x + c * u:.5f} {y + s * u:.5f} {top - nose:.5f}" size="{nose:.5f} {hy:.5f}" '
                                f'zaxis="{-s:.6f} {c:.6f} 0" rgba="{COL[col % 3]}" friction="0.9 0.01 0.001"/>')
        return self

    def ramp(self, x0, y0, yaw, slope, length=None, width=40.0, col=1):
        """Plane rising at `slope` (rad) along direction yaw from the line through (x0, y0); length (horizontal) None: endless."""
        L = 40.0 if length is None else length
        c, s, cy, sy, th = math.cos(slope), math.sin(slope), math.cos(yaw), math.sin(yaw), 0.5
        half = L / c / 2
        # a slab whose upper face is the ramp
        u, z = L / 2 + s * th, L / 2 * math.tan(slope) - c * th
        X = (c * cy, c * sy, s)
        self.xml.append(f'<geom type="box" pos="{x0 + cy * u:.5f} {y0 + sy * u:.5f} {z:.5f}" size="{half:.5f} {width / 2:.4f} {th}" '
                        f'xyaxes="{X[0]:.7f} {X[1]:.7f} {X[2]:.7f} {-sy:.7f} {cy:.7f} 0" rgba="{COL[col]}" friction="0.9 0.01 0.001"/>')
        self.ramps.append((x0, y0, cy, sy, math.tan(slope), L, width / 2))
        return self

    def height(self, xs, ys):
        x, y = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        z = np.zeros(x.shape)
        for bx, by, hx, hy, top, c, s, r in self.boxes:
            dx, dy = x - bx, y - by
            u = np.abs(c * dx + s * dy)
            if r:
                e = np.clip(u - (hx - r), 0.0, r)
                top = top - r + np.sqrt(r * r - e * e)
            z = np.where((u <= hx) & (np.abs(c * dy - s * dx) <= hy), np.maximum(z, top), z)
        for x0, y0, c, s, t, L, w in self.ramps:
            u, v = (x - x0) * c + (y - y0) * s, (y - y0) * c - (x - x0) * s
            z = np.where((u >= 0) & (u <= L) & (np.abs(v) <= w), np.maximum(z, u * t), z)
        return z

    def out(self):
        return "\n    ".join(self.xml), self.height


def flat():
    return "", Terrain().height


def slope(deg, x0=-20.0, yaw=0.0):
    """Endless slope rising along yaw; with x0 = -20 its height at the origin is 20 tan(deg): see start_z()."""
    return Terrain().ramp(x0 * math.cos(yaw), x0 * math.sin(yaw), yaw, math.radians(deg), 60.0, 60.0).out()


def ramp(deg, x0=1.5, length=4.0, landing=3.0, width=3.0):
    """Ramp up to a landing and a drop at its end."""
    a = math.radians(deg)
    return Terrain().ramp(x0, 0, 0.0, a, length, width).box(x0 + length + landing / 2, 0, landing / 2, width / 2, length * math.tan(a)).out()


def kerb(h, x0=1.0, depth=4.0, yaw=0.0, width=3.0, far=False, nose=0.0):
    """One edge up at x0 and one down at x0 + depth, turned by yaw about (x0, 0), or about (x0 + depth, 0) with far."""
    c, s, k = math.cos(yaw), math.sin(yaw), -1 if far else 1
    return Terrain().box(x0 + depth * far + k * c * depth / 2, k * s * depth / 2, depth / 2, width / 2, h, yaw, nose=nose).out()


def cable_bridge(x0=1.0, yaw=0.0, width=3.0, h=0.045, flank=0.15, top=0.30):
    """The rubber bridge over the cables in the passage of demo/world/quarter.py: flanks of 16.7 deg and a flat lid, turned by yaw about (x0, 0)."""
    c, s, u, a = math.cos(yaw), math.sin(yaw), flank + top / 2, math.atan2(h, flank)
    e = 2 * flank + top
    return Terrain().ramp(x0, 0.0, yaw, a, flank, width).ramp(x0 + c * e, s * e, yaw + math.pi, a, flank, width) \
        .box(x0 + c * u, s * u, top / 2, width / 2, h, yaw).out()


def stairs(rise, run, n=6, x0=1.0, landing=2.0, down=True, jitter=0.0, seed=0, yaw=0.0, width=2.4, nose=0.009):
    """n risers up from x0, a landing, and the same flight down again; nose: radius of the edges. jitter: random error of every edge and tread height
    (m, uniform +-). yaw turns the flight about (x0, 0)."""
    rng = np.random.default_rng(seed)
    T, c, s = Terrain(), math.cos(yaw), math.sin(yaw)
    j = lambda: float(rng.uniform(-jitter, jitter)) if jitter else 0.0
    end = (n - 1) * run + landing + ((n - 1) * run if down else 0.0)
    for i in range(n):
        a, b = i * run + (j() if i else 0.0), end - (i * run + j() if down else 0.0)
        T.box(x0 + c * (a + b) / 2, s * (a + b) / 2, (b - a) / 2, width / 2, (i + 1) * rise + j(), yaw, i, nose)
    return T.out()


def rubble(hmax=0.08, seed=0, x0=1.0, length=4.0, width=3.0, density=9.0, size=(0.10, 0.45)):
    """Random flat stones and boards up to hmax, any heading, overlapping."""
    rng, T = np.random.default_rng(seed), Terrain()
    for _ in range(int(density * length * width)):
        T.box(x0 + rng.uniform(0, length), rng.uniform(-width / 2, width / 2), rng.uniform(*size) / 2, rng.uniform(*size) / 2,
              hmax * rng.uniform(0.2, 1.0) ** 1.3, rng.uniform(0, math.pi), int(rng.integers(3)))
    return T.out()


def uneven(seed=0, family="mixed", k=1.0, half=7.0, centre=(0.0, 0.0)):
    """Uneven ground of the Mk2 benchmark (sim/terrain.py: hills, gravel, potholes, low kerbs), the piece of 2 half x 2 half metres
    around `centre`, lifted so that all of it is above the floor. centre: away from the flat pad at the origin."""
    sys.path.insert(1, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "sim"))
    import terrain as T
    h = T.make(np.random.default_rng(seed), family, k)
    sp = 2 * T.HALF / (T.N - 1)
    c, r, n = round((centre[0] + T.HALF) / sp), round((centre[1] + T.HALF) / sp), round(half / sp)
    z = h[r - n:r + n + 1, c - n:c + n + 1]
    z = z - z.min() + 0.01
    return _field(z, sp)


def _field(z, sp):
    """World made of a grid of heights (rows along y, columns along x, sp metres apart, centred at the origin)."""
    lo, span, ny, nx = float(z.min()), max(float(z.max() - z.min()), 1e-4), z.shape[0] - 1, z.shape[1] - 1
    a, b = nx * sp / 2, ny * sp / 2
    text = " ".join(f"{v:.5f}" for v in z[::-1].ravel())                              # (the file format counts rows from the far side)
    xml = (f'</worldbody><asset><hfield name="uneven" nrow="{ny + 1}" ncol="{nx + 1}" size="{a:.6f} {b:.6f} {span:.6f} 0.5" elevation="{text}"/></asset>'
           f'<worldbody><geom name="uneven" type="hfield" hfield="uneven" pos="0 0 {lo:.6f}" rgba="{COL[0]}" friction="0.9 0.01 0.001"/>')

    def height(xs, ys):                                        # each cell is split along its diagonal, as in MuJoCo
        x, y = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        u, v = np.clip((x + a) / sp, 0, nx - 1e-6), np.clip((y + b) / sp, 0, ny - 1e-6)
        i, j = v.astype(int), u.astype(int)
        u, v = u - j, v - i
        A, B, C, D = z[i, j], z[i, j + 1], z[i + 1, j], z[i + 1, j + 1]
        return np.where(u >= v, A + u * (B - A) + v * (D - B), A + v * (C - A) + u * (D - C))
    return xml, height


def slabs(step, rng, half, a=0.4):
    """Slabs of 40 x 40 cm, each a box of its own (a step in a height field has no edge), up to `step` higher or lower than their neighbour."""
    n = (round(2 * half[1] / a), round(2 * half[0] / a))
    dz, tx, ty = rng.uniform(-step / 2, step / 2, n), rng.normal(0, 0.003, n), rng.normal(0, 0.003, n)
    dz += 0.01 - (dz - a / 2 * (np.abs(tx) + np.abs(ty))).min()
    xml, t = [], 0.03
    for j in range(n[0]):
        for i in range(n[1]):
            p, q = tx[j, i], ty[j, i]
            m = t * np.array([-p, -q, 1.0]) / math.sqrt(1 + p * p + q * q)
            xml.append(f'<geom type="box" pos="{(i + .5) * a - half[0] - m[0]:.5f} {(j + .5) * a - half[1] - m[1]:.5f} {dz[j, i] - m[2]:.5f}" size="{a / 2} {a / 2} {t}" '
                       f'xyaxes="1 0 {p:.6f} 0 1 {q:.6f}" rgba="{COL[(i + 2 * j) % 3]}" friction="0.9 0.01 0.001"/>')

    def height(xs, ys):
        x, y = np.broadcast_arrays(np.asarray(xs, float) + half[0], np.asarray(ys, float) + half[1])
        i, j = np.floor(x / a).astype(int), np.floor(y / a).astype(int)
        on = (i >= 0) & (i < n[1]) & (j >= 0) & (j < n[0])
        i, j = np.clip(i, 0, n[1] - 1), np.clip(j, 0, n[0] - 1)
        return np.where(on, dz[j, i] + tx[j, i] * (x - (i + .5) * a) + ty[j, i] * (y - (j + .5) * a), 0.0)
    return "\n    ".join(xml), height


def street(kind, seed=0, half=(8.0, 4.0), sp=0.02):
    """Everyday surfaces. slabs: up to 5 mm higher or lower than their neighbour and slightly tilted; slabs20: the same, badly
    laid, up to 20 mm (slabs40: 40 mm); cobbles: 11 cm setts in shifted rows, crowns of 10 to 15 mm; asphalt: waves of 8 mm from trough to crest (0.8 to 3 m long) and every few metres an edge of 20 mm, up or down."""
    rng = np.random.default_rng(seed)
    if kind.startswith("slabs"):
        return slabs({"slabs": 0.005, "slabs20": 0.020, "slabs40": 0.040}[kind], rng, half)
    x, y = np.meshgrid(np.arange(-half[0], half[0] + sp / 2, sp), np.arange(-half[1], half[1] + sp / 2, sp))
    if kind == "cobbles":
        q = 0.11
        j = np.floor(y / q).astype(int) - int(-half[1] / q) + 1
        xs = x + 0.5 * q * (j % 2)
        i = np.floor(xs / q).astype(int) - int(-half[0] / q) + 1
        n = (j.max() + 1, i.max() + 1)
        crown, dz = rng.uniform(0.010, 0.015, n), rng.uniform(-0.003, 0.003, n)
        r2 = ((xs % q - q / 2) ** 2 + (y % q - q / 2) ** 2) / (q / 2) ** 2
        z = dz[j, i] - crown[j, i] * np.minimum(r2, 1.0)
    else:
        z = np.zeros_like(x)
        for _ in range(8):
            k, a = 2 * math.pi / rng.uniform(0.8, 3.0), rng.uniform(0, 2 * math.pi)
            z += np.sin(k * (x * math.cos(a) + y * math.sin(a)) + rng.uniform(0, 6.3))
        z *= 0.004 / np.percentile(np.abs(z), 95)
        for x0 in np.arange(-half[0] + 1.5, half[0], 3.0) + rng.uniform(-0.8, 0.8, len(np.arange(-half[0] + 1.5, half[0], 3.0))):
            if abs(x0) > 0.6:
                a = math.tan(rng.uniform(-0.5, 0.5))
                z += 0.020 * (1 if rng.random() < 0.5 else -1) * (x - x0 - a * y > 0)
    return _field(z - z.min() + 0.01, sp)


def start_z(height, x=0.0, y=0.0, clear=0.004):
    """Axle height for a robot placed at (x, y): the ground under both tyres, dilated by the wheel."""
    import spec as S
    R, W = S.R_FREE * 1e-3, S.WHEEL_Y * 1e-3
    u = np.linspace(-R, R, 121) * 0.999
    return float(max((height(x + u, np.full(u.shape, y + s * W)) + np.sqrt(R * R - u * u)).max() for s in (1, -1))) + clear


class as_mapped:
    """The same terrain as an elevation map would show it: cells, frozen noise per cell, and a shift of the whole map."""
    def __init__(self, height, noise=0.010, shift=(0.0, 0.0), cell=0.02, seed=0):
        self.a = height, noise, shift, cell, seed

    def __call__(self, xs, ys):
        height, noise, shift, cell, seed = self.a
        x, y = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        i, j = np.floor((x - shift[0]) / cell), np.floor((y - shift[1]) / cell)
        n = np.sin(i * 12.9898 + j * 78.233 + seed * 37.719) * 43758.5453            # hash -> uniform, then a triangular law
        m = np.sin(i * 39.3467 + j * 11.135 + seed * 83.155) * 24634.6345
        e = ((n - np.floor(n)) + (m - np.floor(m)) - 1.0) * noise * 2.449             # standard deviation = noise
        return height((i + 0.5) * cell, (j + 0.5) * cell) + e


@functools.lru_cache(4)
def _seen(seed, n=512, cell=0.02):
    """What the robot's own ground map (autonomy, 2 cm cells) is wrong by on level ground, m: an error that grows with the distance, seams where data of two moments
    meet, and the cells' own noise. Measured against the true ground along four missions in the town, 260 m: steps over 2, 4, 8, 16 cm 1.0, 1.6, 2.4, 3.5 mm
    (sd), largest edge in sight 5.6 mm (median), 11 (one place in ten), 14 (one in thirty). Here: 1.3, 1.8, 2.7, 4.0; 5.8, 11.5, 14.8."""
    g, k, L, X = np.random.default_rng(seed), np.fft.fftfreq(n, cell), n * cell, np.arange(n) * cell
    K = np.maximum(np.hypot(k[:, None], k[None, :]), 0.5)
    z = np.fft.ifft2(np.fft.fft2(g.normal(size=(n, n))) * K ** -1.6).real
    z *= 0.0016 / (np.roll(z, 4, 1) - z).std()
    for _ in range(int(1.5 * L * L)):
        cx, cy, r, t = g.uniform(0, L), g.uniform(0, L), g.uniform(0.15, 0.5), g.uniform(0, math.pi)
        a, b = ((X - cx + L / 2) % L - L / 2)[None, :], ((X - cy + L / 2) % L - L / 2)[:, None]
        d = np.maximum(np.abs(a * math.cos(t) + b * math.sin(t)) - r, np.abs(b * math.cos(t) - a * math.sin(t)) - r * g.uniform(0.3, 1))
        z += g.normal(0, 0.0065) * np.clip(0.5 - d / (2 * g.uniform(0.01, 0.06)), 0, 1)
    return z + g.normal(0, 0.0006, (n, n))


@functools.lru_cache(16)
def _told(seed, n=512, cell=0.05):
    """What the planner's height of an edge (Terrain.tall_at, 5 cm cells, the mean of all looks) is wrong by, m: 4 mm (sd), alike over 0.2 m, and now and then a
    place that is none. Where the town is level it shows more than 4, 8, 12, 16 mm in 14, 6, 2.5, 1.3 % of the cells (one look in six of two missions)."""
    g = np.random.default_rng(seed + 10**6)
    z = np.fft.ifft2(np.fft.fft2(g.normal(size=(n, n))) * np.exp(-0.5 * (2 * math.pi * SPREAD * np.hypot(*np.meshgrid(*[np.fft.fftfreq(n, cell)] * 2))) ** 2)).real
    z *= TOLD / z.std()
    X = np.arange(n) * cell
    for _ in range(int(1.4 * (n * cell) ** 2)):
        i, j = g.integers(0, n, 2)
        z[np.ix_(np.arange(i, i + g.integers(2, 5)) % n, np.arange(j, j + g.integers(2, 5)) % n)] += abs(g.normal(0, 0.014))
    return z


TOLD, SPREAD, ALIKE = 0.004, 0.07, 0.3
# m, what is left of a low edge in the planner's height (true, shown): it keeps the mean of all looks and counts from 15 to 20 mm on (240 drives over edges with all sensors)
LOW = (0.0, 0.010, 0.014, 0.016, 0.018, 0.020, 0.024, 0.030, 0.040), (0.0, 0.0, 0.001, 0.003, 0.0065, 0.010, 0.017, 0.024, 0.037)


class as_seen:
    """The same terrain as the robot's own map shows it, the whole map shifted by shift (m). An edge is smeared over 8 cm there (along the four missions a step
    of 21 mm rises over 8 to 10 cm)."""
    def __init__(self, height, shift=(0.0, 0.0), seed=0):
        self.a = height, shift, _seen(seed)
        self.told = _told(seed)

    def __call__(self, xs, ys):
        height, shift, z = self.a
        x, y = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        i, j = np.floor((x - shift[0]) / 0.02), np.floor((y - shift[1]) / 0.02)
        smear = sum(height((i + 0.5) * 0.02 + a, (j + 0.5) * 0.02 + b) for a, b in ((-0.03, 0.01), (-0.01, -0.03), (0.01, 0.03), (0.03, -0.01))) / 4
        return smear + z[j.astype(int) % len(z), i.astype(int) % len(z)]

    def steps(self, xs, ys):
        """The planner's height of the edge there: the change over 20 cm along x or y, less what the ground beside it rises by, and never below 0. It comes from the same
        looks as the fine map and shares part of its error."""
        height, shift, z = self.a
        x, y = np.broadcast_arrays(np.asarray(xs, float), np.asarray(ys, float))
        i, j = np.floor((x - shift[0]) / 0.05), np.floor((y - shift[1]) / 0.05)
        x, y, top, m = (i + 0.5) * 0.05, (j + 0.5) * 0.05, 0.0, len(z)
        at = lambda x, y: height(x, y) + ALIKE * z[np.floor(y / 0.02).astype(int) % m, np.floor(x / 0.02).astype(int) % m]
        for a, b in ((1, 0), (0, 1)):
            h = [at(x + a * d, y + b * d) for d in (-0.35, -0.15, -0.10, 0.10, 0.15, 0.35)]
            l, r = h[1] - h[0], h[5] - h[4]
            top = np.maximum(top, np.abs(h[3] - h[2] - np.where(l * r > 0, np.sign(l) * np.minimum(np.abs(l), np.abs(r)), 0.0)))
        n = len(self.told)
        less = 0.003 * np.clip(self.told[(j // 20).astype(int) % n, (i // 20).astype(int) % n] / TOLD, -2, 2)     # (one drive's looks keep less of it than another's)
        top = np.where((top > 0.008) & (top < LOW[0][-1]), np.interp(top - less, *LOW), top)
        return np.maximum(top + self.told[j.astype(int) % n, i.astype(int) % n], 0.0)


def spot(height, lean=12.0):
    """x of a place near the origin (y = 0, heading along x) where the robot can stand: its axle leans less than this (deg)."""
    a = np.linspace(-1, 1, 41) * 0.28
    cap = np.sqrt(0.297 ** 2 - a ** 2) - 0.297
    for x in (0.0, 0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 2.0, -2.0, 2.5, -2.5):
        z = [max(float((height(x + a, y) + cap).max()) for y in (s * 0.072, s * 0.104)) for s in (1, -1)]
        if abs(math.degrees(math.atan2(z[0] - z[1], 0.18))) < lean:
            return x
    raise ValueError("no place to stand")


def place(robot, height, x=0.0, y=0.0, yaw=0.0, standing=True, clear=0.002):
    """Put a Robot on this terrain: on both tyres, pitched along the slope, arms on the ground and the mast up (standing) or both stowed."""
    import mujoco
    import spec as S
    W, r, c, s = S.WHEEL_Y * 1e-3, S.R_FREE * 1e-3, math.cos(yaw), math.sin(yaw)
    d, e, a = robot.d, 0.30, np.linspace(-math.pi, 0, 91)
    pitch = -math.atan2(float(height(x + e * c, y + e * s) - height(x - e * c, y - e * s)), 2 * e)

    def pose(roll):
        """Rotation with this roll, and the height of the axle's middle at which each tyre touches."""
        cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        z = []
        for side in (1, -1):
            u = np.concatenate([R @ np.array([r * np.cos(a), np.full(91, side * o), r * np.sin(a)]) for o in (S.WHEEL_IN * 1e-3 + 0.004, S.CROWN_Y * 1e-3)], 1)
            z.append(float((height(x + u[0], y + u[1]) - u[2]).max()))
        return R, z
    lo, hi = -0.6, 0.6
    for _ in range(24):                                        # roll until both tyres touch
        m = 0.5 * (lo + hi)
        zl, zr = pose(m)[1]
        lo, hi = (m, hi) if zl > zr else (lo, m)
    R, z = pose(0.5 * (lo + hi))
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, R.ravel())
    d.qpos[:3], d.qpos[3:7], d.qvel[:] = [x, y, max(z) + clear], q, 0.0
    if standing:
        L, px, tr, st, v = S.ARM_L * 1e-3, S.PIVOT_X * 1e-3, S.TIP_R * 1e-3, math.radians(S.STOW_DEG), np.linspace(-1, 1, 21) * S.TIP_R * 1e-3
        for n, sx in (("armF", 1), ("armR", -1)):
            for k in np.arange(math.radians(90), st - math.radians(S.MIN_DEG), 0.004):         # lower the arm until a tip wheel touches
                g = 9.0
                for ty in S.TIP_Y:
                    w = d.qpos[:3] + R @ np.array([sx * (px + L * math.cos(st - k)), sx * ty * 1e-3, L * math.sin(st - k)])
                    g = min(g, float((w[2] - np.sqrt(tr * tr - v * v) - height(w[0] + c * v, w[1] + s * v)).min()))
                if g < 0.003:
                    break
            d.qpos[robot.jq[n]] = k
    robot.mast_goal = 1.0 if standing else 0.0
    robot.set_mast(robot.mast_goal * S.MAST_TRAVEL * 1e-3)
    mujoco.mj_forward(robot.m, d)
    return robot
