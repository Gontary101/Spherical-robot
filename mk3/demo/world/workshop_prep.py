"""Pictures for workshop.py: history of the floor, two drawings for the wall. Plain python: python3 workshop_prep.py (after prep.py, which makes derived/shop.png)."""
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy import ndimage as nd
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", ".."))
import spec as SP                                            # noqa: E402

DERIVED = os.path.join(HERE, "assets", "derived")
FONTS = os.path.join(HERE, "..", "..", "..", "render", "fonts")
X0, X1, Y0, Y1 = 55.0, 64.6, -5.0, 5.0                        # the room, as studio.py


def prep_floor(d=0.0035):
    """derived/workshop_floor.png from derived/shop.png (prep.py): R dirt and rubber as there plus the robot's own track from the door to its place,
    G dust that collects along walls and round feet, B oil."""
    im = np.asarray(Image.open(os.path.join(DERIVED, "shop.png")).convert("RGB"), np.float32)[::-1] / 255
    h, w = im.shape[:2]
    X, Y = np.meshgrid(X0 + (np.arange(w) + 0.5) * (X1 - X0) / w, Y0 + (np.arange(h) + 0.5) * (Y1 - Y0) / h)
    r = np.random.default_rng(12)
    q = lambda s: (lambda g: g / g.std())(nd.gaussian_filter(r.normal(0, 1, X.shape).astype(np.float32), s / d))      # noqa: E731
    mid, fine = q(0.05), q(0.006)
    dark = im[..., 0].copy()
    t = np.linspace(0, 1, 260)[:, None]
    P = (1 - t) ** 3 * (58.0, 5.0) + 3 * t * (1 - t) ** 2 * (58.1, 2.6) + 3 * t ** 2 * (1 - t) * (59.2, 0.4) + t ** 3 * (62.6, -0.35)
    T = np.gradient(P, axis=0)
    T /= np.linalg.norm(T, axis=1)[:, None]
    small = (slice(None, None, 3), slice(None, None, 3))
    for off, a in ((0.085, 0.34), (-0.085, 0.27)):
        L = P + off * np.stack([-T[:, 1], T[:, 0]], 1)
        dist, _ = cKDTree(L).query(np.stack([X[small].ravel(), Y[small].ravel()], 1))
        dist = nd.zoom(dist.reshape(X[small].shape).astype(np.float32), (h / X[small].shape[0], w / X[small].shape[1]), order=1)[:h, :w]
        dark += a * np.clip((0.021 - dist) / 0.004, 0, 1) * np.clip(0.62 + 0.30 * mid + 0.22 * fine, 0, 1)
    wall = np.minimum.reduce([X - X0, X1 - X, Y - Y0, Y1 - Y])
    dust = 0.9 * np.exp(-np.maximum(wall, 0) / 0.16) + 0.55 * np.exp(-np.maximum(X1 - 0.55 - X, 0) / 0.20) * np.clip((4.6 - abs(Y - 0.4)) / 1.2, 0, 1)
    dust = np.clip(dust * (0.8 + 0.25 * mid + 0.15 * fine), 0, 1)
    oil = np.zeros(X.shape, np.float32)
    for x, y, R0 in ((61.62, 1.55, 0.055), (61.70, 1.71, 0.018), (61.52, 1.66, 0.010), (62.95, 0.72, 0.085), (59.1, 1.45, 0.022), (59.16, 1.52, 0.008)):
        oil = np.maximum(oil, np.clip(1.25 - 0.75 * (np.hypot(X - x, Y - y) * (1 + 0.10 * mid) / R0) ** 3, 0, 1))
    out = np.clip(np.stack([dark, dust, oil], -1) + r.uniform(-0.5, 0.5, (h, w, 3)) / 255, 0, 1)
    Image.fromarray((out[::-1] * 255 + 0.5).astype(np.uint8)).save(os.path.join(DERIVED, "workshop_floor.png"))


def prep_sheets():
    """derived/workshop_sheet<k>.png: drawings on the wall, drawn from the outline of the wheel (spec.py)."""
    prof = np.array(SP.wheel_profile(4, 40))                  # (radius, distance from the middle), mm
    font = lambda s: ImageFont.truetype(os.path.join(FONTS, "Poppins-Regular.ttf"), s)                    # noqa: E731
    for k in range(2):
        W, Hh = 1400, 990
        im = Image.new("RGB", (W, Hh), (243, 241, 234))
        d = ImageDraw.Draw(im)
        ink = (38, 40, 52)
        d.rectangle((28, 28, W - 29, Hh - 29), outline=ink, width=3)
        d.rectangle((W - 420, Hh - 170, W - 29, Hh - 29), outline=ink, width=3)
        for y in (Hh - 122, Hh - 76):
            d.line((W - 420, y, W - 29, y), fill=ink, width=2)
        for i, s in enumerate((("GYRA Mk3", "Wheel, left", "Scale 1:2"), ("GYRA Mk3", "Tread, 10 segments", "Scale 1:2"))[k]):
            d.text((W - 405, Hh - 164 + 47 * i), s, fill=ink, font=font(28))
        cx, cy, s = 420, 440, 1.12
        for R0, wd in ((297, 4), (268, 2), (163, 4), (150, 2), (62, 3), (24, 3)):
            d.ellipse((cx - R0 * s, cy - R0 * s, cx + R0 * s, cy + R0 * s), outline=ink, width=wd)
        for a in np.radians(np.arange(0, 360, 36 if k == 0 else 12)):
            r0, r1 = (62, 163) if k == 0 else (268, 297)
            d.line((cx + r0 * s * math.cos(a), cy + r0 * s * math.sin(a), cx + r1 * s * math.cos(a), cy + r1 * s * math.sin(a)), fill=ink, width=3)
        red = (150, 60, 50)
        d.line((cx - 370, cy, cx + 370, cy), fill=red, width=1)
        d.line((cx, cy - 370, cx, cy + 370), fill=red, width=1)
        ox = 1010
        for sg in (1, -1):
            q = [(ox + y * s, cy - sg * x * s) for x, y in prof]
            d.line(q, fill=ink, width=4)
        d.line((ox - 40, cy, ox + 330, cy), fill=red, width=1)
        for x0_, x1_, y_, t_ in ((cx - 297 * s, cx + 297 * s, 850, "594"), (ox + prof[:, 1].min() * s, ox + prof[:, 1].max() * s, 812, "205")):
            d.line((x0_, y_, x1_, y_), fill=ink, width=2)
            for x in (x0_, x1_):
                d.line((x, y_ - 14, x, y_ + 14), fill=ink, width=2)
            d.text(((x0_ + x1_) / 2 - 24, y_ - 40), t_, fill=ink, font=font(28))
        im.save(os.path.join(DERIVED, f"workshop_sheet{k}.png"))


if __name__ == "__main__":
    prep_floor()
    prep_sheets()
