"""Finding a new front in a panorama for facades.SCAN / WIN: turns a piece of a wall back into its elevation, with a grid of metres.

    python3 measure_front.py <scan: zaw, cob, red, green> <a0,a1,z0,z1> <out.jpg> [phi=..] [D=..] [ppm=120]

a: metres to the right of the foot of the normal, z: metres over the camera. phi (deg from the left edge of the picture) is right when level edges
stay level; solve() gives it from two points (az, el) on one level edge. D only sets the scale: choose it so that a door is 2.1 m high.
Needs the panoramas (python3 assets.py --fronts; addresses on the asset pages, checksums in facades.SHA256).
"""
import math
import sys

import numpy as np

import facades as F


def solve(p1, p2):
    """Direction square to a wall from two points (az, el), in degrees, on one level edge of it."""
    a, e, b, f = map(math.radians, (*p1, *p2))
    r = math.tan(e) / math.tan(f)
    x = math.atan2(r * math.cos(b) - math.cos(a), math.sin(a) - r * math.sin(b))
    return math.degrees(x + (math.pi if math.cos(a - x) < 0 else 0)) % 360


def main(scan, box, out, *opt):
    from PIL import Image, ImageDraw
    k = dict(o.split("=") for o in opt)
    ppm = float(k.pop("ppm", 120))
    F.SCAN[scan].update({q: float(v) for q, v in k.items()})
    a0, a1, z0, z1 = map(float, box.split(","))
    p = F.plane(scan, a0, a1, z0, z1, int((a1 - a0) * ppm), int((z1 - z0) * ppm))
    im = Image.fromarray((F.srgb(p * 0.3 / np.median(p @ F.LUM)) * 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    for m in np.arange(math.ceil(a0 * 2) / 2, a1, 0.5):
        d.line(((m - a0) * ppm, 0, (m - a0) * ppm, 14), fill=(255, 0, 0), width=2)
        d.text(((m - a0) * ppm + 3, 0), f"{m:g}", fill=(255, 0, 0))
    for m in np.arange(math.ceil(z0 * 2) / 2, z1, 0.5):
        d.line((0, (z1 - m) * ppm, 14, (z1 - m) * ppm), fill=(255, 0, 0), width=2)
        d.text((16, (z1 - m) * ppm - 6), f"{m:g}", fill=(255, 0, 0))
    im.save(out, quality=90)


if __name__ == "__main__":
    main(*sys.argv[1:])
