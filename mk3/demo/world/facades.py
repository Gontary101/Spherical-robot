"""
House fronts measured off photographs. Four Poly Haven panoramas (CC0, all under an even sky, so nearly without shadows of their own) show whole
fronts of old houses; a front is a plane, so it can be turned back into its true elevation: every pixel of the wall is looked up in the panorama in
the direction in which that point of the wall was seen. The panes and frames lie deeper than the wall and are looked up in their own plane, what the
reveal hid from the camera is taken from the other half of the window.

    python3 facades.py panes    makes only fronts/win_*_p.png again from the masks: which pane a point of the glass belongs to, as two random numbers
    python3 facades.py          writes fronts/fac_*.jpg (walls), fronts/win_*.jpg + win_*_m.png (windows; mask: frame or glass) and fronts/facades.json

town.py makes geometry of it: walls with openings, windows at their depth, sills. Colours are reflectances (the light of the photograph is divided out).
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
A = os.path.join(HERE, "assets")
OUT = os.path.join(HERE, "fronts")                          # small and in the repository; the panoramas are not
RAW = os.path.join(A, "derived", "raw")
W, H, R0, R1 = 16384, 8192, 1200, 5200                      # size of the panoramas, rows that are kept (63.6 to -24.3 deg)
LUM = np.array([0.2126, 0.7152, 0.0722], np.float32)

# phi: direction (deg, from the left edge of the picture) in which the wall is square to the line of sight; D: distance (sets the scale); d: depth of
# the window plane behind the wall. a = metres to the right of the foot of that line, z = metres over the camera.
SCAN = dict(
    zaw=dict(f=("hdri", "zawiszy_czarnego_16k.hdr"), phi=154.49, D=9.0, d=0.31),
    cob=dict(f=("hdri", "cobblestone_parish_road_16k.hdr"), phi=335.95, D=4.1, d=0.35),
    red=dict(f=("hdri", "braustuble_alley_16k.hdr"), phi=128.97, D=4.6, d=0.12),
    green=dict(f=("hdri", "braustuble_alley_16k.hdr"), phi=292.5, D=2.3, d=0.22),
)
Z1 = dict(l=(4.312, 7.455), r=(4.43, 7.53))
WIN = dict(zaw={}, cob={}, red={}, green={})                 # openings: name -> (a0, a1, z0, z1, rise of the arch)
for _i, (_p, _q) in enumerate(((-13.59, -11.65), (-10.30, -8.376), (-7.04, -5.116), (-3.735, -1.84))):
    WIN["zaw"][f"a{_i}"] = (_p, _q, 4.312, 7.455, 0)
for _i, (_p, _q) in enumerate(((0.772, 2.669), (4.028, 5.93), (7.276, 9.159), (10.53, 12.41))):
    WIN["zaw"][f"a{_i + 4}"] = (_p, _q, 4.43, 7.525, 0)
for _i, (_p, _q) in enumerate(((-13.52, -11.614), (-10.25, -8.357), (-7.02, -5.10), (-3.75, -1.857))):
    WIN["zaw"][f"b{_i}"] = (_p, _q, 9.68, 12.745, 0)
for _i, (_p, _q) in enumerate(((0.731, 2.614), (3.959, 5.848), (7.179, 9.062), (10.41, 12.29))):
    WIN["zaw"][f"b{_i + 4}"] = (_p, _q, 9.70, 12.775, 0)
for _i, (_p, _q) in enumerate(((-13.88, -11.87), (-10.52, -8.486), (-7.10, -5.136), (-3.764, -1.793))):
    WIN["zaw"][f"g{_i}"] = (_p, _q, -0.87, 1.985, 0)
for _i, (_p, _q) in enumerate(((0.821, 2.76), (4.131, 6.08), (7.455, 9.41), (10.786, 12.70))):
    WIN["zaw"][f"g{_i + 4}"] = (_p, _q, -0.80, 2.05, 0)
WIN["cob"] = dict(g0=(2.625, 4.34, -0.58, 2.62, 0.40), g1=(6.00, 7.725, -0.58, 2.62, 0.40), u0=(2.575, 4.24, 5.08, 8.02, 0), u1=(5.90, 7.52, 5.04, 7.98, 0), u2=(10.10, 11.72, 4.98, 7.92, 0), m=(-0.7625, 0.925, 5.08, 8.03, 0))

WIN["green"] = dict(n0=(1.392, 2.45, 3.28, 4.73, 0), n1=(2.51, 3.68, 3.30, 4.73, 0), n2=(3.98, 5.02, 3.30, 4.70, 0), n3=(5.05, 6.20, 3.26, 4.70, 0), s=(1.824, 2.92, -0.22, 1.25, 0, 0.12), door=(4.62, 6.17, -1.05, 1.25, 0, 0.32))

_RLE = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
int main(int c,char**v){FILE*f=fopen(v[1],"rb"),*o=fopen(v[2],"wb");int r0=atoi(v[3]),r1=atoi(v[4]);char l[512];int w,h;while(fgets(l,512,f)&&l[0]!='\n');if(!fgets(l,512,f)||sscanf(l,"-Y %d +X %d",&h,&w)!=2||w<8||w>32767)return 2;
unsigned char*p=malloc(w*4),*q=malloc(w*4);for(int y=0;y<h&&y<r1;y++){int a[4];for(int i=0;i<4;i++)a[i]=getc(f);if(a[0]!=2||a[1]!=2)return 3;
for(int k=0;k<4;k++){int x=0;while(x<w){int n=getc(f);if(n==EOF)return 4;if(n>128){n-=128;int b=getc(f);if(x+n>w)return 5;memset(p+k*w+x,b,n);}else if(n==0||x+n>w||fread(p+k*w+x,1,n,f)!=(size_t)n)return 6;x+=n;}}
if(y>=r0){for(int x=0;x<w;x++)for(int k=0;k<4;k++)q[x*4+k]=p[k*w+x];fwrite(q,4,w,o);}}fclose(o);return 0;}
"""
_cache = {}
SHA256 = dict(zawiszy_czarnego_16k="5c785ca01a3c8a4198e48a850243412912483fc0fc99accba71867b59511f80d", cobblestone_parish_road_16k="8a2b5ad85abe72dd23bd483f04342357ca86a47fdd877b54f148be28b4e76bd1",
              braustuble_alley_16k="76c6818b5f5743ef97d75b9cd9d6195fa6672fd09fc7f6bc8a2834885291dceb")


def pano(k):
    """Rows R0 .. R1 of a panorama as RGBE bytes (unpacked once into derived/raw)."""
    name = SCAN[k]["f"][1][:-4]
    if name not in _cache:
        p = os.path.join(RAW, name + ".rgbe")
        if not os.path.exists(p):
            import hashlib
            import subprocess
            with open(os.path.join(A, *SCAN[k]["f"]), "rb") as f:
                if hashlib.file_digest(f, "sha256").hexdigest() != SHA256[name]:
                    raise ValueError(name + ": not the picture the measures were taken from")
            os.makedirs(os.path.dirname(p), exist_ok=True)
            c = os.path.join(RAW, "rle")
            open(c + ".c", "w").write(_RLE)
            subprocess.run(["cc", "-O2", "-o", c, c + ".c"], check=True)
            subprocess.run([c, os.path.join(A, *SCAN[k]["f"]), p + ".part", str(R0), str(R1)], check=True)
            os.replace(p + ".part", p)
        _cache[name] = np.memmap(p, np.uint8, "r").reshape(-1, W, 4)
    return _cache[name]


def dec(p):
    return p[..., :3].astype(np.float32) * np.ldexp(1.0, p[..., 3].astype(int) - 136)[..., None].astype(np.float32)


def look(k, a, z, d=0.0):
    """Radiance at the points (a, z) of the plane d behind the wall."""
    s, P = SCAN[k], pano(k)
    D = s["D"] + d
    x = (s["phi"] + np.degrees(np.arctan2(a, D))) % 360 / 360 * W - 0.5
    y = np.clip((90 - np.degrees(np.arctan2(z, np.hypot(a, D)))) / 180 * H - 0.5 - R0, 0, len(P) - 2)
    xi, yi = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = (x - xi)[..., None].astype(np.float32), (y - yi)[..., None].astype(np.float32)
    g = lambda i, j: dec(P[yi + i, (xi + j) % W])             # noqa: E731
    return (g(0, 0) * (1 - fx) + g(0, 1) * fx) * (1 - fy) + (g(1, 0) * (1 - fx) + g(1, 1) * fx) * fy


# Names scratched into the wall: (a0, a1, z0, z1) and from how far beside or above the same wall is taken instead
HEAL = dict(zaw=((-3.70, -1.95, 8.90, 9.60, -3.30, 0.0), (10.75, 12.33, 8.78, 9.62, -3.25, 0.0), (9.90, 10.43, 9.95, 10.52, 0.0, 0.62), (12.33, 12.82, 9.80, 10.42, 0.0, 0.66), (11.05, 11.90, 4.05, 4.43, -3.25, 0.0)))


def plane(k, a0, a1, z0, z1, w, h, d=0.0, ss=2, fix=None):
    """Picture w x h (first row on top) of a piece of the wall; a0 > a1 turns it round. fix(a, z) -> (a, z) may send points elsewhere."""
    a = a0 + (np.arange(w * ss) + 0.5) / (w * ss) * (a1 - a0)
    z = z1 - (np.arange(h * ss) + 0.5) / (h * ss) * (z1 - z0)
    out = np.empty((h, w, 3), np.float32)
    for r in range(0, h, 64):
        m = min(h, r + 64) - r
        p, q = np.meshgrid(a, z[r * ss:(r + m) * ss])
        if fix:
            p, q = fix(p, q)
        c = look(k, p, q, d)
        for x0, x1, y0, y1, da, dz in HEAL.get(k, ()) if d == 0 else ():
            e = np.clip(np.minimum(np.minimum(p - x0, x1 - p), np.minimum(q - y0, y1 - q)) / 0.05, 0, 1)
            if e.max() > 0:
                e = e[..., None].astype(np.float32)
                c = (c.reshape(*p.shape, 3) * (1 - e) + look(k, p + da, q + dz, 0.0).reshape(*p.shape, 3) * e).reshape(c.shape)
        out[r:r + m] = c.reshape(m, ss, w, ss, 3).mean((1, 3))
    return out


def srgb(v):
    v = np.clip(v, 0, 1)
    return np.where(v < 0.0031308, v * 12.92, 1.055 * np.maximum(v, 1e-6) ** (1 / 2.4) - 0.055)


def save(name, a, q=92):
    from PIL import Image
    Image.fromarray((srgb(a) * 255 + 0.5).astype(np.uint8)).save(os.path.join(OUT, name + ".jpg"), quality=q, subsampling=0)


def median(k, a0, a1, z0, z1):
    return np.median(plane(k, a0, a1, z0, z1, 60, 60).reshape(-1, 3), 0)


# ------------------------------------------------------------------ windows
def _bars(k, w, h, n):
    """Where the frame is (1) and where glass (0), as shares of the opening."""
    m = np.zeros((h, w), np.float32)

    def r(x0, x1, y0, y1):
        m[int(round((1 - y1) * h)):int(round((1 - y0) * h)), int(round(x0 * w)):int(round(x1 * w))] = 1
    if k == "zaw":
        for q in ((0, 0.05, 0, 1), (0.95, 1, 0, 1), (0, 1, 0, 0.072), (0, 1, 0.95, 1), (0, 1, 0.608, 0.694), (0.452, 0.548, 0, 0.65), (0.488, 0.506, 0.69, 1), (0.238, 0.252, 0, 1), (0.744, 0.758, 0, 1), (0, 1, 0.330, 0.342), (0, 1, 0.817, 0.829)):
            r(*q)
    elif k == "green":                                        # n: name of the opening
        Q = dict(n0=((0, 0.13, 0, 1), (0.87, 1, 0, 1), (0.45, 0.55, 0, 1), (0, 1, 0.53, 0.56), (0, 1, 0.955, 1)), s=((0, 0.10, 0, 1), (0.88, 1, 0, 1), (0.42, 0.50, 0, 1), (0, 1, 0.64, 0.665), (0, 1, 0.92, 1), (0, 1, 0, 0.33)), door=((0, 1, 0, 1),))
        Q["n1"], Q["n2"] = Q["n0"], ((0, 0.14, 0, 1), (0.86, 1, 0, 1), (0.95, 1, 0, 1))
        Q["n3"] = Q["n2"]
        for q in Q[n]:
            r(*q)
    return m


SWAP = dict(zaw=dict(g0="g1", g4="g5"), cob=dict(u2="u0"))    # a hedge, a hydrant sign and a pier stand before these


def windows(k, tw, th, cols):
    """All windows of a scan in one picture, tw x th each."""
    from PIL import Image
    S, names = SCAN[k], list(WIN[k])
    rows = (len(names) + cols - 1) // cols
    big, mask, at = np.zeros((rows * th, cols * tw, 3), np.float32), np.zeros((rows * th, cols * tw), np.float32), {}
    D = S["D"]
    for i, n in enumerate(names):
        a0, a1, z0, z1 = WIN[k][n][:4]
        d = WIN[k][n][5] if len(WIN[k][n]) > 5 else S["d"]
        e = 0.02

        def fix(a, z):
            s = D / (D + d)
            p, q = a * s, z * s
            a = np.where((p < a0 + e) | (p > a1 - e), a0 + a1 - a, a)
            z = np.where((q < z0 + e) | (q > z1 - e), np.where(q < z0 + e, z1 - (z - z0) - 0.0, z), z)
            return a, z
        p = plane(k, a0, a1, z0, z1, tw, th, d, 2, fix)
        y, x = (i // cols) * th, (i % cols) * tw
        big[y:y + th, x:x + tw] = p
        mask[y:y + th, x:x + tw] = _bars(k, tw, th, n)
        at[n] = [x / (cols * tw), 1 - (y + th) / (rows * th), tw / (cols * tw), th / (rows * th)]
    return big, mask, at


def foot(p, m, pg, mg):
    """Upper windows of the library: the sill hides their lowest quarter from the camera in the street. The last row of panes goes on
    downwards, the rail comes from a window below; the shaded top of the frame is frame too."""
    p, m, h = p.copy(), m.copy(), len(p)
    r = lambda v: int(round(v * h))                           # noqa: E731
    a, b = r(0.828), r(0.930)
    t = np.arange(r(0.17), r(0.225))                          # glazing bars: how far apart
    full = p[r(0.40):r(0.835)].mean((1, 2))
    full = full - full.mean()
    d = int(t[np.argmax([(full[k:] * full[:-k]).mean() for k in t])])
    p[a:b], m[a:b] = p[a - d:b - d].copy(), m[a - d:b - d].copy()
    white = lambda q, w: np.median(q[w > 0.8], 0)             # noqa: E731
    p[b:] = pg[b:] * white(p[r(0.62):r(0.80)], m[r(0.62):r(0.80)]) / white(pg[r(0.62):r(0.80)], mg[r(0.62):r(0.80)])
    m[b:] = 1.0
    u, v = r(0.058), r(0.135)
    m[u:v] = np.median(m[v:r(0.175)], 0)
    m[:u] = 1.0
    m[r(0.322):r(0.400)] = 1.0                                # the transom with its shadows
    return p, m


# ------------------------------------------------------------------ walls
def canvas(spec, ppm):
    """spec: w, h (m) of the front, tone(s), parts [(scan, x0, x1, z0, z1, a0, a1, s0, s1, tone, feather)]: the piece a0..a1, s0..s1 of the scan
    comes to x0..x1, z0..z1 of the front. Later parts lie over earlier ones, `feather` metres soft at the edges (x, z)."""
    w, h = int(round(spec["w"] * ppm)), int(round(spec["h"] * ppm))
    out = np.zeros((h, w, 3), np.float32)
    for k, x0, x1, z0, z1, a0, a1, s0, s1, mul, fe in spec["parts"]:
        i0, i1, j0, j1 = int(round(x0 * ppm)), int(round(x1 * ppm)), int(round((spec["h"] - z1) * ppm)), int(round((spec["h"] - z0) * ppm))
        p = plane(k, a0, a1, s0, s1, i1 - i0, j1 - j0) * np.asarray(mul, np.float32)
        m = np.ones(p.shape[:2], np.float32)
        for ax, f, n in ((1, fe[0], i1 - i0), (0, fe[1], j1 - j0)):
            if f > 0:
                t = np.arange(n) + 0.5
                q = np.clip(np.minimum(t, n - t) / (f * ppm), 0, 1)
                q = q * q * (3 - 2 * q)
                m = m * (q[None, :] if ax else q[:, None])
        c0, c1, r0, r1 = max(0, i0), min(w, i1), max(0, j0), min(h, j1)
        g = (slice(r0 - j0, r1 - j0), slice(c0 - i0, c1 - i0))
        mm = m[g][..., None]
        t = out[r0:r1, c0:c1]
        out[r0:r1, c0:c1] = t * (1 - mm) + p[g] * mm
    return out


def place(k, parts):
    """The openings of the scan that lie in the given parts, in coordinates of the front: [(name, x0, x1, z0, z1, turned, scale)]"""
    out = []
    for q in parts:
        if q[0] != k:
            continue
        _, x0, x1, z0, z1, a0, a1, s0, s1 = q[:9]
        sx, sz = (x1 - x0) / (a1 - a0), (z1 - z0) / (s1 - s0)
        for n, (p0, p1, y0, y1, rise, *_) in WIN[k].items():
            if min(a0, a1) <= p0 and p1 <= max(a0, a1) and s0 <= y0 + 0.1 and y1 <= s1 and SWAP.get(k, {}).get(n, n) and not any(abs(x0 + (p0 + p1) / 2 * sx - a0 * sx - (o[1] + o[2]) / 2) < 0.3 and abs(z0 + (y0 - s0) * sz - o[3]) < 0.3 for o in out):
                b = sorted((x0 + (p0 - a0) * sx, x0 + (p1 - a0) * sx))
                out.append((SWAP.get(k, {}).get(n, n), *b, z0 + (y0 - s0) * sz, z0 + (y1 - s0) * sz, sx < 0, sz, rise * sz))
    return out


ZL, ZR = (-14.05, -1.45), (0.38, 12.93)                      # the two bays of the grey school, four windows each
TONES = dict(cream=(0.555, 0.495, 0.385), ochre=(0.47, 0.375, 0.24), rose=(0.49, 0.375, 0.305), sage=(0.385, 0.395, 0.315), white=(0.62, 0.58, 0.50), grey=(0.36, 0.34, 0.31), sand=(0.52, 0.42, 0.28), brick=(0.45, 0.24, 0.16))


def school(w, tone, bay, turned=False, cols=(0, 4), rows=2, stone=(1.0, 1.0, 1.0), base=0.95):
    """A front out of the grey school: rusticated ground floor and `rows` storeys of rendered wall in another colour."""
    a, b = ZL if bay == "l" else ZR
    lo = -0.87 if bay == "l" else -0.80
    mid = {("l", 0): a, ("l", 1): -10.975, ("l", 2): -7.708, ("l", 3): -4.425, ("l", 4): b, ("r", 0): a, ("r", 1): 3.40, ("r", 2): 6.65, ("r", 3): 9.95, ("r", 4): b}
    a, b = mid[(bay, cols[0])], mid[(bay, cols[1])]
    s = w / (b - a)
    top = {1: 8.55, 2: 13.62}[rows]
    line = 3.02 if bay == "l" else 3.08
    pl = np.asarray(TONES[tone]) / median("zaw", a + 0.2, b - 0.2, 8.0, 9.0)
    st = np.asarray(stone) * 0.33 / float(median("zaw", a + 0.2, b - 0.2, 2.1, 2.9) @ LUM)
    if turned:
        a, b = b, a
    z = lambda q: base + (q - lo) * s                         # noqa: E731
    parts = [("zaw", 0, w, z(line) - 0.004, z(top), a, b, line - 0.004 / s, top, pl, (0, 0)), ("zaw", 0, w, base - 0.02, z(line), a, b, lo - 0.02 / s, line, st, (0, 0)),
             ("zaw", 0, w, base - 0.96 * s, base, a, b, line - 0.96, line, st, (0, 0)), ("zaw", 0, w, base - 1.90 * s, base - 0.94 * s, b, a, line - 0.96, line, st, (0, 0))]
    return dict(w=w, h=z(top), parts=parts, scale=s, scan="zaw", tone=tone)


def main_building():
    """The sandstone front of the library: pilasters, two bays, the bay of the portal, two bays."""
    st = np.array([0.40, 0.345, 0.27]) / median("cob", 1.8, 2.5, 0.0, 2.4)
    H0, z0, z1 = -1.28, -1.28, 8.50
    hh = z1 - z0
    q = lambda x0, x1, a0, a1, f=0.0: ("cob", x0, x1, 0.0, hh, a0, a1, z0, z1, st, (f, 0))        # noqa: E731
    parts = [q(0.0, 1.47, 13.85, 12.38), q(1.43, 9.17, 1.72, 9.46), q(9.13, 12.17, 9.42, 12.46), *[("cob", x0, x1, za - z0, zb - z0, a0, a1, za, zb, st * m, (0, 0)) for za, zb, m in ((z0, 3.86, 1.0), (3.86, z1, 0.80)) for x0, x1, a0, a1 in ((12.12, 14.20, 2.161, 0.081), (14.20, 16.28, 0.081, 2.161))], q(16.24, 23.98, 9.46, 1.72), q(23.94, 25.5, 12.38, 13.94)]
    c = 14.2 - 0.081                                          # the window over the portal, put together from two halves
    return dict(w=25.5, h=hh, parts=parts, scale=1.0, scan="cob", extra=[("u0", c - 0.7625, 14.2 + 14.2 - c + 0.7625, 5.08 - z0, 8.03 - z0, False, 1.0, 0)])


def green_house():
    """The green house of two storeys: four windows in one stone frame, a window with board shutters, the door in its deep stone jambs."""
    k, g = 0.89, 0.34 / float(median("green", 3.0, 4.3, 1.7, 2.9) @ LUM)
    z = lambda q: (q + 1.08) * k                              # noqa: E731
    a0, a1 = 1.02, 1.02 + 4.93 / k
    m = g * np.array([0.84, 0.76, 0.86])                       # a duller green than the photograph's
    parts = [("green", 0, 4.93, 0, z(5.30), a0, a1, -1.08, 5.30, m, (0, 0)), ("green", 0, 4.93, z(5.18), z(6.10), a0, a1, 1.66, 2.58, m, (0, 0.09)), ("green", -0.1, 0.42, z(4.60), z(5.6), 3.1, 3.1 + 0.52 / k, 1.62, 2.62, m, (0.08, 0.08))]
    return dict(w=4.93, h=z(6.0), parts=parts, scale=k, scan="green")


def shop_house(w, tone, bay, cols, gf, rows=2, turned=False):
    """Rendered house with a shop below: storeys of the grey school over a plain ground floor of height gf."""
    q = school(w, tone, bay, turned, cols, rows)
    k, up = q["scale"], q["parts"][0]
    a, b, z0, top, pl = up[5], up[6], 3.32, up[8], up[9]
    lo, hi = min(a, b), max(a, b)
    parts = []
    for i in range(int(gf / (1.7 * k)) + 2):                  # strips of wall without windows, one over the other
        parts.append(("zaw", 0, w, i * 1.62 * k - 0.15, i * 1.62 * k + 1.8 * k, *((a, b) if i % 2 else (b, a)), 7.70, 9.50, pl, (0, 0.12 if i else 0)))
    parts.append(("zaw", 0, w, gf - 0.12, gf + (top - z0) * k, a, b, z0, top, pl, (0, 0.10)))
    parts.append(("zaw", 0, w, gf + 0.12, gf + (top - z0) * k, a, b, z0 + 0.24 / k, top, pl, (0, 0)))
    return dict(w=w, h=gf + (top - z0) * k, parts=parts, scale=k, scan="zaw", tone=tone, gf=gf, _=(lo, hi))


FRONTS = dict(
    main=(main_building, 180),
    n0=(lambda: shop_house(5.88, "cream", "r", (0, 3), 3.55), 160),
    n1=(green_house, 230),
    cafe=(lambda: shop_house(5.92, "rose", "l", (1, 4), 3.55), 160),
    se0=(lambda: school(7.78, "cream", "l", False, stone=(1.10, 1.0, 0.86)), 110),
    se2=(lambda: school(7.48, "white", "l", True, rows=1, base=1.05), 90),
    w0=(lambda: school(8.58, "ochre", "r", False, stone=(1.10, 1.0, 0.84)), 110),
    e2=(lambda: school(8.68, "rose", "r", True), 80),
)


# What stands behind the panes of the school's windows: the photograph where it is dark enough, else what people hang there
BEHIND = dict(a0="photo", a1="curtains", a2="photo", a3="dark", a4="blind .58", a5="net", a6="curtains", a7="photo", b0="dark", b1="photo", b2="net", b3="curtains", b4="blind .30", b5="photo", b6="shutter .70", b7="blind .85",
              g0="photo", g1="photo", g2="blind .45", g3="photo", g4="dark", g5="photo", g6="net", g7="dark")


def cloth(w, h, r, tone, folds, thick=1.0):
    """Hanging cloth, as reflectance: soft folds that open a little towards the hem."""
    x = np.linspace(0, 1, w)[None] - 0.5
    y = np.linspace(0, 1, h)[:, None]
    x = x * (1.0 - 0.06 * y) + 0.004 * np.sin(5 * y + r.uniform(0, 6))
    q = sum(a * np.sin(2 * np.pi * folds * m * x + r.uniform(0, 6) + 0.8 * np.sin(2 * np.pi * folds * 0.31 * x + r.uniform(0, 6))) for a, m in ((0.5, 1.0), (0.28, 1.7), (0.16, 2.9)))
    return (0.72 + 0.30 * thick * q)[..., None] * np.asarray(tone, np.float32) * (1.0 - 0.18 * y[..., None])


def inhabit(n, img, mask, i):
    """Room, curtains and blinds behind the panes (mask 0) of one window. Glass of the photographs is compressed: the sky it mirrored was theirs."""
    h, w = mask.shape
    r = np.random.default_rng(900 + i)
    kind, *q = BEHIND.get(n, "photo").split()
    glass = 0.95 * img / (1 + 2.3 * img)
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    y, x = y / h, x / w
    room = 0.030 + 0.028 * np.exp(-((x - r.uniform(0.2, 0.8)) / 0.3) ** 2 - ((y - 0.8) / 0.35) ** 2)
    room = room[..., None] * np.array([1.05, 1.0, 0.92], np.float32) * (0.8 + 0.4 * r.random())
    tone = [(0.62, 0.59, 0.52), (0.56, 0.50, 0.40), (0.66, 0.65, 0.62), (0.40, 0.27, 0.20), (0.36, 0.40, 0.36), (0.55, 0.42, 0.24)][int(r.integers(0, 6))]
    m = mask
    if kind == "dark":
        glass = room + 0.10 * glass
    elif kind == "curtains":                                  # two halves, never drawn alike
        a, b = r.uniform(0.17, 0.34), 1 - r.uniform(0.14, 0.42)
        e = 0.012 * np.sin(y * 9 + r.uniform(0, 6)) + 0.05 * (y - 0.4) ** 2
        side = np.maximum(np.clip((a - e - x) * 90, 0, 1), np.clip((x - b - e) * 90, 0, 1))[..., None]
        glass = (room + 0.12 * glass) * (1 - side) + side * 0.60 * cloth(w, h, r, tone, 11)
    elif kind == "net":
        c = cloth(w, h, r, (0.60, 0.60, 0.58), 17, 0.55)
        hem = np.clip((y - 0.06) * 60, 0, 1)[..., None]
        glass = room + 0.52 * c * hem
    elif kind == "blind":
        t = float(q[0])
        u = (y * h / 9.5) % 1.0
        c = (0.50 - 0.22 * (u > 0.80) + 0.07 * u)[..., None] * np.asarray(tone, np.float32) / max(tone) * 0.72
        on = np.clip((t + 0.01 * (x - 0.5) * r.normal() - y) * h / 2, 0, 1)[..., None]
        glass = (room + 0.10 * glass) * (1 - on) + on * c
    elif kind == "shutter":                                   # roller shutter before the frame
        t = float(q[0])
        u = (y * h / 11.0) % 1.0
        c = (0.46 - 0.20 * (u > 0.86) + 0.05 * np.sin(u * 3.1) + 0.03 * np.sin(y * 7))[..., None] * np.array([1.0, 0.96, 0.86], np.float32)
        on = ((y < t) & (x > 0.02) & (x < 0.98)).astype(np.float32)[..., None]
        low = ((y > t) & (y < t + 0.02)).astype(np.float32)[..., None] * 0.6                                  # its shadow
        img, glass = (img * (1 - on) + on * c) * (1 - low), (room + 0.3 * glass) * (1 - low)
        m = np.maximum(mask, on[..., 0])
    return img * m[..., None] + glass * (1 - m[..., None]), m


def mended(a):
    """Front n1: at the foot of the door's right frame the plaster has come off the stone. The front is built flat and its door frame mirrored, so the damage
    became an ornament without depth: the frame above it, which leans 0.114 to the side, is carried on down over it."""
    from scipy import ndimage as nd
    y, x = np.mgrid[0:a.shape[0], 0:a.shape[1]].astype(np.float32)
    m = nd.gaussian_filter(((x > 905) & (x < 1106 - 0.114 * (y - 1296)) & (y > 1290) & (y < 1407)).astype(np.float32), 2.5)[..., None]
    d = 118.0
    q = np.stack([nd.map_coordinates(a[..., c], [y - d, x + 0.114 * d], order=1, mode="nearest") for c in range(3)], -1)
    return (a * (1 - m) + q * m).astype(a.dtype)


def main(only=(), meta=False):
    from PIL import Image
    os.makedirs(OUT, exist_ok=True)
    p = os.path.join(OUT, "facades.json")
    js = json.load(open(p)) if os.path.exists(p) else dict(win={}, front={})
    for k, tw, th, cols, grey in (("zaw", 256, 416, 6, 0.72), ("cob", 400, 720, 6, 0.72), ("green", 360, 480, 6, 0.72)):
        if meta or only and k not in only:
            continue
        big, mask, at = windows(k, tw, th, cols)
        if k == "green":
            fr = np.array([0.90, 1.0, 1.0]) * float(median("green", 3.0, 4.3, 1.7, 2.9) @ LUM) * grey / 0.34
        elif k == "cob":                                        # dark rooms: what is bright is frame
            fr = np.array([np.median(big[..., i][:, :tw * 2][big[:, :tw * 2] @ LUM > np.percentile(big[:, :tw * 2] @ LUM, 62)]) for i in range(3)])
            mask = np.clip((big @ LUM / (fr @ LUM) - 0.48) / 0.25, 0, 1)
        else:
            fr = np.median(big[mask > 0.5], 0)
        big = big * grey / fr
        if k == "zaw":                                        # a hydrant sign with a letter stands before g4
            i, j = list(at).index("g4"), list(at).index("g5")
            big[(i // cols) * th:(i // cols + 1) * th, (i % cols) * tw:(i % cols + 1) * tw] = big[(j // cols) * th:(j // cols + 1) * th, (j % cols) * tw:(j % cols + 1) * tw][:, ::-1]
        for i, n in enumerate(at):
            y, x = (i // cols) * th, (i % cols) * tw
            q = (slice(y, y + th), slice(x, x + tw))
            if k == "cob" and n[0] in "um":
                g = (slice(0, th), slice(0, tw))              # g0, seen in full, lends its bottom rail
                big[q], mask[q] = foot(big[q], mask[q], big[g], mask[g])
            if k == "zaw":
                big[q], mask[q] = inhabit(n, big[q], mask[q], i)
            elif n != "door":
                g = big[q]
                big[q] = g * mask[q][..., None] + (0.95 * g / (1 + 1.6 * g)) * (1 - mask[q][..., None])
        save("win_" + k, big)
        Image.fromarray((mask * 255).astype(np.uint8)).save(os.path.join(OUT, f"win_{k}_m.png"))
        js["win"][k] = dict(at=at, d={n: (q[5] if len(q) > 5 else SCAN[k]["d"]) for n, q in WIN[k].items()})
        print("windows", k, big.shape, flush=True)
    for n, (f, ppm) in FRONTS.items():
        if only and n not in only:
            continue
        s = f()
        if not meta:
            save("fac_" + n, mended(canvas(s, ppm)) if n == "n1" else canvas(s, ppm))
        js["front"][n] = dict(w=s["w"], h=s["h"], scan=s["scan"], scale=s["scale"], tone=s.get("tone"), gf=s.get("gf"), win=place(s["scan"], s["parts"]) + s.get("extra", []))
        print("front", n, round(s["w"], 2), round(s["h"], 2), len(js["front"][n]["win"]), "windows", flush=True)
    js["front"] = {n: js["front"][n] for n in FRONTS if n in js["front"]}
    json.dump(js, open(p, "w"))


def panes():
    """Every pane was cut and puttied for itself: a number for its lean to the side and one for its lean forward (128 = true), carried on under the bars."""
    from PIL import Image
    from scipy import ndimage as nd
    for k in ("zaw", "cob", "green"):
        g = np.asarray(Image.open(os.path.join(OUT, f"win_{k}_m.png")).convert("L")) < 128
        L, n = nd.label(nd.binary_opening(g, iterations=1))
        big = np.flatnonzero(np.bincount(L.ravel()) >= 60)[1:]
        r = np.random.default_rng(len(k) + n)
        t = np.zeros((n + 1, 3))
        t[big, :2] = r.normal(0, 1, (len(big), 2))
        t[big, 2] = r.uniform(-1, 1, len(big))
        at = nd.distance_transform_edt(~np.isin(L, big), return_distances=False, return_indices=True)
        q = np.clip(t[L[at[0], at[1]]] * (48, 48, 100) + 128, 0, 255).astype(np.uint8)
        Image.fromarray(q).save(os.path.join(OUT, f"win_{k}_p.png"), optimize=True)
        print("panes", k, len(big), g.shape)


if __name__ == "__main__":
    if sys.argv[1:] == ["panes"]:
        sys.exit(panes())
    main([a for a in sys.argv[1:] if a[0] != "-"], "--meta" in sys.argv)
