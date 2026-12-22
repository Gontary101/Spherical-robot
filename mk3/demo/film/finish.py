"""
Second stage: raw renders -> pictures -> film. Lays the moving part over the locked camera's plate, applies the lens and film
response (bloom, vignette, AgX, grain), upscales to 1080p, draws titles and telemetry, encodes. Changing words, colour or music of
the cut never needs a new render.

    $FPY finish.py frame <shot> <frame> [quality]     -> out/<shot>_<frame>.jpg          (FPY: python with numpy, OpenEXR, opencv, pillow, opencolorio)
    $FPY finish.py film [quality] [out.mp4] [shot,shot]    -> out/film.mp4 (a missing frame repeats the last one; the count is printed). JOBS: processes
    $FPY finish.py view a.exr [b.jpg]                 grade one raw picture
"""
import glob
import json
import math
import multiprocessing
import os
import subprocess
import sys

import cv2
import numpy as np
import OpenEXR
from PIL import Image, ImageDraw, ImageFont

import filmspec as FS

HERE = os.path.dirname(os.path.abspath(__file__))
FONTS = os.path.join(HERE, "fonts")
if not os.path.isdir(FONTS): FONTS = os.path.join(HERE, "..", "..", "..", "render", "fonts")
BPY = os.environ.get("BPY", "/tmp/claude-0/s/525340786753/scratchpad/bpyenv/bin/python")
OCIO_CONFIG = os.environ.get("OCIO_CONFIG") or next(iter(glob.glob(os.path.join(os.path.dirname(BPY), "..", "lib/python3*/site-packages/bpy/*/datafiles/colormanagement/config.ocio"))), "")    # Blender's own AgX
_cpu = {}


# ------------------------------------------------------------------------------------------------- pictures
def exr(path):
    """Render -> rgb (float32), dyn (coverage of moving things or None), z (depth or None), bid (body number x coverage or None)."""
    with OpenEXR.File(path, separate_channels=True) as f:
        rgb, o = [None] * 3, {}
        for part in f.parts:
            for n, c in part.channels.items():
                if n.endswith(("Combined.R", "Combined.G", "Combined.B")) or n in "RGB": rgb["RGB".index(n[-1])] = c.pixels
                for a in ("dyn", "bid", "Depth"):
                    if f".{a}." in n or n.startswith(a): o[a] = np.nan_to_num(np.asarray(c.pixels, np.float32), nan=1e4 if a == "Depth" else 0)
    return np.stack(rgb, -1).astype(np.float32), o.get("dyn"), np.minimum(o["Depth"], 1e4) if "Depth" in o else None, o.get("bid")


def agx(rgb, look="AgX - Medium High Contrast", exposure=0.0):
    """Scene-linear Rec.709 -> display sRGB through Blender's own AgX (the config file that ships with it)."""
    import PyOpenColorIO as O
    if look not in _cpu:
        c = O.Config.CreateFromFile(OCIO_CONFIG); t = O.DisplayViewTransform(src="Linear Rec.709", display="sRGB", view="AgX"); v = O.LegacyViewingPipeline(); v.setDisplayViewTransform(t); v.setLooksOverrideEnabled(True); v.setLooksOverride(look)
        _cpu[look] = v.getProcessor(c, c.getCurrentContext()).getDefaultCPUProcessor()
    im = np.ascontiguousarray(rgb * 2.0 ** exposure, np.float32); _cpu[look].applyRGB(im); return np.clip(im, 0, 1)


def lens_effects(im):
    """Bloom of the lens, slight vignette: on scene-linear light."""
    h, w = im.shape[:2]; hi = np.minimum(np.maximum(im - 1.6, 0), 12)
    if hi.max() > 0:
        s = cv2.resize(hi, (w // 4, h // 4), interpolation=cv2.INTER_AREA); b = sum(k * cv2.GaussianBlur(s, (0, 0), g * w / 4 / 480) for g, k in ((1.6, .5), (5, .3), (16, .2))); im = im + .055 * cv2.resize(b, (w, h))
    y, x = np.mgrid[0:h, 0:w].astype(np.float32); r2 = ((x - w / 2) ** 2 + (y - h / 2) ** 2) / (w * w / 4); return im * (1 / (1 + .16 * r2) ** 2)[..., None]


def grain(im, k, amount=.010):
    """Sensor noise: fine, softened, strongest in the mid tones, new on every frame."""
    R = np.random.default_rng(977 + k); h, w = im.shape[:2]; n = cv2.GaussianBlur(R.standard_normal((h, w), np.float32), (0, 0), .7) * 2.1; c = cv2.GaussianBlur(R.standard_normal((h, w, 3), np.float32), (0, 0), 1.0) * 2.4
    l = im.mean(-1, keepdims=True); return im + amount * (.35 + 2.6 * l * (1 - l)) * (n[..., None] + .35 * c)


def grade(rgb, k=0, size=(1920, 1080), exposure=0.0, look="AgX - Medium High Contrast", film=True):
    im = lens_effects(rgb) if film else rgb
    im = agx(np.maximum(im, 0), look, exposure)
    if (im.shape[1], im.shape[0]) != tuple(size):
        im = cv2.resize(im, size, interpolation=cv2.INTER_CUBIC if im.shape[1] < size[0] else cv2.INTER_AREA)
        im = im + .45 * (im - cv2.GaussianBlur(im, (0, 0), 1.1 * size[0] / 1920 + .2))
    return np.clip(grain(im, k) if film else im, 0, 1)


# ------------------------------------------------------------------------------------------------- locked cameras: plate + moving part
def unplate(P, J, F, cams, w, h):
    """The plate (equirectangular window) seen by the camera, averaged over the shutter: cams = several cameras in the open time."""
    H, W = P.shape[:2]; y, x = np.mgrid[0:h, 0:w].astype(np.float32); out = 0
    for c in cams:
        f = c["lens"] / 36 * w; d = np.stack([(x + .5 - w / 2) / f, -(y + .5 - h / 2) / f, -np.ones_like(x)], -1) @ c["R"].T.astype(np.float32)
        lon = (np.arctan2(d[..., 1], d[..., 0]) - J["yaw"] + math.pi) % (2 * math.pi) - math.pi; lat = np.arctan2(d[..., 2], np.hypot(d[..., 0], d[..., 1]))
        u = (J["lon"][1] - lon) / (J["lon"][1] - J["lon"][0]) * W - .5; v = (J["lat"][1] - lat) / (J["lat"][1] - J["lat"][0]) * H - .5
        out = out + cv2.remap(P, u.astype(np.float32), v.astype(np.float32), cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
    return np.maximum(out / len(cams), 0)


def lay_over(bg, rgb, dyn, box, soft=20):
    """Put a rendered rectangle over the plate. Moving things are taken as rendered; around them only the change of light
    (shadow, bounce) is, smoothed and with small differences ignored, so that the ground keeps the plate's clean texture."""
    x0, y0, x1, y1 = box; b = bg[y0:y1, x0:x1]; e = .02
    lum = lambda i: i @ np.array([.2126, .7152, .0722], np.float32)
    k = np.clip(cv2.dilate(np.nan_to_num(dyn), np.ones((3, 3), np.uint8)), 0, 1); w = 1 - np.clip(k * 1.5, 0, 1) + 1e-4
    bl = lambda a, s: cv2.GaussianBlur(a, (0, 0), s)
    r = np.log((lum(rgb) + e) / (lum(b) + e)); s1, s2 = bl(r * w, 1.3) / bl(w, 1.3), bl(r * w, 5) / bl(w, 5)
    edge = np.clip(np.abs(s1 - s2) * 6, 0, 1); s = s1 * edge + s2 * (1 - edge); s = np.sign(s) * np.maximum(np.abs(s) - .015, 0) * (1 + .015 / (np.abs(s) + .015))
    c = np.stack([bl(np.log((rgb[..., i] + e) / (b[..., i] + e)) * w, 6) / bl(w, 6) for i in range(3)], -1); c = c - c.mean(-1, keepdims=True); c *= np.clip(np.abs(s) * 5, 0, 1)[..., None]
    # close to the moving thing the render itself: contact shadows and reflected colour keep their full depth
    n = cv2.distanceTransform((k < .5).astype(np.uint8), cv2.DIST_L2, 5) / bg.shape[1]; n = np.maximum(k, np.clip(1 - (n - .012) / .03, 0, 1)); n = n * n * (3 - 2 * n)
    base = b * np.exp(np.clip(s[..., None] + c, -4, 1.5)); im = base + (rgb - base) * n[..., None]
    h, w_ = k.shape; f = np.ones((h, w_), np.float32)                # feather towards sides that are inside the picture
    H, W = bg.shape[:2]; ax, ay = np.arange(w_, dtype=np.float32), np.arange(h, dtype=np.float32)
    if x0 > 0: f *= np.clip(ax / soft, 0, 1)
    if x1 < W: f *= np.clip((w_ - 1 - ax) / soft, 0, 1)
    if y0 > 0: f *= np.clip(ay / soft, 0, 1)[:, None]
    if y1 < H: f *= np.clip((h - 1 - ay) / soft, 0, 1)[:, None]
    f = np.maximum(f, k)[..., None]; bg[y0:y1, x0:x1] = b * (1 - f) + im * f


# ------------------------------------------------------------------------------------------------- the same place of the same thing in several frames
_near = {}


def raw(F, s, j, d):
    """All rectangles of a frame on one canvas: rgb, dyn, z, bid, boxes; pixels outside have z = 0. None if it is not rendered."""
    key = d, j
    if key not in _near:
        p = f"{d}/f{j:04d}"; _near[key] = None
        if 0 <= j < s["n"] and os.path.exists(p + ".json"):
            J = json.load(open(p + ".json")); C = [np.zeros((J["h"], J["w"], 3), np.float32), *[np.zeros((J["h"], J["w"]), np.float32) for _ in range(3)]]
            for i, (x0, y0, x1, y1) in enumerate(J["boxes"]):
                for c, a in zip(C, exr(f"{p}_r{i}.exr")):
                    if a is not None: c[y0:y1, x0:x1] = a
            _near[key] = (*C, J["boxes"])
    return _near[key]


def stabilise(F, s, k, d, reach=3):
    """A frame averaged with its neighbours along the true motion. Every pixel's place in the world follows from its depth and the
    known camera; the same place of the same rigid body (recorded pose), or of the standing world, is looked up in the frames
    before and after. That divides the sampling noise by up to sqrt(2 reach + 1) and stops the crawling of the denoiser. People are
    left alone. Colours are held within the range of the pixel's own neighbourhood, so shadows and reflections do not trail."""
    for q in [q for q in _near if q[0] != d or abs(q[1] - k) > reach + 1]: del _near[q]
    A = raw(F, s, k, d)
    if A is None: raise FileNotFoundError(f"{d}/f{k:04d}.json")
    im, dyn, z, bid, boxes = A; h, w = z.shape; lg = lambda a: np.log(np.maximum(a, 0) + .02)
    if not z.any(): return im, dyn, boxes
    y, x = np.mgrid[0:h, 0:w].astype(np.float32); L = lg(im); r = FS.shot_rec(s); names = [*r["B"], *r["D"]]

    def ray(c): return c["lens"] / 36 * w, c["R"].astype(np.float32), np.asarray(c["pos"], np.float32)

    def body(n, j):
        p, q = FS.pose(r["B"][n] if n in r["B"] else r["D"][n], r["hz"], float(FS.rec_time(F, s, j))); a, b, c, e = q
        return np.array([[1 - 2 * (c * c + e * e), 2 * (b * c - a * e), 2 * (b * e + a * c)], [2 * (b * c + a * e), 1 - 2 * (b * b + e * e), 2 * (c * e - a * b)], [2 * (b * e - a * c), 2 * (c * e + a * b), 1 - 2 * (b * b + c * c)]], np.float32), p.astype(np.float32)

    def number(dy, bi):
        """0 standing world, n body number (edges between bodies: the lowest number beside them), -1 outlines and things that bend."""
        n = np.zeros(dy.shape, np.float32); v = bi / np.maximum(dy, 1e-3); m = (dy > .97) & (v > .5) & (np.abs(v - np.rint(v)) < .02); n[m] = np.rint(v[m]); mv = dy > .02
        near = cv2.erode(np.where(m, n, 99).astype(np.float32), np.ones((3, 3), np.uint8)); return np.where(mv & ~m, np.where((near < 99) & (dy > .97), near, -1), n).astype(np.int16), mv & ~m
    f, R, o = ray(FS.camera(F, s, k)); X = np.stack([(x + .5 - w / 2) / f * z, -(y + .5 - h / 2) / f * z, -z], -1) @ R.T + o; N, E = number(dyn, bid)
    m = cv2.blur(L, (5, 5)); sd = np.sqrt(np.maximum(cv2.blur(L * L, (5, 5)) - m * m, 0)) * 1.5 + .05; acc, wt = L.copy(), np.ones((h, w), np.float32); ids = [int(i) for i in np.unique(N) if i > 0]; at = {i: np.nonzero(N == i) for i in ids}; now = {i: body(names[i - 1], k) for i in ids}
    for j in range(k - reach, k + reach + 1):
        B = raw(F, s, j, d) if j != k else None
        if B is None: continue
        ij, dj, zj, bj, _ = B; g, Rj, oj = ray(FS.camera(F, s, j)); Y = X.copy()
        for i in ids: (Ra, pa), (Rb, pb) = now[i], body(names[i - 1], j); Y[at[i]] = (X[at[i]] - pa) @ Ra @ Rb.T + pb
        p = (Y - oj) @ Rj; q = np.maximum(-p[..., 2], .05); u = (p[..., 0] / q * g + w / 2 - .5).astype(np.float32); v = (-p[..., 1] / q * g + h / 2 - .5).astype(np.float32)
        t = lambda a, i=cv2.INTER_NEAREST: cv2.remap(a, u, v, i, borderMode=cv2.BORDER_REPLICATE)
        Nj, Ej = number(dj, bj); e = (N >= 0) & (z > 0) & (t(Nj) == N) & (E | (np.abs(t(zj) - q) < .02 * q + .015)) & (u > 0) & (u < w - 1) & (v > 0) & (v < h - 1); e = cv2.GaussianBlur(e.astype(np.float32), (0, 0), .8) * e
        c = np.clip(t(lg(ij), cv2.INTER_LANCZOS4), m - sd, m + sd); acc += c * e[..., None]; wt += e
    return np.maximum(np.exp(acc / wt[..., None]) - .02, 0).astype(np.float32), dyn, boxes


_plates = {}


def linear(F, s, k, qn):
    """Scene-linear frame of a shot."""
    d = os.path.join(FS.OUT, "raw", qn, s["id"]); p = f"{d}/plate.exr"; im, dyn, boxes = stabilise(F, s, k, d)
    if not FS.is_static(s) or s.get("full") or not os.path.exists(p): return im
    if p not in _plates: _plates.clear(); _plates[p] = (exr(p)[0], json.load(open(p[:-4] + ".json")))
    P, PJ = _plates[p]; h, w = dyn.shape
    sh = s["camera"].get("shutter", .3); a, b = FS.camera(F, s, k - sh / 2), FS.camera(F, s, k + sh / 2); move = np.degrees(np.arccos(np.clip((np.trace(a["R"].T @ b["R"]) - 1) / 2, -1, 1))) * w / (2 * math.degrees(math.atan(18 / a["lens"])))
    n = int(np.clip(math.ceil(move / 1.5), 1, 15)); bg = unplate(P, PJ, F, [FS.camera(F, s, k + sh * ((i + .5) / n - .5)) for i in range(n)], w, h)
    for x0, y0, x1, y1 in boxes: lay_over(bg, im[y0:y1, x0:x1], dyn[y0:y1, x0:x1], (x0, y0, x1, y1))
    return bg


# ------------------------------------------------------------------------------------------------- titles and telemetry
def font(weight, size): return ImageFont.truetype(os.path.join(FONTS, f"Poppins-{weight}.ttf"), size)


def text(d, xy, t, weight, size, fill, anchor="ls", spacing=0.0):
    f = font(weight, size)
    if not spacing: d.text(xy, t, font=f, fill=fill, anchor=anchor); return d.textlength(t, font=f)
    x = xy[0] - (sum(d.textlength(c, font=f) + spacing for c in t) if anchor[0] == "r" else 0)
    for c in t: d.text((x, xy[1]), c, font=f, fill=fill, anchor="l" + anchor[1]); x += d.textlength(c, font=f) + spacing
    return x - xy[0]


def wrap(d, t, f, w):
    out, line = [], ""
    for q in t.split():
        if d.textlength((line + " " + q).strip(), font=f) > w and line: out.append(line); line = q
        else: line = (line + " " + q).strip()
    return out + [line]


def hud(F, s, k):
    """Transparent overlay of a frame (RGBA, 1920 x 1080), or None."""
    W, H = F["width"], F["height"]; L = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(L); t, n = k / F["fps"], s["n"] / F["fps"]; any_ = False
    fade = lambda a=.45, dl=0.0: float(np.clip(min((t - dl) / a, (n - t) / a), 0, 1)) if not s.get("hold") else 1.0
    f = FS.ease(fade()); A = lambda c, a=1.0: (*c, int(255 * a * f)); r = FS.shot_rec(s); rt = float(FS.rec_time(F, s, k)); white, soft = (255, 255, 255), (226, 231, 236)
    if s.get("card"):
        c = s["card"]; any_ = True; d.rectangle((0, 0, W, H), fill=(9, 12, 16, int(225 * f))); y = 400 if c.get("rows") else 520
        text(d, (150, y), c["title"], "SemiBold", 84, A(white))
        for q in wrap(d, c.get("text", ""), font("Regular", 33), 1350): y += 58; text(d, (152, y + 14), q, "Regular", 33, A(soft))
        for row in c.get("rows", []):
            y += 56; x = 152
            for i, q in enumerate(row): text(d, (x, y + 40), str(q), "Medium" if i else "Regular", 27, A(white if i else soft)); x += c.get("cols", [620] + [330] * 9)[i]
            d.line((152, y + 56, W - 152, y + 56), fill=A(white, .14), width=1)
    if s.get("title") or s.get("telemetry"):
        any_ = True; g = np.zeros((H, W, 4), np.uint8); a = np.clip((np.arange(H) - (H - 330)) / 330, 0, 1); g[..., :3] = (8, 11, 15); g[..., 3] = (150 * f * a ** 1.4)[:, None]; L = Image.alpha_composite(L, Image.fromarray(g, "RGBA")); d = ImageDraw.Draw(L)
    if s.get("title"):
        q = wrap(d, s.get("text", ""), font("Regular", 27), 1050) if s.get("text") else []; y = H - 74 - 40 * (len(q) - 1) if q else H - 74
        for i, l in enumerate(q): text(d, (86, y + 40 * i), l, "Regular", 27, A(soft))
        text(d, (84, (y - 50) if q else H - 78), s["title"], "SemiBold", 50, A(white))
    x = W - 84
    for q in reversed(s.get("telemetry", [])):
        v = f"{FS.telemetry(r, rt, q['v']):.{q.get('digits', 1)}f}".replace("-0.0", "0.0"); fu, fv, fl = font("Regular", 26), font("Light", 62), font("Regular", 21); wu, wv = d.textlength(" " + q["unit"], font=fu), max(d.textlength(v, font=fv), d.textlength("0" * (q.get("digits", 1) + 1) + ".", font=fv))
        d.text((x, H - 104), " " + q["unit"], font=fu, fill=A(soft), anchor="rs"); d.text((x - wu, H - 104), v, font=fv, fill=A(white), anchor="rs"); d.text((x, H - 70), q["label"], font=fl, fill=A(soft, .85), anchor="rs"); x -= max(wu + wv, d.textlength(q["label"], font=fl)) + 54
    say = FS.latest(r["say"], rt * r["hz"]) if s.get("say") else None
    if say:
        any_ = True; q = wrap(d, say, font("Regular", 25), 560); w = max(d.textlength(l, font=font("Regular", 25)) for l in q); d.rounded_rectangle((W - 84 - w - 52, 70, W - 84, 70 + 36 * len(q) + 34), 14, fill=(10, 14, 18, int(170 * f)))
        for i, l in enumerate(q): text(d, (W - 84 - w - 26, 112 + 36 * i), l, "Regular", 25, A(white))
    if s.get("tags"):
        any_ = True; J = _robot(); cam = FS.camera(F, s, k); B = {b: FS.pose(P, r["hz"], rt) for b, P in r["B"].items()}; u = k / max(1, s["n"] - 1); X = float(FS.val(s["explode"], u)) if s.get("explode") is not None else 0.0; e = FS.ease(np.clip((u - s.get("tags_from", .3)) / .12, 0, 1))
        for g in s["tags"]:
            m = J["nodes"].get(g["node"])
            if not m: print("no node", g["node"]); continue
            p, q_ = B.get(m["body"], B["base"]); q_ = q_ / np.linalg.norm(q_); w, v = q_[0], q_[1:]; c = np.array(m["centre"]) - np.array(r["home"].get(m["body"], [0, 0, 0])) + FS.explode_offset(m, X); c = c + 2 * np.cross(v, np.cross(v, c) + w * c) + p
            a = FS.project(cam, F, c)[0][0]; b = g["at"]; c1 = (255, 255, 255, int(200 * f * e)); d.line((*a, *b), fill=c1, width=2); d.ellipse((a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4), fill=(255, 255, 255, int(255 * f * e))); an = "rs" if g.get("left") else "ls"; o = -12 if g.get("left") else 12
            d.text((b[0] + o, b[1] + 4), g["text"], font=font("Medium", 23), fill=(255, 255, 255, int(255 * f * e)), anchor=an); g.get("sub") and d.text((b[0] + o, b[1] + 32), g["sub"], font=font("Regular", 19), fill=(214, 221, 227, int(255 * f * e)), anchor=an)
    return L if any_ else None


_rj = {}


def _robot():
    if not _rj: _rj.update(json.load(open(os.path.join(FS.ROBOT, "robot.json"))))
    return _rj


def compose(F, s, k, qn, with_hud=True):
    im = grade(linear(F, s, k, qn), s["start"] + k, (F["width"], F["height"]), s.get("exposure", F.get("exposure", 0.0)), F.get("look", "AgX - Medium High Contrast"))
    im = (im * 255 + .5).astype(np.uint8)
    f = min(1.0, k / (F["fps"] * s["fade_in"])) if s.get("fade_in") else 1.0; f *= min(1.0, (s["n"] - 1 - k) / (F["fps"] * s["fade_out"])) if s.get("fade_out") else 1.0
    if f < 1: im = (im * f).astype(np.uint8)
    L = hud(F, s, k) if with_hud else None
    if L is not None: im = np.asarray(Image.alpha_composite(Image.fromarray(im).convert("RGBA"), L).convert("RGB"))
    return im


def _piece(a):
    F = FS.film(); s = FS.shot(F, a[1]); out = []
    for k in a[2]:
        try: out.append(compose(F, s, k, a[0]).tobytes())
        except FileNotFoundError: out.append(None)
    return out


def film(qn, out, ids="", crf=16, jobs=int(os.environ.get("JOBS", 4))):
    F = FS.film(); F["shots"] = [s for s in F["shots"] if not ids or s["id"] in ids.split(",")]; p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{F['width']}x{F['height']}", "-r", str(F["fps"]), "-i", "-", "-c:v", "libx264", "-preset", "slow", "-crf", str(crf),
                                         "-pix_fmt", "yuv420p", "-color_primaries", "bt709", "-color_trc", "bt709", "-colorspace", "bt709", "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    miss = 0; last = None
    with multiprocessing.Pool(jobs, cv2.setNumThreads, (1,)) as pool:        # pieces of a shot: neighbours share what they have read
        work = [(qn, s["id"], range(a, min(a + 12, s["n"]))) for s in F["shots"] for a in range(0, s["n"], 12)]
        for pics in pool.imap(_piece, work):
            for im in pics:
                miss += im is None; last = im if im is not None else None if os.environ.get("SKIP") else last
                if last is not None: p.stdin.write(last)
    p.stdin.close(); p.wait(); print("wrote", out, f"({miss} frames missing)" if miss else "")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "view":
        im = exr(a[1])[0]; o = a[2] if len(a) > 2 else a[1][:-4] + ".jpg"; Image.fromarray((grade(im, 0, (im.shape[1], im.shape[0]), float(os.environ.get("EV", 0))) * 255).astype(np.uint8)).save(o, quality=93); print(o, im.shape)
    elif a[0] == "frame":
        F = FS.film(); s = FS.shot(F, a[1]); o = os.path.join(FS.OUT, f"{a[1]}_{int(a[2]):04d}.jpg"); Image.fromarray(compose(F, s, int(a[2]), a[3] if len(a) > 3 else "final")).save(o, quality=94); print(o)
    else: film(a[1] if len(a) > 1 else "final", a[2] if len(a) > 2 else os.path.join(FS.OUT, "film.mp4"), a[3] if len(a) > 3 else "")
