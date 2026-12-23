"""
Second stage: raw renders -> pictures -> film. Applies the lens and film response (white balance, bloom, vignette, noise, AgX, full sensor;
exposure and look from world/layout.py), draws titles and telemetry, encodes. Changing words, colour or music of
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
from paths import place

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "world"))
import layout as L  # noqa: E402  (exposure and look belong to the light)

HERE = os.path.dirname(os.path.abspath(__file__))
FONTS = os.path.join(HERE, "fonts")
if not os.path.isdir(FONTS): FONTS = os.path.join(HERE, "..", "..", "..", "render", "fonts")
BPY = place("BPY")
OCIO_CONFIG = os.environ.get("OCIO_CONFIG") or next(iter(glob.glob(os.path.join(os.path.dirname(BPY), "..", "lib/python3*/site-packages/bpy/*/datafiles/colormanagement/config.ocio"))), "")    # Blender's own AgX
_cpu = {}
WHITE = dict(campus=(1.374, 1.178, .894), studio=(1, 1, 1))     # what the camera takes for white, scene-linear: the band of a bollard in the sun (getup, frame 0); the workshop is balanced as it is (paper on the wall 8 % warm, floor by the window 4 % cool)
WARM = 2 / 3                                                    # so far the balance goes: a camera leaves a low sun some of its warmth, and with all of it the shade turned blue
FULL = 1.8                                                      # scene-linear after the exposure: here the sensor is full, 3.3 stops above middle grey


# ------------------------------------------------------------------------------------------------- pictures
def exr(path):
    """Render -> scene-linear rgb (float32)."""
    if not os.path.exists(path): raise FileNotFoundError(path)
    with OpenEXR.File(path, separate_channels=True) as f:
        c = f.parts[0].channels; return np.stack([c[next(n for n in c if n.split(".")[-1] == x)].pixels for x in "RGB"], -1).astype(np.float32)


def agx(rgb, look=L.LOOK, exposure=0.0):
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


def balance(rgb, scene="campus"):
    """White balance: what is white in the sun of this town comes out nearly grey, at the same brightness. The shade is lit by the sky and is a little cooler, lamps stay warm."""
    w = np.array(WHITE[scene]) ** WARM; y = [.2126, .7152, .0722]; return rgb * (w @ y / w).astype(np.float32)


def noise(im, k):
    """Noise of a sensor at some ISO 800, on scene-linear light, new on every frame: photons (root of the light) and electronics. The curve after it makes it strongest in the shadows
    and leaves nothing of it where the sensor is full. Colour is coarser than brightness, as a camera leaves it."""
    R = np.random.default_rng(977 + k); h, w = im.shape[:2]; f = lambda c, s, up: cv2.GaussianBlur(R.standard_normal((h, w, c), np.float32), (0, 0), s).reshape(h, w, c) * up
    c = f(3, 1.5, 5.3); return im + np.sqrt(1.2e-4 * np.maximum(im, 0) + 1.8e-3 ** 2) * (f(1, .55, 1.65) + .55 * (c - c.mean(-1, keepdims=True)))


def full(d):
    """The sensor is full at FULL: what AgX would still roll off above it is white. Below middle grey nothing changes."""
    t = float(agx(np.full((1, 1, 3), FULL, np.float32))[0, 0, 0]); m = .46; u = np.clip((d - m) / (t - m), 0, None); return np.minimum(d + (1 - t) * u * u * d / t, 1)


def grade(rgb, k=0, size=(1920, 1080), exposure=0.0, look=L.LOOK, film=True, scene="campus"):
    """exposure: stops on top of the light of the world (layout.EXPOSURE)."""
    im = balance(np.maximum(rgb, 0), scene) * 2.0 ** (L.EXPOSURE + exposure); im = lens_effects(im) if film else im; same = (im.shape[1], im.shape[0]) == tuple(size)
    if not same: im = np.maximum(cv2.resize(im, size, interpolation=cv2.INTER_CUBIC if im.shape[1] < size[0] else cv2.INTER_AREA), 0)
    im = full(agx(noise(im, k) if film else im, look))
    if not same: im = im + .45 * (im - cv2.GaussianBlur(im, (0, 0), 1.1 * size[0] / 1920 + .2))
    return np.clip(im, 0, 1)


def linear(F, s, k, qn):
    """Scene-linear frame of a shot."""
    p = os.path.join(FS.OUT, "raw", qn, s["id"], f"f{k:04d}"); rgb = exr(p + ".exr"); g = FS.mist(s)
    if not g or not json.load(open(p + ".json")).get("rooms"): return rgb      # no mist wanted, or none to be seen from this camera
    if not os.path.exists(p + "_mist.exr"):                      # every other frame has its own; the rest take it from both neighbours
        near = lambda i, e: os.path.join(os.path.dirname(p), f"f{i:04d}{e}"); there = lambda i: os.path.exists(near(i, ".exr")) and os.path.exists(near(i, ".json")) and (os.path.exists(near(i, "_mist.exr")) or not json.load(open(near(i, ".json"))).get("rooms"))
        miss = [i for i in (k - 1, k + 1) if not there(i)]       # (a neighbour whose camera sees no mist yet has no picture: it fades in from nothing)
        if miss: raise FileNotFoundError(f"{s['id']} {k}: its mist comes from frames {k - 1} and {k + 1}, but {miss} are not here")
    import air                                                   # the light in the mist (world/air.py); another strength needs no new render
    return np.asarray(air.apply(rgb, p + "_mist.exr", g), np.float32)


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
    for i, l in enumerate(s.get("credits", [])): text(d, (W - 84, H - 78 - 27 * (len(s["credits"]) - 1 - i)), l, "Regular", 19, A(soft, .9), "rs")      # sources whose licence asks to be named
    x = W - 84
    for q in reversed(s.get("telemetry", [])):
        v = f"{FS.telemetry(r, rt, q['v'], FS.rec_time(F, s, 0)):.{q.get('digits', 1)}f}".replace("-0.0", "0.0"); fu, fv, fl = font("Regular", 26), font("Light", 62), font("Regular", 21); wu, wv = d.textlength(" " + q["unit"], font=fu), max(d.textlength(v, font=fv), d.textlength("0" * (q.get("digits", 1) + 1) + ".", font=fv))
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
            p, q_ = B.get(m["body"], B["base"]); q_ = q_ / np.linalg.norm(q_); w, v = q_[0], q_[1:]; c = np.array(m["centre"]) - np.array(r["home"].get(m["body"], [0, 0, 0])) + FS.explode_offset(m, X, g["node"]); c = c + 2 * np.cross(v, np.cross(v, c) + w * c) + p
            a = FS.project(cam, F, c)[0][0]; b = g["at"]; c1 = (255, 255, 255, int(200 * f * e)); d.line((*a, *b), fill=c1, width=2); d.ellipse((a[0] - 4, a[1] - 4, a[0] + 4, a[1] + 4), fill=(255, 255, 255, int(255 * f * e))); an = "rs" if g.get("left") else "ls"; o = -12 if g.get("left") else 12
            d.text((b[0] + o, b[1] + 4), g["text"], font=font("Medium", 23), fill=(255, 255, 255, int(255 * f * e)), anchor=an); g.get("sub") and d.text((b[0] + o, b[1] + 32), g["sub"], font=font("Regular", 19), fill=(214, 221, 227, int(255 * f * e)), anchor=an)
    return L if any_ else None


_rj = {}


def _robot():
    if not _rj: _rj.update(json.load(open(os.path.join(FS.ROBOT, "robot.json"))))
    return _rj


def compose(F, s, k, qn, with_hud=True):
    im = grade(linear(F, s, k, qn), s["start"] + k, (F["width"], F["height"]), s.get("exposure", 0.0), scene=s["scene"])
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
                                         "-pix_fmt", "yuv420p", "-color_primaries", "bt709", "-color_trc", "bt709", "-colorspace", "bt709", "-movflags", "+faststart", pic := out[:-4] + ".silent.mp4"], stdin=subprocess.PIPE)
    miss = 0; last = None
    with multiprocessing.Pool(jobs, cv2.setNumThreads, (1,)) as pool:        # pieces of a shot: neighbours share what they have read
        work = [(qn, s["id"], range(a, min(a + 12, s["n"]))) for s in F["shots"] for a in range(0, s["n"], 12)]
        for pics in pool.imap(_piece, work):
            for im in pics:
                miss += im is None; last = im if im is not None else None if os.environ.get("SKIP") else last
                if last is not None: p.stdin.write(last)
    p.stdin.close()
    if p.wait(): sys.exit(f"ffmpeg ended with {p.returncode}: no film")
    if os.environ.get("SILENT") or miss and os.environ.get("SKIP"): os.replace(pic, out); print("wrote", out, "without sound", f"({miss} frames missing)" if miss else ""); return      # left out frames: the sound would no longer fit
    import sound
    wav = sound.write(F, out[:-4] + ".wav", F["shots"]); subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", pic, "-i", wav, "-map", "0:v", "-map", "1:a", "-c:v", "copy", "-c:a", "aac", "-b:a", "256k", "-movflags", "+faststart", out], check=True)
    os.remove(pic); os.remove(wav); print("wrote", out, f"({miss} frames missing)" if miss else "")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "view":
        im = exr(a[1]); o = a[2] if len(a) > 2 else a[1][:-4] + ".jpg"; Image.fromarray((grade(im, 0, (im.shape[1], im.shape[0]), float(os.environ.get("EV", 0)), scene=os.environ.get("ROOM", "campus")) * 255).astype(np.uint8)).save(o, quality=93); print(o, im.shape)
    elif a[0] == "frame":
        F = FS.film(); s = FS.shot(F, a[1]); o = os.path.join(FS.OUT, f"{a[1]}_{int(a[2]):04d}.jpg"); Image.fromarray(compose(F, s, int(a[2]), a[3] if len(a) > 3 else "final")).save(o, quality=94); print(o)
    else: film(a[1] if len(a) > 1 else "final", a[2] if len(a) > 2 else os.path.join(FS.OUT, "film.mp4"), a[3] if len(a) > 3 else "")
