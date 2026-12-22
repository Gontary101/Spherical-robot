"""
Sky, sun and air of the demo world, all from one photograph (Poly Haven `driving_school`, CC0, October, broken cumulus, unclipped sun).

    build(coll) -> the sun lamp; sets the world and writes the ring of horizon colours that bl.air() fades into

The scan is prepared once (derived/sky_*.hdr): the sun disc is taken out and handed to a lamp in exactly its place, with its colour and its
irradiance; white balance of a camera set to daylight; turned so that the sun stands at layout.SUN["az"]; the sun is 32.4 deg high in the scan
and layout.SUN["el"] here: the zone between the roofs of the horizon and the sun is pressed together by that much, as rows of clouds are that
stand farther away. Two pictures come out of it: the whole sphere in 2k, and 8k of the zone the cameras see (-3 to 48 degrees).
"""
import hashlib
import math
import os

import bpy
import numpy as np

import bl
import layout as L

SCAN = os.path.join(bl.ASSETS, "hdri", "driving_school_8k.hdr")
WB = np.array([1.0, 0.965, 1.15], np.float32)               # daylight balance: a sunlit grey card comes out faintly warm, shade blue
LUM = np.array([0.2126, 0.7152, 0.0722], np.float32)
CAP = 26.0                                                  # radiance (of the scan) above which it is the sun's disc and not the glare round it
TOTAL = 9.0 * math.sin(math.radians(27.0)) + 2.0            # light on open level ground, sun and sky: the exposures of the film expect it
BAND = (-3.0, 48.0)


def _warp(e_sun, e_scan):
    """Height in the scan (deg) for a height in the world: true up to 5 deg, pressed together up to the sun, spread again above it."""
    x = np.linspace(0, 90, 9001)
    d = x[1] - x[0]

    def curve(m, q):
        s = np.interp(x, (0, 5, 11, e_sun + 3, e_sun + 25, 90), (1, 1, m, m, q, q))
        return np.concatenate([[0], np.cumsum((s[1:] + s[:-1]) / 2 * d)])
    a, b = 0.5, 3.0
    for _ in range(60):
        m = (a + b) / 2
        a, b = (m, b) if np.interp(e_sun, x, curve(m, 1.0)) < e_scan else (a, m)
    qa, qb = 0.05, 3.0
    for _ in range(60):
        q = (qa + qb) / 2
        qa, qb = (q, qb) if curve(m, q)[-1] < 90 else (qa, q)
    y = curve(m, q)
    return lambda e: np.sign(e) * np.interp(np.abs(e), x, y)


def _save(name, a):
    h, w = a.shape[:2]
    im = bpy.data.images.new(name, w, h, float_buffer=True)
    im.pixels.foreach_set(np.concatenate([a, np.ones((h, w, 1), np.float32)], 2).ravel())
    im.filepath_raw, im.file_format = os.path.join(bl.ASSETS, "derived", name + ".hdr"), "HDR"
    im.save()
    bpy.data.images.remove(im)


def prepare():
    """Returns the numbers of the lamp and the names of the two pictures; does the work only when scan, sun or this recipe have changed."""
    key = hashlib.sha1(repr((os.path.getsize(SCAN), L.SUN, WB.tolist(), CAP, BAND, 3)).encode()).hexdigest()[:8]
    out = os.path.join(bl.ASSETS, "derived")
    npz = os.path.join(out, f"sky_{key}.npz")
    if os.path.exists(npz):
        with np.load(npz) as f:
            return dict(f), key
    os.makedirs(out, exist_ok=True)
    im = bpy.data.images.load(SCAN)
    w, h = im.size
    p = np.empty(w * h * 4, np.float32)
    im.pixels.foreach_get(p)
    bpy.data.images.remove(im)
    p = p.reshape(h, w, 4)[..., :3] * WB                     # row 0 = bottom
    lum = p @ LUM
    i, j = np.unravel_index(int(lum.argmax()), lum.shape)
    y, x = np.mgrid[max(0, i - 40):i + 41, j - 40:j + 41]
    q = np.where(lum[y, x] > 0.3 * lum.max(), lum[y, x], 0)  # centre of the disc
    i, j = float((q * y).sum() / q.sum()), float((q * x).sum() / q.sum())
    e_scan = (i + 0.5) / h * 180 - 90
    el = np.radians((np.arange(h) + 0.5) / h * 180 - 90)
    dw = (2 * math.pi / w) * (math.pi / h) * np.cos(el)
    k = CAP / np.maximum(p.max(-1, keepdims=True), CAP)      # what is brighter than the cap is the sun: capped with its colour kept
    E = (p * (1 - k) * dw[:, None, None]).sum((0, 1))        # and its irradiance goes to the lamp
    p *= k
    del lum, k
    f = _warp(L.SUN["el"], e_scan)
    jw = ((0.5 - L.SUN["az"] / 360) % 1) * w                 # column of the sun in Blender's own mapping of directions
    p = np.roll(p, int(round(jw - (j + 0.5))), 1)

    def rows(e):                                             # rows of the scan at heights e (deg) of the world
        r = np.clip((f(e) + 90) / 180 * h - 0.5, 0, h - 1.001)
        a = r.astype(int)
        t = (r - a)[:, None, None].astype(np.float32)
        return p[a] * (1 - t) + p[a + 1] * t
    band = rows(np.arange(int((BAND[1] - BAND[0]) * h / 180)) * 180 / h + BAND[0] + 90 / h)
    e2 = (np.arange(1024) + 0.5) / 1024 * 180 - 90
    low = sum(rows(e2 + o) for o in (-0.066, -0.022, 0.022, 0.066)) / 4
    low = low.reshape(1024, 2048, w // 2048, 3).mean(2)
    r2 = np.radians(e2)
    up = e2 > 0
    sky = (low[up] * (np.cos(r2) * np.sin(r2))[up][:, None, None]).sum((0, 1)) * (2 * math.pi / 2048) * (math.pi / 1024)
    gain = TOTAL / float((E * math.sin(math.radians(L.SUN["el"])) + sky) @ LUM)
    band, low = band * np.float32(gain), low * np.float32(gain)
    b = low[(e2 > 7) & (e2 < 15)].mean(0)                    # colour of the air: open sky a little above the horizon, smoothed over 30 degrees
    ring = np.stack([np.convolve(np.tile(b[:, c], 3), np.ones(171) / 171, "same")[2048:4096] for c in range(3)], 1)[16::32]
    _save(f"sky_low_{key}", low)
    _save(f"sky_band_{key}", band)
    d = dict(E=E * gain, sky=sky * gain, ring=ring, scan=np.array([e_scan, gain]))
    np.savez(npz, **d)
    return d, key


def build(coll):
    d, key = prepare()
    E, sky = d["E"], d["sky"]
    print("sun: %.1f deg in the scan, %.1f here; facing it" % (d["scan"][0], L.SUN["el"]), E.round(2), "lum %.2f" % (E @ LUM), "open sky on the ground", sky.round(2), "lum %.2f" % (sky @ LUM))
    a = bpy.data.images.new("air", 64, 1, float_buffer=True)
    a.pixels.foreach_set(np.concatenate([d["ring"], np.ones((64, 1))], 1).astype(np.float32).ravel())
    a.filepath_raw, a.file_format = bl.AIR, "OPEN_EXR"
    a.save()
    bpy.data.images.remove(a)
    W = bpy.data.worlds.new("sky")
    bpy.context.scene.world = W
    W.use_nodes = True
    n = bl.Nodes.__new__(bl.Nodes)
    n.t, n.c = W.node_tree, {}
    n.t.nodes.clear()
    img = lambda s: bpy.data.images.load(os.path.join(bl.ASSETS, "derived", f"sky_{s}_{key}.hdr"), check_existing=True)      # noqa: E731
    low, band = img("low"), img("band")
    low.use_half_precision = band.use_half_precision = True
    v = n.new("ShaderNodeTexCoord").outputs["Generated"]
    s = n.new("ShaderNodeSeparateXYZ", {0: v})
    e = n.math("MULTIPLY", n.math("ARCSINE", s.outputs[2]), 180 / math.pi)
    u = n.math("MULTIPLY_ADD", n.math("ARCTAN2", s.outputs[1], s.outputs[0]), -0.5 / math.pi, 0.5)
    uv = n.new("ShaderNodeCombineXYZ", {0: u, 1: n.ramp(e, *BAND)})
    fine = n.new("ShaderNodeTexImage", {0: uv}, image=band, interpolation="Cubic", extension="REPEAT")
    rest = n.new("ShaderNodeTexEnvironment", {0: v}, image=low)
    inside = n.math("MULTIPLY", n.ramp(e, BAND[0] + 0.3, BAND[0] + 0.8), n.ramp(e, BAND[1] - 0.3, BAND[1] - 4.0))
    c = n.mix(rest.outputs[0], fine.outputs[0], inside)
    # The film camera wears a graduated filter: above the roofs the sky comes 0.8 stops darker and with more drawing in the clouds, for camera
    # rays only; the light in the square stays that of the photograph.
    y = n.new("ShaderNodeRGBToBW", {0: c}).outputs[0]
    g = n.math("MULTIPLY", n.math("POWER", n.math("MAXIMUM", y, 0.01), 0.42), 0.57)
    f = n.new("ShaderNodeVectorMath", {0: n.new("ShaderNodeHueSaturation", {"Saturation": 1.1, "Color": c}).outputs[0]}, operation="SCALE")
    n.put(f.inputs["Scale"], g)
    t = n.new("ShaderNodeMapRange", {0: e, 1: 2.0, 2: 20.0}, interpolation_type="SMOOTHSTEP").outputs[0]
    c = n.mix(c, f.outputs[0], n.math("MULTIPLY", t, n.new("ShaderNodeLightPath").outputs["Is Camera Ray"]))
    bg = n.new("ShaderNodeBackground", {0: c})
    n.t.links.new(bg.outputs[0], n.new("ShaderNodeOutputWorld").inputs[0])
    W.cycles.sampling_method = "MANUAL"
    W.cycles.sample_map_resolution = 1024
    m = float(E.max())
    q = bpy.data.lights.new("sun", "SUN")
    q.color, q.energy, q.angle = tuple(float(c / m) for c in E), m, math.radians(0.55)
    o = bpy.data.objects.new("sun", q)
    import mathutils
    a, e = math.radians(L.SUN["az"]), math.radians(L.SUN["el"])
    o.rotation_euler = mathutils.Vector((math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), math.sin(e))).to_track_quat("Z", "Y").to_euler()
    o.location = (0, 0, 30)
    coll.objects.link(o)
    return o
