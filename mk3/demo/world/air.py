"""Air of the finished scene: thin mist in which the low sun draws rays, and motes that drift in it. Nothing that is in the scene is changed.

On the card (Blender), after the .blend is loaded:
    air.add(scene, camera, off=objects)   once per shot: motes; they keep away from the objects (robot, people)
    air.pose(scene, t)                    before every frame, t = film time in seconds: where a mote is depends on t and the camera only
    air.mist(scene, camera, path, seed=k) after the picture of the frame, if air.due(k, n, camera): only the light in the mist, as a picture of its own (OpenEXR,
                                          9 s). Gives back the rooms with mist, () when this view needs none: then there is no file
    air.remove(scene)                     everything away again
When the film is graded (no Blender needed):
    rgb = air.apply(rgb, path, gain)      scene-linear picture + mist; gain 1 = as built, 0.5 softer, 2 stronger: a matter of taste that costs no render
Mist inside the picture itself, add(..., mist=True), looks the same and costs 40 s more per frame at 1920x1080 / 192 on a T4.
"""
import math
import os
import re

import numpy as np

import layout as L
import quarter as Q
import wind

try:
    import bpy
    import mathutils
except ImportError:                                           # grading: apply() works without
    bpy = None

G = 0.04                                                      # clear of walls and floors
# room: x0, x1, y0, y1, z0, z1, scattering per metre, how much of it goes forward, motes per cubic metre
ROOMS = dict(
    square=(-46.0, L.X_WALL - G, -46.0, 22.9, 0.17, 15.0, 0.0011, 0.72, 7.0),
    lobby=(L.LOBBY["x0"] + G, L.LOBBY["x1"] - G, L.LOBBY["y0"] + G, L.LOBBY["y1"] - G, L.Z2 + 0.02, L.Z2 + L.LOBBY["h"] - G, 0.0085, 0.55, 45.0),
    passage=(L.X_NSIDE + 0.36, Q.PASS["x1"] - 0.05, Q.PASS["y0"] + G, Q.PASS["y1"] - 0.30 - G, 0.62, Q.PASS["h"] - G, 0.0120, 0.55, 22.0),
    lane=(L.X_NSIDE + 0.05, Q.LANE["x1"], Q.LANE["y0"] + G, Q.LANE["y1"] - G, 0.64, 9.0, 0.0040, 0.65, 10.0),
)
CELL = np.array([5.0, 5.0, 3.0])                              # the pattern of motes repeats after that many metres; only the copy at the camera is drawn
NEAR, CLEAR, FAR = 0.35, 0.65, 2.45                           # nothing nearer to the lens; full size from CLEAR on; gone before the cell ends
DRIFT = dict(square=0.11, lane=0.08, passage=0.045, lobby=0.012)                              # m/s in the mean, with the gusts and the direction of wind.py


def towards_sun(R):
    """Cosine between the view (camera matrix R) and the direction of the sun."""
    a, e = math.radians(L.SUN["az"]), math.radians(L.SUN["el"])
    return float(-np.array(R)[:3, 2] @ (math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), math.sin(e)))


def weight(R):
    """Strength of the square's mist for this view: it fades in between 75 and 60 degrees from the sun, so that it cannot jump in when a camera turns."""
    x = min(1.0, max(0.0, (towards_sun(R) - 0.25) / 0.25))
    return x * x * (3 - 2 * x)


def rooms(camera):
    """Rooms whose mist is worth its time from this camera."""
    M = np.array(camera.matrix_world)
    p = M[:3, 3]
    out = [k for k, q in ROOMS.items() if k != "square" and q[0] <= p[0] <= q[1] and q[2] <= p[1] <= q[3] and p[2] <= q[5] + 1.0]
    q = ROOMS["square"]
    if towards_sun(M) > 0.25 and (out or q[0] <= p[0] <= q[1] and q[2] <= p[1] <= q[3]):
        out.append("square")
    return tuple(out)


def _mist(k, coll, gain):
    x0, x1, y0, y1, z0, z1, d, g, _ = ROOMS[k]
    m = bpy.data.materials.new("air_" + k)
    m.use_nodes = True
    t = m.node_tree
    t.nodes.clear()
    v, o = t.nodes.new("ShaderNodeVolumeScatter"), t.nodes.new("ShaderNodeOutputMaterial")
    v.inputs["Density"].default_value, v.inputs["Anisotropy"].default_value, v.inputs["Color"].default_value = d * gain, g, (1.0, 0.985, 0.96, 1.0)
    t.links.new(v.outputs[0], o.inputs["Volume"])
    me = bpy.data.meshes.new("air_" + k)
    me.from_pydata([(x, y, z) for z in (z0, z1) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))], [],
                   [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)])
    me.materials.append(m)
    q = bpy.data.objects.new("air_" + k, me)
    q.display_type = "BOUNDS"
    q.visible_glossy = False                                  # puddles and panes show the square without it
    coll.objects.link(q)


def _mote_material():
    m = bpy.data.materials.new("air_mote")
    m.use_nodes = True
    t = m.node_tree
    t.nodes.clear()
    a, b, s, o = (t.nodes.new("ShaderNode" + k) for k in ("BsdfTranslucent", "BsdfDiffuse", "MixShader", "OutputMaterial"))
    a.inputs["Color"].default_value = (14.0, 13.2, 11.8, 1.0)   # a speck this small throws far more light forward than a leaf of the same colour
    b.inputs["Color"].default_value = (0.8, 0.77, 0.7, 1.0)
    s.inputs[0].default_value = 0.3
    t.links.new(a.outputs[0], s.inputs[1])
    t.links.new(b.outputs[0], s.inputs[2])
    t.links.new(s.outputs[0], o.inputs["Surface"])
    return m


_V = np.array([(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)], float)
_F = np.array([(0, 2, 4), (2, 1, 4), (1, 3, 4), (3, 0, 4), (2, 0, 5), (1, 2, 5), (3, 1, 5), (0, 3, 5)])


def _seeds(n):
    """What a mote keeps for ever: place in the cell, size, form, how it wanders and turns, from which density on it is there."""
    r = np.random.default_rng(1905)
    return dict(x=r.random((n, 3)) * CELL, r=np.clip(r.lognormal(math.log(0.00034), 0.42, n), 0.00018, 0.0009), form=r.uniform(0.35, 1.0, (n, 3)), v=r.normal(0, 0.012, (n, 3)),
                w=r.uniform(0.15, 0.75, (n, 3)), p=r.uniform(0, 2 * math.pi, (n, 3)), a=r.uniform(0.01, 0.07, (n, 3)), turn=r.uniform(-1.6, 1.6, n), dens=r.random(n))


def motes(cam, t, S, boxes=()):
    """Places (n, 3) and radii (n) at the time t for the camera matrix cam; none within a hand of the boxes ((low), (high))."""
    c, f = cam[:3, 3], -cam[:3, 2]
    room = next((k for k in ("lobby", "passage", "lane") if all(ROOMS[k][2 * i] <= c[i] <= ROOMS[k][2 * i + 1] for i in range(3))), "square")
    u = DRIFT[room]
    x = S["x"] + u * wind.D * (t + wind.swing(S["x"], t))[:, None] + S["v"] * min(1.0, 0.35 + 6 * u) * t + S["a"] * np.sin(S["w"] * t + S["p"])
    mid = c + f * 2.3
    d = (x - mid) / CELL
    d = (d - np.round(d)) * CELL
    x = mid + d
    edge = np.abs(d / CELL).max(1) * 2                        # 1 on the wall of the cell, where a mote changes sides
    dist = np.linalg.norm(x - c, axis=1)
    k = np.clip((dist - NEAR) / (CLEAR - NEAR), 0, 1) * np.clip((1.0 - edge) / 0.12, 0, 1)
    q = ROOMS[room]
    k *= S["dens"] < q[8] / max(v[8] for v in ROOMS.values())
    for a, b in boxes:
        k *= np.clip((np.linalg.norm(np.maximum(0, np.maximum(a - x, x - b)), axis=1) - 0.04) / 0.10, 0, 1)
    k *= ((x > (q[0], q[2], q[4])) & (x < (q[1], q[3], q[5]))).all(1)
    return x, S["r"] * k


def pose(scene, t):
    """Motes where they are at the film time t; call it after the camera, robot and people of the frame are set."""
    o = bpy.data.objects.get("air_motes")
    if o is None:
        return
    cam = scene.objects[o["camera"]]
    S = _seeds(o["n"])
    dg = bpy.context.evaluated_depsgraph_get()
    B = []
    for n in o["off"].split("|") if o["off"] else ():
        e = scene.objects[n].evaluated_get(dg)
        c = np.array([e.matrix_world @ mathutils.Vector(v) for v in e.bound_box])
        B.append((c.min(0), c.max(0)))
    x, r = motes(np.array(cam.evaluated_get(dg).matrix_world), float(t), S, B)
    a = S["turn"] * t + S["p"][:, 0]
    ca, sa = np.cos(a)[:, None], np.sin(a)[:, None]
    q = _V[None] * S["form"][:, None]
    q = np.stack([q[..., 0] * ca - q[..., 2] * sa, q[..., 1], q[..., 0] * sa + q[..., 2] * ca], -1)
    o.data.vertices.foreach_set("co", (x[:, None] + q * r[:, None, None]).astype(np.float32).ravel())
    o.data.update()


def remove(scene):
    c = bpy.data.collections.get("air")
    if c is None:
        return
    for o in list(c.objects):
        me = o.data
        mats = list(me.materials)
        bpy.data.objects.remove(o)
        bpy.data.meshes.remove(me)
        for m in mats:
            if m and not m.users:
                bpy.data.materials.remove(m)
    bpy.data.collections.remove(c)


def add(scene, camera, mist=False, motes=True, gain=1.0, t=0.0, off=()):
    """Make the air for this camera. off: objects (robot, people) that motes keep away from. mist: True or names of rooms: mist in the picture itself
    (gain: more or less of it) instead of in one of its own. Gives back the rooms that got mist."""
    remove(scene)
    bpy.context.view_layer.update()
    coll = bpy.data.collections.new("air")
    scene.collection.children.link(coll)
    mist = rooms(camera) if mist is True else tuple(mist or ())
    for k in mist:
        _mist(k, coll, gain)
    if motes:
        n = int(max(v[8] for v in ROOMS.values()) * CELL.prod())
        me = bpy.data.meshes.new("air_motes")
        me.from_pydata(np.zeros((6 * n, 3)).tolist(), [], (_F[None] + 6 * np.arange(n)[:, None, None]).reshape(-1, 3).tolist())
        me.materials.append(_mote_material())
        o = bpy.data.objects.new("air_motes", me)
        o["camera"], o["n"], o["off"] = camera.name, n, "|".join(q.name for q in off)
        o.visible_shadow = o.visible_diffuse = o.visible_glossy = o.visible_transmission = False
        coll.objects.link(o)
        pose(scene, t)
    return mist


DEPTH = 100.0                                                 # m, white in the distance pass


def mist(scene, camera, path, samples=16, seed=0, percent=50):
    """Picture of the light that the mist alone sends to the camera (half size, no bounces, no denoiser), and of the distance. All settings come back afterwards."""
    R = rooms(camera)
    if not R:
        return ()
    c, r, v, w = scene.cycles, scene.render, bpy.context.view_layer, scene.world.mist_settings
    im = r.image_settings
    keep = [(c, k, getattr(c, k)) for k in ("samples", "use_adaptive_sampling", "use_denoising", "max_bounces", "seed", "use_animated_seed")]
    keep += [(r, k, getattr(r, k)) for k in ("filepath", "resolution_percentage")] + [(w, k, getattr(w, k)) for k in ("start", "depth", "falloff")]
    keep += [(im, k, getattr(im, k)) for k in ("media_type", "file_format", "color_mode", "color_depth", "exr_codec")]
    keep += [(v, k, getattr(v, k)) for k in ("use_pass_mist", "use_pass_combined")] + [(v.cycles, "use_pass_volume_direct", v.cycles.use_pass_volume_direct)]
    coll = bpy.data.collections.new("air_mist")
    scene.collection.children.link(coll)
    old = scene.camera
    try:
        for k in R:
            _mist(k, coll, weight(camera.matrix_world) if k == "square" else 1.0)
        scene.camera = camera
        c.samples, c.use_adaptive_sampling, c.use_denoising, c.max_bounces, c.seed, c.use_animated_seed = samples, False, False, 0, seed, False
        w.start, w.depth, w.falloff = 0.0, DEPTH, "LINEAR"
        v.use_pass_mist, v.cycles.use_pass_volume_direct = True, True
        im.media_type = "MULTI_LAYER_IMAGE"
        im.file_format, im.color_depth, im.exr_codec = "OPEN_EXR_MULTILAYER", "16", "DWAA"
        r.filepath, r.resolution_percentage = path, percent
        v.use_pass_combined = False
        bpy.ops.render.render(write_still=True)
    finally:
        for o in list(coll.objects):
            me, m = o.data, o.data.materials[0]
            bpy.data.objects.remove(o)
            bpy.data.meshes.remove(me)
            bpy.data.materials.remove(m)
        bpy.data.collections.remove(coll)
        scene.camera = old
        for q, k, x in keep:
            setattr(q, k, x)
    return R


def read(path):
    """-> light of the mist (h, w, 3), distance in metres (h, w)."""
    import OpenEXR
    with OpenEXR.File(path, separate_channels=True) as f:
        c = {n: q.pixels for p in f.parts for n, q in p.channels.items()}
    pick = lambda a, b: np.asarray(c[next(n for n in c if a in n and n.rsplit(".", 1)[-1] in b)], np.float32)      # noqa: E731
    return np.stack([pick("Volume Direct", x) for x in "RGB"], -1), pick("Mist", "ZVXY") * DEPTH


def smooth(v, rgb, r=6, eps=0.02):
    """Sampling noise out of the mist (h, w, n), and its edges sharp at the size of the finished picture: in every small window the mist is a linear
    function of the picture's brightness and colour and of the mist's own coarse shape (guided filter)."""
    import cv2
    h, w = v.shape[:2]
    med = np.stack([cv2.medianBlur(np.ascontiguousarray(v[..., i]), 5) for i in range(v.shape[-1])], -1)
    v = np.minimum(v, med * 2.5 + 0.01 * (med.max((0, 1)) + 1e-6))                     # single sparks
    big = np.maximum(rgb, 0).astype(np.float32) + 0.03
    own = np.log(cv2.GaussianBlur(np.minimum(v, med * 2.5 + 0.004)[..., :3].mean(-1), (0, 0), 2.0) + 0.004)
    size = rgb.shape[1::-1]
    lum = big.mean(-1)
    full = np.stack([np.log(lum), np.log(big[..., 0] / big[..., 2]), cv2.resize(own, size, interpolation=cv2.INTER_LINEAR)], -1)
    g = np.dstack([cv2.resize(full[..., :2], (w, h), interpolation=cv2.INTER_AREA), own])
    mean = lambda x: cv2.boxFilter(x, -1, (2 * r + 1, 2 * r + 1), borderType=cv2.BORDER_REFLECT)       # noqa: E731
    m = mean(g)
    c = {(i, j): mean(g[..., i] * g[..., j]) - m[..., i] * m[..., j] + eps * (i == j) for i in range(3) for j in range(i, 3)}
    A, B, C, D, E, F = c[0, 0], c[0, 1], c[0, 2], c[1, 1], c[1, 2], c[2, 2]
    q = np.stack([D * F - E * E, C * E - B * F, B * E - C * D, A * F - C * C, B * C - A * E, A * D - B * B], -1)
    q /= (A * q[..., 0] + B * q[..., 1] + C * q[..., 2])[..., None]
    out = []
    for k in range(v.shape[-1]):
        p = v[..., k]
        mp = mean(p)
        x, y, z = (mean(g[..., i] * p) - m[..., i] * mp for i in range(3))
        a = np.stack([q[..., 0] * x + q[..., 1] * y + q[..., 2] * z, q[..., 1] * x + q[..., 3] * y + q[..., 4] * z,
                      q[..., 2] * x + q[..., 4] * y + q[..., 5] * z], -1)
        ab = cv2.resize(mean(np.dstack([a, mp - (a * m).sum(-1)])), size, interpolation=cv2.INTER_LINEAR)
        lo, hi = (cv2.resize(cv2.GaussianBlur(e(med[..., k], np.ones((5, 5), np.uint8)), (0, 0), 2.0), size, interpolation=cv2.INTER_LINEAR) for e in (cv2.erode, cv2.dilate))
        out.append(np.clip((ab[..., :3] * full).sum(-1) + ab[..., 3], lo, hi))
    return np.stack(out, -1)


def due(k, n, camera=None):
    """Does frame k of a shot with n frames need a mist picture of its own? Every other one: mist changes slowly, and a picture costs 9 s, plus 5 s in the
    frame after it. In the lobby every one: beside a person who passes 3 m from the lens the mist taken from the neighbours was off by 11 of 255 (4.5 outside)."""
    return k % 2 == 0 or k == n - 1 or (camera is not None and "lobby" in rooms(camera))


def _numbered(path, step):
    """f0012_mist.exr -> f0013_mist.exr"""
    d, n = os.path.split(path)
    m = re.match(r"(\D*)(\d+)(.*)$", n)
    k = int(m[2]) + step if m else -1
    return os.path.join(d, f"{m[1]}{k:0{len(m[2])}d}{m[3]}") if k >= 0 else ""


def _picture(path):
    import OpenEXR
    with OpenEXR.File(path, separate_channels=True) as f:
        c = f.parts[0].channels
        return np.stack([np.asarray(c[next(n for n in c if n.rsplit(".", 1)[-1] == x)].pixels, np.float32) for x in "RGB"], -1)


def between(rgb, path):
    """Mist of a frame that has no picture of it: from the frames before and after it, each moved along with what one sees in the finished pictures. Where
    something passes, the ground beside it is hidden in one of them: the one whose moved picture fits this frame better counts more."""
    import cv2
    out = weights = 0
    for step in (-1, 1):
        p = _numbered(path, step)
        q = p.replace("_mist", "")
        if not p or not os.path.exists(p) or not os.path.exists(q):
            continue
        v = np.dstack(read(p))
        size = v.shape[1::-1]
        a, b = (np.clip(cv2.resize(np.maximum(x, 0), size, interpolation=cv2.INTER_AREA), 0, 1.5).astype(np.float32) ** (1 / 2.2) / 1.21 for x in (rgb, _picture(q)))
        flow = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM).calc(*(np.uint8(255 * x.mean(-1)) for x in (a, b)), None)
        Y, X = np.mgrid[0:size[1], 0:size[0]].astype(np.float32)
        few = flow[8::16, 8::16].copy()                       # beside an edge the flow is often that of the other side: what moves around it as a second try
        wide = [cv2.resize(cv2.erode(m, np.ones((5, 5))) if k else cv2.dilate(m, np.ones((5, 5))), size, interpolation=cv2.INTER_LINEAR) for m in (few[..., 0], few[..., 1]) for k in (0, 1)]
        for f in (flow, np.dstack([wide[0], wide[2]]), np.dstack([wide[1], wide[3]]), np.dstack([wide[0], wide[3]]), np.dstack([wide[1], wide[2]])):
            x, y = X + f[..., 0], Y + f[..., 1]
            off = np.abs(a - cv2.remap(b, x, y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)).max(-1)
            w = (np.exp(-(cv2.GaussianBlur(off, (0, 0), 2.0) / 0.02) ** 2) * ((x >= 0) & (x < size[0]) & (y >= 0) & (y < size[1])) + 1e-4)[..., None]
            out = out + w * cv2.remap(v, x, y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            weights = weights + w
    return out / weights if np.ndim(weights) else None


def apply(rgb, path, gain=1.0, *, attenuation=1.0):
    """Scene-linear picture with its mist (path: f####_mist.exr beside the pictures f####.exr); as it is when neither this frame nor its neighbours
    have a mist picture."""
    if gain <= 0:
        return rgb
    v = np.dstack(read(path)) if os.path.exists(path) else between(rgb, path)
    if v is None:
        return rgb
    v = smooth(v, rgb)
    # Extinction follows the density of the visible medium. Volume Direct
    # already includes the angular fade, so leave that term unchanged.
    return rgb * np.exp(-gain * attenuation * ROOMS["square"][6] * np.minimum(v[..., 3:], 60.0)) + gain * v[..., :3]
