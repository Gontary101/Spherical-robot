"""
Builds the demo world for path tracing: a European town square in low sun, and a small workshop stage. Nothing is made by hand; positions
come from layout.py (the physics in ../campus.py reads the same file), textures and models are CC0 scans listed in ASSETS.md.

    <bpy python> build_scene.py [--only ground,things,...] [--out out/campus.blend]

Collections `campus` and `studio`, metres, z up. Movable things are single objects whose origin is the body frame of the simulation:
location = xpos, rotation_quaternion = xquat (w x y z); names as in campus.dynamic().
"""
import argparse
import json
import math
import os
import sys

import bpy
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bl  # noqa: E402
import layout as L  # noqa: E402

OUT = os.path.join(bl.HERE, "out")
ALL = tuple(p for p in ("ground", "town", "lobby", "things", "street_things", "props", "terrain", "town_quarter", "stalls", "green", "litter", "traces", "wind", "mend", "studio") if os.path.exists(os.path.join(bl.HERE, p + ".py")) or p == "things")      # props: after the furniture; wind, mend: last


def collection(name):
    c = bpy.data.collections.new(name)
    bpy.context.scene.collection.children.link(c)
    return c


def settings():
    s = bpy.context.scene
    s.render.engine = "CYCLES"
    c = s.cycles
    c.device = "CPU"
    c.samples = 24
    c.use_adaptive_sampling = True
    c.adaptive_threshold = 0.015
    c.adaptive_min_samples = 8
    c.use_denoising = True
    c.denoiser = "OPENIMAGEDENOISE"
    c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    c.denoising_prefilter = "ACCURATE"                      # keeps the grain of stone and leaves
    c.max_bounces, c.diffuse_bounces, c.glossy_bounces, c.transmission_bounces, c.transparent_max_bounces, c.volume_bounces = 5, 3, 3, 4, 8, 0
    c.sample_clamp_indirect = 6.0
    c.sample_clamp_direct = 0.0
    c.caustics_reflective = c.caustics_refractive = False
    c.blur_glossy = 0.6
    c.use_light_tree = True
    s.render.use_persistent_data = True
    s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = 1280, 720, 100
    s.render.film_transparent = False
    s.view_settings.view_transform = "AgX"
    s.view_settings.look = L.LOOK
    s.view_settings.exposure = L.EXPOSURE
    s.unit_settings.system = "METRIC"


def cam(name, loc, at, f=35.0, coll=None, fstop=None, focus=None):
    c = bpy.data.cameras.new(name)
    c.lens = f
    c.sensor_width = 36.0
    c.clip_start, c.clip_end = 0.02, 400
    if fstop:
        c.dof.use_dof, c.dof.aperture_fstop, c.dof.focus_distance = True, fstop, focus
    o = bpy.data.objects.new(name, c)
    import mathutils
    d = mathutils.Vector(at) - mathutils.Vector(loc)
    o.location = loc
    o.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
    (coll or bpy.context.scene.collection).objects.link(o)
    return o


CAMS = dict(street=((-4.0, -3.6, 1.1), (4.0, -0.4, 0.7), 28), kerb=((1.0, -2.3, 0.35), (4.2, 0.2, 0.15), 35), stairs=((5.2, -3.4, 0.75), (9.3, -0.6, 0.75), 32),
            cafe=((11.2, 1.0, 1.55), (16.5, -3.2, 1.6), 28), square=((10.2, 4.2, 2.6), (20.0, -2.0, 2.6), 24), door=((15.8, -1.9, 1.75), (21.0, -1.1, 1.9), 28),
            lobby=((20.9, 1.6, 2.4), (24.8, -2.4, 1.7), 24), low=((12.2, 0.4, 1.22), (20.0, -1.6, 1.75), 30), back=((13.0, -0.8, 2.3), (0.0, 0.6, 1.0), 24),
            top=((-2.5, -9.5, 7.5), (11.0, 1.5, 0.5), 24), patch=((-1.6, 0.4, 0.45), (0.9, 2.3, 0.15), 40), along=((1.2, -7.5, 1.4), (4.0, 12.0, 1.8), 28))


OTHER = dict(car1="car_b", cone1="cone_b", cone3="cone_b")                    # the same solid thing, another picture: a second cover, a cone that was driven over


def things(coll):
    import units
    import props  # noqa: F401  puts its own cartons, parcels, chairs ... in place of those of units.py
    U = units.build_all()
    rest = L.settled()
    for n, k, x, y, z, yaw, mv in L.THINGS:
        o = bpy.data.objects.new(n, U[OTHER.get(n, k)])
        o.rotation_mode = "QUATERNION"
        if n in rest:
            o.location, o.rotation_quaternion = rest[n]
        else:
            a = math.radians(yaw)
            z = L.rest_z(n, k, x, y, yaw) if k in L.FIXED else z
            o.location, o.rotation_quaternion = (x, y, z), (math.cos(a / 2), 0, 0, math.sin(a / 2))
        coll.objects.link(o)
    for i, (x, y) in enumerate(L.LAMPS):
        o = bpy.data.objects.new(f"lamp{i}", U["lamp"])
        o.location = (x, y, L.lamp_z(x, y))
        o.rotation_mode = "QUATERNION"
        coll.objects.link(o)


def set_down(names, ground):
    """Static things: shift by the last tenths of a millimetre so that the visible feet touch the visible stones (gap 0.2 mm)."""
    from street_things import clearance, tree_of
    T = tree_of([bpy.data.objects[n] for n in ground if n in bpy.data.objects])
    worst = 0.0
    for n in names:
        o = bpy.data.objects.get(n)
        if o is None:
            continue
        v, _ = bl.arrays(o.data)
        import mathutils
        M = np.array(mathutils.Matrix.LocRotScale(o.location, o.rotation_quaternion, o.scale))
        w = v @ M[:3, :3].T + M[:3, 3]
        w = w[w[:, 2] < w[:, 2].min() + 0.012]
        if len(w) > 6000:
            w = w[np.argsort(w[:, 2])[:6000]]
        d = clearance(w, T) - 2e-4
        if abs(d) < 0.02:
            o.location.z -= d
            worst = max(worst, abs(d))
        else:
            print("  not set down:", n, round(d * 1e3, 1), "mm")
    print("  set down %d things, largest shift %.2f mm" % (len(names), worst * 1e3))


def sun_path(hours, latitude=48.5, declination=1.0):
    """Direction (el, az in rad, layout's azimuth) of the sun `hours` before the time of the film, for an afternoon in early autumn."""
    f, d = math.radians(latitude), math.radians(declination)
    cosh = (math.sin(math.radians(L.SUN["el"])) - math.sin(f) * math.sin(d)) / (math.cos(f) * math.cos(d))
    h0 = math.acos(max(-1.0, min(1.0, cosh)))

    def at(h):
        e = math.asin(math.sin(f) * math.sin(d) + math.cos(f) * math.cos(d) * math.cos(h))
        return e, math.atan2(math.sin(h), math.cos(h) * math.sin(f) - math.tan(d) * math.cos(f))          # azimuth from south to west
    e, a = at(h0 - math.radians(15.0 * hours))
    return e, math.radians(L.SUN["az"]) + at(h0)[1] - a      # to the west = clockwise from above


def weather(coll, hours=2.0, step=0.08):
    """How the ground dried since the rain stopped: a map seen from above. Per cell the rain that came through (open sky within 20 degrees of
    the vertical) and the water that sun and air took away since then (0.50 and 0.12 mm per hour; wet stone holds about 0.36 mm). Movable
    things are left out. The rays are Cycles': a white sheet that only the camera sees lies 3 cm above the ground, everything else only casts
    its shadow on it. Written to assets/derived/wet.png for bl.Nodes.rain()."""
    import time
    t0 = time.time()
    sc = bpy.context.scene
    x0, x1, y0, y1 = bl.WET_BOX
    nx, ny = int(round((x1 - x0) / step)), int(round((y1 - y0) / step))
    names = {t[0] for t in L.THINGS if t[6]}
    away = [o for o in bpy.data.objects if not o.hide_render and (o.type == "LIGHT" or o.name in names or o.name.startswith("far_"))]
    seen = [o for o in bpy.data.objects if o.type == "MESH" and o.visible_camera]
    hid = [c for c in bpy.data.collections if c.name == "studio" and not c.hide_render]
    keep = dict(world=sc.world, camera=sc.camera, path=sc.render.filepath, fmt=sc.render.image_settings.file_format, size=(sc.render.resolution_x, sc.render.resolution_y))
    cy = {k: getattr(sc.cycles, k) for k in ("samples", "use_denoising", "use_adaptive_sampling", "diffuse_bounces", "max_bounces", "filter_width")}
    for o in away + hid:
        o.hide_render = True
    for o in seen:
        o.visible_camera = False
    new = []
    X, Y = np.meshgrid(np.linspace(x0, x1, nx // 2 + 1), np.linspace(y0, y1, ny // 2 + 1), indexing="ij")
    Z = np.vectorize(lambda x, y: float(L.ground(x, y)))(X, Y) + 0.03
    P = np.stack([X, Y, Z], -1).reshape(-1, 3)
    q = np.arange(X.size).reshape(X.shape)
    F = np.stack([q[:-1, :-1], q[1:, :-1], q[1:, 1:], q[:-1, 1:]], -1).reshape(-1, 4)
    me = bpy.data.meshes.new("wet_probe")
    me.from_pydata(P.tolist(), [], F.tolist())
    m = bpy.data.materials.new("wet_probe")
    m.use_nodes = True
    m.node_tree.nodes.clear()
    d, u, o = (m.node_tree.nodes.new(k) for k in ("ShaderNodeBsdfDiffuse", "ShaderNodeCombineXYZ", "ShaderNodeOutputMaterial"))
    d.inputs["Color"].default_value = (1, 1, 1, 1)
    u.inputs[2].default_value = 1.0
    m.node_tree.links.new(u.outputs[0], d.inputs["Normal"])
    m.node_tree.links.new(d.outputs[0], o.inputs[0])
    me.materials.append(m)
    probe = bpy.data.objects.new("wet_probe", me)
    probe.visible_shadow = probe.visible_diffuse = False
    c = bpy.data.cameras.new("wet_cam")
    c.type, c.ortho_scale, c.clip_end = "ORTHO", max(x1 - x0, y1 - y0), 200.0
    co = bpy.data.objects.new("wet_cam", c)
    co.location = ((x0 + x1) / 2, (y0 + y1) / 2, 100.0)
    W = bpy.data.worlds.new("wet_sky")
    W.use_nodes = True
    bg = next(n for n in W.node_tree.nodes if n.type == "BACKGROUND")
    bg.inputs[0].default_value = (1, 1, 1, 1)
    new += [probe, co]
    vl = bpy.context.view_layer
    vl.material_override = m                                  # no textures needed: a third of the memory
    sc.collection.objects.link(probe)
    sc.collection.objects.link(co)
    sc.world, sc.camera = W, co
    sc.render.resolution_x, sc.render.resolution_y = nx, ny
    sc.render.image_settings.file_format = "OPEN_EXR"
    sc.cycles.use_denoising = sc.cycles.use_adaptive_sampling = False
    sc.cycles.diffuse_bounces, sc.cycles.max_bounces, sc.cycles.samples = 0, 8, 48
    sys.path.append(os.path.join(bl.HERE, "..", "cloud"))
    import bench
    sc.cycles.device = "GPU" if bench.device()[0] else "CPU"

    def lamp(el, az, share, angle):
        s = bpy.data.lights.new("wet_sun", "SUN")
        s.energy, s.angle = share * math.pi / math.sin(el), angle
        o = bpy.data.objects.new("wet_sun", s)
        import mathutils
        o.rotation_euler = mathutils.Vector((math.cos(az) * math.cos(el), math.sin(az) * math.cos(el), math.sin(el))).to_track_quat("Z", "Y").to_euler()
        sc.collection.objects.link(o)
        return o

    def shoot(world, lamps):
        bg.inputs[1].default_value = world
        sc.render.filepath = os.path.join(OUT, "wet_tmp.exr")
        bpy.ops.render.render(write_still=True)
        for o in lamps:
            s = o.data
            bpy.data.objects.remove(o)
            bpy.data.lights.remove(s)
        im = bpy.data.images.load(sc.render.filepath)
        a = np.empty(nx * ny * 4, np.float32)
        im.pixels.foreach_get(a)
        bpy.data.images.remove(im)
        os.remove(sc.render.filepath)
        return a.reshape(ny, nx, 4)[..., 0]
    k = 8
    came = shoot(0.0, [lamp(math.pi / 2 - 1e-3, 0.0, 1.0, math.radians(40))]).clip(0, 1)
    sun = shoot(0.0, [lamp(*sun_path(hours * (i + 0.5) / k), 1.0 / k, 0.01) for i in range(k)]).clip(0, 1)
    air_ = shoot(1.0, []).clip(0, 1)
    damp = np.clip(1.0 - hours * (0.50 * sun + 0.12 * air_) / 0.36, 0, 1)
    M = np.stack([np.where(came > 0.03, damp, 0.5), came, sun, np.ones_like(sun)], -1).astype(np.float32)
    # the robot's way is dry, as its physics takes it: people walk there, their shoes carry the last damp away. 0.45 m to each side, then a soft edge
    gx, gy = np.meshgrid(x0 + (np.arange(nx) + 0.5) * step, y0 + (np.arange(ny) + 0.5) * step)
    way = np.full(gx.shape, 9.0)
    for W_ in L.WAYS:
        for (a, b), (c_, e) in zip(W_[:-1], W_[1:]):
            t = np.clip(((gx - a) * (c_ - a) + (gy - b) * (e - b)) / ((c_ - a) ** 2 + (e - b) ** 2), 0, 1)
            way = np.minimum(way, np.hypot(gx - a - t * (c_ - a), gy - b - t * (e - b)))
    rng = np.random.default_rng(5)
    ragged = sum(k_ * np.sin(gx * fx + p_) * np.sin(gy * fy + q_) for k_, fx, fy, p_, q_ in zip((0.08, 0.06, 0.04), (2.1, 4.7, 9.3), (2.7, 5.3, 8.1), rng.uniform(0, 6, 3), rng.uniform(0, 6, 3)))
    M[..., 0] *= np.clip((way + ragged * np.clip((way - 0.45) / 0.3, 0, 1) - 0.45) / 0.45, 0, 1)
    vl.material_override = None
    for o in new:
        bpy.data.objects.remove(o)
    bpy.data.meshes.remove(me)
    bpy.data.materials.remove(m)
    bpy.data.cameras.remove(c)
    sc.world, sc.camera, sc.render.filepath, sc.render.image_settings.file_format = keep["world"], keep["camera"], keep["path"], keep["fmt"]
    sc.render.resolution_x, sc.render.resolution_y = keep["size"]
    bpy.data.worlds.remove(W)
    for a, v in cy.items():
        setattr(sc.cycles, a, v)
    sc.cycles.device = "CPU"
    for o in away + hid:
        o.hide_render = False
    for o in seen:
        o.visible_camera = True
    im = bpy.data.images.new("wet_new", nx, ny, is_data=True)
    im.pixels.foreach_set(M.ravel())
    im.filepath_raw, im.file_format = os.path.join(bl.ASSETS, "derived", "wet.png"), "PNG"
    im.save()
    bpy.data.images.remove(im)
    for im in bpy.data.images:
        if im.filepath and os.path.basename(im.filepath) == "wet.png":
            im.reload()
    # the robot's way: its physics knows only dry ground, so damp stretches are named
    for k, W in enumerate(L.WAYS):
        s, spots = 0.0, []
        for (a, b), (c, d) in zip(W[:-1], W[1:]):
            ln = math.hypot(c - a, d - b)
            for t in np.arange(0, ln, 0.1):
                x, y = a + (c - a) * t / ln, b + (d - b) * t / ln
                i, j = int((x - x0) / step), int((y - y0) / step)
                w = 4                                         # 0.33 m to each side
                m = M[max(0, j - w):j + w + 1, max(0, i - w):i + w + 1]
                q = (m[..., 0] * (m[..., 1] > 0.1)).max()
                if x < L.X_WALL and q > 0.45:
                    if spots and s + t - spots[-1][1] < 0.35:
                        spots[-1][1], spots[-1][3], spots[-1][4] = s + t, (x, y), max(q, spots[-1][4])
                    else:
                        spots.append([s + t, s + t, (x, y), (x, y), q])
            s += ln
        print(f"  way {k}: " + ("dry" if not spots else "damp " + "; ".join("%.1f m from (%.1f, %.1f) to (%.1f, %.1f)" % (e - a + 0.1, *p, *q) for a, e, p, q, _ in spots)))
    r = M[..., 1] > 0.1
    print("weather: %.0f s, rain reached %.0f %% of the map, %.0f %% of that still damp" % (time.time() - t0, 100 * r.mean(), 100 * (M[..., 0][r] > 0.45).mean()), flush=True)


# Taken out with J7, picture and shape together: the bag on the floor, apple and bell on the desk, scarf and coat on their pegs. J7 has other things there or nothing,
# and a shape without a picture is an obstacle that nobody sees.
GONE = ("desk_bag", "desk_apple", "desk_bell", "prop_scarf", "prop_coat")
# Shapes that things of the picture got with J7, because the robot can reach them (check_reach.py), and those that stand in the file as they are: fronts of houses,
# down-pipes, doorsteps, measured by check_reach.py with a copy
# of dressing.json as second argument.
GIVEN, FRONTS = ("prop_cushion", "prop_fleece", "hung_jacket", "trace_bicycle"), "front_"


def dressing(path=os.path.join(bl.HERE, "dressing.json")):
    """Small fixed things that are placed by the picture (crockery, things on the desk, pictures) and the bent tree stems, as collision shapes
    for campus.py: [name, type, size, centre, quaternion], taken from the finished meshes."""
    import json
    import mathutils
    out = []

    def world(o):
        q = o.rotation_quaternion if o.rotation_mode == "QUATERNION" else o.rotation_euler.to_quaternion()
        return np.array(q.to_matrix()), np.array(o.location), [q.w, q.x, q.y, q.z], np.array(o.scale)

    def put(n, ty, size, c, o):
        R, t, q, _ = world(o)
        out.append([n, ty, [round(float(v), 5) for v in size], [round(float(v), 5) for v in R @ c + t], [round(float(v), 6) for v in q]])

    def dense(o, d=0.012):                                   # points on the surface, in the object's own axes
        v, t = bl.arrays(o.data)
        v = v * world(o)[3]
        T = v[t]
        n = max(1, int(math.ceil(max(np.linalg.norm(T[:, i] - T[:, i - 1], axis=1).max() for i in range(3)) / d)))
        n = min(n, 60)
        g = np.array([(i / n, j / n) for i in range(n + 1) for j in range(n + 1 - i)])
        return (T[:, None, 0] + g[None, :, :1] * (T[:, None, 1] - T[:, None, 0]) + g[None, :, 1:] * (T[:, None, 2] - T[:, None, 0])).reshape(-1, 3)

    def pieces(v, t):                                        # triangles of every connected piece
        _, w = np.unique(np.round(v, 5), axis=0, return_inverse=True)
        w = w.ravel()[t]
        lab = np.arange(w.max() + 1)
        while True:                                          # the smallest number wanders through each piece
            m = lab[w].min(1)
            new = lab.copy()
            np.minimum.at(new, w.ravel(), np.repeat(m, 3))
            new = new[new]
            if (new == lab).all():
                break
            lab = new
        lab = lab[w[:, 0]]
        u = np.argsort(lab, kind="stable")
        return np.split(u, np.flatnonzero(np.diff(lab[u])) + 1)

    def slab(T, a, b):                                       # corners of what lies between two heights: points inside, and the edges cut at a and b
        P = [T.reshape(-1, 3)[(T[..., 2].ravel() >= a - 1e-6) & (T[..., 2].ravel() <= b + 1e-6)]]
        p, q = T.reshape(-1, 3), T[:, (1, 2, 0)].reshape(-1, 3)
        for z in (a, b):
            m = (p[:, 2] - z) * (q[:, 2] - z) < 0
            f = (z - p[m, 2]) / (q[m, 2] - p[m, 2])
            P.append(p[m] + f[:, None] * (q[m] - p[m]))
        return np.concatenate(P)
    layers = dict(cup=3, sugar=2, vase=12, lamp=16, screen=10, croissant=2, bag=12)
    for o in bpy.data.collections["campus"].all_objects:
        n = o.name
        if o.type != "MESH" or not (("table" in n and "_" in n) or n.startswith(("desk_", "picture"))):
            continue
        kind = n.split("_")[1].rstrip("0123456789") if "_" in n else "picture"
        if kind == "crumbs":                                 # sugar and crumbs, under 3 mm
            continue
        p = dense(o, 0.004)
        lo, hi = p.min(0), p.max(0)
        if kind in ("saucer", "plate"):
            c = (lo + hi) / 2
            m = hi[2] - lo[2]
            for i, (a, b) in enumerate(((0, 0.35), (0.35, 0.7), (0.7, 1.0))):
                w = p[(p[:, 2] >= lo[2] + a * m - 1e-6) & (p[:, 2] <= lo[2] + b * m + 1e-6)]
                put(f"{n}_{i}", "cylinder", [np.hypot(w[:, 0] - c[0], w[:, 1] - c[1]).max(), (b - a) / 2 * m], [c[0], c[1], lo[2] + (a + b) / 2 * m], o)
            continue
        z = np.linspace(lo[2], hi[2], layers.get(kind, 1) + 1)
        for i, (a, b) in enumerate(zip(z[:-1], z[1:])):
            w = p[(p[:, 2] >= a - 1e-6) & (p[:, 2] <= b + 1e-6)]
            l, h = w.min(0), w.max(0)
            put(f"{n}_{i}", "box", [max(5e-4, (h[0] - l[0]) / 2), max(5e-4, (h[1] - l[1]) / 2), max(5e-4, (b - a) / 2)], [(l[0] + h[0]) / 2, (l[1] + h[1]) / 2, (a + b) / 2], o)
    for n in ("prop_stand", "prop_umbrellas", "prop_extinguisher", "prop_scarf", "prop_coat", "prop_cushion0", "prop_cushion1", "prop_cushion2", "prop_fleece", "hung_jacket", "lobby_fittings", "lobby_signs", "lobby_pegs", "posters"):       # what stands or hangs at the walls of the lobby, piece by piece
        o = bpy.data.objects.get(n)
        if o is None:
            continue
        v, t = bl.arrays(o.data)
        v = v * world(o)[3]
        z0 = L.Z2 + 1.75 - o.location.z                      # higher up nothing of the robot gets there
        B = []
        for k in pieces(v, t):
            q = v[np.unique(t[k])]
            if q[:, 2].min() < z0:
                B.append((q.min(0) - 0.006, q.max(0) + 0.006, k))
        while n != "prop_umbrellas":                         # pieces that touch are one thing; umbrellas lean across each other
            for i, j in ((i, j) for i in range(len(B)) for j in range(i)):
                if (B[i][0] <= B[j][1]).all() and (B[j][0] <= B[i][1]).all():
                    B[j] = (np.minimum(B[i][0], B[j][0]), np.maximum(B[i][1], B[j][1]), np.concatenate([B[i][2], B[j][2]]))
                    del B[i]
                    break
            else:
                break
        i = 0
        for lo, hi, k in B:
            lo, hi = lo + 0.006, hi - 0.006
            c = max(1, int(round((hi[2] - lo[2]) / 0.06))) if n.startswith(("prop_", "hung_")) else 1
            T = v[t[k]]
            ys = np.linspace(lo[1], hi[1], 1 + (max(1, int(round((hi[1] - lo[1]) / 0.08))) if n.startswith("hung_") else 1))      # hanging cloth has sleeves and folds: columns too
            for a, b, c0, c1 in ((a, b, c0, c1) for a, b in zip(np.linspace(lo[2], hi[2], c + 1)[:-1], np.linspace(lo[2], hi[2], c + 1)[1:]) for c0, c1 in zip(ys[:-1], ys[1:])):
                w = slab(T, a, b)
                w = w[(w[:, 1] >= c0 - 0.008) & (w[:, 1] <= c1 + 0.008)] if len(ys) > 2 else w
                if len(w):
                    l, h = w.min(0), w.max(0)
                    put(f"{n}_{i}", "box", [max(5e-4, (h[0] - l[0]) / 2), max(5e-4, (h[1] - l[1]) / 2), max(5e-4, (b - a) / 2)], [(l[0] + h[0]) / 2, (l[1] + h[1]) / 2, (a + b) / 2], o)
                    i += 1
    o = bpy.data.objects.get("trace_bicycle")                # a second bicycle of the same make: its shapes, where it leans
    if o is not None:
        R, t, q, _ = world(o)
        for i, (ty, c, size, a, _) in enumerate(L.SHAPES["bike_b"]):
            a = mathutils.Quaternion(q) @ mathutils.Quaternion(a or (1.0, 0.0, 0.0, 0.0))
            out.append([f"trace_bicycle_{i}", dict(box="box", cyl="cylinder", ball="sphere")[ty], [round(float(v), 5) for v in size], [round(float(v), 5) for v in R @ np.array(c) + t], [round(float(v), 6) for v in a]])
    for i, (x, y) in enumerate(L.PLANTERS):
        o = bpy.data.objects.get(f"tree{i}")
        if o is None:
            continue
        me = o.data
        v, t = bl.arrays(me)
        mi = np.empty(len(me.loop_triangles), np.int32)
        me.loop_triangles.foreach_get("material_index", mi)
        T = v[t[np.isin(mi, [k for k, m in enumerate(me.materials) if m.name.startswith("bark")])]] * world(o)[3]
        T = T[T[:, :, 2].min(1) < 2.4]
        g = np.random.default_rng(0).dirichlet((1, 1, 1), 400)
        p = np.einsum("kj,njc->nkc", g, T).reshape(-1, 3)
        z0 = L.PLANTER["h"] - 0.03 - (o.location.z - L.planter_z(i))
        zs = np.arange(z0, 2.3, 0.25)
        c = np.zeros(2)
        for j, (a, b) in enumerate(zip(zs[:-1], zs[1:])):
            w = p[(p[:, 2] >= a) & (p[:, 2] <= b)]
            w = w[np.hypot(w[:, 0] - c[0], w[:, 1] - c[1]) < 0.11]
            if len(w) < 20:
                break
            c = (w[:, :2].min(0) + w[:, :2].max(0)) / 2
            put(f"trunk{i}_{j}", "cylinder", [np.hypot(w[:, 0] - c[0], w[:, 1] - c[1]).max(), (b - a) / 2], [c[0], c[1], (a + b) / 2], o)
    # The recordings stand on this file: nothing leaves it unnoticed, and what is new without being in it is picture only and named here (check_reach.py says whether
    # the robot can get to it).
    if os.path.exists(path) and not os.environ.get("NEW_SHAPES"):
        old, now = json.load(open(path)), {q[0]: q for q in out}
        out_ = [q[0] for q in old if q[0].startswith(GONE)]
        old = [q for q in old if not q[0].startswith((*GONE, *GIVEN))]
        now.update({q[0]: q for q in old if q[0].startswith(FRONTS)})
        gone = [q[0] for q in old if q[0] not in now]
        assert not gone, f"solid things that are no longer in the picture: {gone}"
        new = sorted({n.rsplit("_", 1)[0] for n in now} - {q[0].rsplit("_", 1)[0] for q in old} - {n.rsplit("_", 1)[0] for n in now if n.startswith((*GONE, *GIVEN))})
        out = [now[q[0]] for q in old] + [q for q in out if q[0].startswith(GIVEN)]
        print(f"dressing: {len(out_)} shapes taken out, {sum(q[0].startswith(GIVEN) for q in out)} given, changed: {[q[0] for q in old if now[q[0]] != q]}, picture only: {new}")
    with open(path + ".tmp", "w") as f:
        f.write("[" + ",\n".join(json.dumps(q) for q in out) + "]\n")
    os.replace(path + ".tmp", path)
    print("dressing:", len(out), "shapes")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default=",".join(ALL))
    ap.add_argument("--out", default=os.path.join(OUT, "campus.blend"))
    ap.add_argument("--dry", action="store_true", help="keep the last map of the drying ground")
    ap.add_argument("--shapes", action="store_true", help="only measure the small shapes of dressing.json again, from the finished scene, and stamp the scene with them")
    a = ap.parse_args()
    parts, state = a.only.split(","), L.stamp()
    if a.shapes:
        bpy.ops.wm.open_mainfile(filepath=a.out, use_scripts=False, load_ui=False)
        was = json.loads(bpy.context.scene["state"])
        assert {k: v for k, v in was.items() if k != "dressing.json"} == {k: v for k, v in state.items() if k != "dressing.json"}, "the scene is from other files: build it again"
        dressing()
        return save(a.out, state)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    campus, studio = collection("campus"), collection("studio")
    settings()
    import sky
    sky.build(campus)
    import time
    import importlib
    for p in parts:
        t = time.time()
        if p == "things":
            things(campus)
            import litter
            set_down([t[0] for t in L.THINGS if not t[6]] + [f"lamp{i}" for i in range(len(L.LAMPS))], [n for n in litter.GROUND])
        else:
            importlib.import_module(p).build(studio if p == "studio" else campus)
        print(f"{p}: {time.time() - t:.1f} s, objects {len(bpy.data.objects)}", flush=True)
    if {"things", "street_things", "lobby", "green"} <= set(parts):
        dressing()
        if {"town", "ground"} <= set(parts) and not a.dry:
            weather(campus)
    for n, (loc, at, f) in CAMS.items():
        cam("cam_" + n, loc, at, f)
    bpy.context.scene.camera = bpy.data.objects["cam_street"]
    for im in bpy.data.images:
        if im.users == 0:
            bpy.data.images.remove(im)
    save(a.out, state)


def save(out, state):
    state["dressing.json"] = L.stamp()["dressing.json"]         # written by this run, the others were read
    bpy.context.scene["state"] = json.dumps(state)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    tmp = out + ".tmp.blend"
    bpy.ops.wm.save_as_mainfile(filepath=tmp, compress=False)
    os.replace(tmp, out)                                   # readers never see half a file
    tris = sum(len(o.data.loop_triangles) if o.data.loop_triangles else len(o.data.polygons) * 2 for o in bpy.data.objects if o.type == "MESH")
    print("saved", out, "triangles about", tris)


if __name__ == "__main__":
    main()
