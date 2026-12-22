"""Air of the finished scene: thin mist in which the low sun draws rays, and motes that drift in it.

    import air
    air.add(scene, camera, off=objects)   after the .blend is loaded, once per shot; changes nothing that is there, makes the collection "air"
    air.pose(scene, t)            before every frame, t = film time in seconds; where a mote is depends on t and the camera only
    air.remove(scene)             everything away again

add(..., mist=("square", "lobby", ...)) names the rooms by hand; otherwise the camera decides: the room it stands in, and the open square only when it
looks towards the sun, for with the sun behind it nobody sees the mist and it only costs time. mist=() leaves the motes alone, motes=False the mist.
"""
import math

import bpy
import mathutils
import numpy as np

import layout as L
import quarter as Q
import wind

G = 0.04                                                      # clear of walls and floors
# room: x0, x1, y0, y1, z0, z1, scattering per metre, how much of it goes forward, motes per cubic metre
ROOMS = dict(
    square=(-46.0, L.X_WALL - G, -46.0, 22.9, 0.17, 15.0, 0.0016, 0.72, 7.0),
    lobby=(L.LOBBY["x0"] + G, L.LOBBY["x1"] - G, L.LOBBY["y0"] + G, L.LOBBY["y1"] - G, L.Z2 + 0.02, L.Z2 + L.LOBBY["h"] - G, 0.0050, 0.55, 45.0),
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
    return dict(x=r.random((n, 3)) * CELL, r=np.clip(r.lognormal(math.log(0.00040), 0.42, n), 0.00020, 0.0014), form=r.uniform(0.35, 1.0, (n, 3)), v=r.normal(0, 0.012, (n, 3)),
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


def add(scene, camera, mist=None, motes=True, gain=1.0, t=0.0, off=()):
    """Make the air for this camera; gain: more or less mist than usual; off: objects (robot, people) that motes keep away from. Gives back the
    rooms that got mist."""
    remove(scene)
    bpy.context.view_layer.update()
    coll = bpy.data.collections.new("air")
    scene.collection.children.link(coll)
    mist = rooms(camera) if mist is None else tuple(mist)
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
