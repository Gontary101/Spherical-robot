"""
Pedestrians for the film: Microsoft Rocketbox avatars (MIT) with rebuilt Cycles materials, walking on CMU motion capture.

    blender-python people.py build          assets/rocketbox/*.glb -> assets/people.blend  (one collection per person)
    blender-python people.py gaits          assets/cmu/*.glb, assets/rocketbox/idle/*.glb  -> assets/gaits.npz

Gaits are stored as world-space rotation deltas from the avatar's rest pose per bone and phase, with the root path that locks
the stance foot to the ground. `Walker` plays them against recorded positions: the phase is the distance walked divided by
the stride, so feet do not slide, and it blends to a standing clip as the speed drops.
"""
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
A = os.path.join(HERE, "assets")
LIB, GAITS = os.path.join(A, "people.blend"), os.path.join(A, "gaits.npz")

# avatar, gait clip, idle clip, height scale, degrees the upper arms are held away from the body, so that sleeves clear the jacket: one number, or (walking, standing); found with tools/arms.py
CAST = [("male-adult-07", "g0", "m-idle-look-around-02", 1.00, (3.5, 11.0)), ("female-adult-14", "g1", "f-idle-neutral-01", 0.97, 4.0),
        ("male-adult-12", "g2", "m-idle-waiting-01", 1.02, 7.5), ("female-adult-05", "g3", "f-idle-neutral-01", 0.98, 6.0),
        ("male-adult-02", "g3", "m-idle-neutral-01", 0.99, 12.0), ("female-adult-09", "g1", "f-idle-look-around-01", 1.00, 3.0),
        ("male-adult-08", "g2", "m-gestic-listen-accept-01", 1.01, 6.0), ("female-adult-13", "g0", "f-gestic-listen-accept-01", 0.98, 3.0)]
BONES = ["Pelvis", "Spine", "Spine1", "Spine2", "Neck", "Head", "L Clavicle", "L UpperArm", "L Forearm", "L Hand", "R Clavicle", "R UpperArm",
         "R Forearm", "R Hand", "L Thigh", "L Calf", "L Foot", "L Toe0", "R Thigh", "R Calf", "R Foot", "R Toe0"]
FINGERS = [f"{s} Finger{a}{b}" for s in "LR" for a in "01234" for b in ("", "1", "2")]


# ------------------------------------------------------------------------------------------------- materials and library
def _nodes(m):
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    return nt, nt.nodes, nt.links


def _tex(nt, img, uv, colour=True):
    n = nt.nodes.new("ShaderNodeTexImage")
    n.image, n.interpolation = img, "Linear"
    img.colorspace_settings.name = "sRGB" if colour else "Non-Color"
    nt.links.new(uv.outputs[0], n.inputs[0])
    return n


def materials(name, mats):
    """Rebuild the three atlas materials (body: cloth + hands, head: skin + eyes + scalp hair, opacity: hair cards)."""
    import bpy
    for kind, m in mats.items():
        img = {}
        for n in m.node_tree.nodes:
            if n.type == "TEX_IMAGE" and n.image:
                img["nor" if "normal" in n.image.name.lower() else "col"] = n.image
        nt, N, L = _nodes(m)
        out, b = N.new("ShaderNodeOutputMaterial"), N.new("ShaderNodeBsdfPrincipled")
        uv = N.new("ShaderNodeUVMap")
        c = _tex(nt, img["col"], uv)
        skin = N.new("ShaderNodeAttribute"); skin.attribute_name = "skin"
        eye = N.new("ShaderNodeAttribute"); eye.attribute_name = "eye"

        def math_(op, a, bb, clamp=False):
            n = N.new("ShaderNodeMath"); n.operation, n.use_clamp = op, clamp
            for k, v in ((0, a), (1, bb)):
                if hasattr(v, "links") or hasattr(v, "is_output"): L.new(v, n.inputs[k])
                else: n.inputs[k].default_value = v
            return n.outputs[0]
        def flesh(col):
            """Skin as it is: less orange than the scan, redder and paler patches of 1 to 4 cm."""
            hs = N.new("ShaderNodeHueSaturation"); hs.inputs["Hue"].default_value = 0.488; hs.inputs["Saturation"].default_value = 0.72; hs.inputs["Value"].default_value = 0.92; L.new(col, hs.inputs["Color"])
            n = N.new("ShaderNodeTexNoise"); n.inputs["Scale"].default_value = 26; n.inputs["Detail"].default_value = 4; n.inputs["Roughness"].default_value = 0.6; L.new(uv.outputs[0], n.inputs[0])
            r = N.new("ShaderNodeMapRange"); r.inputs["From Min"].default_value, r.inputs["From Max"].default_value = 0.36, 0.66; L.new(n.outputs[0], r.inputs["Value"])
            tint = N.new("ShaderNodeMix"); tint.data_type = "RGBA"; tint.inputs[6].default_value, tint.inputs[7].default_value = (0.93, 0.97, 0.96, 1), (1.06, 0.88, 0.86, 1); L.new(r.outputs[0], tint.inputs[0])
            m = N.new("ShaderNodeMix"); m.data_type, m.blend_type = "RGBA", "MULTIPLY"; m.inputs[0].default_value = 1; L.new(hs.outputs[0], m.inputs[6]); L.new(tint.outputs[2], m.inputs[7]); return m.outputs[2]
        nm = None
        if "nor" in img:
            nt_ = _tex(nt, img["nor"], uv, False)
            nm = N.new("ShaderNodeNormalMap"); nm.inputs["Strength"].default_value = 1.0 if kind == "body" else 0.9
            L.new(nt_.outputs[0], nm.inputs["Color"])
        pos = N.new("ShaderNodeTexCoord")
        if kind == "body":
            hsv = N.new("ShaderNodeHueSaturation"); hsv.inputs["Saturation"].default_value = 0.86; hsv.inputs["Value"].default_value = 0.86
            L.new(c.outputs[0], hsv.inputs["Color"])
            gain = N.new("ShaderNodeGamma"); gain.inputs["Gamma"].default_value = 1.12; L.new(hsv.outputs[0], gain.inputs[0])
            hand = N.new("ShaderNodeMix"); hand.data_type = "RGBA"; L.new(skin.outputs["Fac"], hand.inputs[0]); L.new(gain.outputs[0], hand.inputs[6]); L.new(flesh(c.outputs[0]), hand.inputs[7]); L.new(hand.outputs[2], b.inputs["Base Color"])
            # weave: two crossed waves in uv, 0.5 mm yarns, plus soft creases
            w = [N.new("ShaderNodeTexWave") for _ in range(2)]
            for k, n in enumerate(w):
                n.bands_direction = "XY"[k]; n.inputs["Scale"].default_value = 420; n.inputs["Distortion"].default_value = 1.2; L.new(uv.outputs[0], n.inputs[0])
            weave = math_("MULTIPLY", w[0].outputs[1], w[1].outputs[1])
            cr = N.new("ShaderNodeTexNoise"); cr.inputs["Scale"].default_value = 9; cr.inputs["Detail"].default_value = 5; L.new(uv.outputs[0], cr.inputs[0])
            h = math_("ADD", math_("MULTIPLY", weave, 0.0004), math_("MULTIPLY", cr.outputs[0], 0.012))
            bump = N.new("ShaderNodeBump"); bump.inputs["Strength"].default_value = 0.55; bump.inputs["Distance"].default_value = 1.0
            L.new(h, bump.inputs["Height"]); L.new(nm.outputs[0], bump.inputs["Normal"]); L.new(bump.outputs[0], b.inputs["Normal"])
            b.inputs["Roughness"].default_value = 0.86
            L.new(math_("SUBTRACT", 0.86, math_("MULTIPLY", skin.outputs["Fac"], 0.36)), b.inputs["Roughness"])
            L.new(math_("ADD", 0.18, math_("MULTIPLY", skin.outputs["Fac"], 0.20)), b.inputs["Specular IOR Level"])
            L.new(math_("SUBTRACT", 0.07, math_("MULTIPLY", skin.outputs["Fac"], 0.07)), b.inputs["Sheen Weight"])      # wool and denim: a little fuzz, in the colour of the cloth. More looks like satin along every crease in low sun
            b.inputs["Sheen Roughness"].default_value = 0.6; L.new(gain.outputs[0], b.inputs["Sheen Tint"])
            sss = math_("MULTIPLY", skin.outputs["Fac"], 0.35)
        elif kind == "head":
            L.new(flesh(c.outputs[0]), b.inputs["Base Color"])
            pore = N.new("ShaderNodeTexVoronoi"); pore.inputs["Scale"].default_value = 260; L.new(uv.outputs[0], pore.inputs[0])
            bump = N.new("ShaderNodeBump"); bump.inputs["Strength"].default_value = 0.18; bump.inputs["Distance"].default_value = 0.0006
            L.new(pore.outputs[0], bump.inputs["Height"]); L.new(nm.outputs[0], bump.inputs["Normal"]); L.new(bump.outputs[0], b.inputs["Normal"])
            rn = N.new("ShaderNodeTexNoise"); rn.inputs["Scale"].default_value = 14; L.new(uv.outputs[0], rn.inputs[0])
            base = math_("ADD", 0.40, math_("MULTIPLY", rn.outputs[0], 0.18))
            bw = N.new("ShaderNodeRGBToBW"); L.new(c.outputs[0], bw.inputs[0]); dark = N.new("ShaderNodeMapRange"); L.new(bw.outputs[0], dark.inputs["Value"])      # painted hair and stubble under the strands: matt, not shining skin
            for k, v in (("From Min", .055), ("From Max", .025), ("To Min", 0.0), ("To Max", 1.0)): dark.inputs[k].default_value = v
            dull = math_("MULTIPLY", dark.outputs[0], math_("SUBTRACT", 1.0, eye.outputs["Fac"]))
            L.new(math_("ADD", math_("MULTIPLY", base, math_("SUBTRACT", 1.0, math_("MULTIPLY", eye.outputs["Fac"], 0.85))), math_("MULTIPLY", dull, 0.4)), b.inputs["Roughness"])
            L.new(math_("SUBTRACT", 0.5, math_("MULTIPLY", dull, 0.45)), b.inputs["Specular IOR Level"])
            sss = math_("MULTIPLY", math_("SUBTRACT", 1.0, eye.outputs["Fac"]), 0.30)
        else:
            L.new(c.outputs[0], b.inputs["Base Color"]); b.inputs["Roughness"].default_value = 0.85; b.inputs["Specular IOR Level"].default_value = 0.10      # flat cards of hair under the strands: they must not shine as one sheet
            a = N.new("ShaderNodeMapRange"); a.inputs["From Min"].default_value = .12; a.inputs["From Max"].default_value = .75
            L.new(c.outputs[1], a.inputs[0]); L.new(a.outputs[0], b.inputs["Alpha"]); sss = None
        if sss is not None:
            L.new(sss, b.inputs["Subsurface Weight"]); b.inputs["Subsurface Radius"].default_value = (1.0, 0.32, 0.18); b.inputs["Subsurface Scale"].default_value = 0.008
        L.new(b.outputs[0], out.inputs[0])


def rebuild(col):
    """Materials of a loaded person as this file describes them now (the library keeps only meshes, rigs and pictures)."""
    for o in col.objects:
        if o.type != "MESH": continue
        mats = {("head" if "head" in m.name else "opacity" if "opacity" in m.name else "body"): m for m in o.data.materials if m and not m.get("now")}
        materials(col.name, mats)
        for m in mats.values(): m["now"] = 1


def hair(col, arm, ob, seed=0, n=26000):
    """Strands on the painted hair of a head: a cap of polygons with a picture of hair has a hard outline and one highlight. Roots lie where the
    picture shows the colour of the crown; every strand takes its colour from its root, is combed back and down, and turns with the head bone."""
    import bpy
    from mathutils import Matrix
    me = ob.data; name = "S_" + col.name[2:]; bone = arm.data.bones["Bip01 Head"]; woman = "female" in col.name; R = np.random.default_rng(seed + 5)
    cu = bpy.data.hair_curves.get(name)
    if cu is None:
        k = next(i for i, m in enumerate(me.materials) if "head" in m.name); im = next(x.image for x in me.materials[k].node_tree.nodes if x.type == "TEX_IMAGE" and "color" in x.image.name); w, h = im.size; px = np.empty(w * h * 4, np.float32); im.pixels.foreach_get(px); px = px.reshape(h, w, 4)[..., :3]
        me.calc_loop_triangles(); T = me.loop_triangles; nt = len(T); vi, li, mi = np.empty(3 * nt, np.int32), np.empty(3 * nt, np.int32), np.empty(nt, np.int32); T.foreach_get("vertices", vi); T.foreach_get("loops", li); T.foreach_get("material_index", mi)
        co = np.empty(3 * len(me.vertices), np.float32); me.vertices.foreach_get("co", co); M = np.array(ob.matrix_world); co = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]; nv = np.empty(3 * len(me.vertices), np.float32); me.vertices.foreach_get("normal", nv); nv = nv.reshape(-1, 3) @ np.linalg.inv(M[:3, :3]); nv /= np.linalg.norm(nv, axis=1, keepdims=True)
        uv = np.empty(2 * len(me.loops), np.float32); me.uv_layers.active.data.foreach_get("uv", uv); uv = uv.reshape(-1, 2); g = ob.vertex_groups["Bip01 Head"].index; wt = np.array([next((x.weight for x in v.groups if x.group == g), 0) for v in me.vertices])
        vi, li = vi.reshape(-1, 3), li.reshape(-1, 3); m = (mi == k) & (wt[vi].min(1) > .8); vi, li = vi[m], li[m]; P = co[vi]; area = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1); top = P[..., 2].max(); c0 = (P.reshape(-1, 3).min(0) + P.reshape(-1, 3).max(0)) / 2
        i = R.choice(len(vi), 6 * n, p=area / area.sum()); a, b = R.random((2, len(i))); f = a + b > 1; a[f], b[f] = 1 - a[f], 1 - b[f]; B = np.stack([1 - a - b, a, b], 1)[..., None]
        p, nr, t = (P[i] * B).sum(1), (nv[vi[i]] * B).sum(1), (uv[li[i]] * B).sum(1) % 1; rgb = px[np.minimum((t[:, 1] * h).astype(int), h - 1), np.minimum((t[:, 0] * w).astype(int), w - 1)]; nr /= np.linalg.norm(nr, axis=1, keepdims=True)
        crown = np.median(rgb[p[:, 2] > top - .02], 0); lum = rgb.mean(1); d = np.abs(rgb - crown).max(1); face = (p[:, 1] < c0[1] - .02) & (p[:, 2] < top - .085); grey = (rgb[:, 0] - rgb[:, 2] < .07) & (crown[0] - crown[2] < .12) & (lum < .62)      # a highlight painted into dark hair is not skin
        keep = ((d < .11 + .10 * (lum < crown.mean())) | grey) & ~face & (p[:, 2] > top - .20) & (nr[:, 2] > -.6); j = np.flatnonzero(keep)[:n]; p, nr, rgb = p[j], nr[j], rgb[j]; rgb = rgb * np.minimum(1, 1.25 * crown.mean() / np.maximum(rgb.mean(1), 1e-3))[:, None]
        if len(j) < 500: return None
        back = np.array([0, .55, -.45]) + np.c_[np.sign(p[:, 0]) * .25, np.zeros(len(p)), np.zeros(len(p))]; tan = back - nr * (back * nr).sum(1, keepdims=True); tan /= np.linalg.norm(tan, axis=1, keepdims=True) + 1e-6
        clump = np.sin(p @ np.array([310., 190., 260.]) + seed)[:, None] * .22; tan = tan + clump * np.cross(nr, tan) + R.normal(0, .09, p.shape); L = (.034 if woman else .027) * R.uniform(.6, 1.2, len(p)) * np.clip((p[:, 2] - (top - .15)) / .11, .22, 1); up = (.12 if woman else .28) * R.uniform(.7, 1.35, len(p)); K = 6
        from mathutils.kdtree import KDTree                      # locks: hairs that lie together have one direction, lift and length, and their tips draw together. Without them it is a smooth cap
        nc = len(p) // 26; kd = KDTree(nc)
        for q in range(nc): kd.insert(p[q], q)
        kd.balance(); ci = np.array([kd.find(v)[1] for v in p]); tan += (R.normal(0, .22, (nc, 3)))[ci]; L *= R.uniform(.72, 1.35, nc)[ci]; up *= R.uniform(.5, 1.6, nc)[ci]
        X = np.empty((len(p), K, 3)); X[:, 0] = p - nr * .001; u = nr
        for q in range(1, K): s = tan + nr * (up * (1.25 - q / K * 1.1))[:, None]; X[:, q] = X[:, q - 1] + s / np.linalg.norm(s, axis=1, keepdims=True) * (L / (K - 1))[:, None]
        pull = (np.arange(K) / (K - 1)) ** 1.4 * .62; X += pull[None, :, None] * (X[ci] + .22 * (p - p[ci])[:, None] - X)
        r = np.linalg.norm(X - c0, axis=2); lo = r[:, :1] + np.arange(K) * .0004; X = c0 + (X - c0) * (np.maximum(r, np.minimum(lo, r + .004)) / r)[..., None]      # never back into the head
        cu = bpy.data.hair_curves.new(name); cu.add_curves([K] * len(p)); cu.position_data.foreach_set("vector", X.astype(np.float32).ravel()); rad = cu.attributes.get("radius") or cu.attributes.new("radius", "FLOAT", "POINT"); rad.data.foreach_set("value", np.tile(np.linspace(4.2e-5, 1.4e-5, K), len(p)).astype(np.float32))
        lin = np.where(rgb < .04045, rgb / 12.92, ((rgb + .055) / 1.055) ** 2.4); lin = lin * R.uniform(.7, 1.35, (len(p), 1)); at = cu.attributes.new("root", "FLOAT_COLOR", "CURVE"); at.data.foreach_set("color", np.c_[lin, np.ones(len(p))].astype(np.float32).ravel())
        m = bpy.data.materials.new(name); nt, N, L_ = _nodes(m); o_, b_, c_ = N.new("ShaderNodeOutputMaterial"), N.new("ShaderNodeBsdfHairPrincipled"), N.new("ShaderNodeAttribute"); c_.attribute_name = "root"; b_.parametrization = "COLOR"; L_.new(c_.outputs["Color"], b_.inputs["Color"]); b_.inputs["Roughness"].default_value = .40; b_.inputs["Radial Roughness"].default_value = .55; b_.inputs["Random Roughness"].default_value = .5; L_.new(b_.outputs[0], o_.inputs[0]); cu.materials.append(m)
    o = bpy.data.objects.new(name, cu); (ob.users_collection[0]).objects.link(o); o.parent, o.parent_type, o.parent_bone = arm, "BONE", bone.name
    o.matrix_parent_inverse = (arm.matrix_world @ bone.matrix_local @ Matrix.Translation((0, bone.length, 0))).inverted(); return o


def build():
    import bpy
    import bmesh
    bpy.ops.wm.read_factory_settings(use_empty=True)
    keep = set()
    for name, *_r in CAST:
        f = os.path.join(A, "rocketbox", name + ".glb")
        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=f)
        new = [o for o in bpy.data.objects if o not in before]
        col = bpy.data.collections.new("P_" + name); keep.add(col.name)
        bpy.context.scene.collection.children.link(col)
        arm = next(o for o in new if o.type == "ARMATURE")
        meshes = [o for o in new if o.type == "MESH" and any(m.type == "ARMATURE" for m in o.modifiers)]
        arm.name = "A_" + name
        for b in arm.pose.bones: b.custom_shape = None
        extra = []
        for k, o in enumerate(meshes):
            o.name = f"M_{name}_{k}"
            if o.data.shape_keys: o.shape_key_clear()
            gi = {g.index: g.name for g in o.vertex_groups}
            sk, ey = np.zeros(len(o.data.vertices), np.float32), np.zeros(len(o.data.vertices), np.float32)
            for v in o.data.vertices:
                for g in v.groups:
                    n = gi[g.group]
                    if ("Hand" in n or "Finger" in n): sk[v.index] += g.weight
                    if n.endswith("Eye"): ey[v.index] += g.weight
            for nm, a in (("skin", np.clip(sk * 1.6 - .5, 0, 1)), ("eye", (ey > .9).astype(np.float32))):
                at = o.data.attributes.new(nm, "FLOAT", "POINT"); at.data.foreach_set("value", a)
            for p in o.data.polygons: p.use_smooth = True
            mats = {}
            for s in o.material_slots:
                m = s.material; mats["head" if "head" in m.name else "opacity" if "opacity" in m.name else "body"] = m
            materials(name, mats)
            hair = [i for i, s in enumerate(o.material_slots) if "opacity" in s.material.name]
            if hair:                                             # hair cards and lashes: own object, not subdivided
                h = o.copy(); h.data = o.data.copy(); h.name = f"H_{name}_{k}"; extra.append(h); col.objects.link(h)
            for ob, cards in ((o, False),) + (((h, True),) if hair else ()):
                bm = bmesh.new(); bm.from_mesh(ob.data)
                bmesh.ops.delete(bm, geom=[f for f in bm.faces if (f.material_index in hair) != cards], context="FACES")
                bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=2e-5 / max(ob.matrix_world.to_scale()))
                if not cards:                                    # tris to quads where flat: smoother subdivision
                    bmesh.ops.join_triangles(bm, faces=bm.faces, angle_face_threshold=.6, angle_shape_threshold=.8, cmp_uvs=True, cmp_materials=True)
                for f in bm.faces: f.smooth = True
                bm.to_mesh(ob.data); bm.free()
                if ob.data.has_custom_normals: ob.data.normals_split_custom_set([(0, 0, 0)] * len(ob.data.loops))
            sub = o.modifiers.new("sub", "SUBSURF"); sub.levels, sub.render_levels = 0, 1
        for o in new:
            for c in list(o.users_collection): c.objects.unlink(o)
            if o is arm or o in meshes: col.objects.link(o)
            else: bpy.data.objects.remove(o)
        print(name, "height", round(max((o.matrix_world @ v.co).z for o in meshes for v in o.data.vertices), 3), [(o.name, len(o.data.polygons)) for o in meshes])
    for c in list(bpy.data.collections):
        if c.name not in keep: bpy.data.collections.remove(c)
    for im in bpy.data.images:
        if im.source == "FILE" and not im.packed_file: im.pack()
    bpy.ops.wm.save_as_mainfile(filepath=LIB, compress=False)
    print("wrote", LIB, os.path.getsize(LIB) // 2**20, "MB")


# ------------------------------------------------------------------------------------------------- motion: retarget + play
CMU = {"Pelvis": "root", "Spine": "lowerback", "Spine1": "upperback", "Spine2": "thorax", "Neck": "lowerneck", "Head": "head",
       "L Clavicle": "lclavicle", "L UpperArm": "lhumerus", "L Forearm": "lradius", "L Hand": "lradius", "R Clavicle": "rclavicle", "R UpperArm": "rhumerus",
       "R Forearm": "rradius", "R Hand": "rradius", "L Thigh": "lfemur", "L Calf": "ltibia", "L Foot": "lfoot", "L Toe0": "ltoes", "R Thigh": "rfemur",
       "R Calf": "rtibia", "R Foot": "rfoot", "R Toe0": "rtoes"}
AIM = {"L UpperArm": ("L Forearm", "lradius"), "L Forearm": ("L Hand", "lwrist"), "R UpperArm": ("R Forearm", "rradius"), "R Forearm": ("R Hand", "rwrist"),
       "L Thigh": ("L Calf", "ltibia"), "L Calf": ("L Foot", "lfoot"), "R Thigh": ("R Calf", "rtibia"), "R Calf": ("R Foot", "rfoot"),
       "L Foot": ("L Toe0", "ltoes"), "R Foot": ("R Toe0", "rtoes")}
CLIPS = ["07_02-walk", "08_03-walk", "12_02-walk", "16_15-walk"]          # g0 ... g3


def between(a, b):
    """Smallest rotation that takes direction a to direction b."""
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _axis(ax, ang):
    """Rotations about y (1), z (2), or a nod about the lateral axis of a head turned by yaw ("side", (nod, yaw))."""
    if ax == "side":
        nod, y = ang; Z = _axis(2, y); c, s = np.cos(nod), np.sin(nod); o = 0 * c
        X = np.stack([1 + o, o, o, o, c, -s, o, s, c], 1).reshape(-1, 3, 3); return Z @ X @ np.transpose(Z, (0, 2, 1))
    c, s = np.cos(ang), np.sin(ang); o = 0 * c
    return np.stack([c, o, s, o, 1 + o, o, -s, o, c] if ax == 1 else [c, -s, o, s, c, o, o, o, 1 + o], 1).reshape(-1, 3, 3)


def m2q(R):
    R = np.asarray(R); q = np.empty(R.shape[:-2] + (4,))
    t = np.trace(R, axis1=-2, axis2=-1)
    c = np.stack([1 + t, 1 + 2 * R[..., 0, 0] - t, 1 + 2 * R[..., 1, 1] - t, 1 + 2 * R[..., 2, 2] - t], -1)
    k = c.argmax(-1); s = np.sqrt(np.take_along_axis(c, k[..., None], -1))
    a, b, d = R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]
    e, f, g = R[..., 0, 1] + R[..., 1, 0], R[..., 0, 2] + R[..., 2, 0], R[..., 1, 2] + R[..., 2, 1]
    o = s[..., 0] ** 2
    q = np.select([k[..., None] == i for i in range(4)], [np.stack([o, a, b, d], -1), np.stack([a, o, e, f], -1), np.stack([b, e, o, g], -1), np.stack([d, f, g, o], -1)])
    return q / (2 * s)


def q2m(q):
    w, x, y, z = np.moveaxis(q / np.linalg.norm(q, axis=-1, keepdims=True), -1, 0)
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                     2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1).reshape(q.shape[:-1] + (3, 3))


def nlerp(a, b, u):
    """Quaternion blend; u broadcasts over the leading axes."""
    u = np.asarray(u)[..., None]
    q = a * (1 - u) + np.where((a * b).sum(-1, keepdims=True) < 0, -b, b) * u
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def _clip(path):
    """World rest rotations / joint positions and per-frame world rotations / positions of every bone of a clip."""
    import bpy
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=path)
    o = next(x for x in bpy.data.objects if x.type == "ARMATURE")
    n = [b.name for b in o.data.bones]
    O = o.matrix_world.copy(); Or = np.array(O.to_3x3().normalized())
    rest_R = {b.name: Or @ np.array(b.matrix_local.to_3x3().normalized()) for b in o.data.bones}
    rest_p = {b.name: np.array(O @ b.head_local) for b in o.data.bones}
    R, P = {k: [] for k in n}, {k: [] for k in n}
    act = bpy.data.actions[0]; S = bpy.context.scene; f0, f1 = act.frame_range; fps = S.render.fps
    N = int(round((f1 - f0) / fps * 60)) if fps else 0
    for i in range(N + 1):
        t = f0 + i * fps / 60; S.frame_set(int(t), subframe=t - int(t))
        W = o.matrix_world; Wr = np.array(W.to_3x3().normalized())
        for b in o.pose.bones:
            R[b.name].append(Wr @ np.array(b.matrix.to_3x3().normalized())); P[b.name].append(np.array(W @ b.head))
    return rest_R, rest_p, {k: np.array(v) for k, v in R.items()}, {k: np.array(v) for k, v in P.items()}


def gaits():
    rr, rp, _, _ = _clip_rest(os.path.join(A, "rocketbox", CAST[0][0] + ".glb"))
    out = {}
    for gi, clip in enumerate(CLIPS):
        cR, cp, R, P = _clip(os.path.join(A, "cmu", clip + ".glb"))
        n = len(R["root"]); trav = P["root"][-1] - P["root"][0]; H = rotz(-math.pi / 2 - math.atan2(trav[1], trav[0]))     # travel -> -Y
        D = {}
        for b in BONES:
            C = np.eye(3)
            if b in AIM:
                d0, d1 = rp["Bip01 " + AIM[b][0]] - rp["Bip01 " + b], cp[AIM[b][1]] - cp[CMU[b]]
                if "Foot" in b: d0, d1 = d0 * [1, 1, 0], d1 * [1, 1, 0]
                C = between(d0, d1)
            elif b.endswith("Hand"): C = between(rp["Bip01 " + b] - rp["Bip01 " + b[:2] + "Forearm"], cp[CMU[b][0] + "wrist"] - cp[CMU[b]])
            elif b.endswith("Toe0"): C = between((rp["Bip01 " + b] - rp["Bip01 " + b[:2] + "Foot"]) * [1, 1, 0], (cp[CMU[b]] - cp[CMU[b][0] + "foot"]) * [1, 1, 0])
            D[b] = np.einsum("ij,njk,kl,lm->nim", H, R[CMU[b]], cR[CMU[b]].T, C)
        # one cycle: the pair of frames with the most similar pose and velocity
        F = np.stack([(P[j] - P["root"]) @ H.T for j in ("lfoot", "rfoot", "ltibia", "rtibia", "lwrist", "rwrist", "head")], 1).reshape(n, -1)
        V = np.gradient(F, axis=0) * 8; F = np.concatenate([F, V], 1)
        best = min(((np.linalg.norm(F[a] - F[b]), a, b) for a in range(6, n - 50) for b in range(a + 48, min(n - 4, a + 84))))
        a, b = best[1], best[2]; L = b - a; Q = []
        for k in BONES:
            q = m2q(D[k][a:b + 1])
            for i in range(1, len(q)):
                if q[i] @ q[i - 1] < 0: q[i] *= -1
            err = np.linspace(0, 1, L + 1)                             # spread the closing error over the whole cycle
            e = nlerp(q, np.repeat(q[:1], L + 1, 0), 0); d = q[0] * np.sign(q[0] @ q[-1]) - q[-1]
            q = q + d[None] * err[:, None]; q /= np.linalg.norm(q, axis=1, keepdims=True)
            x = np.linspace(0, L, 65)[:64]; i = np.floor(x).astype(int); Q.append(nlerp(q[i], q[i + 1], x - i))
        out[f"g{gi}"] = np.stack(Q, 1).astype(np.float32)                 # 64 phases x bones x wxyz
        print(clip, "cycle", L, "frames, closing error", round(best[0], 3), "speed", round(float(np.linalg.norm((P["root"][b] - P["root"][a])[:2]) / L * 60), 2))
    for name in sorted({c[2] for c in CAST}):
        _, _, R, P = _clip(os.path.join(A, "rocketbox", "idle", name + ".glb"))
        q = np.stack([m2q(R["Bip01 " + b] @ rr["Bip01 " + b].T) for b in BONES], 1)[::4]                                  # 15 Hz
        out["i_" + name] = q.astype(np.float32)
        fl = []
        for b in FINGERS:                                         # fingers: local rotation, relaxed, constant
            d = b.split("Finger")[1]; p = "Bip01 " + (b[0] + " Hand" if len(d) == 1 else b[:-1] if d[1] == "1" else b[:-1] + "1")
            fl.append(m2q((R[p][0] @ rr[p].T).T @ (R["Bip01 " + b][0] @ rr["Bip01 " + b].T)))
        out["f_" + name] = np.array(fl, np.float32); print(name, len(q) / 15, "s")
    np.savez_compressed(GAITS, **out); print("wrote", GAITS)


def _clip_rest(path):
    import bpy
    bpy.ops.wm.read_factory_settings(use_empty=True); bpy.ops.import_scene.gltf(filepath=path)
    o = next(x for x in bpy.data.objects if x.type == "ARMATURE"); O = o.matrix_world; Or = np.array(O.to_3x3().normalized())
    return ({b.name: Or @ np.array(b.matrix_local.to_3x3().normalized()) for b in o.data.bones}, {b.name: np.array(O @ b.head_local) for b in o.data.bones}, None, None)


class Walker:
    """One person: poses for a recorded track of (x, y, z, heading, speed) samples. The upper body plays the clip; the feet are
    planted: every ground contact gets a fixed footprint on the true ground (moved along the path until heel and toe share one
    level: a tread, a slab, never an edge), the foot rolls over heel and ball on it, and a two-bone leg solve connects it to the pelvis."""

    def __init__(self, arm, cast, data, ground=None, seed=0):
        self.arm, self.seed = arm, seed
        self.ground = ground or (lambda x, y: np.zeros(np.broadcast(x, y).shape))
        O = arm.matrix_world; self.Or = np.array(O.to_3x3().normalized()); self.t0 = np.array(O.translation)
        self.rest = {b.name: np.array(b.matrix_local.to_3x3().normalized()) for b in arm.data.bones}
        self.par = {b.name: (b.parent.name if b.parent else None) for b in arm.data.bones}
        self.p0 = {b.name[6:]: np.array(O @ b.head_local) for b in arm.data.bones}
        self.gait, self.idle, self.fing = data[cast[1]], data["i_" + cast[2]], data["f_" + cast[2]]
        self.abduct = np.radians(np.ones(2) * (cast[4] if len(cast) > 4 else 0))      # walking, standing
        p = self.p0
        self.sole = {}
        for s_ in "LR":                                           # heel and ball on the ground under the rest foot, relative to the ankle
            an, to = p[s_ + " Foot"], p[s_ + " Toe0"]; f = (to - an) * [1, 1, 0]; f /= np.linalg.norm(f)
            self.sole[s_] = np.array([an * [1, 1, 0] - f * .045 - an, to * [1, 1, 0] - an]); self.sole[s_ + "yaw"] = math.atan2(f[1], f[0]) + math.pi / 2
            self.sole[s_ + "toe"] = to - an; self.pts = getattr(self, "pts", {}); self.pts[s_] = self._sole_points(s_)
            h = (self.pts[s_][0] @ f); self.sole[s_][0] = np.r_[(f * (h.min() + .012))[:2], self.sole[s_][0][2]]        # heel: the shoe's own edge
        self._lock()

    def _sole_points(self, s):
        """Points of the shoe sole from the avatar's mesh: (moved by the foot bone, relative to the ankle), (by the toe bone, relative to the toe joint)."""
        ob = next((c for c in self.arm.children if c.type == "MESH" and c.name.startswith("M_")), None); out = []
        co = np.empty(3 * len(ob.data.vertices)); ob.data.vertices.foreach_get("co", co); M = np.array(ob.matrix_world); co = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]
        gn = {g.index: g.name for g in ob.vertex_groups}; low = np.flatnonzero(co[:, 2] < .03); own = {i: gn[max(ob.data.vertices[int(i)].groups, key=lambda g: g.weight).group] for i in low if len(ob.data.vertices[int(i)].groups)}
        for b in (" Foot", " Toe0"):
            P = np.array([co[i] for i, n in own.items() if n == f"Bip01 {s}{b}"]).reshape(-1, 3)
            if len(P): a = np.linspace(0, 2 * math.pi, 16, endpoint=False); z = P[:, 2].min(); Q = P[P[:, 2] < z + .012]; P = Q[np.unique([np.argmax(Q[:, :2] @ [math.cos(t), math.sin(t)]) for t in a] + [np.argmin(Q[:, 2])])]
            out.append(P - self.p0[s + b])
        idx = np.flatnonzero((co[:, 2] > .015) & (co[:, 2] < .11)); f = (self.p0[s + " Toe0"] - self.p0[s + " Foot"]) * [1, 1, 0]; f /= np.linalg.norm(f)
        P = np.array([co[i] for i in idx if len(ob.data.vertices[int(i)].groups) and gn[max(ob.data.vertices[int(i)].groups, key=lambda g: g.weight).group] == f"Bip01 {s} Foot"]).reshape(-1, 3); K = []
        for lo in (.015, .04, .07): q = P[(P[:, 2] >= lo) & (P[:, 2] < lo + .04)]; K += [q[i] for i in np.argsort(q @ f)[:4]] + [q[i] for i in np.argsort(-(q @ f))[:2]] if len(q) else []
        out.append(np.array(K).reshape(-1, 3) - self.p0[s + " Foot"]); al = np.concatenate([out[0] @ f, (out[1] + self.p0[s + " Toe0"] - self.p0[s + " Foot"]) @ f, out[2] @ f if len(K) else out[0] @ f])
        self.ext = getattr(self, "ext", {}); self.ext[s] = (float(al.min()), float(al.max())); return out

    def _legs(self, Q):
        """Hip, knee, ankle of both legs relative to the pelvis joint, and the bone deltas."""
        M = {b: q2m(Q[:, i]) for i, b in enumerate(BONES)}; p = self.p0; r = lambda b, v: np.einsum("nij,j->ni", M[b], v); out = {}
        for s in "LR":
            if self.par[f"Bip01 {s} Thigh"].endswith("Spine"): hip = r("Pelvis", p["Spine"] - p["Pelvis"]) + r("Spine", p[s + " Thigh"] - p["Spine"])
            else: hip = r("Pelvis", p[s + " Thigh"] - p["Pelvis"])
            kn = hip + r(s + " Thigh", p[s + " Calf"] - p[s + " Thigh"]); an = kn + r(s + " Calf", p[s + " Foot"] - p[s + " Calf"])
            out[s] = (hip, kn, an)
        return M, out

    def _soles(self, Q):
        M, J = self._legs(Q)
        return np.stack([J[s][2] + np.einsum("nij,j->ni", M[s + " Foot"], self.sole[s][k]) for s in "LR" for k in (0, 1)], 1)

    def _lock(self):
        """Pelvis path that keeps the supporting foot still, the stride it gives, and the contact phases of each foot."""
        self.gait = self.gait.copy()
        for s in "LR":                                            # the capture's ankle has an offset: flat in mid stance, hardly any roll
            _, J = self._legs(self.gait); an = J[s][2]; oth = J["R" if s == "L" else "L"][2]; i_, t_ = BONES.index(s + " Foot"), BONES.index(s + " Toe0"); R = q2m(self.gait[:, i_]); f0 = self.sole[s][1] - self.sole[s][0]; f0 = f0 / np.linalg.norm(f0)
            fw = R @ f0; pit = np.arcsin(np.clip(fw[:, 2], -1, 1)); yw = np.arctan2(fw[:, 1], fw[:, 0]) - math.atan2(f0[1], f0[0]); yw = (yw + math.pi) % (2 * math.pi) - math.pi
            st = np.where((an[:, 2] < oth[:, 2]) & (np.abs(an[:, 1] - oth[:, 1]) < .22))[0]; p_ = pit - np.median(pit[st]); side = np.array([f0[1], -f0[0], 0])     # pitch about the foot's lateral axis
            K = np.array([[0, -side[2], side[1]], [side[2], 0, -side[0]], [-side[1], side[0], 0]]); Rp = np.eye(3) + np.sin(p_)[:, None, None] * K + (1 - np.cos(p_))[:, None, None] * (K @ K); Rn = np.stack([rotz(y) for y in yw * .6 + .4 * np.median(yw)]) @ Rp
            rel = np.einsum("nji,njk->nik", R, q2m(self.gait[:, t_])); self.gait[:, i_] = m2q(Rn); self.gait[:, t_] = nlerp(m2q(Rn @ rel), m2q(Rn), .5)
        P = self._soles(self.gait); n = len(P); k = np.exp(-.5 * (np.arange(-4, 5) / 1.5) ** 2); k /= k.sum()
        sm = lambda x: np.stack([np.convolve(np.r_[c[-4:], c, c[:4]], k, "valid") for c in np.atleast_2d(x.T)], -1).reshape(x.shape)
        z = -P[..., 2].min(1); w = np.exp(-(P[..., 2] + z[:, None]) / .006); w /= w.sum(1, keepdims=True)
        d = np.roll(P, -1, 0) - P; wm = (w + np.roll(w, -1, 0)) / 2; wm /= wm.sum(1, keepdims=True)
        v = sm(-(wm[..., None] * d).sum(1)[:, :2]); X = np.r_[np.zeros((1, 2)), np.cumsum(v, 0)]
        self.stride = float(-X[-1, 1]); osc = X[:-1] - (np.arange(n) / n)[:, None] * X[-1]
        self.osc = np.c_[osc - osc.mean(0), sm(z)]
        h = P[..., 2] + self.osc[:, 2:3]; con = np.stack([h[:, 0:2].min(1), h[:, 2:4].min(1)], 1) < .016
        for f in (0, 1):                                          # one contact run per cycle
            c = con[:, f]; runs = []; i0 = int(np.argmin(c)); L = 0
            for i in range(n + 1):
                if i < n and c[(i0 + i) % n]: L += 1
                else:
                    if L: runs.append((L, (i0 + i - L) % n))
                    L = 0
            L, a = max(runs); con[:, f] = False; con[(a + np.arange(L)) % n, f] = True
        self.con = con; ay = P[:, 1::2, 1]                       # phase where the swinging foot passes the standing one
        e = np.abs(ay[:, 0] - ay[:, 1]) + 9 * (con.sum(1) != 1); self.pass_ = np.sort([int(np.argmin(np.where(con[:, f], e, 99))) for f in (0, 1)])
        Pi = self._soles(self.idle[:1])[0]; Pi = Pi - (Pi.mean(0) * [1, 1, 0]); self.stand = {s: (Pi[2 * f] + Pi[2 * f + 1]) / 2 for f, s in enumerate("LR")}
        P_ = self._soles(self.idle); self.ioff = np.c_[-P_[..., :2].mean(1), -P_[..., 2].min(1)]

    def solve(self, track, hz, look=None):
        """Whole track at its own rate -> dict(loc, yaw, off, quats per bone, prints). look: (n, 3) points the person watches."""
        T = np.asarray(track, float); n = len(T); dt = 1 / hz

        def smooth(x, s):
            s = max(1.0, s * hz); r = int(3 * s); k = np.exp(-.5 * (np.arange(-r, r + 1) / s) ** 2); k /= k.sum()
            return np.convolve(np.pad(x, r, mode="edge"), k, "valid")
        x, y = smooth(T[:, 0], .10), smooth(T[:, 1], .10); step = np.hypot(np.diff(x), np.diff(y)); v = smooth(np.r_[step, step[-1:]] * hz, .12)
        yaw = smooth(np.unwrap(T[:, 3]), .15) + math.pi / 2       # avatars face -y
        # stride: shorter when slower; on a flight of stairs one tread per step
        hx, hy = np.cos(yaw - math.pi / 2), np.sin(yaw - math.pi / 2)
        zz = np.stack([self.ground(x + a * hx, y + a * hy) for a in np.arange(-.45, .76, .15)]); jumps = (np.abs(np.diff(zz, axis=0)) > .08).sum(0); on = jumps >= 2
        amp = np.where(on, .60 / self.stride, np.clip(np.sqrt(np.maximum(v, .05) / 1.25), .5, 1.1)); amp = np.clip(smooth(amp, .15), .25, 1.1); amp = np.where(on, np.minimum(amp, .64 / self.stride), amp)
        # phase: distance over stride; a person who stops finishes the step until one foot passes the other, then stands
        ph, hold = np.zeros(n), np.zeros(n, bool); p = .37 * self.seed % 1; pas = self.pass_ / 64; go = v > .16
        for i in range(n):
            if go[i]: p += v[i] * dt / (self.stride * amp[i])
            else:
                g = min((q - p) % 1 for q in pas)
                if g < 1e-6 or g > 1 - 1e-6: hold[i] = True
                else: p += min(g, .55 * dt)
                hold[i] = hold[i] or g < .02
            ph[i] = p
        if not go[0]:                                             # someone who stands from the start stands still
            m = int(np.argmax(go)) if go.any() else n; ph[:m] = pas[0] + math.floor(ph[0]); hold[:m] = True; ph[m:] += pas[0] - (ph[m] - math.floor(ph[m])) if m < n else 0
        f = (ph % 1) * 64; i = np.floor(f).astype(int) % 64; u = f - np.floor(f)
        qg = nlerp(self.gait[i], self.gait[(i + 1) % 64], u[:, None]); og = self.osc[i] * (1 - u[:, None]) + self.osc[(i + 1) % 64] * u[:, None]
        m = len(self.idle); ti = np.arange(n) * dt * 15 + 31 * self.seed; ti = np.abs((ti + m - 1) % (2 * m - 2) - (m - 1)); j = np.clip(np.floor(ti).astype(int), 0, m - 2); ui = ti - j
        qi = nlerp(self.idle[j], self.idle[j + 1], ui[:, None]); oi = self.ioff[j] * (1 - ui[:, None]) + self.ioff[j + 1] * ui[:, None]
        w = np.clip(smooth(1.0 - hold, .16), 0, 1); w = np.where(hold & (w < .01), 0, w)
        q = nlerp(qi, qg, w[:, None]); o = oi * (1 - w[:, None]) + og * w[:, None]
        # standing: the weight rests on one leg and changes over every 9 s or so; the free hip drops, the shoulders lean back the other way
        R_ = np.random.default_rng(50 + self.seed); per = R_.uniform(8, 12); ph_ = R_.uniform(0, 2 * math.pi); side = np.tanh(2.6 * np.sin(2 * math.pi * np.arange(n) * dt / per + ph_)) * (1 - w); lean = np.zeros((n, 3)); lean[:, 0] = .038 * side; lean[:, 2] = -.012 * np.abs(side)

        def tilt(b, ax, ang):                                     # turn a bone (and what hangs on it) in the body frame
            q[:, BONES.index(b)] = m2q(np.einsum("nij,njk->nik", _axis(ax, ang), q2m(q[:, BONES.index(b)])))
        up_ = ["Neck", "Head"] + [f"{s_} {b}" for s_ in "LR" for b in ("Clavicle", "UpperArm", "Forearm", "Hand")]
        tilt("Pelvis", 1, -.065 * side); tilt("Spine", 1, -.02 * side)
        for b in ("Spine1", "Spine2", *up_): tilt(b, 1, .035 * side)
        # head and, less, chest towards the thing they watch: eyes lead, the head covers most of the angle, at most 55 degrees
        if look is not None:
            a_ = np.arctan2(look[:, 1] - y, look[:, 0] - x) - (yaw - math.pi / 2); a_ = (a_ + math.pi) % (2 * math.pi) - math.pi; vis = np.clip((1.9 - np.abs(a_)) / .5, 0, 1); a_ = smooth(np.clip(a_, -1.25, 1.25) * vis, .35) * (1 - .55 * w)
            dn_ = np.arctan2(1.55 - (look[:, 2] - self.ground(x, y)), np.hypot(look[:, 0] - x, look[:, 1] - y)); dn_ = smooth(np.clip(dn_, -.1, .6) * vis, .35) * (1 - .55 * w)
            for b, c_ in (("Spine1", .08), ("Spine2", .16), *[(u, .16) for u in up_[2:]], ("Neck", .45), ("Head", .75)): tilt(b, 2, c_ * a_)
            for b, c_ in (("Neck", .30), ("Head", .65)): tilt(b, "side", (c_ * dn_, .75 * a_))
        for b in (" Foot", " Toe0"):                              # short steps roll less over heel and ball
            for s_ in "LR": j_ = BONES.index(s_ + b); q[:, j_] = nlerp(np.tile([1.0, 0, 0, 0], (n, 1)), q[:, j_], np.minimum(1, amp))
        o = o + lean; M, J = self._legs(q); Rz = np.stack([np.cos(yaw), -np.sin(yaw), 0 * yaw, np.sin(yaw), np.cos(yaw), 0 * yaw, 0 * yaw, 0 * yaw, 1 + 0 * yaw], 1).reshape(n, 3, 3)
        turn = lambda a: np.einsum("nij,nj->ni", Rz, a)
        pel = np.c_[x, y, o[:, 2]] + turn(o * [1, 1, 0]); prints, lift = [], np.zeros((n, 2)); tgt, fR, tR, con_ = {}, {}, {}, {}
        for fi, s in enumerate("LR"):
            con = self.con[i, fi] | hold; con_[s] = con; Fw = np.einsum("nij,njk->nik", Rz, M[s + " Foot"])          # foot delta in the world
            fwd = -Fw[:, :, 1] ; fy = np.unwrap(np.arctan2(fwd[:, 1], fwd[:, 0]) + math.pi / 2)
            mid_l = (self.sole[s][0] + self.sole[s][1]) / 2; anw = pel + turn(J[s][2]); base = anw + np.einsum("nij,j->ni", Fw, mid_l)
            ed = np.flatnonzero(np.diff(np.r_[0, con.astype(int), 0])); L_ = []
            for a_, b_ in zip(ed[::2], ed[1::2]):
                walk = ~hold[a_:b_]; idx = np.arange(a_, b_)
                if walk.sum() > 6:                                # planted while walking: where the clip's foot is in mid stance
                    k = idx[walk][walk.sum() // 2]
                    if a_ == 0 and not hold[a_]: k = idx[walk][min(3, walk.sum() - 1)]
                    c, yk = base[k, :2], fy[k]
                else:                                             # stepped into standing: beside the other foot
                    k = idx[len(idx) // 2]; c = np.array([x[k], y[k]]) + (Rz[k] @ self.stand[s])[:2]; yk = yaw[k]
                hd = np.array([math.sin(yk), -math.cos(yk)]); sd = np.array([-hd[1], hd[0]]); best = None
                mid = float(mid_l @ (self.sole[s][1] - self.sole[s][0]) / np.linalg.norm(self.sole[s][1] - self.sole[s][0])); x0, x1 = self.ext[s][0] - mid - .015, self.ext[s][1] - mid + .015
                for e in sorted(np.arange(-.30, .301, .01), key=abs):
                    g = self.ground(*(c + hd * e + np.array([[-.09, 0], [.0, .0], [.11, 0], [.08, .035], [.08, -.035], [x0, 0], [x1, 0]]) @ np.array([hd, sd])).T); up = g[5:].max(); g = g[:5]
                    slope = np.ptp(g[:3]) < .045 and abs(g[1] - (g[0] * .55 + g[2] * .45)) < .004
                    if np.ptp(g) < .010 + .05 * slope and up < g.max() + .010 + .03 * slope: best = (e, g); break
                e, g = best or (0, self.ground(*(c + hd * np.array([[-.09], [0], [.11]])).T)); c = c + hd * e
                sl = (g[2] - g[0]) / .20 if best else 0.0
                L_.append((a_, b_, c, yk, float(np.max(g[:3])) if abs(sl) < .02 else float(g[0] * .55 + g[2] * .45), sl if abs(sl) > .02 else 0.0)); prints.append((s, a_, b_, *c, L_[-1][4]))
            pos, R = np.empty((n, 3)), Fw.copy(); dl, dy = np.full((n, 3), np.nan), np.full(n, np.nan)
            for a_, b_, c, yk, gz, sl in L_:
                r = np.arange(a_, b_); da = (yk - fy[r] + math.pi) % (2 * math.pi) - math.pi; dy[r] = da
                Rr = np.stack([rotz(t) for t in da]) @ Fw[r]
                if sl: tl = between(np.array([0, 0, 1.0]), np.array([-sl * math.sin(yk), sl * math.cos(yk), 1.0])); Rr = tl @ Rr
                hp = w[r]                                          # standing: foot flat on its print
                flat = rotz(yk) if not sl else tl @ rotz(yk)
                Rr = q2m(nlerp(np.repeat(m2q(flat)[None], len(r), 0), m2q(Rr), hp)); R[r] = Rr
                foot = np.einsum("ij,kj->ki", flat, self.sole[s] - mid_l) + [*c, gz]                           # heel and ball prints
                loc = np.einsum("nij,kj->nki", Rr, self.sole[s]); wt = np.exp(-(loc[..., 2] - loc[..., 2].min(1, keepdims=True)) / .004); wt /= wt.sum(1, keepdims=True)
                pos[r] = (wt[..., None] * (foot[None] - loc)).sum(1); dl[r] = pos[r] - anw[r]
            g0 = [L_[int(np.argmin([min(abs(a - k), abs(b - k)) for a, b, *_ in L_]))][4] if L_ else 0 for k in range(n)]
            k = np.arange(n); ok = ~np.isnan(dy)
            if ok.any():                                          # swing: carry the correction from one print to the next
                ns = np.flatnonzero(~ok); pr = np.maximum.accumulate(np.where(ok, k, -1)); nx = np.minimum.accumulate(np.where(ok, k, n + 9)[::-1])[::-1]
                for t in ns:
                    a_, b_ = pr[t], nx[t]
                    if a_ < 0: a_ = b_
                    if b_ > n: b_ = a_
                    uu = 0 if a_ == b_ else (t - a_) / (b_ - a_); uu = uu * uu * (3 - 2 * uu); d = dl[a_] * (1 - uu) + dl[b_] * uu
                    if a_ != b_:                                  # up a step early, down a step late: over the edge, not through it
                        dz = dl[b_][2] - dl[a_][2]; vv = (t - a_) / (b_ - a_); vv = min(1, vv / .6) if dz > 0 else max(0, (vv - .45) / .55); d[2] = dl[a_][2] + dz * vv * vv * (3 - 2 * vv)
                    pos[t] = anw[t] + d; R[t] = rotz(dy[a_] * (1 - uu) + dy[b_] * uu) @ Fw[t]
                    lo = pos[t] + np.einsum("ij,kj->ki", R[t], self.sole[s]); gg = self.ground(lo[:, 0], lo[:, 1]); need = float((gg + .015 * min(1, 6 * uu * (1 - uu)) - lo[:, 2]).max())
                    pos[t, 2] += max(0, need)
                cut = np.flatnonzero(np.diff(np.r_[0, (~ok).astype(int), 0]))
                for a_, b_ in zip(cut[::2], cut[1::2]):           # up a step: first straight up, then forward
                    if a_ > 0 and b_ < n and dl[b_][2] + anw[b_][2] - dl[a_ - 1][2] - anw[a_ - 1][2] > .06:
                        r = np.arange(a_ - 1, b_ + 1); u_ = (r - r[0]) / (r[-1] - r[0]); g_ = np.clip((u_ - .16) / .84, 0, 1); old = pos[r, :2].copy()
                        for c_ in (0, 1): pos[r, c_] = np.interp(g_, u_, old[:, c_])
            else: pos = anw + [0, 0, 1]
            # toes: flat on the ground while the heel rises; then the true ground lifts or lowers the whole foot until the sole touches it
            rel = np.einsum("nji,njk->nik", M[s + " Foot"], M[s + " Toe0"]); toe = np.einsum("nij,njk->nik", R, rel); yb = np.arctan2(-R[:, 0, 1], R[:, 1, 1]); hu = (R @ (self.sole[s][0] - self.sole[s][1]))[:, 2]
            wt = smooth((con & (hu > .002)).astype(float), .03); tR[s] = q2m(nlerp(m2q(toe), m2q(np.stack([rotz(t) for t in yb])), wt))
            A_ = pos[:, None] + np.einsum("nij,kj->nki", R, self.pts[s][0]); jt = pos + R @ self.sole[s + "toe"]; Z_ = [A_] + ([jt[:, None] + np.einsum("nij,kj->nki", tR[s], self.pts[s][1])] if len(self.pts[s][1]) else []); Z_ = np.concatenate(Z_, 1)
            need = (self.ground(Z_[..., 0], Z_[..., 1]) - Z_[..., 2]).max(1); K_ = pos[:, None] + np.einsum("nij,kj->nki", R, self.pts[s][2]); over = (self.ground(K_[..., 0], K_[..., 1]) - K_[..., 2]).max(1) + .006
            sw = np.where(con, 0, np.maximum(0, np.maximum(need + .004, np.where(over > .012, over, 0)))); q_ = max(1, int(.08 * hz)); up = np.max(np.stack([np.roll(np.pad(sw, q_), k_)[q_:-q_] for k_ in range(-q_, q_ + 1)]), 0)
            need = np.where(con, need - .0008, np.maximum(sw, smooth(up, .02) * np.clip(np.minimum(k - np.maximum.accumulate(np.where(con, k, -99)), np.minimum.accumulate(np.where(con, k, n + 99)[::-1])[::-1] - k) / 3, 0, 1))); pos[:, 2] += need
            tgt[s], fR[s] = pos, R; lift[:, fi] = [z_ for z_ in g0]
        # pelvis height: clip height over the mean of the footprints, lowered where a leg would not reach
        zg = smooth(lift.mean(1), .13); pel[:, 2] = zg + o[:, 2]; low = np.zeros(n)
        for s in "LR":
            L1, L2 = np.linalg.norm(self.p0[s + " Calf"] - self.p0[s + " Thigh"]), np.linalg.norm(self.p0[s + " Foot"] - self.p0[s + " Calf"])
            hip = pel + turn(J[s][0]); d = tgt[s] - hip; h = np.hypot(d[:, 0], d[:, 1]); r = (L1 + L2) * .9985
            low = np.maximum(low, np.maximum(0, -d[:, 2] - np.sqrt(np.maximum(1e-4, r * r - h * h))))
        r_ = int(.10 * hz); low = np.max(np.stack([np.roll(np.pad(low, r_, mode="edge"), k)[r_:-r_] for k in range(-r_, r_ + 1)]), 0); pel[:, 2] -= smooth(low, .05) + .001
        D = {b: M[b] for b in BONES}; Ri = np.transpose(Rz, (0, 2, 1)); self.miss = 0.0
        for s in "LR":
            hip = pel + turn(J[s][0]); kb = turn(J[s][1] - J[s][0]); ab = turn(J[s][2] - J[s][0]); d = tgt[s] - hip
            L1, L2 = np.linalg.norm(self.p0[s + " Calf"] - self.p0[s + " Thigh"]), np.linalg.norm(self.p0[s + " Foot"] - self.p0[s + " Calf"])
            l = np.linalg.norm(d, axis=1); self.miss = max(self.miss, float((l - (L1 + L2)).max())); lc = np.clip(l, abs(L1 - L2) + .01, (L1 + L2) * .9999); e = d / l[:, None]
            al = (L1 * L1 + lc * lc - L2 * L2) / (2 * lc); hh = np.sqrt(np.maximum(0, L1 * L1 - al * al))
            eb = ab / np.linalg.norm(ab, axis=1, keepdims=True); pole = kb - (kb * eb).sum(1, keepdims=True) * eb
            fw = -np.einsum("nij,j->ni", Rz, np.array([0, 1.0, 0])); pole = pole + .02 * fw; pole -= (pole * e).sum(1, keepdims=True) * e; pole /= np.linalg.norm(pole, axis=1, keepdims=True)
            kn = hip + e * al[:, None] + pole * hh[:, None]; an = hip + e * lc[:, None]
            for b, old, new in ((" Thigh", kb, kn - hip), (" Calf", ab - kb, an - kn)):
                D[s + b] = np.stack([Ri[k] @ between(old[k], new[k]) @ Rz[k] @ M[s + b][k] for k in range(n)])
            D[s + " Foot"] = np.einsum("nij,njk->nik", Ri, fR[s])
            D[s + " Toe0"] = np.einsum("nij,njk->nik", Ri, tR[s])
        if self.abduct.any():
            for s, sg in (("L", 1), ("R", -1)):
                a_ = self.abduct[1] + (self.abduct[0] - self.abduct[1]) * w; c, z_, o_, i_ = np.cos(a_), np.sin(a_) * sg, 0 * a_, 0 * a_ + 1; A_ = np.array([[c, o_, -z_], [o_, i_, o_], [z_, o_, c]]).transpose(2, 0, 1)
                for b in (" UpperArm", " Forearm", " Hand"): D[s + b] = A_ @ D[s + b]
        B = {}
        for b in BONES:
            p_ = self.par["Bip01 " + b]; Rb = self.rest["Bip01 " + b]; E = np.einsum("ij,njk,kl->nil", self.Or.T, D[b], self.Or)
            if p_: E = np.einsum("nji,njk->nik", np.einsum("ij,njk,kl->nil", self.Or.T, D[p_[6:]], self.Or), E)
            qq = m2q(np.einsum("ij,njk,kl->nil", Rb.T, E, Rb))
            for k in range(1, n):
                if qq[k] @ qq[k - 1] < 0: qq[k] *= -1
            B["Bip01 " + b] = qq
        for k, b in enumerate(FINGERS):
            n_ = "Bip01 " + b
            if n_ in self.rest: B[n_] = m2q(self.rest[n_].T @ self.Or.T @ q2m(self.fing[k]) @ self.Or @ self.rest[n_])
        c, s = np.cos(yaw), np.sin(yaw); p0 = self.p0["Pelvis"] - self.t0   # object origin so that the pelvis joint lands on `pel`
        org = np.c_[pel[:, 0] - (c * p0[0] - s * p0[1]), pel[:, 1] - (s * p0[0] + c * p0[1]), pel[:, 2] - p0[2]]
        return dict(loc=org, yaw=yaw, bones=B, prints=prints, hold=hold)


if __name__ == "__main__":
    {"build": build, "gaits": lambda: gaits()}[sys.argv[-1]]()
