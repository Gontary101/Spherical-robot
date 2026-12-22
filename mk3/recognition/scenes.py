"""
Renders the planned test pictures in the built scene (demo/world, one joint state) with the robot's colour camera.

    <bpy python> scenes.py <campus.blend> <plan.json> <poses.npz> <folder of the CC0 things> <out dir> [samples] [stop after s]

Writes per picture <id>.exr (linear colour, depth, number of the object in every pixel) and <id>.npz (LiDAR points, matrices); index.json: number -> object.
The scene file is only read. Pictures that exist are left out, so a second run goes on where the first one stopped.
"""
import json
import math
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "demo", "cloud"), os.path.join(HERE, "..", "demo", "film"), os.path.join(HERE, "..", "demo", "world")]
import bench  # noqa: E402
import camera as C  # noqa: E402
import people as PP  # noqa: E402
import poses  # noqa: E402

KNOWN = ("ball", "bike", "car", "chair", "armchair", "bench", "tubplant", "parasol", "table", "coffeetable", "crate", "carton", "cone", "parcel", "bin", "board",
         "wetsign", "bollard", "sign", "stand", "cabinet", "desk", "bookshelf", "door", "prop", "posters", "x_", "lobby")


def load(scene):
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(scene), use_scripts=False)
    world = os.path.realpath(os.path.join(HERE, "..", "demo", "world"))
    for im in bpy.data.images:                               # textures again beside this copy of the world
        if im.source == "FILE" and not im.packed_file and not os.path.exists(bpy.path.abspath(im.filepath)):
            f = im.filepath.replace(os.sep, "/")
            p = next((q for q in (os.path.join(world, f.split("/demo/world/")[-1]), os.path.join(world, "out", f.lstrip("/"))) if os.path.exists(q)), None)
            if p:
                im.filepath = os.path.normpath(p)
            else:
                print("texture missing:", im.filepath)


UNDER = -60.0                                               # m, where things wait that are not in the picture


class People:
    def __init__(self, names, lib):
        self.lib, self.arm, self.obs, self.base = lib, {}, {}, {}
        names = sorted(set(names))
        if not names:
            return
        with bpy.data.libraries.load(PP.LIB) as (a, b):
            b.collections = list(names)
        for i, n in enumerate(names):
            col = bpy.data.collections[n]
            PP.rebuild(col)
            bpy.context.scene.collection.children.link(col)
            bpy.context.view_layer.update()
            arm = next(o for o in col.objects if o.type == "ARMATURE")
            hair = PP.hair(col, arm, next(o for o in col.objects if o.name.startswith("M_")), i)
            self.arm[n], self.obs[n] = arm, [o for o in col.objects if o.type == "MESH"] + ([hair] if hair else [])
            S = arm.matrix_world.to_scale()
            self.base[n] = Quaternion(lib[n + "|base"])
            arm.parent, arm.scale = None, S

    def show(self, n, it=None):
        """Not used: far under the ground, not hidden (hiding rebuilds the whole scene for every picture)."""
        k = f"{n}|{it['pose']}" if it else next(q[:-4] for q in self.lib.files if q.startswith(n + "|") and q.endswith("|loc"))
        poses.set_pose(self.arm[n], self.base[n], self.lib[k + "|loc"], float(self.lib[k + "|yaw"]), list(zip(self.lib[n + "|bones"].tolist(), self.lib[k + "|q"].tolist())),
                       it["at"] if it else (0, 0, UNDER), it["turn"] if it else 0.0)


def lidar(p, dg, n=20000):
    """Only to check fuse.scan_from_depth (LIDAR=1; takes 55 s per picture on the rented machine). What a scan of 0.1 s of the Mid-360 (20,000 points over 360 x 59 deg) meets in the camera's field: true points and the object they lie on."""
    r = np.random.default_rng([int(p["id"][2:]), 360])
    B = C.rot(p["yaw"], p["pitch"])
    o = np.array([p["x"], p["y"], p["ground"] + C.R_WHEEL]) + B @ C.LIDAR
    m = int(n * 50 / 360)
    az, el = np.radians(r.uniform(-25, 25, m)), np.radians(r.uniform(-52, 7, m))
    D = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1) @ B.T
    P, N, s = [], [], bpy.context.scene
    for d in D:
        h = s.ray_cast(dg, Vector(o), Vector(d), distance=20.0)
        if h[0]:
            P.append(h[1][:]), N.append(h[4].pass_index)
    return np.array(P, np.float32).reshape(-1, 3), np.array(N, np.int16)


def main(scene, plan, lib, things, out, samples="24", stop="1000"):
    t0 = time.time()
    os.makedirs(out, exist_ok=True)
    plan = json.load(open(plan))
    n = {s: sum(p["split"] == s for p in plan) for s in ("tune", "test", "mount")}
    at = dict.fromkeys(n, 0)
    for p in plan:                                           # the three sets in step, so that a stop leaves the same share of each
        p["turn"] = (at[p["split"]] + .5) / n[p["split"]]
        at[p["split"]] += 1
    todo = [p for p in sorted(plan, key=lambda p: p["turn"]) if not os.path.exists(os.path.join(out, p["id"] + ".done"))]
    load(scene)
    S = bpy.context.scene
    kind, name = bench.device()
    S.cycles.device = "GPU" if kind else "CPU"
    S.cycles.denoising_use_gpu = bool(kind)
    if not kind:
        S.render.threads_mode, S.render.threads = "FIXED", 1
    print("device", kind, name, f"scene open after {time.time() - t0:.0f} s", flush=True)
    lib = np.load(lib)
    Pp = People([i["obj"] for p in plan for i in p["items"] if i["cls"] == "person"], lib)
    for n in poses.THINGS:
        poses.load_thing(n, things)
    if "studio" in bpy.data.collections:
        bpy.data.collections["studio"].hide_render = True
    home, index = {}, {}
    k = 0
    for o in sorted(bpy.data.objects, key=lambda o: o.name):
        o.pass_index = 0
        if o.type == "MESH" and o.name.split(".")[0].startswith(KNOWN):
            k += 1
            o.pass_index = k
            index[k] = o.name
    for n, L_ in Pp.obs.items():
        k += 1
        index[k] = n
        for o in L_:
            o.pass_index = k
        Pp.show(n)
    json.dump(index, open(os.path.join(out, "index.json"), "w"))
    for n in {i["obj"] for p in plan for i in p["items"] if i["cls"] != "person"} | {"x_" + n for n in poses.THINGS}:
        home[n] = bpy.data.objects[n].matrix_world.copy()
    for n in ("x_" + n for n in poses.THINGS):
        bpy.data.objects[n].hide_render = bpy.data.objects[n].hide_viewport = False
    c = bpy.data.cameras.new("robot")
    c.clip_start, c.clip_end = 0.02, 600
    cam = bpy.data.objects.new("robot", c)
    S.collection.objects.link(cam)
    S.camera = cam
    S.render.resolution_percentage = int(os.environ.get("PERCENT", 100))
    S.render.use_motion_blur = False
    S.cycles.samples, S.render.use_persistent_data = int(samples), True
    S.cycles.adaptive_min_samples = 0
    for v in S.view_layers:
        v.use_pass_z = v.use_pass_object_index = True
    S.render.image_settings.media_type = "MULTI_LAYER_IMAGE"
    S.render.image_settings.file_format, S.render.image_settings.color_depth, S.render.image_settings.exr_codec = "OPEN_EXR_MULTILAYER", "16", "ZIP"
    suns = [o for o in bpy.data.objects if o.type == "LIGHT" and o.data.type == "SUN"]
    power = {o.name: o.data.energy for o in suns}
    away = {"x_" + n: Matrix.Translation((0, 0, UNDER)) @ home["x_" + n] for n in poses.THINGS}
    for n, M in away.items():
        bpy.data.objects[n].matrix_world = M
    up = Matrix(((1, 0, 0), (0, -1, 0), (0, 0, -1)))          # Blender's camera looks along -z with y up
    mem = bench.Memory()
    mem.start()
    print(f"{len(todo)} pictures to do, {len(index)} numbered objects, suns {[o.name for o in suns]}, ready after {time.time() - t0:.0f} s", flush=True)
    shown, T = set(), []
    for p in todo:
        if time.time() - t0 > float(stop):
            break
        t = time.time()
        for n in shown:                                       # everything of the last picture back to its place
            if n in Pp.arm:
                Pp.show(n)
            else:
                bpy.data.objects[n].matrix_world = away[n] if n in away else home[n]
        shown = set()
        mats = {}
        for it in p["items"]:
            n = it["obj"]
            shown.add(n)
            if n in Pp.arm:
                Pp.show(n, it)
                continue
            M = Matrix.Translation(it["at"]) @ Matrix.Rotation(it["turn"], 4, "Z") @ Matrix.Translation([-a for a in it["centre"]])
            o = bpy.data.objects[n]
            o.matrix_world = M @ home[n]
            mats[n] = np.array(M)
        for o in suns:
            o.data.energy = power[o.name] if p["sun"] else 0.0
        _, _, w, h, f = C.mount(p["mount"])
        S.render.resolution_x, S.render.resolution_y = w, h
        S.render.use_border = S.render.use_crop_to_border = h > w                      # of an upright picture only the upper square goes through the network
        S.render.border_min_x, S.render.border_max_x, S.render.border_min_y, S.render.border_max_y = 0, 1, max(0.0, 1 - w / h), 1
        c.sensor_fit, c.sensor_height, c.lens = "VERTICAL", 24.0, 24.0 * f / h
        R, q = C.pose(p["x"], p["y"], p["ground"], p["yaw"], p["pitch"], p["mount"])
        cam.matrix_world = Matrix.Translation(q) @ (Matrix(R.tolist()) @ up).to_4x4()
        bpy.context.view_layer.update()
        a = time.time()
        P, N = lidar(p, bpy.context.evaluated_depsgraph_get()) if os.environ.get("LIDAR") else (np.zeros((0, 3), np.float32), np.zeros(0, np.int16))
        b = time.time()
        S.render.filepath = os.path.join(os.path.abspath(out), p["id"] + ".exr")
        bpy.ops.render.render(write_still=True)
        np.savez_compressed(os.path.join(out, p["id"] + ".npz"), lidar=P, lidar_obj=N, **{"M_" + n: m for n, m in mats.items()})
        open(os.path.join(out, p["id"] + ".done"), "w").close()
        T.append(time.time() - t)
        print(f"{p['id']} {T[-1]:.1f} s (scene {a - t:.1f}, lidar {b - a:.1f}, picture {time.time() - b:.1f}), {len(P)} points, graphics memory {mem.peak} MB", flush=True)
    mem.on = False
    print(f"done {len(T)} pictures in {time.time() - t0:.0f} s, middle {np.median(T) if T else 0:.1f} s per picture", flush=True)


if __name__ == "__main__":
    main(*sys.argv[1:])
