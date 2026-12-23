"""Cameras tried out on this machine: a ball for the robot, posts for people, a red box where the mission's car stands; no textures. 20 s a picture after a minute of loading.
    CAMPUS=<town, or its light copy> $BPY tools/look.py -- <folder> '<shot>;<camera as json, or - for the one in film.json>;<frame,frame>' ...      -> <folder>/<n>_<shot>_<frame>.png
    <shot> may be a recording: rec:<name>:<seconds from>:<seconds long>"""
import json, os, sys
import bpy, numpy as np
from mathutils import Matrix
H = os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."); sys.path[:0] = [H, os.path.join(H, ".."), os.path.join(H, "..", "world")]
import blender_film as BF, filmspec as FS
out, *A = sys.argv[sys.argv.index("--") + 1:]; os.makedirs(out, exist_ok=True); bpy.ops.wm.open_mainfile(filepath=os.path.abspath(FS.WORLD), use_scripts=False, load_ui=False); BF.choose_scene("campus"); S = bpy.context.scene; F = FS.film()
S.render.engine = "CYCLES"; S.cycles.device = "CPU"; S.cycles.samples = 12; S.cycles.use_denoising = True; S.cycles.max_bounces = 4; S.render.resolution_x, S.render.resolution_y, S.render.resolution_percentage = 640, 360, 100; S.render.threads_mode = "FIXED"; S.render.threads = 2
S.render.use_persistent_data = True; S.render.image_settings.file_format = "PNG"; S.render.use_compositing = False; S.render.film_transparent = False; cam = bpy.data.objects.new("look", bpy.data.cameras.new("look")); S.collection.objects.link(cam); S.camera = cam
S.view_settings.exposure = float(os.environ.get("EXPOSURE", 0))
def mat(n, c): m = bpy.data.materials.new(n); m.use_nodes = True; m.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (*c, 1); return m
def add(op, m, **k): getattr(bpy.ops.mesh, op)(**k); o = bpy.context.object; o.data.materials.append(m); return o
black, blue, red = mat("k", (.02, .02, .02)), mat("p", (.05, .1, .5)), mat("c", (.8, .02, .02)); ball = add("primitive_uv_sphere_add", black, radius=.32); men = [add("primitive_cylinder_add", blue, radius=.22, depth=1.75) for _ in range(8)]; car = add("primitive_cube_add", red, size=1); car.scale = (1.86, 4.4, 1.4)
for n, a in enumerate(A):
    i, c, ks = a.split(";")
    if i.startswith("rec:"): _, r_, t0, d = i.split(":"); s = dict(id=r_, rec=r_, speed=1.0, dur=float(d), scene="campus", n=int(float(d) * 24), overlays=[], start=0); s["from"] = float(t0)
    else: s = dict(FS.shot(F, i))
    if c != "-": s["camera"] = FS.numbers(json.loads(c))
    r = FS.shot_rec(s)
    for k in map(int, ks.split(",")):
        t = float(FS.rec_time(F, s, k)); j = min(int(round(t * r["hz"])), len(r["people"]) - 1); C = FS.camera(F, s, k); ball.location = FS.pose(r["B"]["base"], r["hz"], t)[0]
        for m, p in zip(men, [*r["people"][j], *[(0, 0, -50)] * 8]): m.location = (p[0], p[1], p[2] + .875)
        q = r.get("offstage", {}).get("car"); car.location = (*q[j][:2], .7) if q is not None and q[j][4] else (0, 0, -50)
        cam.matrix_world = Matrix([[*C["R"][0], C["pos"][0]], [*C["R"][1], C["pos"][1]], [*C["R"][2], C["pos"][2]], [0, 0, 0, 1]]); cam.data.lens = C["lens"]; cam.data.dof.use_dof = False; S.render.filepath = os.path.join(out, f"{n}_{s['id']}_{k}.png"); bpy.ops.render.render(write_still=True)
        near = min((float(np.linalg.norm(np.array(p[:2]) - np.array(ball.location)[:2])) for p in r["people"][j]), default=9); print("LOOK", n, s["id"], k, "robot", np.round(ball.location, 2), "nearest person", round(near, 2), "to camera", round(float(np.linalg.norm(np.array(ball.location) - C["pos"])), 2), flush=True)
