"""Scene J8 = scene J7 with the last cures (world.md, "J8"), nothing else touched: every object not named here is the one of J7, to the last bit.

    python tools/mend_j7.py campus_j7.blend campus_j8.blend [part,part,...]          parts: slabs walls cloth desk bush books front mend (all)

A full build (build_scene.py) uses the same functions in the same places; only grains and leaves in the corners of the old walls fall differently there."""
import os
import sys
import time

import bpy
import numpy as np

sys.path.insert(0, os.environ.get("WORLD") or os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import bl  # noqa: E402
import layout as L  # noqa: E402
from bl import MB  # noqa: E402

PARTS = ("slabs", "walls", "cloth", "desk", "bush", "books", "front", "mend")
WALLS = ("terrace_wall1", "terrace_wall2", "terrace_wall3", "rampwall3", "rampwall5", "south_wall", "stair_cheek0", "stair_cheek1")


def again(build, names):
    """Build these objects once more and give their meshes to the objects of the scene, which keep place and name."""
    q = bpy.data.collections.new("again")
    bpy.context.scene.collection.children.link(q)
    old = {n: bpy.data.objects[n] for n in names}
    for n, o in old.items():
        o.name = "old_" + n
    build(q)
    for o in list(q.objects):
        if o.name in old:
            old[o.name].data = o.data
        bpy.data.objects.remove(o)
    for n, o in old.items():
        o.name = n
    bpy.data.collections.remove(q)


def cloth(q):
    import drape
    import stalls
    for n, side, m, seed in (("stall1", -1, "cloth_green", 610), ("stall2", 1, "cloth_check", 710), ("stall3", -1, "cloth_grey", 810)):
        S, b = stalls.Stall(n, side), MB(seed + 1)
        zt = S.top - 0.0015
        V, _, _ = drape.soft(b, "table" + n[-1], m, 0.0007, 1, (0, 0, zt), form=stalls.folds(S.W, seed + 5))
        lo, hi = V.min(0), V.max(0)
        assert lo[0] > 0.031 and hi[0] < S.W - 0.031 and lo[1] > 0.001 and hi[1] < S.D - 0.030 and hi[2] < zt + 1e-4, (n, lo, hi)
        S.add(b, f"{n}_cloth", q)


def picture(name, path):
    """Another picture under the same name, packed."""
    for im in bpy.data.images:
        if name in im.name or name in im.filepath:
            d = open(path, "rb").read()
            im.pack(data=d, data_len=len(d))
            print("  picture", im.name, len(d))


def main(src, out, parts=",".join(PARTS)):
    parts, t = parts.split(","), time.time()
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(src), use_scripts=False, load_ui=False)
    import green
    import ground
    import lobby
    import mend
    if "slabs" in parts:
        again(ground.paving, ("pavement_slabs", "square_slabs"))
    if "walls" in parts:
        again(ground.walls, WALLS)
    if "cloth" in parts:
        again(cloth, [f"stall{i}_cloth" for i in (1, 2, 3)])
    if "desk" in parts:
        again(lambda q: lobby.jacket(q, np.array([L.LOBBY["x1"] - 0.043, -0.42, L.Z2 + 1.72])), ("hung_jacket",))
        o, b = bpy.data.objects["desk_phone"], MB(462)
        lobby.phone(b)
        me = b.mesh("unit_phone8")
        o.location[2] += float(bl.arrays(o.data)[0][:, 2].min() - bl.arrays(me)[0][:, 2].min())
        o.data = me
    if "bush" in parts:
        B = [o for o in bpy.data.objects if o.name.startswith("undergrowth")]
        for me in {o.data for o in B}:
            green._dense(me)
        for m in {m for o in B for m in o.data.materials}:
            green._through(m)
        for o in B:
            green._twin(o, o.users_collection[0])
    if "books" in parts:
        picture("books.png", os.path.join(bl.ASSETS, "derived", "books.png"))
    if "front" in parts:
        picture("fac_n1", os.path.join(bl.HERE, "fronts", "fac_n1.jpg"))
    if "mend" in parts:
        mend.build(bpy.data.collections["campus"])
    loose = [i.filepath for i in bpy.data.images if i.source == "FILE" and i.users and not i.packed_file]
    double = [m.name for m in bpy.data.materials if m.name[-4:-3] == "." and m.users]
    print(f"mended in {time.time() - t:.0f} s; pictures not in the file: {loose or 'none'}; materials twice: {double or 'none'}")
    bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(out), copy=True, compress=False)
    print(os.path.getsize(out) >> 20, "MB", flush=True)
    os._exit(1 if loose else 0)


main(*sys.argv[1:])
