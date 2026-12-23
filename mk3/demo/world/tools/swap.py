"""One object of a finished scene from a build of its part alone, when only that object's code changed (a full build gives the same: compare with export_visible.py).

    python build_scene.py --only lobby --out out/part.blend;  python tools/swap.py out/campus.blend out/part.blend bookshelf
"""
import os
import sys

import bpy

scene, part, *names = sys.argv[1:]
scene, part = os.path.abspath(scene), os.path.abspath(part)
bpy.ops.wm.open_mainfile(filepath=scene, use_scripts=False, load_ui=False)
for n in names:
    old = bpy.data.objects[n]
    with bpy.data.libraries.load(part, link=False) as (_, got):
        got.objects = [n]
    new = got.objects[0]
    kind = lambda o: sorted((a.name, a.domain, a.data_type) for a in o.data.attributes)                                      # noqa: E731
    pose = lambda o: [round(float(x), 7) for q in (o.location, o.rotation_euler, o.rotation_quaternion, o.scale) for x in q]             # noqa: E731
    assert kind(old) == kind(new) and pose(old) == pose(new), f"{n}: not the same kind of object, build the whole scene"
    mine = {m.name.split(".")[0]: m for m in old.data.materials}
    for i, m in enumerate(new.data.materials):                # the scene's own materials
        new.data.materials[i] = mine[m.name.split(".")[0]]
    was, name = old.data, old.data.name
    k = len(was.polygons)
    old.data = new.data
    bpy.data.objects.remove(new)
    bpy.data.meshes.remove(was)
    old.data.name = name
    print(f"{n}: {k} faces replaced by {len(old.data.polygons)}, materials {[m.name for m in old.data.materials]}")
for _ in range(3):
    for kind_ in (bpy.data.materials, bpy.data.node_groups, bpy.data.images):
        for q in [q for q in kind_ if q.users == 0]:
            kind_.remove(q)
bpy.ops.wm.save_as_mainfile(filepath=scene + ".tmp.blend", compress=False)
os.replace(scene + ".tmp.blend", scene)
sys.stdout.flush()
