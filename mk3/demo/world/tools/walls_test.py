"""The finished scene with town.walls() instead of ground.walls():  <bpy python> tools/walls_test.py in.blend out.blend"""
import os
import sys

import bpy

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import lobby  # noqa: E402, F401  (materials)
import props  # noqa: E402, F401
import town  # noqa: E402

bpy.ops.wm.open_mainfile(filepath=os.path.abspath(sys.argv[1]), use_scripts=False)
c = bpy.data.collections["campus"]
m = {o.name for o in c.all_objects}
town.walls(c)
for o in [o for o in c.all_objects if o.name not in m]:
    k = o.name.split(".")[0]
    print("wall", o.name, "in place of", k if k in m else "nothing")
    if k in m:
        bpy.data.objects.remove(bpy.data.objects[k])
        o.name = k
bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(sys.argv[2]))
