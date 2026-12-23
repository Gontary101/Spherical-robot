"""Where the sun reaches along the kerb: $BPY tools/sun.py <campus.blend> x0:x1:step y0:y1:step z   ('.' sun, 'o' dappled by a tree, '#' shadow; also names what casts it)"""
import collections, sys
import bpy, numpy as np
from mathutils import Vector
bpy.ops.wm.open_mainfile(filepath=sys.argv[1], use_scripts=False); S = bpy.context.scene; hidden = 0


def show(lc):                                                     # ray casts see only what the viewport shows, the render sees more
    lc.exclude = False; lc.hide_viewport = False; lc.collection.hide_viewport = False
    for c in lc.children: show(c)
if "all" in sys.argv: show(bpy.context.view_layer.layer_collection)
for o in S.objects:
    if not o.hide_render and (o.hide_viewport or o.hide_get()): hidden += 1; o.hide_viewport = False; o.hide_set(False)
print("shown for this test:", hidden)
su = next(o for o in S.objects if o.type == "LIGHT" and o.data.type == "SUN"); d = (su.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized(); bpy.context.view_layer.update(); dg = bpy.context.evaluated_depsgraph_get(); by = collections.Counter()
X, Y = [np.arange(*map(float, a.split(":"))) for a in sys.argv[2:4]]; z = float(sys.argv[4]); print("sun towards", [round(v, 3) for v in d]); print("   x  ", " ".join("%4.1f" % x for x in X))
for y in Y[::-1]:
    L = []
    for x in X:
        p = Vector((x, y, z)); n = "."
        r = S.ray_cast(dg, p + d * .02, d, distance=400)
        if r[0]: n = "o" if any(w in r[4].name.lower() for w in ("tree", "leaf", "branch", "canopy")) else "#"; by[r[4].name] += n == "#"
        L.append(n)
    print("%6.1f" % y, "   " + "    ".join(L))
print("shadow from", by.most_common(8))
