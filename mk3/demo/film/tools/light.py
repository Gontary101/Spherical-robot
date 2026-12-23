"""A scene file without its pictures and what only colours a surface: a fifth of the bytes, every shape, place and name as before. For checks on another machine (tools/verify_far.sh), never for a picture:
    $BPY tools/light.py -- <scene.blend> <light.blend>
Writes <light.blend>.of, the checksum of the whole scene, only when both have the same signature (blender_film.world_sign: names, places, shapes); with LIGHT=1 the light one then counts as that scene."""
import os
import sys

import bpy

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import blender_film as BF  # noqa: E402
import filmspec as FS  # noqa: E402


def sign(p):
    bpy.ops.wm.open_mainfile(filepath=p, load_ui=False, use_scripts=False); bpy.context.view_layer.update(); return BF.world_sign(bpy.context.scene)


a, b = sys.argv[sys.argv.index("--") + 1:]; whole = sign(a); bpy.data.batch_remove(list(bpy.data.images))
for m in bpy.data.meshes:
    while m.uv_layers: m.uv_layers.remove(m.uv_layers[0])
bpy.ops.wm.save_as_mainfile(filepath=b, compress=True, copy=True); light = sign(b)
if light != whole: sys.exit(f"{b}: another world ({light}) than {a} ({whole})")
open(b + ".of", "w").write(FS.sha(a)); print(f"{os.path.getsize(a) / 1e6:.0f} MB, light {os.path.getsize(b) / 1e6:.0f} MB, both {whole}")
