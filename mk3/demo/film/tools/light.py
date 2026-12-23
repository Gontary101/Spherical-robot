"""A scene file without its pictures and what only colours a surface: a fifth of the bytes, every shape, place and name as before (the same signature, blender_film.world_sign). For checks on another machine:
    $BPY tools/light.py -- <scene.blend> <light.blend>"""
import os
import sys

import bpy

a, b = sys.argv[sys.argv.index("--") + 1:]; bpy.ops.wm.open_mainfile(filepath=a, load_ui=False, use_scripts=False); bpy.data.batch_remove(list(bpy.data.images))
for m in bpy.data.meshes:
    while m.uv_layers: m.uv_layers.remove(m.uv_layers[0])
bpy.ops.wm.save_as_mainfile(filepath=b, compress=True, copy=True); print(f"{os.path.getsize(a) / 1e6:.0f} MB, light {os.path.getsize(b) / 1e6:.0f} MB")
