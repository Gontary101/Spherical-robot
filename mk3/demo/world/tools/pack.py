"""Puts every picture a scene uses into the .blend, so that it renders on a machine without the scans.   python tools/pack.py in.blend out.blend"""
import os
import sys

import bpy

a, b = (os.path.abspath(q) for q in sys.argv[1:3])
bpy.ops.wm.open_mainfile(filepath=a, use_scripts=False, load_ui=False)
lost = [i.filepath for i in bpy.data.images if i.source == "FILE" and i.users and not i.packed_file and not os.path.exists(bpy.path.abspath(i.filepath))]
for i in bpy.data.images:
    if i.source == "FILE" and i.users and not i.packed_file and os.path.exists(bpy.path.abspath(i.filepath)):
        i.pack()
bpy.ops.wm.save_as_mainfile(filepath=b, copy=True, compress=False)
n = [i for i in bpy.data.images if i.packed_file]
print(f"packed {len(n)} pictures, {sum(i.packed_file.size for i in n) / 1e6:.0f} MB, missing: {lost or 'none'}, {os.path.getsize(b) / 1e6:.0f} MB")
sys.stdout.flush()
os._exit(1 if lost else 0)
