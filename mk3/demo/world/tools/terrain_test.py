"""The ground of the quarter alone:  <bpy python> tools/terrain_test.py out/terrain.blend   (then shots.py with that file); prep.py park first"""
import os
import sys

import bpy

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import build_scene as B  # noqa: E402
import sky  # noqa: E402
import terrain  # noqa: E402

bpy.ops.wm.read_factory_settings(use_empty=True)
c = bpy.data.collections.new("campus")
bpy.context.scene.collection.children.link(c)
B.settings()
sky.build(c)
terrain.build(c)
bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(sys.argv[1]))
