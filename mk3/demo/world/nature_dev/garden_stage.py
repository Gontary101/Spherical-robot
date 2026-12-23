"""garden_stage.py out.blend: the park alone (ground, fence, stand-ins for library, garden walls and houses, sky), for pictures of garden.py"""
import os, sys, time
os.environ['GARDEN'] = '1'
W = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, W)
import bpy, build_scene as BS, bl, sky, ground, litter, terrain, garden, wind
bpy.ops.wm.read_factory_settings(use_empty=True); C = BS.collection('campus'); BS.settings(); sky.build(C); bl.plain('stand_in', (.42, .36, .29), .9, noise=.08, scale=3)
b = bl.MB(5)
for q in ((30, 30.24, 2.75, 24, 0, 2.6), (30, 30.24, 27.2, 30, 0, 2.6), (30, 30.24, -12, -4, 0, 2.6), (8.6, 30, 27.2, 47, 0, 10.2), (20, 29.9, -12, 23.9, 0, 12)): b.abox(*q, 'stand_in')
b.obj('stand_in', C); terrain.park(C); terrain.fence(C); t = time.time(); garden.build(C); print('garden %.0f s' % (time.time() - t), 'unique polygons', sum(len(m.polygons) for m in bpy.data.meshes))
bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(sys.argv[1]), compress=False)
