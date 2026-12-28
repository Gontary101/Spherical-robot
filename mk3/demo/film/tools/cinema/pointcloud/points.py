"""Blender 5.0.1. Allocate native PointCloud storage for the sense overlay only."""
import hashlib
import bpy
import numpy as np

LOG = []
BF_SHA = 'f588320d49abdcbb03501842f64a605a55918024d6b0ceaf2b45ba6ca42d9390'


def need(ok, what):
    if not ok:
        raise RuntimeError('sense PointCloud: ' + what)


def allocate(n):
    """Use a private throwaway scene. No modifiers, faces, camera, or animation."""
    data = bpy.data
    scene = data.scenes.new('_sense_alloc')
    layer = scene.view_layers[0]
    mesh = data.meshes.new('points')
    mesh.vertices.add(n)
    obj = data.objects.new('_sense_alloc', mesh)
    scene.collection.objects.link(obj)
    with bpy.context.temp_override(scene=scene, view_layer=layer, object=obj, active_object=obj,
                                   selected_objects=[obj], selected_editable_objects=[obj]):
        layer.update()
        layer.objects.active = obj
        obj.select_set(True, view_layer=layer)
        need(bpy.ops.object.convert(target='POINTCLOUD') == {'FINISHED'}, 'conversion')
    need(obj.type == 'POINTCLOUD' and mesh.users == 0, 'converted object')
    pc = obj.data
    data.objects.remove(obj, do_unlink=True)
    data.meshes.remove(mesh)
    data.scenes.remove(scene)
    need(pc.id_type == 'POINTCLOUD' and len(pc.points) == n and not pc.materials, 'allocation')
    if '.select_vert' in pc.attributes:
        pc.attributes.remove(pc.attributes['.select_vert'])
    need(set(pc.attributes.keys()) == {'position'}, 'unexpected attribute')
    return pc


def _points(self, P):
    need(self.s['id'] == 'sense', 'scope')
    P = np.ascontiguousarray(P, dtype=np.float32)
    need(P.ndim == 2 and P.shape[1] == 3 and len(P) > 0 and np.isfinite(P).all(), 'positions')
    pc = allocate(len(P))
    pc.attributes['position'].data.foreach_set('vector', P.ravel())
    radius = np.full(len(P), .0055, np.float32)
    pc.attributes.new('radius', 'FLOAT', 'POINT').data.foreach_set('value', radius)
    pc.materials.append(self.mat['points'])
    xyz, r = np.empty_like(P), np.empty_like(radius)
    pc.attributes['position'].data.foreach_get('vector', xyz.ravel())
    pc.attributes['radius'].data.foreach_get('value', r)
    need(xyz.tobytes() == P.tobytes() and r.tobytes() == radius.tobytes(), 'readback')
    obj = bpy.data.objects.new('points', pc)
    self.col.objects.link(obj)
    need(obj.type == 'POINTCLOUD' and obj.active_material == self.mat['points'], 'material')
    LOG.append(dict(n=len(P), sha256=hashlib.sha256(xyz.tobytes()).hexdigest(),
                    radius_sha256=hashlib.sha256(r.tobytes()).hexdigest()))
    return obj


def install(BF, shot):
    need(shot == 'sense' and bpy.app.version == (5, 0, 1) and BF.bpy is bpy, 'scope/version')
    with open(BF.__file__, 'rb') as src:
        need(hashlib.sha256(src.read()).hexdigest() == BF_SHA, 'unexpected source')
    need(BF.Overlays._points.__module__ == BF.__name__, 'another adapter')
    BF.Overlays._points = _points
