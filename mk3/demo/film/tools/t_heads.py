import sys,bpy,time; H='/home/user/Spherical-robot/mk3/demo/film'; sys.path[:0]=[H,H+'/..',H+'/../world']
import people as PP, blender_film as BF, math
from mathutils import Vector
bpy.ops.wm.open_mainfile(filepath=PP.LIB,use_scripts=False); S=bpy.context.scene; ids=sys.argv[1].split(','); x=0
for c in list(bpy.data.collections):
    if c.name[2:] not in ids:
        for o in c.objects: o.hide_render=True
for i,n in enumerate(ids):
    c=bpy.data.collections['P_'+n]; arm=next(o for o in c.objects if o.type=='ARMATURE'); ob=next(o for o in c.objects if o.name.startswith('M_')); PP.rebuild(c); bpy.context.view_layer.update(); t=time.time(); h=PP.hair(c,arm,ob,i) if len(sys.argv)<4 or sys.argv[3]!='no' else None; print('HAIR',n,h and len(h.data.curves),round(time.time()-t,1),'s')
    arm.rotation_mode='XYZ'; arm.location.x+=.34*i; arm.rotation_euler.z+=.5
q=dict(BF.Q['draft'],w=1100,h=420,spp=48); BF.setup(q,2); S.render.use_motion_blur=False
l=bpy.data.lights.new('s','SUN'); l.energy=5; l.angle=.01; o=bpy.data.objects.new('s',l); o.rotation_euler=(1.0,0,-.9); S.collection.objects.link(o)
w=bpy.data.worlds.new('w'); S.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(.5,.62,.8,1); w.node_tree.nodes['Background'].inputs[1].default_value=.7
c=S.camera; z=1.64; X=.34*(len(ids)-1)/2; c.location=(X,-4.2,z+.05); c.rotation_euler=(math.pi/2,0,0); c.data.lens=36*4.2/(.34*len(ids)+.1); c.data.dof.use_dof=False
t=time.time(); BF.render(sys.argv[2]); print('DONE',round(time.time()-t),'s')
