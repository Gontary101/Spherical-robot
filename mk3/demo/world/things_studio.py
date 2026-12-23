"""Studio for single things under the sky of the film (no town): python things_studio.py out W H spp 'item;item' cams [mat=pave k=v]   items: unit kind, or py:expr(b) adding to an MB; each 'name@x,y,yaw'. cams: name;x,y,z;tx,ty,tz;lens|..."""
import bpy,sys,time,os,math,mathutils,numpy as np
W=os.path.dirname(os.path.abspath(__file__)); T=os.path.join(W,'out',''); os.makedirs(T,exist_ok=True); sys.path.insert(0,W)
isk=lambda a: '=' in a.split(';')[0] and not a.startswith('py:')
pos=[a for a in sys.argv[1:] if not isk(a)]; kw=dict(a.split('=',1) for a in sys.argv[1:] if isk(a))
out,w,h,spp,items,cams=pos[:6]
bpy.ops.wm.read_factory_settings(use_empty=True)
import build_scene as BS,bl,layout as L,ground,town,units,props,street_things as ST,lobby,sky
s=bpy.context.scene; BS.settings(); c=bpy.data.collections.new('campus'); s.collection.children.link(c); sky.build(c)
z=float(kw.get('z',L.Z1))
b=bl.MB(1); b.sheet(np.stack([*np.meshgrid(np.linspace(-3,3,3),np.linspace(-3,3,3),indexing='ij'),np.full((3,3),z)],-1),kw.get('mat','concrete_cast')); b.obj('floor',c)
for it in items.split(';'):
    nm,_,p=it.partition('@'); x,y,yaw=[float(v) for v in (p or '0,0,0').split(',')]
    if nm.startswith('py:'):
        b=bl.MB(3); eval(nm[3:],dict(b=b,props=props,np=np,L=L)); o=b.obj(nm[3:9],c)
    else:
        me=units.build_all([nm])[nm]; o=bpy.data.objects.new(nm,me); c.objects.link(o); print(nm,len(me.polygons),[round(v,4) for v in np.r_[bl.arrays(me)[0].min(0),bl.arrays(me)[0].max(0)]])
    o.location=(x,y,z); o.rotation_mode='QUATERNION'; yaw=math.radians(yaw); o.rotation_quaternion=(math.cos(yaw/2),0,0,math.sin(yaw/2))
if 'run' in kw: exec(open(kw['run']).read())
s.render.resolution_x,s.render.resolution_y=int(w),int(h); s.cycles.samples=int(spp); s.render.threads_mode='FIXED'; s.render.threads=int(kw.get('th',2)); s.view_settings.exposure+=float(kw.get('ev',0))
for q in cams.split('|'):
    name,loc,at,f=q.split(';')[:4]; loc=[float(v) for v in loc.split(',')]; at=[float(v) for v in at.split(',')]; loc[2]+=z; at[2]+=z
    s.camera=BS.cam(name,loc,at,float(f)); s.render.filepath=f'{T}{out}_{name}.png'; t=time.time(); u=time.process_time(); bpy.ops.render.render(write_still=True); print(name,round(time.time()-t,1),'s wall',round(time.process_time()-u,1),'cpu s',flush=True)
import resource; print('peak MB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss//1024)
