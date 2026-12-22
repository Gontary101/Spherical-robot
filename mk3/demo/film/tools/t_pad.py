import sys, os
H='/home/user/Spherical-robot/mk3/demo/film'; sys.path[:0]=[H,H+'/..',H+'/../world']
import blender_film as BF, filmspec as FS, touch, numpy as np, bpy, time
from mathutils import Vector
F=FS.film(); s=FS.shot(F,'t_kerb'); BF.DIET=False
S,act=BF.load_shot(F,s,BF.Q['draft'],2); R=act.rubber; out={}
print('tris',sum(len(o.data.polygons) for o in R.wheel),len(R.wheel),'free',R.free.round(4),flush=True)
for k in map(int,sys.argv[1:]):
    t=time.time(); act.goto(S,k); dt=time.time()-t; dg=bpy.context.evaluated_depsgraph_get(); print(k,'deepest %.1f mm, crown %.1f, shoulder skin %.1f, laid %.1f mm, %.1f s'%(R.deepest*1e3,R.crown*1e3,R.skin*1e3,R.laid*1e3,dt),flush=True)
    for o,rest in R.P.items():
        M=np.array(o.evaluated_get(dg).matrix_world); v=np.empty(3*len(o.data.vertices),np.float32); o.data.vertices.foreach_get('co',v); v=v.reshape(-1,3)
        a=rest@M[:3,:3].T+M[:3,3]; b=v@M[:3,:3].T+M[:3,3]; d=np.linalg.norm(b-a,axis=1)
        if d.max()>1e-4: i=d.argmax(); print('   ',o.name,'moved %.1f mm, at %s -> %s, n>1mm %d'%(d.max()*1e3,a[i].round(4),b[i].round(4),(d>1e-3).sum()))
        if o in R.wheel and d.max()>1e-4: 
            tri=np.empty(len(o.data.polygons)*3,np.int32); o.data.polygons.foreach_get('vertices',tri); out[f'{k}|{o.name}|a']=a; out[f'{k}|{o.name}|b']=b; out[f'{k}|{o.name}|t']=tri.reshape(-1,3); out[f'{k}|{o.name}|c']=np.array(act.bodies[R.wheel[o]].matrix_world)
for i,e in enumerate(R.env): out[f'env|{e.name}|{i}|v']=e.v; out[f'env|{e.name}|{i}|t']=e.tri
np.savez('/tmp/claude-0/s/525340786753/scratchpad/film/test/pad.npz',**out); print('SAVED')
