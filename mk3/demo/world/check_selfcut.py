"""python check_selfcut.py x.blend: printed and thin sheets that cut, or nearly touch, another part of the SAME object (check_overlap only compares objects)."""
import bpy,os,sys,re,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import bl
from mathutils.bvhtree import BVHTree
bpy.ops.wm.open_mainfile(filepath=sys.argv[-1],use_scripts=False,load_ui=False)
seen=set(); bad=0
for o in bpy.data.collections['campus'].all_objects:
    if o.type!='MESH' or o.data.name in seen: continue
    seen.add(o.data.name); mats=[m.name if m else '' for m in o.data.materials]
    P=[i for i,m in enumerate(mats) if re.match(r'print|tape|chalk|note|newsprint',m)]
    if not P: continue
    o.data.calc_loop_triangles(); T=o.data.loop_triangles; k=len(T); t=np.empty(k*3,np.int32); T.foreach_get('vertices',t); t=t.reshape(-1,3); mi=np.empty(k,np.int32); T.foreach_get('material_index',mi)
    v=bl.arrays(o.data)[0].astype(float)
    for i in P:
        pins=[k for k,m in enumerate(mats) if o.name=='lobby_fittings' and m in ('brass','enamel_white','sign_red')]        # they go through the notices on the board
        a,b=t[mi==i],t[(mi!=i)&~np.isin(mi,pins)]
        if not len(a) or not len(b): continue
        A,B=(BVHTree.FromPolygons(v.tolist(),x.tolist(),all_triangles=True) for x in (a,b))
        n=A.overlap(B); c=v[a].mean(1); near=[B.find_nearest(q)[3] for q in c.tolist()]
        # neighbours of the same kind lying in one plane
        s=A.overlap(A); f=np.cross(v[a[:,1]]-v[a[:,0]],v[a[:,2]]-v[a[:,0]]); f/=np.linalg.norm(f,axis=1)[:,None]+1e-12
        s=[(x,y) for x,y in s if x<y and not set(np.round(v[a[x]],5).tolist().__str__().split('], ['))&set(np.round(v[a[y]],5).tolist().__str__().split('], [')) and abs(f[x]@f[y])>.999]
        if n or min(near)<(.00006 if mats[i].startswith('chalk') else .00012): bad+=1; print(f"{o.name:22s} {mats[i]:12s} cuts {len(n)} pairs, nearest {min(near)*1000:.2f} mm", 'at',np.round(c[n[0][0]],3) if n else '')
        if s: print(f"{o.name:22s} {mats[i]:12s} {len(s)} pairs of its own cross", np.round(c[s[0][0]],3)); bad+=1
print('selfcut: faults',bad)
