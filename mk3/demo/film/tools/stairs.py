import sys; exec(open('/tmp/claude-0/s/525340786753/scratchpad/film/scripts/walk.py').read().split("for n,c in zip")[0])
from mathutils import Quaternion
S=bpy.context.scene; tr=[]
up=lambda t:(6.0+.62*t,-2.5,0,0.0,.62); dn=lambda t:(11.2-.62*t,-1.5,0,math.pi,.62)
for (i,f) in ((0,up),(1,dn),(1,up),(2,dn)):
    n,c=names[i],P.CAST[i]; arm=bpy.data.objects['A_'+n]; ob=bpy.data.objects[f'M_{n}_0']; bpy.context.view_layer.update()
    if n not in globals().setdefault('REST',{}): REST[n]=arm.matrix_world.copy(); ob.modifiers.remove(ob.modifiers['sub'])
    rest=REST[n]; arm.matrix_world=rest; bpy.context.view_layer.update()
    for pb in arm.pose.bones: pb.rotation_mode='QUATERNION'; pb.rotation_quaternion=(1,0,0,0)
    bpy.context.view_layer.update()
    w=P.Walker(arm,c,data,g,seed=1); T=[f(k/hz) for k in range(int(8.2*hz))]; A=w.solve(T,hz); arm.rotation_mode='QUATERNION'
    gn={q.index:q.name for q in ob.vertex_groups}; nv=len(ob.data.vertices); co=np.empty(3*nv); ob.data.vertices.foreach_get('co',co); R=np.array(ob.matrix_world); rz=(co.reshape(-1,3)@R[:3,:3].T+R[:3,3])[:,2]
    own=[gn[max(v.groups,key=lambda q:q.weight).group] if v.groups else '' for v in ob.data.vertices]
    ft={s:np.array([rz[k]<.012 and own[k].startswith(f'Bip01 {s} ') for k in range(nv)]) for s in 'LR'}; base=rest.to_quaternion(); V=[]; K=range(60,480,2)
    for k in K:
        arm.location=A['loc'][k]; arm.rotation_quaternion=Quaternion((0,0,1),A['yaw'][k])@base
        for b,q in A['bones'].items(): arm.pose.bones[b].rotation_quaternion=q if q.ndim==1 else q[k]
        bpy.context.view_layer.update(); e=ob.evaluated_get(bpy.context.evaluated_depsgraph_get()); me=e.data; v=np.empty(3*nv); me.vertices.foreach_get('co',v); M=np.array(e.matrix_world); V.append(v.reshape(-1,3)@M[:3,:3].T+M[:3,3])
    V=np.array(V); low=rz<.5; X=V[:,low]; h=X[...,2]-np.minimum.reduce([g(X[...,0]+a,X[...,1]) for a in (-.004,0,.004)]); worst=h.min(1); kw=int(worst.argmin()); j=int(h[kw].argmin())
    sole=np.concatenate([V[:,ft[s]] for s in 'LR'],1); hs=(sole[...,2]-g(sole[...,0],sole[...,1])); print(n,f.__name__ if hasattr(f,'__name__') else '','miss %.4f'%w.miss,'deepest %.1f mm at frame %d'%(1000*worst.min(),K[kw]),own[np.flatnonzero(low)[j]],X[kw,j].round(3),'frames < -5 mm: %d of %d'%((worst<-.005).sum(),len(K)),'float max %.1f mm'%(1000*hs.min(1).max()),end=' ')
    for s in 'LR':
        X=V[:,ft[s]]; hh=X[...,2]-g(X[...,0],X[...,1]); c=(hh[1:]<.003)&(hh[:-1]<.003); d=np.hypot(*(X[1:]-X[:-1])[...,:2].transpose(2,0,1))*30; sl=np.array([np.median(d[q][c[q]]) if c[q].sum()>2 else 0 for q in range(len(c))]); print(s,'slide p95 %.3f max %.3f at %d'%(np.percentile(sl,95),sl.max(),K[int(sl.argmax())]),end=' ')
    pz=A['loc'][:,2]; print('\n   pelvis jerk',round(float(np.abs(np.diff(pz,2)).max()*hz*hz),1),'m/s2; prints',[(q[0],q[1],round(float(q[3]),2),round(float(q[5]),2)) for q in A['prints']][:14])
