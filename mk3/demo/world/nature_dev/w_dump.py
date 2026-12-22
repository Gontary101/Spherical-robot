q=time.time(); G.planters(C); G.park(C); G.climbers(C); print('built',round(time.time()-q))
for k in range(4): s.frame_set(k); u=time.process_time(); w=time.time(); WI.pose(s,20.+k/24); print('pose cpu %.2f wall %.2f'%(time.process_time()-u,time.time()-w))
print('shoots', sum(len(o.data.vertices) for o in s.objects if 'rig' in o), 'unique polygons',sum(len(m.polygons) for m in bpy.data.meshes))
for k in bpy.data.collections:
    if 'poses' in k: print(k.name,sum(len(o.data.polygons) for o in k.objects))
out={}
for o in s.objects:
    if 'rig' in o and 'tree' in o.name:
        a=[]
        for t in (12.,12.25,12.5,13.,14.,14.25,14.5,15.): p=WI.shoots_at(WI._rig(o),t,WI.KP,WI.KA)[0]; a.append(p)
        a=np.array(a); sd=np.linalg.norm(a.std(0),axis=1); print(o.name,len(sd),'sway mm p50 p95',(np.percentile(sd,[50,95])*1e3).round(1))
