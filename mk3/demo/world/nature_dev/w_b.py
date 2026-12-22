q=time.time(); G.planters(C); print('planters',round(time.time()-q,1),flush=True); G.climbers(C)
T=[o for o in C.objects if o.name in('tree0_leaves','tree0','plant0_ivy')]
def inst():
    dg=bpy.context.evaluated_depsgraph_get(); dg.update(); return {tuple(i.persistent_id)[:2]+(i.parent.name,):np.array(i.matrix_world) for i in dg.object_instances if i.is_instance and i.parent and i.parent.name=='tree0_leaves'}
s.frame_set(5); q=time.process_time(); WI.pose(s,10.); print('pose first',round(time.process_time()-q,2))
for k in range(3): s.frame_set(6+k); q=time.process_time(); WI.pose(s,10.+(k+1)/24); print('pose next',round(time.process_time()-q,3))
def wv():
    o=bpy.data.objects['tree0']; c=np.empty(3*len(o.data.vertices),np.float32); o.data.vertices.foreach_get('co',c); return c.reshape(-1,3)
a=inst(); s.frame_set(8,subframe=.25); b=inst(); s.frame_set(8,subframe=0); d=[np.linalg.norm(a[k][:3,3]-b[k][:3,3]) for k in a]; print('instances',len(a),'moved in a quarter frame mm: median %.3f max %.3f'%(1e3*np.median(d),1e3*max(d)))
# the same moment reached another way must give the same picture; and agree with the version without states
WI._R.clear() if False else None
s.frame_set(100); WI.pose(s,33.); s.frame_set(8); WI.pose(s,10.+3/24); c=inst(); print('any order: largest difference mm',1e3*max(np.linalg.norm(a[k]-c[k]) for k in a))
sys.path.insert(0,'.'); import importlib.util as iu; sp=iu.spec_from_file_location('wind_a','wind_a.py'); WA=iu.module_from_spec(sp); sp.loader.exec_module(WA)
R=WI._rig(bpy.data.objects['tree0_leaves']); wb=wv()
p,q_,i,u,th=WI.shoots_at(R,10.125,8,3); u2,t2=WA.wood(WA._rig(bpy.data.objects['tree0_leaves']),10.125); print('wood against the slow version mm',1e3*abs(u-u2).max(),'of',1e3*abs(u2).max())
