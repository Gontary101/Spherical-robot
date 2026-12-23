import terrain, garden, quarter as Q
bpy.data.objects.remove(bpy.data.objects['floor'])
q=time.time(); terrain.park(C); terrain.fence(C); print('terrain',round(time.time()-q,1),flush=True)
b=bl.MB(5); b.abox(30,30.24,2.75,24,0,2.6,'wall_'); b.abox(30.0,30.24,27.2,30,0,2.6,'wall_'); b.abox(8.6,30,27.2,47,0,10.2,'wall_'); b.abox(26,29.9,-12,23.9,0,12,'wall_'); b.obj('walls_',C)
FF=garden.Field()
for f in ('trees','lawn','leaves'):
    q=time.time(); getattr(garden,f)(*((C,) if f=='trees' else (C,FF))); print(f,round(time.time()-q,1),flush=True)
print('unique polygons',sum(len(m.polygons) for m in bpy.data.meshes))
