G.planters(C)
q=time.time(); WI.pose(s,10.0); WI.pose(s,10.2); print('pose',(time.time()-q)/2)
for o in s.objects:
    if o.type=='MESH': print(o.name,len(o.data.vertices),len(o.data.polygons))
