import town
q=time.time(); G.planters(C); print('planters',round(time.time()-q,1),flush=True); G.climbers(C)
b=bl.MB(12)
b.quad([(3,-9,2.2),(3,-3,2.2),(4.2,-3,1.7),(4.2,-9,1.7)],'awning_red')
for i in range(20): b.quad([(4.2,-9+.3*i,1.5),(4.2,-8.7+.3*i,1.5),(4.2,-8.7+.3*i,1.7),(4.2,-9+.3*i,1.7)],'awning_red')
b.abox(5.4,5.6,-5.4,-5.2,0,6,'steel_paint'); b.obj('testwall',C)
print('cut',WI.clear_sprays(C)); v=WI.valances(C); print([o.name for o in v]); s.frame_set(5); q=time.process_time(); a=WI.pose(s,10.); print('pose cpu',round(time.process_time()-q,2)); q=time.process_time(); a=WI.pose(s,10.+1/24); print('pose cpu 2',round(time.process_time()-q,2))
for o in v:
    c=np.empty(3*len(o.data.vertices),np.float32); o.data.vertices.foreach_get('co',c); c=c.reshape(-1,3); print('valance x',c[:,0].min(),c[:,0].max(),'z',c[:,2].min(),c[:,2].max())
