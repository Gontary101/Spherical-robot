q=time.time(); G.planters(C); print('planters',round(time.time()-q,1)); lib=G.loose_leaves(); print(len(lib)); q=time.time(); G.climbers(C); print('climbers',round(time.time()-q,1)); q=time.time(); u=time.process_time(); WI.pose(s,3.); print('pose',round(time.time()-q,1),round(time.process_time()-u,2))
def tris(o): return len(o.data.polygons)
