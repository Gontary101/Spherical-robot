import resource,importlib.util
def shot(name,loc,at,f,w,h,spp,exp=None):
    c=BS.cam(name,loc,at,f); s.camera=c; s.render.resolution_x,s.render.resolution_y=w,h; s.cycles.samples=spp
    if exp is not None: s.view_settings.exposure=exp
    s.render.filepath=f'out/{name}.png'; t=time.time(); u=time.process_time(); bpy.ops.render.render(write_still=True); print('RENDER',name,round(time.time()-t,1),'wall',round(time.process_time()-u,1),'cpu',round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/2**20,2),'GB',flush=True)
shot('t2_front',(-4.5,-3.0,1.5),(0,0,3.6),58,560,480,40)
shot('t2_shade',(1.0,1.5,1.5),(3.6,4.4,0),30,560,360,40)
