# t_crop.py shot frame x0 y0 x1 y1 (pixels at 1920x1080) spp out : part of a full-quality frame on the processor
import sys
import os; H=os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')); sys.path[:0]=[H,H+'/..',H+'/../world']
import blender_film as BF, filmspec as FS, bpy, time
sh,k,x0,y0,x1,y1,spp,out=sys.argv[1],*map(int,sys.argv[2:8]),sys.argv[8]
F=FS.film(); s=FS.shot(F,sh); q=dict(BF.Q['final'],spp=spp,noise=.03); S,act=BF.load_shot(F,s,q,2); act.overlays.update(k); act.goto(S,k); BF.lens(F,s,S,k)
r=S.render; r.use_border=r.use_crop_to_border=True; r.border_min_x,r.border_max_x,r.border_min_y,r.border_max_y=x0/1920,x1/1920,1-y1/1080,1-y0/1080
t=time.time(); BF.render(out); print('DONE',round(time.time()-t),'s')
