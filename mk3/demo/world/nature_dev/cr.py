# crops of the finished scene on the processor: cr.py scene "view" x0 x1 y0 y1 (shares, y from below) width height spp out t
import sys,time,bpy,os,numpy as np,importlib.util
W='/home/user/Spherical-robot/mk3/demo/world'; sys.path.insert(0,W); import shots
p=importlib.util.spec_from_file_location('wind',os.path.join(W,'wind.py')); WI=importlib.util.module_from_spec(p); sys.modules['wind']=WI; p.loader.exec_module(WI)
sc,jobs=sys.argv[1],sys.argv[2:]
bpy.ops.wm.open_mainfile(filepath=sc,use_scripts=False); s=bpy.context.scene; bpy.context.view_layer.update(); s.frame_set(3); WI.pose(s,13.0)
if 'studio' in bpy.data.collections: bpy.data.collections['studio'].hide_render=True
s.render.threads_mode='FIXED'; s.render.threads=2; s.render.use_persistent_data=True; s.render.use_simplify=True; s.cycles.texture_limit_render='256'
for j in jobs:
    v,b,spp,out=j.split('|'); _,s.camera=shots.camera(v); x0,x1,y0,y1=map(float,b.split(',')); r=s.render; r.resolution_x,r.resolution_y,r.resolution_percentage=1920,1080,50
    r.use_border=r.use_crop_to_border=True; r.border_min_x,r.border_max_x,r.border_min_y,r.border_max_y=x0,x1,y0,y1; s.cycles.samples=int(spp); r.image_settings.file_format='PNG'; r.filepath=out; t=time.time(); bpy.ops.render.render(write_still=True); print('CROP',out,round(time.time()-t),'s',flush=True)
