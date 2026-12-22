"""t1.py out what cam W H spp [k=v]: small test stage: sky, sun, a paved plane, a wall; one tree or planter"""
import sys,os,time,math; W='/home/user/Spherical-robot/mk3/demo/world'; sys.path.insert(0,W); sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/world/nature_dev')
import bpy,numpy as np,mathutils
bpy.ops.wm.read_factory_settings(use_empty=True)
import importlib.util
spec=importlib.util.spec_from_file_location('wind','/home/user/Spherical-robot/mk3/demo/world/nature_dev/wind_new.py'); WI=importlib.util.module_from_spec(spec); sys.modules['wind']=WI; spec.loader.exec_module(WI)
spec=importlib.util.spec_from_file_location('green','/home/user/Spherical-robot/mk3/demo/world/nature_dev/green_new.py'); G=importlib.util.module_from_spec(spec); sys.modules['green']=G; spec.loader.exec_module(G)
import build_scene as BS, bl, layout as L
a=[x for x in sys.argv[1:] if '=' not in x]; kw=dict(x.split('=',1) for x in sys.argv[1:] if '=' in x)
out,what,cam,w,h,spp=a[:6]
C=BS.collection('campus'); BS.settings(); __import__('sky').build(C); s=bpy.context.scene
b=bl.MB(3); bl.plain('floor_',(.30,.28,.26),.8,noise=.1,scale=6); bl.plain('wall_',(.42,.36,.29),.9,noise=.08,scale=3)
b.quad([(-40,-40,0),(40,-40,0),(40,40,0),(-40,40,0)],'floor_')
if 'wall' in kw: x=float(kw['wall']); b.quad([(x,40,0),(x,-40,0),(x,-40,12),(x,40,12)],'wall_')
b.obj('floor',C)
import traceback
def run(f):
    try: exec(open(f).read(),globals())
    except Exception: traceback.print_exc()
t0=time.time(); [run(f) for f in what.split(',')]; print('built',round(time.time()-t0,1),'s',flush=True)
import resource
loc,at,f=[np.array([float(v) for v in q.split(',')]) for q in cam.split(';')]
co=BS.cam('c',loc,at,float(f[0])); s.camera=co
s.render.resolution_x,s.render.resolution_y=int(w),int(h); s.cycles.samples=int(spp); s.render.threads_mode='FIXED'; s.render.threads=int(kw.get('th',2))
if 'exp' in kw: s.view_settings.exposure=float(kw['exp'])
if int(spp)==0:
    if 'then' in kw: run(kw['then'])
    sys.stdout.flush(); os._exit(0)
s.render.filepath=out; t=time.time(); u=time.process_time(); bpy.ops.render.render(write_still=True); print('RENDER',round(time.time()-t,1),'wall',round(time.process_time()-u,1),'cpu',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/2**20,'GB',flush=True)
if 'then' in kw: run(kw['then'])
