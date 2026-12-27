"""Render exact shot intervals from the Mk3 simulation edit in Cycles.
The illustration is a separate deliverable, not a mechanical qualification.
A fresh blender process owns one shot. No completions accepted without EXR data.
"""
import argparse,sys,os,time,pathlib,subprocess,json,hashlib
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('shot');p.add_argument('--width',type=int,default=1440)
p.add_argument('--samples',type=int,default=64)
p.add_argument('--minimum',type=int,default=12)
p.add_argument('--noise',type=float,default=.041)
p.add_argument('--first',type=int,default=0);p.add_argument('--stop',type=int)
p.add_argument('--frames',type=str);p.add_argument('--threads',type=int,default=7)
p.add_argument('--mist',type=int,default=10)
p.add_argument('--track',action='store_true')
p.add_argument('--no-mist',action='store_true')
p.add_argument('--test',action='store_true')
p.add_argument('--output',default='cinema')
p.add_argument('--root',default='/content/version1')
args=p.parse_args()
root=Path(args.root).resolve()
home=root/'mk3/demo/film'
for key,value in dict(ROBOT=root/'robot',WORKSHOP='/content/master/workshop.blend',CAMPUS='/content/campus.blend',FILM_OUT=root/'out',BPY=sys.executable,FPY=sys.executable,SEQ=root/'robot/sequence.json').items():
 os.environ.setdefault(key,str(value))
sys.path.insert(0,str(home))
os.chdir(home)
import robot_shots as RS
from robot_shots import FS,BF,touch
import numpy as np
start=time.time()
F=FS.film()
if len(F['shots'])!=22 or F['total']!=3043:raise ValueError((F['missing'],F['total']))
sys.path.insert(0,str(home.parent/'world'))
"""Use the surveyed market and zebra crossing surfaces for avatar foot placement and path overlays."""
import numpy as np
import layout as L
import quarter as Q
def install():
    if getattr(L.ground,'_market',False):
        return
    original=L.ground
    lane=Q.LANE
    def ground(x,y):
        x,y=np.broadcast_arrays(np.asarray(x,float), np.asarray(y,float))
        on=(x>=lane['x0'])&(x<=lane['x1'])&(y>=lane['y0'])&(y<=lane['y1'])
        z=L.KERB+(Q.Z_LANE-L.KERB)*(x-lane['x0'])/(lane['x1']-lane['x0'])
        floor=np.where(on,z,original(x,y))
        # Depth under the translucent path on the lowered crossing, per quarter.solids().
        cross=np.abs(y-Q.ZEBRA['y'])<=Q.ZEBRA['w']/2.
        d=np.maximum(L.X_OPP-x,x-L.X_KERB)
        slope=Q.ZEBRA['drop']+(L.KERB-Q.ZEBRA['drop'])*d/.8
        floor=np.where(cross&(x>=L.GUT_X)&(x<L.X_KERB),0.,floor)
        return np.where(cross&(d>=0.)&(d<=.8),slope,floor)
    ground._market=True
    L.ground=ground

if args.shot in ('zebra','kerb_low','lane'):install()
FS.shot(F,'ramp')['camera']['frame']=[0,.16]
if args.track:
 s=FS.shot(F,'lane'); q=json.load(open(root/'guide.json'))
 s.update(q);s['id']='lane';s['overlays']=[];s['camera']={'pos': [12.65, 26.8, 5.25], 'off': [1.32, 0.1, 0.38], 'aim': 'robot', 'lens': {'k': [[0, 35.6], [0.26, 35.6], [1, 39.5]]}, 'fstop': 9, 'hand': 0.2, 'shutter': 0.3}
RS.ready(F)
s=FS.shot(F,args.shot)
record=FS.shot_rec(s)
if FS.rec_time(F,s,0)<0 or FS.rec_time(F,s,s['n']-1)>record['t'][-1]+1/record['hz']:raise ValueError('recording interval')
if any(p.name=='standin' for p in (root,home)): raise ValueError('no proxy')
if 'layout' in s.get('show',{}):
 bad=RS.proof(s)
 if bad: raise ValueError(bad)
for env in ('SCENE',):
 if os.getenv(env):raise ValueError(env)
print('loading',s['id'],'n',s['n'],'t',s['from'],'rec',s['rec'],flush=True)
own,rub=BF.Actors,touch.Rubber
BF.Actors=lambda F,s,studio: (RS.Actors if 'show'in s else own)(F,s,studio)
touch.Rubber=lambda act,*x: act.soles_(rub,*x) if 'build' in act.s.get('show',{}) else None if 'show' in act.s and 'clear' not in act.s['show'] else rub(act,*x)
BF.scene_file(s)
q={'w':args.width,'h':args.width*9//16,'spp':args.samples,'noise':args.noise}
assert q['w']%16==0 and 1<=args.minimum<=args.samples
path=Path(FS.OUT)/'raw'/args.output/s['id']
path.mkdir(exist_ok=True,parents=True)
frames=list(map(int,args.frames.split(','))) if args.frames else list(range(args.first,args.stop or s['n']))
assert len(frames)==len(set(frames)) and 0<=min(frames) and max(frames)<s['n']
params={'shot':s['id'],'index':s['start'],'frames':s['n'],'recording':s['rec'],'source':hashlib.sha256((Path(FS.REC)/(s['rec']+'.json')).read_bytes()).hexdigest(),'world':FS.sha(FS.world(s)),'cad':FS.sha(str(root/'robot/robot.glb')),'fps':F['fps'],'track':args.track,'no_mist':args.no_mist,'start':s['from'],'camera':s['camera'],'speed':s['speed'],'quality':q,'minimum':args.minimum,'mist':args.mist,'blender':BF.bpy.app.version_string,'pass_script':hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
params=json.loads(json.dumps(params,sort_keys=True,default=lambda a:a.tolist()))
meta=path/'meta.json'
if meta.exists():
 prev=json.load(open(meta))
 if prev!=params:raise ValueError('settings changed: '+str([k for k in params if params[k]!=prev.get(k)]))
else:
 meta.write_text(json.dumps(params,sort_keys=True))
if args.test:
 print(json.dumps(params)[:400],flush=True);sys.exit()
def exists(k):
 f=path/f'f{k:04d}'
 if not f.with_suffix('.json').is_file():return False
 data=json.load(open(f.with_suffix('.json')))
 for kind in data['sha256']:
  z=Path(str(f)+kind)
  if not z.is_file() or hashlib.sha256(z.read_bytes()).hexdigest()!=data['sha256'][kind]:raise ValueError(z)
 return True
frames=[k for k in frames if not exists(k)]
if not frames:print('already complete');sys.exit()
if args.no_mist:s['air']=False
print('scene ready',s['scene'],s['id'],flush=True)
S,act=BF.load_shot(F,s,q,args.threads)
if 'clear' in s.get('show',{}):
 S.cycles.transparent_max_bounces=64;S.cycles.max_bounces=16
S.cycles.adaptive_min_samples=args.minimum
print('ready',args.shot,round(time.time()-start,2),'s',S.cycles.device,'quality',q,flush=True)
for k in frames:
 t=time.time()
 f=str(path/f'f{k:04d}')
 act.overlays.update(k);act.goto(S,k);BF.lens(F,s,S,k);S.cycles.seed=k
 ready=time.time()-t
 T=BF.render(f+'.exr')
 mist_start=time.time()
 rooms=list(act.air.rooms(S.camera)) if act.air and FS.mist(s) else []
 files=['.exr']
 if rooms and act.air.due(k,s['n'],S.camera):
  act.air.mist(S,S.camera,f+'_mist.exr',samples=args.mist,seed=k)
  files+=['_mist.exr']
 elapsed=time.time()-t
 info=dict(k=k,frame=k,shot=s['id'],start=s['start'],time=round(float(FS.rec_time(F,s,k)),8),seed=k,rooms=rooms,render=T,prepare=round(ready,3),mist=round(time.time()-mist_start,3),seconds=round(elapsed,3),sha256={p:hashlib.sha256(Path(f+p).read_bytes()).hexdigest()for p in files})
 Path(f+'.partial').write_text(json.dumps(info))
 os.replace(f+'.partial',f+'.json')
 print('FRAME',args.shot,k,round(elapsed,2),round(ready,2),T,rooms,flush=True)
print('COMPLETED',args.shot,len(frames),round(time.time()-start,2),flush=True)
