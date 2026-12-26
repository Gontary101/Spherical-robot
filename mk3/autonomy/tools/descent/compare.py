"""Diagnostic window. A checkpoint cannot establish loads on the continuous take."""
import argparse,sys,os,math,json
from pathlib import Path
import numpy as np
import play
sys.path.extend((play.Q.DEMO, str(Path(play.Q.DEMO)/'world')))
import record
opt=argparse.ArgumentParser()
opt.add_argument('checkpoint')
opt.add_argument('out',type=Path)
opt.add_argument('--until',type=float,required=True)
opt.add_argument('--slide',type=float)
opt.add_argument('--skate',type=float)
opt.add_argument('--save-every',type=float)
opt.add_argument('--guard',action='store_true')
opt.add_argument('--roller-edge',action='store_true')
args=opt.parse_args()
trial=play.Play.load(args.checkpoint)
sim=trial.sim
print('used package',play.__file__)
if args.slide: sim.ll.wbc.p.landing_slide=args.slide
if args.skate: trial.nav.local.skate_speed=args.skate
start=sim.t
assert args.until>start and trial.full
print('window',start,args.until,'slide',getattr(sim.ll.wbc.p,"landing_slide",None),'skate',trial.nav.local.skate_speed,flush=True)
class Peaks(record.FilmLoads):
    def __init__(self):
        super().__init__()
        self.detail={}
        self.log=[]
    def step(self,dt,forces,torque,edge,wheels):
        super().step(dt,forces,torque,edge,wheels)
        u,s,c=np.abs(self.fast[2:]).T
        inner=s/250+np.hypot(u,c)/570
        side=np.abs(self.fast[:2,1])/250
        across=np.abs(self.fast[:2,2])/np.where(np.abs(torque)>60.,350.,480.)
        vals=np.vstack([inner,side,across])
        k,i=np.unravel_index(vals.argmax(),vals.shape)
        v=float(vals[k,i])
        row=dict(ratio=v, second=round(start+self.elapsed,6),reason=['inner','lateral','across'][k],arm=['F','R'][i],
                 filtered_N=np.round(self.fast,4).tolist(),torque_Nm=torque.tolist(),state={name:sim.s[name] for name in ('v','vy','w','pitch','qF','dF','qR','dR')},
                 at=sim.plane_xy().tolist(),command=trial.text,mode=sim.ll.mode,brake=bool(sim.ll.wbc.brake))
        row["sample_N"]=forces.tolist()
        row["centres"]=dict(armF=sim.r.d.geom("tipFi").xpos.tolist(),armR=sim.r.d.geom("tipRi").xpos.tolist())
        row["touch"]=self.touch
        if v>self.detail.get('ratio',0.):self.detail=row
        if v>.70:
            if not self.log or row['second']-self.log[-1]['second']>.02:
                self.log.append(row)
                print('spike',row['second'],round(v,5),row['reason'],row['arm'],row['at'],row['command'],flush=True)
            elif v>self.log[-1]['ratio']:self.log[-1]=row
class ContactRecorder(record.Recorder):
    def _accept_contacts(self,t,touches,now,forces,torque,edge):
        self._forces.touch=[dict(pair=self._name[x]+" / "+self._name[y],depth=depth,normal_N=N)
                            for x,y,depth,N in touches if self._name[x].startswith("tip")]
        return super()._accept_contacts(t,touches,now,forces,torque,edge)
snap={}
original=type(sim.ll.wbc).step
def step(self,s,r,dt):
    tau=original(self,s,r,dt)
    if sim.t>=627:
       f=sim.ll.foot
       snap.update(cmd=[r.v,r.w,r.a],torques=list(tau),state={name:s[name] for name in ('v','vz','vy','w','pitch','qF','dF','qR','dR')},
                   hover=r.hover,hovering=self.hovering,coast=r.coast,angle=r.alpha,lift=r.lift,touch=self.touch,floor=f.floor,
                   dist=f.dist,gap=f.low,edge=f.edge,felt=f.felt,up=f.up,fast=f.fast,under=f.under,ground_target=f.zt,
                   slope=f.ramp,actual_slope=sim.ll.drive.slope,xy=sim.plane_xy().tolist())
    return tau
type(sim.ll.wbc).step=step
def encode(value):
 if isinstance(value,np.ndarray):return value.tolist()
 if isinstance(value,np.bool_):return bool(value)
 return float(value)

import climb,importlib.util,hashlib
def digest(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
original_sha = digest(climb.__file__)
if original_sha != "23534161af49786e41aad12a9fc3751b4028a396aeb588a17ac0714cf2a21d53":
    raise ValueError('Unexpected climb.py in the source package')
patch_file=Path(__file__).with_name('guard.py')
if args.guard:
    spec = importlib.util.spec_from_file_location('guard',patch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if type(sim.ll.foot) is not climb.Footing: raise TypeError('unexpected foot controller')
    climb.Footing.look = module.Footing.look
    if args.roller_edge:
        sim.ll.foot.roller_guard = dict(checks=0,lift_samples=0)
    else:
        sim.ll.foot.descent_guard = dict(checks=0,veto_samples=0)
import platform
baseline=dict(state_sha256=digest(args.checkpoint),code_sha256=digest(__file__),foot_sha256=original_sha,
              option='roller edge' if args.roller_edge else 'reverse support',
              module_sha256=digest(patch_file) if args.guard else None,
              core=os.getenv('OPENBLAS_CORETYPE'),python=platform.python_version(),
              cpu=next((x.split(':',1)[1].strip() for x in Path('/proc/cpuinfo').read_text().splitlines() if x.startswith('model name')),None))
measure=dict(steps=0,max_speed_m_s=0.,max_magnitude_N=0.,max_front_N=0.,max_rear_N=0.,rear_lift_steps=0,front_lift_steps=0)

stream=args.out.with_suffix('.jsonl').open('x')

if args.save_every: args.out.with_suffix('.states').mkdir(exist_ok=False)
with trial._without_recorder():
 meter=ContactRecorder(sim.r,trial.w.G,hz=1,info={})
 m=meter._forces=Peaks()
 meter.out["forces"]=m.result
 def tick():
    meter.tick(mast=sim.mast,s=sim.s)
    assert abs(sim.t-start-m.elapsed)<1e-6 and "forces" in meter.out
    measure['steps']+=1
    measure['max_speed_m_s']=max(measure['max_speed_m_s'],abs(sim.s['v']))
    measure['max_magnitude_N']=max(measure['max_magnitude_N'],float(np.abs(m.fast).max()))
    measure['max_front_N']=max(measure['max_front_N'],float(abs(m.fast[0,2])))
    measure['max_rear_N']=max(measure['max_rear_N'],float(abs(m.fast[1,2])))
    measure['rear_lift_steps']+=int(sim.ll.foot.up[1])
    measure['front_lift_steps']+=int(sim.ll.foot.up[0])
    if sim.t>=627 and (sim.k%10==0 or abs(sim.s['v'])>.30 or any(sim.ll.foot.up) or m.touch):
        state=dict(snap,t=sim.t,contacts=m.touch,filtered=m.fast,ratio=m.detail.get('ratio',0.))
        print(json.dumps(state,default=encode,separators=(',',':')),file=stream)

    if sim.k%2500==0:
      print('audit',sim.t,sim.plane_xy(),round(m.detail.get('ratio',0.),4),m.result['over'],flush=True)
 sim.tick=tick
 score=trial.run(until=args.until,keep=str(args.out.with_suffix('.states')) if args.save_every else None,every=args.save_every or 10.)
play.check_recorded_loads(score,meter.out)
diag=dict(window=[start,sim.t],slide=getattr(sim.ll.wbc.p,"landing_slide",None),skate=trial.nav.local.skate_speed,
          forces=m.result,press=meter.out['press'],peak=m.detail,spikes=m.log,air=None,
          elapsed_s=score['wall'],loads_since_zero=score['loads'],touches=score['touches'],overlaps=score['ways_mm'],
          error=score['recorded_load_error'],events=score['events'])
stream.close()
diag.update(comparison=baseline,guard=getattr(sim.ll.foot,"roller_guard" if args.roller_edge else "descent_guard",None),measure=measure,trace_sha256=digest(stream.name))
assert measure['steps']==round((sim.t-start)*500.)
args.out.write_text(json.dumps(diag,indent=2,default=encode))
print('peak',m.detail,'error',diag['error'])
