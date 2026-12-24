import numpy as np
def aligned_gap7(r,nb,dual,H):
    # For single-substep worker telemetry, X,Z are post-step while q and
    # pitch are pre-step. Use earlier post-Z with current inertial angles.
    idx=np.flatnonzero(dual)
    idx=idx[idx>0]
    if not len(idx):
        return 0.
    p,q=r[idx,49],r[idx,12]
    roll=r[idx,8]-nb[1]
    # The simulator rounds the stowed arm vector to 10 micrometres in MJCF.
    st=np.radians(154.4)
    tx=round(.4*np.cos(st),5)
    tz=round(.4*np.sin(st),5)
    dz=.185*np.sin(p)+tx*np.sin(p-q)+tz*np.cos(p-q)
    c=np.cos(roll)
    s=np.sin(roll)
    # Vertical support radius of the 40 x 12 x 40 mm skate ellipsoid.
    support=np.sqrt((.040*c)**2+(.012*s)**2)
    gap=r[idx-1,51]+c*dz+np.minimum(.046*s,-.020*s)-H-support
    return max(0.,1000.*float(gap.max()))

import os,sys,json,time,hashlib,multiprocessing as mp
from pathlib import Path
os.environ.update(TREAD='best',N='7',NUMBA_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
import meter
import numpy as np,roll,cl,mujoco,numba
assert (mujoco.__version__,numba.__version__,np.__version__)==('4.2.0','0.68.1','2.5.3')
P=np.load('tables/cma1.npy')
archived=roll.M.MASS
guided=roll.M.load_masses('mass_properties.json')
def test(item):
 label,seed,opt=item
 os.environ.pop('LOAD',None)
 os.environ['MUR']='.6,.9' if 33800<=seed<34000 else '.66,.75'
 if any(start<=seed<start+200 for start in [16500,30300,33200,33600]): os.environ['LOAD']='4'
 roll.M.MASS=guided if label!="history" else archived
 f=roll.Flight(.1286,.320,n=7,jitter=.005,seed=seed)
 f.legacy=label=="history"
 f.sample(np.random.default_rng(seed),1.)
 if label!="history":
  assert abs(f.mass0-35.5804)<.001
  p=f.par.copy();c=p.pop('cargo')
  f.set(**dict(p,mass=f.mass0+p['load'],zc=f.zc0,xc=0.))
  f.par['cargo']=c
 o,r=f.run(P,T=80.,rec=40001)
 dual=(r[:,23]==1)&(r[:,24]==7)&(r[:,25]==2)&(r[:,26]==2)&(r[:,35]==0)&(r[:,48]==0)
 gap=dual&(r[:,44]+r[:,45]<=0.)
 first=np.flatnonzero(dual)
 cut=first[np.r_[True,np.diff(first)>1]] if len(first) else []
 bounds=np.diff(np.r_[False,gap,False].astype(int))
 gaps=np.where(bounds<0)[0]-np.where(bounds>0)[0]
 peakq=float(np.max(r[dual,12])) if dual.any() else 0.
 on7=(r[:,23]==1)&(r[:,24]==7)&(r[:,35]==0)&(r[:,48]==0)
 front=on7&(r[:,25]==2)
 post=front&(r[:,26]!=2)
 climb=on7&(r[:,25]!=0)
 def maxrun(test):
  q=np.diff(np.r_[False,test,False].astype(int))
  return 2*int(max(np.where(q==-1)[0]-np.where(q==1)[0],default=0))
 air=(r[:,44]+r[:,45]<=0.)
 postgap=maxrun(air&post)
 q7=float(np.max(r[on7,12])) if on7.any() else 0.
 qend=float(np.max(r[r[:,24]>=7,12],initial=0))
 dualvel=np.where(dual&np.r_[~dual[1:],True])[0]
 exit_vx=float(r[dualvel[-1],3])if len(dualvel)else 0.
 if seed in [33236,33277,33022,33038,35073,33492,33882,33510,33018,33030] or o[10]>0 and len(cut)>0:
  np.savez_compressed('states/'+label+str(seed),r=r[(r[:,24]>=7)&(r[:,18]>1.)],o=o,x=f.Xr,z=f.Hr,nb=f.nb)

 assert np.isfinite(o).all()
 peaks,bad=cl.judge(o)
 return dict(audit=meter.measure(r,f.m),OT=o[43],Ow=o[44],Of=o[45],Od=o[46],Ov=o[47],Ot=o[48],Om=o[49],On=o[51],tEdge=o[52],edgeMode=o[54],postgap=postgap,post=2*int(post.sum()),postlost=2*int((post&air).sum()),step7=q7,after=qend,exit_vx=exit_vx,peakq=peakq,miss_mm=aligned_gap7(r,f.nb,dual,f.Hr[7]),lean=o[4],yaw=o[14],dual=2*int(dual.sum()),gap=2*int(max(gaps,default=0)),lost=2*int(gap.sum()),n7=len(cut),mass=f.par["mass"],load=f.par["load"],mu=f.par["mu"],label=label,seed=seed,opt=opt,reason=int(o[10]),time=o[1],steps=int(o[0]),tries=int(o[11]),rollback=int(o[69]),issues=bad,**peaks)

if __name__=='__main__':
 Path('states').mkdir(exist_ok=True)
 jobs=json.loads(Path('jobs.json').read_text())
 print(test(jobs[0]),flush=True)
 with mp.get_context('fork').Pool(min(3,len(os.sched_getaffinity(0)))) as pool, open('results.out','w') as stream:
  for result in pool.imap_unordered(test,jobs):
   print(json.dumps(result,allow_nan=False),file=stream,flush=True)
 Path('done').touch()
