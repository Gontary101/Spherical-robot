import sys,time; import os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import numpy as np, quarterworld as Q, simworld, planner, mujoco
fine=len(sys.argv)>1
t=time.time(); w=Q.Quarter((32.6,-43.2),0.0,fine=fine); print('world',time.time()-t,len(w.G),w.H.shape)
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
P=w.prior; img=np.ones(P['occ'].shape+(3,)); img[P['closed']]=(.8,.85,1); img[P['step']>0]=(1,.6,.2); img[P['occ']]=(.25,.25,.28)
plt.figure(figsize=(12,13)); plt.imshow(img,origin='lower',extent=(-20,62,-48,48)); 
for k,v in w.q['places'].items(): plt.plot(v[0],v[1],'r.'); plt.text(v[0],v[1],k,fontsize=8)
t=time.time(); A=planner.Atlas(P)
import json
pl=w.q['places']
for g in ('home','library_desk','back_door','market'):
    t=time.time(); G=A.field(pl[g][:2],0.0); print(g,'%.2f s'%(time.time()-t), {k:round(float(A.at(np.array([v[0]]),np.array([v[1]]))[0]),1) for k,v in pl.items()})
plt.savefig('prior.png',dpi=75,bbox_inches='tight')
t=time.time(); s=simworld.KinSim(w); print('model',time.time()-t,s.r.m.ngeom)
t=time.time(); [s.lidar() for _ in range(5)]; a=time.time(); [s.depth(True) for _ in range(5)]; print('lidar',(a-t)/5,'depth',(time.time()-a)/5)
# truth raster against rays from above
r=np.random.default_rng(0); n=4000; x=r.uniform(-15,61.5,n); y=r.uniform(-47,29.5,n); bad=[]
for a,b in zip(x,y):
    o=np.array([a,b,30.]); gid=np.zeros(1,np.int32); z=30.; 
    for _ in range(12):
        d=mujoco.mj_ray(s.r.m,s.r.d,np.array([a,b,z]),np.array([0,0,-1.]),None,1,-1,gid)
        if d<0: z=None; break
        z-=d+1e-6
        if s.kind[gid[0]]==0: break
    h=float(w.ground(a,b))
    if z is None or abs(z-h)>.03: bad.append((round(a,2),round(b,2),z and round(z,3),round(h,3)))
print('ground differs at',len(bad),'of',n,bad[:25])
