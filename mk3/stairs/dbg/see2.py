"""see2.py climb.npz [runs]: what do the simulated LiDAR and depth cameras, with all their faults, really show from the notch? The poses (body and arms) of a climb in full physics are
played through the sensors and the map of the autonomy (mk3/autonomy). For the next two risers, at the moment the climber looks: how old are the returns of the map cells there, how many
rays of this moment hit them, and how wrong is the map. Sign: + = shown too far away / too high."""
import sys,os,math; A=next(p for p in (os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','autonomy'),'/home/user/Spherical-robot/mk3/autonomy') if os.path.isdir(p)); sys.path[:0]=[A]
import numpy as np, mujoco, navworlds, simworld
from perception import AXLE
from stack import Autonomy
Z=np.load(sys.argv[1]); R=Z['R']; Xr=Z['X']; Hr=Z['H']; n=len(Xr)-1; T,H=.32,.1286; X1=3.0; off=X1-Xr[1]; riser=lambda j: X1+(j-1)*T
def put(sim,x,y,z,pitch,yaw,qF,qR,lean=0.):
    d=sim.r.d; d.qpos[:3]=x,y,z; a,b=math.cos(yaw/2),math.sin(yaw/2); c,s=math.cos(pitch/2),-math.sin(pitch/2); d.qpos[3:7]=a*c,-b*s,a*s,b*c
    d.qpos[sim.r.jq['armF']]=qF; d.qpos[sim.r.jq['armR']]=qR; d.qvel[:]=0; mujoco.mj_forward(sim.r.m,d); sim.s=sim.r.state(); sim.s['pitch']=pitch
def fit(au,sim,j):
    p,x0,y0=au.map.fine.out; F=au.map.fine; n_=F.N; c,s=math.cos(au.yaw),math.sin(au.yaw); ax,ay=sim.s['pos'][:2]; yt=sim.s['yaw']; a=np.arange(riser(j)-ax-.24,riser(j)-ax+.24,.01); X=[];Zz=[];age=[];fresh=[]
    for b in np.arange(-.24,.25,.04):
        i,k=np.floor((au.pos[1]+s*a+c*b-y0)/.02).astype(int),np.floor((au.pos[0]+c*a-s*b-x0)/.02).astype(int); ok=(i>=0)&(k>=0)&(i<p.shape[0])&(k<p.shape[1]); z=np.full(len(a),np.nan); z[ok]=p[i[ok],k[ok]]
        q=a-(riser(j)-ax); lo,hi=z[(q>-.22)&(q<-.07)],z[(q>.07)&(q<.22)]
        g=F.T[(F.lo[1]+i[ok])%n_,(F.lo[0]+k[ok])%n_]; near=np.abs(q[ok])<.05; m=near&(g>0); age.append(np.median(au.map_t-g[m]) if m.sum()>2 else np.nan); fresh.append(np.mean(au.map_t-g[near]<.35))
        if min(np.isfinite(lo).sum(),np.isfinite(hi).sum())<6: continue
        lo,hi=np.nanmedian(lo),np.nanmedian(hi); up=np.flatnonzero(z>.5*(lo+hi)); up=up[np.abs(q[up])<.15]
        if hi-lo<.4*H or len(up)==0: continue
        X.append(q[up[0]]-.005); Zz.append(hi-(au.pos[2]-sim.s['pos'][2])-j*H)
    return (1e3*np.median(X) if len(X)>=4 else np.nan,1e3*np.median(Zz) if len(X)>=4 else np.nan,np.nanmedian(age) if np.isfinite(age).any() else np.nan,np.mean(fresh))
def rays(sim,P,j):
    """true returns of this moment at riser j: its face and 100 mm of the tread behind it, 0.5 m wide"""
    if len(P)==0: return 0,0
    W=P@sim.s['R'].T+sim.s['pos']; w=np.abs(W[:,1]-sim.s['pos'][1])<.25; d=W[:,0]-riser(j); face=w&(np.abs(d)<.05)&(W[:,2]>(j-1)*H+.02)&(W[:,2]<j*H+.04); tr=w&(d>0)&(d<.30)&(np.abs(W[:,2]-j*H)<.05); return int(face.sum()),int(tr.sum())
rows=[]
for run in range(int(sys.argv[2]) if len(sys.argv)>2 else 1):
    steps=[(riser(j)+3.,0.,3.,1.,0.,H*j) for j in range(1,n+1)]; w=navworlds.World('flight',navworlds._wall_specs([]),np.zeros(2),0.,np.array([6.,0.]),steps=steps,seed=700+run)
    sim=simworld.KinSim(w); au=Autonomy(prior=None,odometry=sim.odo); t=0.
    if hasattr(sim.r,'mast'):
        try: sim.r.mast=.12
        except Exception as e: print('mast',e)
    def tick(*a,sense=None):
        global t
        put(sim,*a); sim.odo.step(sim.s,.1); t+=.1; sim.k+=50; sim.t=t; P=sim.sense(); au.step(P); au.map_t=t; return P
    x0=R[0,0]+off; x=x0-1.6; q0=R[0]
    while x<x0-1e-6: x=min(x+.05,x0); tick(x,float(R[0,1]),AXLE,0.,0.,q0[12],q0[13])
    for _ in range(10): tick(x,float(R[0,1]),AXLE,0.,0.,q0[12],q0[13])
    for j in (1,2,3): print('run %d standing before it, riser %d: error %+4.0f tread %+4.0f mm, cells %.1f s old, renewed in the last .35 s %3.0f %%'%((run,j)+fit(au,sim,j)[:3]+(100*fit(au,sim,j)[3],)))
    seen=set(); tl=-1.
    for k in range(0,len(R),10):
        q=R[k]; P=tick(q[0]+off,q[1],q[2],q[6],q[10],q[12],q[13]); i=int(q[24]); mode=int(q[23])
        xn=riser(i)-off-.255 if i<=n else 9
        look=mode==0 and i not in seen and abs(q[0]-xn)<.035 and abs(q[3])<.15 and i<=n-1 and (i>1 or q[18]>2.5)
        if look: seen.add(i); tl=q[18]
        if look or (i in seen and abs(q[18]-tl-.5)<.05 and mode==0):
            for a in (1,2):
                if i+a>n: continue
                f=fit(au,sim,i+a); L=rays(sim,P['lidar'],i+a); D=rays(sim,P['depth'][0],i+a); rows.append((a,i,q[18]-tl>.1)+f+L+D)
                print('run %d step %d %s pitch %3.0f axle %4.0f mm from riser i | riser i+%d: error %+4.0f tread %+4.0f mm, cells %5.1f s old, renewed %3.0f %% | LiDAR now: face %3d tread %3d, camera: face %3d tread %3d'%((run,i,'look  ' if q[18]-tl<.1 else '+.5 s ',math.degrees(q[6]),1e3*(riser(i)-off-q[0]),a)+f[:3]+(100*f[3],)+L+D),flush=True)
E=np.array(rows,float)
for a in (1,2):
    e=E[E[:,0]==a]; g=e[e[:,2]==0]; print('riser i+%d at the look: n %d, seen %.0f %%, riser mean %+.0f sigma %.0f, tread mean %+.0f sigma %.0f, renewed %.0f %%, age median %.1f s'%(a,len(g),100*np.isfinite(g[:,3]).mean(),np.nanmean(g[:,3]),np.nanstd(g[:,3]),np.nanmean(g[:,4]),np.nanstd(g[:,4]),100*g[:,6].mean(),np.nanmedian(g[:,5])))
