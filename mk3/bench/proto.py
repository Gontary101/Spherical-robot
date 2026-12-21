"""Physics proof of the Mk3 architecture: the numbers Mk2 is limited by, on the sizing model."""
import math, os, sys, multiprocessing as mp
import numpy as np
H=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[os.path.join(H,'..'),os.path.join(H,'../sim'),os.path.join(H,'../control')]
import model as M, wbc as W, spec as S
DT=0.002
def make(world="",gravity=(0,0,-9.81),mu=0.9,pos=(0,0,0.297),**kw):
    r=M.Robot(M.build_xml(world,mu=mu,gravity=gravity,pos=pos,**kw)); c=W.WBC(r.mass)
    # deploy the arms to the ground first
    q=W.q_for_height(-S.R*1e-3+W.TR+0.004)
    for a in ("armF","armR"): r.d.qpos[r.jq[a]]=q
    return r,c
def run(r,c,T,cmd,log=None,**kw):
    n=int(T/DT)
    for k in range(n):
        s=r.state(); v,w=cmd(s)
        g=r.m.opt.gravity; r.apply(c.step(s,v,w,DT,g_x=g[0]*math.cos(s['yaw'])+g[1]*math.sin(s['yaw']),**kw)); r.step()
        if log is not None: log.append((s['t'],s['pos'][0],s['pos'][1],s['v'],s['w'],s['pitch'],s['roll'],r.tau[0],r.tau[1],r.tau[2],r.tau[3]))
    return r.state()
def stop(a):
    v0,mu=a; r,c=make(mu=mu); c.a_max=min(5.0,0.62*9.81*mu)
    run(r,c,2.5,lambda s:(v0,0)); s0=r.state(); L=[]; run(r,c,3.0,lambda s:(0,0),L); L=np.array(L)
    x=L[:,1]-s0['pos'][0]; k=np.argmax(np.abs(L[:,3])<0.02)
    return dict(v0=v0,mu=mu,v=round(s0['v'],2),dist=round(float(x[k]),3),t=round(L[k,0]-s0['t'],2),lurch=round(float((L[:200,3]-s0['v']).max()),3),
                creep=round(float(np.abs(x[k:]-x[k]).max()*1000),1),pitch=round(math.degrees(np.abs(L[:,5]).max()),1))
def grade(a):
    deg,mu,dirn=a; g=9.81; t=math.radians(deg)
    gr=(-g*math.sin(t)*math.cos(dirn),-g*math.sin(t)*math.sin(dirn),-g*math.cos(t))
    r,c=make(gravity=gr,mu=mu); run(r,c,1.0,lambda s:(0,0)); L=[]; p0=r.state()['pos'].copy()
    run(r,c,4.0,lambda s:(0.8,0),L); up=r.state()['pos'][0]-p0[0]
    run(r,c,0.8,lambda s:(0,0)); p1=r.state()['pos'].copy(); run(r,c,5.0,lambda s:(0,0.5)); p2=r.state()['pos']
    return dict(deg=deg,mu=mu,climbed=round(float(up),2),turn_drift_mm=round(1000*float(np.linalg.norm(p2[:2]-p1[:2])),1),pitch=round(math.degrees(r.state()['pitch']),1))
if __name__=="__main__":
    with mp.Pool(4) as p:
        A=p.map_async(stop,[(1.0,.9),(2.0,.9),(4.0,.9),(2.0,.6),(2.0,.3)]); B=p.map_async(grade,[(8,.9,0),(12,.9,0),(20,.9,0),(25,.9,0),(30,.9,0),(12,.6,0)])
        for x in A.get(): print(x)
        for x in B.get(): print(x)
