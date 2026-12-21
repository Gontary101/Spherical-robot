import math, os, sys, multiprocessing as mp
import numpy as np
H=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[os.path.join(H,'..'),os.path.join(H,'../sim'),os.path.join(H,'../control')]
import model as M, wbc as W, climb as C, spec as S
DT=0.002
def boxes(steps):
    """steps: list of (x0, x1, top)"""
    return "".join(f'<geom type="box" pos="{(a+b)/2} 0 {t/2}" size="{(b-a)/2} 1.2 {t/2}" friction="0.9 0.01 0.001" rgba=".6 .5 .4 1"/>' for a,b,t in steps)
def hfun(steps):
    def h(x,y):
        x=np.asarray(x,float); z=np.zeros(x.shape)
        for a,b,t in steps: z=np.where((x>=a)&(x<=b),np.maximum(z,t),z)
        return z
    return h
def go(a):
    name,steps,v,mu,T,goal=a
    r=M.Robot(M.build_xml(boxes(steps),mu=mu)); c=W.WBC(r.mass); f=getattr(C,os.environ.get('FOOT','Climber'))(hfun(steps))
    q=W.q_for_height(-S.R*1e-3+W.TR+0.004)
    for n in ("armF","armR"): r.d.qpos[r.jq[n]]=q
    pk=np.zeros(4); pt=0; ok=False
    for k in range(int(T/DT)):
        s=r.state()
        tau=c.step(s,v,0.0,DT,**f.update(s,v,DT))
        r.apply(tau); r.step(); pk=np.maximum(pk,np.abs(r.tau)); pt=max(pt,abs(s['pitch']))
        if s['pos'][0]>goal: ok=True; break
        if abs(s['roll'])>1.2 or abs(s['pitch'])>1.3: break
    s=r.state()
    return name,mu,v,ok,round(s['t'],1),'x %.2f z %.3f pitch %.0f'%(s['pos'][0],s['pos'][2],math.degrees(s['pitch'])),'max pitch %.0f'%math.degrees(pt),'peak',pk.round(0).tolist()
def stairs(rise,run,n,x0=1.0): return [(x0+i*run,x0+n*run+2.0,(i+1)*rise) for i in range(n)]
if __name__=="__main__":
    jobs=[(f"step {h}",[(1.0,4.0,h/1000)],0.35,mu,9.0,1.9) for h in (60,100,140,170,200) for mu in (.9,.7)]
    jobs+=[(f"stairs {int(r*1000)}x{int(t*1000)}",stairs(r,t,6),0.3,mu,20.0,1.0+6*t+.4) for r,t in ((.15,.30),(.17,.28)) for mu in (.9,.7)]
    with mp.Pool(4) as p:
        for x in p.imap(go,jobs): print(x)
