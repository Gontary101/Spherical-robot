"""Falls: drop the stowed robot in random orientations from 0.3 m, let it settle, then let it get up by itself."""
import math, os, sys, multiprocessing as mp
import numpy as np
H=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[os.path.join(H,'..'),os.path.join(H,'../sim'),os.path.join(H,'../control')]
import model as M, recover as RC
def go(a):
    seed,mu,passive=a; rng=np.random.default_rng(seed); r=M.Robot(M.build_xml(pos=(0,0,0.597),mu=mu))
    q=rng.normal(size=4); r.d.qpos[3:7]=q/np.linalg.norm(q); r.d.qvel[:2]=rng.uniform(-1,1,2)
    g=RC.GetUp(); t=None
    for k in range(5000 if passive else 7500):
        s=r.state()
        if passive or k<250: r.apply(np.zeros(4))
        else:
            T,ok=g.step(s,.002); r.apply(T)
            if ok: t=k*.002; break
        r.step()
    s=r.state(); return math.degrees(s['lean']),math.degrees(s['swing']),t
if __name__=="__main__":
    with mp.Pool(4) as p:
        X=p.map(go,[(s,.9,True) for s in range(100)])
        print(f"motors off: {sum(abs(x[0])<5 for x in X)}/100 back on both tyres in 10 s; others lean", [round(x[0]) for x in X if abs(x[0])>=5])
        for mu in (.9,.4):
            X=p.map(go,[(s,mu,False) for s in range(100)]); t=[x[2] for x in X if x[2] is not None]
            print(f"motors on, mu {mu}: upright and still {len(t)}/100, time from drop: median {np.median(t):.1f} s, max {max(t):.1f} s; failed (lean, swing)", [(round(x[0]),round(x[1])) for x in X if x[2] is None])
