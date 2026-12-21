"""Falls: drop the stowed robot in random orientations from 0.3 m, let it settle, then let it get up by itself."""
import math, os, sys, multiprocessing as mp
import numpy as np
H=os.path.dirname(os.path.abspath(__file__)); sys.path[:0]=[os.path.join(H,'..'),os.path.join(H,'../sim'),os.path.join(H,'../control')]
import model as M, recover as RC
def go(a):
    seed,mu=a; rng=np.random.default_rng(seed); r=M.Robot(M.build_xml(pos=(0,0,0.597),mu=mu))
    q=rng.normal(size=4); r.d.qpos[3:7]=q/np.linalg.norm(q); r.d.qvel[:2]=rng.uniform(-1,1,2)
    r.step(2500); rest=math.degrees(abs(r.state()['roll'])); g=RC.GetUp(); t=None
    for k in range(5000):
        s=r.state(); T,ok=g.step(s,.002); r.apply(T); r.step()
        if ok: t=k*.002; break
    s=r.state(); return rest,t,math.degrees(abs(s['roll']))
if __name__=="__main__":
    with mp.Pool(4) as p:
        for mu in (.9,.5):
            X=p.map(go,[(s,mu) for s in range(60)])
            ok=[x for x in X if x[1] is not None]
            print(f"mu {mu}: rested leaning {np.median([x[0] for x in X]):.0f} deg (median); got up {len(ok)}/60, time median {np.median([x[1] for x in ok]) if ok else -1:.1f} s max {max([x[1] for x in ok]) if ok else -1:.1f} s; failed at {[round(x[2]) for x in X if x[1] is None][:8]}")
