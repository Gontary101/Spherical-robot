import sys,math,time,numpy as np
sys.path[:0]=['/home/user/Spherical-robot/mk3/'+x for x in ('demo','sim','control','bench','demo/world','')]
import campus as C, model as M, lowlevel as LL, mujoco
from record import Recorder
T=float(sys.argv[1]) if len(sys.argv)>1 else 9
G=C.geoms(); r=C.robot(G,pos=(float(sys.argv[2]) if len(sys.argv)>2 else 1.0,-.6,(.297 if len(sys.argv)<3 else .417))); h=C.height(G); c=LL.LowLevel()
for n in ("armF","armR"): r.d.qpos[r.jq[n]]=2.3
import wbc as W
q=W.q_for_height(-.295+W.TR+.004)
for n in ("armF","armR"): r.d.qpos[r.jq[n]]=q
rec=Recorder(r,G); t0=time.time()
b=mujoco.mj_name2id(r.m,mujoco.mjtObj.mjOBJ_BODY,"ball0")
if b>=0:
    a=r.m.body_dofadr[b]; r.d.qvel[a:a+3]=[-1.2,-1.0,0]
for k in range(int(T*500)):
    s=r.state(); r.apply(c.step(s,.8 if k>400 else 0,0,.002,h)); r.step(); t=k*.002
    if k%8==0: rec.tick(people=[(7.7-1.2*t,-2.4,.12,math.pi,1.2),(7.05,-3.0,.12,2.0,0)],path=[[x,-.6,float(h(x,-.6))] for x in np.arange(1.2,9.5,.1)] if k==0 else None,goal=(6.2,-.6,.12) if k==0 else None,s=s)
    if k%500==0: print(round(t,1),c.mode,c.blocked,r.d.xpos[r.m.body("base").id].round(3),r.d.xpos[b].round(2),round(time.time()-t0),flush=True)
print(rec.save('/home/user/Spherical-robot/mk3/demo/rec/filmtest.json'))
