import sys,math,time,numpy as np
sys.path[:0]=['/home/user/Spherical-robot/mk3/'+x for x in ('demo','sim','control','bench','demo/world','')]
import campus as C, worlds, lowlevel as LL
from record import Recorder
T=float(sys.argv[1]); x0=float(sys.argv[2]); y0=float(sys.argv[3]); v=float(sys.argv[4]); out=sys.argv[5]
G=C.geoms(); h=C.height(G); r=C.robot(G,pos=(x0,y0,.4)); worlds.place(r,h,x0,y0,0.0); c=LL.LowLevel(); rec=Recorder(r,G); t0=time.time()
for k in range(int(T*500)):
    s=r.state(); t=k*.002; r.apply(c.step(s,v if t>.6 else 0,0,.002,h)); r.step()
    if k%4==0: rec.tick(people=[(4.95,1.35-1.25*(t-4.8),.12,-math.pi/2,1.25)],path=[[x,y0,float(h(x,y0))] for x in np.arange(x0,9.5,.05)] if k==0 else None,s=s)
    if k%250==0: print(round(t,1),c.mode,c.blocked,r.d.xpos[r.m.body('base').id].round(3),'pitch',round(math.degrees(s['pitch']),1),round(time.time()-t0),flush=True)
print('deepest mm',1e3*r.deepest,rec.save(out))
