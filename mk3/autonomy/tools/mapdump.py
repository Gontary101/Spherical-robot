# mapdump.py sc/ep t1,t2 x0,x1,y0,y1: characters: T tall, v void, E edge, . known, blank unknown, o planner path, R robot
import sys; import os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import bench, numpy as np, math
from planner import CELL
sc,ep=sys.argv[1].rsplit('/',1); TT=[float(x) for x in sys.argv[2].split(',')]; x0,x1,y0,y1=[float(x) for x in sys.argv[3].split(',')]
class Stop(Exception): pass
def hook(w,sim,au):
    if sim.t<TT[0]: return
    TT.pop(0); T=au.terrain; m=au.map
    xs=np.arange(x0,x1,.1); ys=np.arange(y1,y0,-.1)
    P=[q[:2] for q in au.field.path(au.pos[0],au.pos[1],au.yaw)]
    print('t %.1f pos %s yaw %.0f v %.2f'%(sim.t,au.pos.round(2),math.degrees(au.yaw),sim.s['v']),au.why, 'steps',[s[:6] for s in w.steps][:4])
    for y in ys:
        L=''
        for x in xs:
            i,j=m.idx(x+.025+np.array([0,.05,0,.05]),y+.025+np.array([0,0,.05,.05]))
            t,k,e=T.tall[i,j],T.known[i,j],T.edge[i,j]>0
            c='T' if (t&k).any() else 'v' if t.any() else 'E' if e.any() else '.' if k.any() else ' '
            if any(abs(p[0]-x-.05)<.05 and abs(p[1]-y-.05)<.05 for p in P): c='o'
            if abs(au.pos[0]-x-.05)<.06 and abs(au.pos[1]-y-.05)<.06: c='R'
            L+=c
        print('%6.2f |%s| %s'%(y,L,' '.join('%5.1f'%au.field.far_at((x,y)) for x in np.linspace(x0+.5,x1-.5,6))))
    # what each heading costs here
    print('value by heading',[round(float(au.field.value(au.pos[0],au.pos[1],a)),1) for a in np.linspace(-math.pi,math.pi,9)],flush=True)
    if not TT: raise Stop
try: bench.episode(sc,int(ep),500,True,hook)
except Stop: pass
