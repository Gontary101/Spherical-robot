# flight.py sc/ep: where and why the no-stairs rule closes cells
import sys; import os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import bench, numpy as np, math, planner
from planner import CELL
sc,ep=sys.argv[1].rsplit('/',1); T1=float(sys.argv[2]); last=[-9,None]
class Stop(Exception): pass
def hook(w,sim,au):
    T=au.terrain
    s=au.why
    key=(s.get('state'),s.get('why','')[:45])
    if key!=last[1] or sim.t-last[0]>3:
        last[:]=[sim.t,key]
        p=sim.plane_xy(); i,j=np.nonzero(T.tall&T.close&(T.edge>0)); X=T.m.org[0]+(j+.5)*CELL; Y=T.m.org[1]+(i+.5)*CELL
        # heights there according to the truth
        n=len(i); st='' if not n else 'x %.2f..%.2f y %.2f..%.2f'%(X.min(),X.max(),Y.min(),Y.max())
        print('%5.1f (%.2f %.2f %4.0f) %s | flight cells %d %s'%(sim.t,*p,math.degrees(sim.s['yaw']),key,n,st), [ (round(float(X[k]),2),round(float(Y[k]),2),round(float(T.edge[i[k],j[k]]),3),round(math.degrees(T.phi[i[k],j[k]]))) for k in range(0,n,max(1,n//5))],flush=True)
    if sim.t>T1: raise Stop
try: r=bench.episode(sc,int(ep),500,True,hook); print(r['failure'],r['time'])
except Stop: pass
