# quick.py "sc/ep" ...: kinematic episodes (seed 500), one line each: result, guard stops, void cells
import sys; import os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import bench, numpy as np
for a in sys.argv[1:]:
    sc,ep=a.rsplit('/',1); K=[0,0,0]
    def hook(w,sim,au):
        K[2]+=w.peds is None and au.tracker is not None and bool(au.tracker.people())      # somebody where there is nobody
        K[0]=au.kept; T=au.terrain; K[1]=max(K[1],int((T.tall&~T.known).sum()))
    r=bench.episode(sc,int(ep),int(os.environ.get("SEED",500)),True,hook); print('%-28s %s t %.1f path %.1f/%.1f stopped by the guard %.1f s, void cells %d, ghosts %.1f s %s'%(a,r['failure'] or 'ok',r['time'],r['path'],r['geo0'] or 0,K[0]/10,K[1],K[2]/10,r.get('hit','')),[ (q['t'],q['why'][:40]) for q in r['log'] if q['state'] in('recover','touch','sensors','search')][:6],{k:v for k,v in r['ms'].items()},flush=True)
