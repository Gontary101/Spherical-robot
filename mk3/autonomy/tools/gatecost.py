"""What the last check before the controller (stack._gate) costs and brings: the same kinematic episodes with and without it.
    gatecost.py "<scenario>" <seed0> <first> <n> [1|0|10]: with, without, both"""
import sys; import os; sys.path.insert(0,os.environ.get('AUT',os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')))
import numpy as np, math, bench, fast
from planner import ARMS,BALL
A=np.array(ARMS); sc,seed,first,n=sys.argv[1],*map(int,sys.argv[2:5]); modes=sys.argv[5] if len(sys.argv)>5 else '10'; T={m:[] for m in modes}
for k in range(first,first+n):
    for m in modes:
        M=dict(q=None,low=9.,own=0.,worst=0.,near=0.,n=0); N=[None]
        def hook(w,sim,au):
            if m=='0': au._gate=lambda a,b,way=None: (a,b)
            N[0]=au; q=(*sim.plane_xy(),sim.s['yaw']); D=[o['p'][:2].copy() for o in w.peds.dyn] if w.peds else []; r=getattr(w.peds,'dyn',None) and .25
            g=lambda q,p: fast.gap(q[0],q[1],math.cos(q[2]),math.sin(q[2]),p[0],p[1],r,BALL,A)[0]
            if M['q'] is not None:
                for i,p in enumerate(M['p']):
                    x,y=g(M['q'],p),g(q,p); M['low']=min(M['low'],g(q,D[i]))
                    if min(x,y)<.25: M['o'][i]=min(M['o'][i]+y-x,0.); M['worst']=min(M['worst'],M['o'][i]); M['near']+=.1
                    else: M['o'][i]=0.
            else: M['o']=[0.]*len(D)
            M['q'],M['p']=q,D
        r=bench.episode(sc,k,seed,True,hook); au=N[0]; T[m].append((r['success'],r['time'],M['worst'],M['low'],r['failure']))
        print('%s/%d %s %-10s t %5.1f/%.0f  v %.2f  nearest %5.2f m, own motion below 0.25 m %4.0f mm, slowed %.1f s, walls %d  %s'%(sc[:12],k,'gate' if m=='1' else 'none',r['failure'] or 'ok',r['time'],r.get('tmax',0) or 0,r['v_mean'],M['low'],1e3*M['worst'],au.slowed,au.walled,r.get('hit') or ''),flush=True)
for m in modes:
    S=T[m]; ok=[a[1] for a in S if a[0]]; print('gate' if m=='1' else 'none','%d of %d, mean time of those %.1f s, moved nearer below 0.25 m in %d, nearest %.2f'%(len(ok),len(S),np.mean(ok) if ok else 0,sum(a[2]<-.02 for a in S),min(a[3] for a in S)),flush=True)
if len(modes)==2:
    d=[a[1]-b[1] for a,b in zip(T[modes[0]],T[modes[1]]) if a[0] and b[0]]; print('longer with the gate by %.1f s on the mean of %d (median %.1f)'%(np.mean(d),len(d),np.median(d)))
