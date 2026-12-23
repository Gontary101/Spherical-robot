# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""hold.py table seed0 n [time|cross] [out.npy]: seeds upward until n climbs have begun. somebody steps onto the stairs, the robot is asked to stop (StairClimber.hold) and may go on 10 s later. time: at any moment of the climb after the friction test; cross: in the middle of a crossing,
steps 1 to 7, anywhere between its start and the top. HOLD0=1: the same climbs, nobody asks. STAND=600: may go on after 600 s. Printed: how long and how far until it stands in a notch on both arms, how much it moves while it waits, and every limit of cl.py over the whole climb"""
import sys,os; sys.path.insert(0,sys.path[0]+'/..'); from cl import *; from roll import *
P=C.grow(np.atleast_2d(np.load(sys.argv[1]))); P=np.repeat(P,3,0) if len(P)==1 else P; s0,n=int(sys.argv[2]),int(sys.argv[3]); how=sys.argv[4] if len(sys.argv)>4 else 'time'; W=[]; bad={}
begun=0
for sd in range(s0,s0+10*n):
    if begun==n: break
    f=Flight(.1286,.32,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); g=np.random.default_rng([sd,7]); u=g.uniform(); f.nb[29]=.2+25.*u if how=='time' else -(int(g.integers(1,8))+min(max(u,.02),.98)); f.nb[30]=0. if os.environ.get('HOLD0') else float(os.environ.get('STAND','10'))
    o,_=f.run(P,T=90.+float(os.environ.get('STAND','10')))
    W.append(np.r_[o,sd,f.par['mu'],f.par['load'],f.nb[29]])
    if o[10]==12: print(sd,'refused at the bottom, mu %.2f'%f.par['mu']); continue
    begun+=1; b=judge(o)[1]; x=why(o) if o[10]!=0 else ','.join(b); bad[x]=bad.get(x,0)+1; k=int(o[88])
    print('%d asked %-26s | stands after %.1f s, %+.0f mm along, moves %.0f mm while it waits | %s %d+%.2f ways back %d | tread %4.0f tip %4.0f wheel %4.0f body %.1f over %.2f | mu %.2f load %d %s'%(sd,'step %d, %s'%(k//10,'crossing, %.0f %% done'%(100*(1-(-f.nb[29]-int(-f.nb[29])))) if how!='time' else ('in the notch','crossing')[k%10]) if k else 'after the top',
        o[80],o[81]*1e3,o[89]*1e3,'BAD' if o[10] else 'out' if b else 'ok ',o[0],o[12],o[11],o[41],max(o[18:20]),o[30],o[17]*1e3,max(o[60],o[35])*1e3,f.par['mu'],f.par['load'],x),flush=True)
W=np.array(W)
if len(sys.argv)>5: np.save(sys.argv[5],W)
rf=int((W[:,10]==12).sum()); W=W[W[:,10]!=12]; s=W[(W[:,88]>0)&(W[:,80]>=0)]
print('COUNT asked %d, stood %d (the rest was on the landing or did not get there) | after s: median %.1f most %.1f | along mm: median %.0f most %.0f, back most %.0f | moved while it waited, most %.0f mm'%((W[:,88]>0).sum(),len(s),*((np.median(s[:,80]),s[:,80].max(),1e3*np.median(s[:,81]),1e3*s[:,81].max(),1e3*s[:,81].min(),1e3*s[:,89].max()) if len(s) else [0]*6)))
print('COUNT refused %d, begun %d, to the end %d, inside every limit %d | %s'%(rf,len(W),(W[:,10]==0).sum(),bad.get('',0),bad))
