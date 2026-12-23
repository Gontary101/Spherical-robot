# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"at every lift of the rear arm in a crossing: speed, pitch, pitch rate; highest pitch afterwards; did this crossing end in the way back? (only to describe the proof's failures, changes nothing). lifts.py p1 33000 33123 writes lifts_p1_33000.npy here: seed, step, time, x from the riser, speed, pitch, pitch rate, highest pitch after it, 1 = ended in the way back, speed scale, code, mass, tries"
import sys,os; HERE_=os.path.dirname(os.path.abspath(__file__))+'/../'; sys.path.insert(0,HERE_); st,lo,hi=sys.argv[1],int(sys.argv[2]),int(sys.argv[3])
os.environ['MUR']='.6,.9' if st=='n' else '.66,.75'
if st in ('p2','p4'): os.environ['LOAD']='4'
from roll import *
P=C.grow(np.atleast_2d(np.load(next(p for p in (HERE_+'cma1.npy',HERE_+'tables/cma1.npy') if os.path.exists(p))))); P=np.repeat(P,3,0) if len(P)==1 else P; out=[]
for sd in range(lo,hi):
    f=Flight(.1286,.32,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); o,R=f.run(P,T=80.,rec=16000); R=R[R[:,18]>0]
    if o[10]==12: continue
    i=0
    for a in range(1,len(R)):
        p,q=R[a-1],R[a]
        if p[23]==1 and q[23]==1 and p[26]==2 and q[26]==0 and q[35]==0:
            b=a
            while b<len(R)-1 and R[b,23]==1 and R[b,24]==q[24]: b+=1
            out.append([sd,q[24],q[18],q[0]-f.Xr[min(int(q[24]),7)],q[3],q[6],q[7],R[a:b+1,6].max(),float(R[a:b+1,35].max()>0),f.nb[2],o[10],f.par['mass'],q[32]])
np.save('lifts_%s_%d.npy'%(st,lo),np.array(out)); print(st,lo,len(out))
