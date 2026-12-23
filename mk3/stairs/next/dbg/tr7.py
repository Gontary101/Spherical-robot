# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"tr7.py seed[:high] ...: every way back: what the crossing before it was like, from 1.2 s before the turn"
import sys; import os
from roll_p import *
P=np.load('cma1.npy')
for q in sys.argv[1:]:
    sd=int(q); f=Flight(.1286,.32,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); o,R=f.run(P,T=80.,rec=60000); R=R[R[:,33]>0]; dt=R[1,33]-R[0,33]
    print('=== %d %s'%(sd,WHY[int(o[10])] or 'to the end'),{k:round(v,3) for k,v in f.par.items()},'steps',o[0],'back',o[11],flush=True)
    A=np.array([math.asin(max(min((f.Xr[min(int(r[31]),7)]+C.RN-r[0])/C.RE,1),-1)) for r in R]); m=R[:,32]==1; t=R[:,33]
    # turns: the smallest a of a crossing that does not end over the top
    j=0
    while j<len(R):
        if not m[j]: j+=1; continue
        e=j
        while e<len(R) and m[e]: e+=1
        if e<len(R) and R[e,31]<=R[j,31] or e>=len(R):
            k=j+int(np.argmin(A[j:e])); print('-- step %d: turned at a %.0f deg, t %.2f'%(R[j,31],A[k]*57.3,t[k]))
            for w in range(max(k-int(.9/dt),j),min(k+int(1.0/dt),len(R)),int(.04/dt)):
                r=R[w]; i=int(r[31]); aF=C.STOW-r[12]+r[6]; aR=C.STOW-r[13]-r[6]
                print('%.2f p%d %d%d%d a %3.0f v %+.2f (1.72a %.2f) pitch %+3.0f om %+.2f | cF %4.0f arm %+3.0f | cR %4.0f arm %+3.0f | T %4.0f F %3.0f R %3.0f | slip %+.2f'%(r[33],i,r[32],r[34],r[35],A[w]*57.3,r[3],1.72*A[w],r[6]*57.3,r[7],np.linalg.norm(r[124:127]+r[127:130]),aF*57.3,np.linalg.norm(r[130:133]+r[133:136]),aR*57.3,r[19]+r[20],r[21],r[22],(r[16]+r[17])/2*C.R-math.copysign(math.hypot(r[3],r[5]),r[3])))
        j=e
