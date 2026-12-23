# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"what the bad climbs have in common: errors drawn, and each change of step / mode (only to describe)"
import sys,os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))+'/..')
sd,ld,mur=sys.argv[1].split(':'); os.environ['MUR']=mur
if ld!='-': os.environ['LOAD']=ld
from roll import *
P=C.grow(np.atleast_2d(np.load(os.path.dirname(os.path.abspath(__file__))+'/../tables/cma1.npy'))); P=np.repeat(P,3,0) if len(P)==1 else P; sd=int(sd)
f=Flight(.1286,.32,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); o,R=f.run(P,T=80.,rec=16000); R=R[R[:,18]>0]
print('== %d %s mass %.1f mu %.2f | speed scale %+.4f'%(sd,WHY[int(o[10])],f.par['mass'],f.par['mu'],f.nb[2]))
last=None
for r in R:
    k=(int(r[24]),int(r[23]),int(r[35]),int(r[32]),int(r[25]),int(r[26]))
    if k!=last and (len(sys.argv)<3 or float(sys.argv[2])<=r[18]):
        print('%.2f s step %d mode %d way back %d tries %d front %d rear %d | x-Xr %+.3f z-H %+.3f v %+.2f phi %+.2f om %+.2f'%(r[18],*k,r[0]-f.Xr[min(k[0],7)],r[2]-f.Hr[max(k[0]-1,0)],r[3],r[6],r[7]))
    last=k
