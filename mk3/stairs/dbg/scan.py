import sys,itertools; D=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))+'/'; sys.path.insert(0,D)
from roll import *; P0=np.load(sys.argv[1]); k0=4*C.NK; ix=lambda n:k0+GB.index(n)
grid=eval(sys.argv[2]); sds=range(700,700+int(sys.argv[3]))
print('table',P0[0,:27].round(2))
for vals in itertools.product(*grid.values()):
    P=P0.copy()
    for n,v in zip(grid,vals):
        if n=='phi0': P[0,26]=v; P[0,25]=max(v,P[0,25]-.2) if v<.3 else P[0,25]
        elif n=='v0_': P[0,:9]=v
        else: P[0,ix(n)]=v
    S=[]
    for sd in sds:
        f=Back(.1286,.32,n=4,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); f.at(3,dx=-.03,phi=.1,v=-.1); o,R=f.run(P,T=12.,imax=3,i0=3,maxtry=0,tmax=9.,rec=9000)
        on=np.flatnonzero((R[:,23]==1)&(R[:,24]==3)&(R[:,26]==1)&(R[:,37]>.15)); en=np.flatnonzero(R[:,24]==2)
        l=R[on[0]] if len(on) else np.full(44,np.nan); e=R[en[0]] if len(en) else np.full(44,np.nan)
        S.append([math.degrees(l[37]),l[3],l[7],math.degrees(l[6]),e[3],e[5],math.degrees(e[6]),o[4]*57.3,o[39],o[41],o[10]==0])
    S=np.array(S); print(' '.join('%s=%g'%(n,v) for n,v in zip(grid,vals)),'| rear leg down at a %.0f v %+.2f om %+.1f pitch %.0f | arrives v %+.2f vz %+.2f pitch %.0f | lean %.0f edge %.0f tread %.0f ok %.1f'%tuple(np.nanmedian(S[:,:10],0).tolist()+[S[:,10].mean()]),flush=True)
