"""opt3.py up rise tread init.npy[,init2.npy] out.npy minutes [w0= w1= pop= scen= fl= sig= seed= n= J= name=value ...]: CMA-ES in full MuJoCo (edge law of the tyres included), scen single edges and fl whole flights
per candidate, J processes, new random stairs, masses and sensor errors every generation"""
import time,sys,re; from roll import *; import multiprocessing as mp
if os.environ.get('PLANAR'):
    from plan import PFlight as Flight
    def fix(o): o=o.copy(); o[37]=o[34]; o[34]=0.; o[41]=o[28] if o[39]<o[28] else 0.; return o
else: fix=lambda o: o
K=dict(a.split('=') for a in sys.argv if "=" in a); A=[a for a in sys.argv[1:] if '=' not in a]; rise,tread,ini,outf,mins=float(A[1])*1e-3,float(A[2])*1e-3,A[3],A[4],float(A[5])
g_=lambda k,d: type(d)(K.pop(k,d)); w,w1,ramp,pop,ns,nf,sig,seed,N_,J_=g_('w0',.5),g_('w1',1.),g_('ramp',25.),g_('pop',24),g_('scen',6),g_('fl',2),g_('sig',.3),g_('seed',1),g_('n',7),g_('J',2)
nk=C.NK; src=open(os.path.join(HERE,'opt2.py')).read(); exec(src[src.index('T_SC='):src.index('DW=dict')].replace('DN','False')); UP.update(cn=(250,0,2500),ae=(.04,-.17,.05),a_rel=(.08,-.16,.95),a_rr=(.06,0,.7),kg=(20,0,300))
Q=[UP[k] for k in GN]; SC,LO,HI=[np.array(t+[q[j] for q in Q],float) for j,t in enumerate((T_SC,T_LO,T_HI))]
rng=np.random.default_rng(seed); x0=np.atleast_2d(C.grow(np.load(ini)))[1 if len(np.atleast_2d(np.load(ini)))>1 else 0].copy()
for k,v in K.items(): x0[4*nk+GN.index(k)]=float(v)
D=len(x0); full=lambda P: np.repeat(P[None],3,0)
cap=lambda x,m=4.: (lambda y: y if y<m/2 else m/2+m/3*math.log(2*y/m))(max(x,0.))
def scen(w,whole):
    i=int(rng.choice([1,2,3,N_-2,N_-1,N_],p=[.2,.16,.14,.14,.14,.22])); u=rng.uniform
    return 0 if whole else i,int(rng.integers(1<<30)),w,dict(dx=u(-.06,.0),phi=u(-.1,.5))
def pen(r,e):
    "over the limits of the parts, with some room. e: edges crossed or tried"
    return (cap(3.*r[42]/e,14)+cap(12*(r[34]*1e3-.08),3)+cap(r[17]*3000)+cap((.004-r[31])*1000*.5)+cap((max(r[18],r[19])-380)/40)+cap((max(r[24],r[25])-50)/8)+cap((r[30]-270)/30)+cap((r[41]-700)/100)+cap(2*(r[37]-.3),1.)
        +cap(5*(r[2]-1.05))+cap(4*(-.5-r[3]))+cap(3*(r[4]-.08)/.1)+.02*sum(r[5:9])+min(10*r[13]/e,4.))
def job(a):
    P,(i,sd,w_,c)=a; f=Flight(rise,tread,n=N_,jitter=.005*w_,seed=sd); f.sample(np.random.default_rng(sd),w_)
    if i==0:
        r,_=f.run(full(P),T=80.,tmax=9.); r=fix(r); v=-10*min(r[0]+r[12],N_)/N_-6*(r[10]==0)+.05*(r[1]-20)+.7*r[11]+pen(r,max(r[0],1.)); return v if v==v else 30.
    if i>1: f.at(i,**c)
    r,_=f.run(full(P),T=10.+4*(i==1),imax=i if i<f.n else 99,i0=i,maxtry=0,tmax=5.5+4*(i==1)); r=fix(r)
    v=-10*min(r[0]-(i-1)+min(r[12],1.),1.)-6*(r[10]==0)+.35*(r[1]-3-2.5*(i==1)-2*(i==f.n))+pen(r,1.); return v if v==v else 30.
if __name__=='__main__':
    mu_=pop//2; ww=math.log(mu_+.5)-np.log(np.arange(1,mu_+1)); ww/=ww.sum(); me=1/(ww**2).sum()
    cc=(4+me/D)/(D+4+2*me/D); cs=(me+2)/(D+me+5); c1=2/((D+1.3)**2+me); cmu=min(1-c1,2*(me-2+1/me)/((D+2)**2+me)); c1*=2; cmu=min(.6,cmu*2.5)
    ds=1+2*max(0,math.sqrt((me-1)/(D+1))-1)+cs; pc=np.zeros(D); ps=np.zeros(D); CC=np.eye(D); chi=math.sqrt(D)*(1-1/(4*D)+1/(21*D*D)); m=np.zeros(D); g=0
    f=Flight(rise,tread,n=N_); f.sample(np.random.default_rng(0),0.); f.run(full(x0),T=.02); pool=mp.get_context('fork').Pool(J_); t0=time.time()                                         # compiled once
    def costs(Ps,sc):
        v=np.array(pool.map(job,[(p,s) for s in sc for p in Ps],chunksize=1)).reshape(len(sc),len(Ps)).T; q=max(1,len(sc)//3); return .65*v.mean(1)+.35*np.sort(v,1)[:,-q:].mean(1),v
    while time.time()-t0<mins*60:
        if g%5==0: ew,BB=np.linalg.eigh(CC); ew=np.sqrt(np.maximum(ew,1e-10))
        sc=[scen(w,q>=ns) for q in range(ns+nf)]; Y=(rng.normal(size=(pop,D))*ew)@BB.T; Y[0]=0.
        Ps=np.clip(x0+(m+sig*Y)*SC,LO,HI); F,V=costs(Ps,sc); k=np.argsort(F); yw=ww@Y[k[:mu_]]; me_=V[0]
        m=(np.clip(x0+(m+sig*yw)*SC,LO,HI)-x0)/SC
        ps=(1-cs)*ps+math.sqrt(cs*(2-cs)*me)*(BB@((BB.T@yw)/ew)); hs=np.linalg.norm(ps)/math.sqrt(1-(1-cs)**(2*(g+1)))<(1.4+2/(D+1))*chi
        pc=(1-cc)*pc+hs*math.sqrt(cc*(2-cc)*me)*yw; CC=(1-c1-cmu)*CC+c1*np.outer(pc,pc)+cmu*(Y[k[:mu_]].T*ww)@Y[k[:mu_]]
        sig=min(max(sig*math.exp(cs/ds*(np.linalg.norm(ps)/chi-1)),.06),.9); g+=1; solved=np.mean(me_<-6)
        if solved>=.6 and w<w1: w=min(w1,w+1/ramp)
        np.save(outf,full(np.clip(x0+m*SC,LO,HI)))
        if g%5==0 or g<3: print('g %3d %4.0fs w %.2f sig %.3f best %.2f med %.2f mean-par %.2f ok %.2f | %s'%(g,time.time()-t0,w,sig,F.min(),np.median(F),F[0],solved,' '.join('%d:%.0f'%(s[0],j) for s,j in zip(sc,me_))),flush=True)
