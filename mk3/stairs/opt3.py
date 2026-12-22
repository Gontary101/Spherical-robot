"""opt3.py up|down|back rise tread init.npy[,init2.npy] out.npy minutes [w0= w1= pop= scen= fl= sig= seed= n= J= name=value ...]: CMA-ES in full MuJoCo (edge law of the tyres included), scen single edges and fl whole flights
per candidate, J processes, new random stairs, masses and sensor errors every generation"""
import time,sys,re; from roll import *; import multiprocessing as mp
if os.environ.get('PLANAR'):
    from plan import PFlight as Flight, PDown as Down
    def fix(o): o=o.copy(); o[37]=o[34]; o[34]=0.; o[41]=o[28] if o[39]<o[28] else 0.; return o
else: fix=lambda o: o
K=dict(a.split('=') for a in sys.argv if "=" in a); A=[a for a in sys.argv[1:] if '=' not in a]; DN=A[0]=='down'; BK=A[0]=='back'; NM=GB if BK else GD if DN else GN; F_=Back if BK else Down if DN else Flight; rise,tread,ini,outf,mins=float(A[1])*1e-3,float(A[2])*1e-3,A[3],A[4],float(A[5])
g_=lambda k,d: type(d)(K.pop(k,d)); ONLY=K.pop('only',''); w,w1,ramp,pop,ns,nf,sig,seed,N_,J_=g_('w0',.5),g_('w1',1.),g_('ramp',25.),g_('pop',24),g_('scen',6),g_('fl',2),g_('sig',.3),g_('seed',1),g_('n',7),g_('J',2)
nk=C.NK; src=open(os.path.join(HERE,'opt2.py')).read(); exec(src[src.index('T_SC='):src.index('Q=[(DW if DN')].replace('DN',str(DN))); UP.update(cn=(250,0,2500),ae=(.04,-.17,.05),a_rel=(.08,-.16,.95),a_rr=(.06,0,.7),kg=(20,0,300))
BW=dict(hold=(.008,.015,.07),kv=(40,40,600),kp=(20,10,300),kd=(4,2,40),kz=(200,0,2500),vz0=(.02,.02,.3),slow=(.1,.1,1),brk1=(5,5,60),brk2=(12,10,115),t_set=(.03,.03,.4),kpL=(30,10,350),kdL=(4,2,40),v0=(.04,.05,.4),pmax=(10,40,115),cz=(15,0,150),
    Nmax=(40,150,420),press=(6,8,60),lead=(1.,1.,20.),vprep=(.03,.04,.3),clr=(.006,.012,.08),one=(.2,0,1.2),lift=(8,10,80),kx=(1,1,10),shT=(.3,0,1.3),gain=(20,0,200),brkp=(20,10,250),phm=(.08,.4,1.1),ph0=(.08,.05,.8),kom=(3,0,30),cap=(.1,.6,1.7),nfu=(10,0,150))
Q=[(BW if BK else DW if DN else UP)[k] for k in NM]
if BK: T_SC[:]=[.04]*nk+[.12]*nk+[.1]*nk+[1e-6]*nk; T_LO[:]=[.03]*nk+[0]*nk+[-.2]*nk+[-1]*nk; T_HI[:]=[.8]*nk+[1.4]*nk+[1.]*nk+[1]*nk
if DN: T_SC[nk:3*nk]=[.12]*nk+[.07]*nk; T_LO[nk:3*nk]=[0]*nk+[.03]*nk; T_HI[nk:3*nk]=[1.4]*nk+[1.]*nk
SC,LO,HI=[np.array(t+[q[j] for q in Q],float) for j,t in enumerate((T_SC,T_LO,T_HI))]
rng=np.random.default_rng(seed); x0=np.atleast_2d(np.load(ini)); x0=x0 if DN else np.hstack([x0,np.repeat(SEEDB[None,x0.shape[1]:],len(x0),0)]) if BK else C.grow(x0); x0=x0[1 if len(x0)>1 else 0].copy()
for k,v in K.items(): x0[4*nk+NM.index(k)]=float(v)
# only=late: the table from the middle of the crossing on and the gains that act there; the rest stays as it is
I=np.arange(len(x0)) if not ONLY else np.array([r_*nk+j for r_,a_ in enumerate((3,4,3,3)) for j in range(a_,nk-(r_==2))]+[4*nk+NM.index(k) for k in 'delta a_rr kv kp kd kT cg lift kg amax cn kz ki v0 rl fd'.split()])
X0=x0.copy(); x0,SC,LO,HI=x0[I],SC[I],LO[I],HI[I]; D=len(x0)
def full(P): q=X0.copy(); q[I]=P; return np.repeat(q[None],3,0)
cap=lambda x,m=4.: (lambda y: y if y<m/2 else m/2+m/3*math.log(2*y/m))(max(x,0.))
def scen(w,whole):
    i=int(rng.choice([1,2,3,N_-2,N_-1,N_],p=[.2,.16,.14,.14,.14,.22])); u=rng.uniform
    return 0 if whole else i,int(rng.integers(1<<30)),w,dict(dx=u(.0,.02),phi=u(-.18,.05)) if DN else dict(dx=u(-.05,-.012),phi=u(-.05,.35),v=u(-.4,-.05)) if BK else dict(dx=u(-.06,.0),phi=u(-.1,.5))
def pen(r,e):
    "over the limits of the parts, with some room. e: edges crossed or tried"
    return (cap(3.*r[42]/e,14)+cap(12*(r[35]*1e3-.08),3)+cap(r[17]*3000)+cap((.004-r[31])*1000*.5)+cap((max(r[18],r[19])-380)/40)+cap((max(r[24],r[25])-50)/8)+cap((r[30]-270)/30)+cap((r[41]-700)/100)+cap(2*(r[37]-.3),1.)
        +cap(5*(r[2]-1.05))+cap(4*(-(1.1 if DN else .5)-r[3]))+cap(3*(r[4]-.08)/.1)+.02*sum(r[5:9])+min(10*r[13]/e,4.))
def job(a):
    P,(i,sd,w_,c)=a; f=F_(rise,tread,n=N_,jitter=.005*w_,seed=sd); f.sample(np.random.default_rng(sd),w_)
    if i==0:
        r,_=f.run(full(P),T=80.,tmax=9.); r=fix(r); v=-10*min(r[0]+r[12],N_)/N_-6*(r[10]==0)+.05*(r[1]-20)+.7*r[11]+pen(r,max(r[0],1.)); return v if v==v else 30.
    if BK:
        if i<f.n: f.at(i,**c)
        r,_=f.run(full(P),T=10.+4*(i in (1,f.n)),imax=i if i>1 else 0,i0=i,maxtry=0,tmax=5.5+4*(i in (1,f.n))); v=-10*min(r[0]-(f.n-i)+(min(r[12]/.95,1.) if r[0]==f.n-i else 0.),1.)-6*(r[10]==0)+.35*(r[1]-2-2.5*(i==f.n)-2*(i==1))+pen(r,1.); return v if v==v else 30.
    if i>1: f.at(i,**c)
    r,_=f.run(full(P),T=10.+4*(i==1),imax=i if i<f.n else 99,i0=i,maxtry=0,tmax=5.5+4*(i==1)); r=fix(r)
    v=-10*min(r[0]-(i-1)+min(r[12],1.),1.)-6*(r[10]==0)+.35*(r[1]-3-2.5*(i==1)-2*(i==f.n))+pen(r,1.); return v if v==v else 30.
if __name__=='__main__':
    mu_=pop//2; ww=math.log(mu_+.5)-np.log(np.arange(1,mu_+1)); ww/=ww.sum(); me=1/(ww**2).sum()
    cc=(4+me/D)/(D+4+2*me/D); cs=(me+2)/(D+me+5); c1=2/((D+1.3)**2+me); cmu=min(1-c1,2*(me-2+1/me)/((D+2)**2+me)); c1*=2; cmu=min(.6,cmu*2.5)
    ds=1+2*max(0,math.sqrt((me-1)/(D+1))-1)+cs; pc=np.zeros(D); ps=np.zeros(D); CC=np.eye(D); chi=math.sqrt(D)*(1-1/(4*D)+1/(21*D*D)); m=np.zeros(D); g=0
    f=F_(rise,tread,n=N_); f.sample(np.random.default_rng(0),0.); f.run(full(x0),T=.02); pool=mp.get_context('fork').Pool(J_); t0=time.time()                                         # compiled once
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
