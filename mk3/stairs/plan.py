"""Planar twin of the robot on stairs, compiled: the same controllers, 10 times faster than MuJoCo. For the optimiser only; every result is checked in MuJoCo.
Coordinates: axle x z, nose-up pitch, world angles of the two arms, spin of the wheels. Contacts: tyres (power law of the tread), tip wheels (300 N/mm), Coulomb with bristles."""
from roll import *
KT,CT=5.0e5,200.; KB,CB=6.e4,150.                                      # tip normal, bristles

EX,EF=M.EDGE_X.copy(),M.EDGE_F.copy()
@njit(cache=True,fastmath=True,error_model="numpy")
def touch(x,z,r,X,H,n,down,cn):
    """contacts of a circle: rows of cn = (depth, nx, nz); 0: flat, 1: edge or riser"""
    cn[:]=0
    for i in range(n+1):                                               # treads
        if down: lo=X[i] if i>0 else -99.; hi=X[i+1]-.009 if i<n else 99.
        else: lo=X[i]+.009 if i>0 else -99.; hi=X[i+1] if i<n else 99.
        if lo<=x<=hi or (lo-r<x<hi+r and z>H[i] and False):
            d=r-(z-H[i])
            if d>cn[0,0] and d<.1: cn[0]=(d,0.,1.)
    for i in range(1,n+1):
        ex,ez,hl,sg=(X[i]-.009,H[i-1]-.009,H[i],1.) if down else (X[i]+.009,H[i]-.009,H[i-1],-1.)
        dx,dz=(x-ex)*sg,z-ez
        if dx>0:
            if dz>=0:
                q=math.hypot(dx,dz); d=r+.009-q
                if d>cn[1,0] and q>1e-9: cn[1]=(d,sg*dx/q,dz/q)
            elif z>hl-.02:
                d=r+.009-dx
                if d>cn[1,0]: cn[1]=(d,sg,0.)

@njit(cache=False,fastmath=True,error_model="numpy")
def prollout(q,u,bp,P,Xk,Hk,Xr,Hr,tl,n,M,T,dt,ns,nb,rec,out,goal,imax,i0,maxtry,tmax,down):
    """q: x z phi aF aR theta, u: their rates; bp: mass factor, base com x z, mu"""
    np.random.seed(int(nb[6])); lag=int(nb[4]); kf,bx,bz,mu,qi,qt,qd,qf,gF_,gR_,qw,qc,qm=bp; mt=min(mu,.85)*qm; Kc=KB*qc; Cc=CB if qc>0 else 1875.
    mem=np.zeros(24); mem[1]=i0
    if not down:
        if i0>1: mem[19]=Xk[i0-1]-Xr[i0-1]
        if i0>2: mem[20]=Xk[i0-2]-Xr[i0-2]
    tau=np.zeros(4); s=np.zeros(19); N=int(T/dt); sq=np.zeros(4); tq=np.zeros((16,4)); nr=0; uu=np.zeros(4); A=np.zeros((6,6)); b=np.zeros(6); cn=np.zeros((2,3)); br=np.zeros(4); ff=np.zeros((2,2)); fm=0.
    pk=np.zeros(n+2); air=np.zeros(2); vmin=9.; tye=0.; out[:]=0; out[3]=9; out[31]=9; prog=0.; tlast=0.; iold=i0; h=dt/ns; al=h*2*math.pi*15; al=al/(1+al)
    mw,iw,mb,ib,ma,ia=MW*kf,IW*kf,MB*kf,IB*kf*qi,MA*kf,IA*kf; g=9.81
    for k in range(N):
        phi,om=q[2],u[2]; dF,dR=om-u[3],-(u[4]+om); qF,qR=C.STOW-q[3]+phi,C.STOW-q[4]-phi
        s[0],s[2]=q[0],q[1]+nb[5]; s[3],s[5]=u[0]*(1+nb[2])+np.random.normal()*nb[3],u[1]+np.random.normal()*nb[3]
        s[6],s[7]=phi+nb[0],om; s[12],s[13],s[14],s[15]=qF,qR,dF,dR; s[16]=s[17]=u[5]+om; s[18]=k*dt
        cl=0 if mem[1]<2 else 2 if mem[1]>=n else 1
        if down: control_down(s,P[cl],mem,Xk,Hk,n,M,dt,tau)
        else: control(s,P[cl],mem,Xk,Hk,n,M,dt,tau)
        tq[k%16]=tau
        if k>=lag: uu[:]=tq[(k-lag)%16]
        else: uu[:]=0
        rj=(s[16],s[17],dF,dR)
        for j in range(4):
            wj=rj[j]; f=abs(wj)*60/(2*math.pi)*2; m=min(int(f),len(tl)-2); lim=tl[m]+(f-m)*(tl[m+1]-tl[m]) if f<len(tl)-1 else 0.
            if uu[j]*wj>0: uu[j]=clamp(uu[j],-lim,lim)
            uu[j]=clamp(uu[j],-120.,120.); sq[j]+=uu[j]**2; out[33]=max(out[33],abs(uu[j]))
        dty=dtp=0.
        for sub in range(ns):
            phi,om=q[2],u[2]; c,sn=math.cos(phi),math.sin(phi); cF,sF,cR,sR=math.cos(q[3]),math.sin(q[3]),math.cos(q[4]),math.sin(q[4]); dF,dR=om-u[3],-(u[4]+om); wl=u[5]+om
            rx,rz=bx*c-bz*sn,bx*sn+bz*c; px,pz=C.PX*c,C.PX*sn
            A[:]=0; b[:]=0
            mt_=mw+mb+2*ma; A[0,0]=A[1,1]=mt_
            A[2,0]=-mb*rz                                              # x row of d(com)/dphi; the pivots cancel (front +, rear -)
            A[2,1]=mb*rx
            A[2,2]=ib+mb*(rx*rx+rz*rz)+2*ma*C.PX**2+2*JA+JW
            A[3,0]=-ma*LC*sF; A[3,1]=ma*LC*cF; A[3,2]=ma*LC*(sF*pz+cF*px)-JA; A[3,3]=ia+ma*LC*LC+JA
            A[4,0]=ma*LC*sR; A[4,1]=ma*LC*cR; A[4,2]=ma*LC*(sR*pz-cR*px)+JA; A[4,4]=ia+ma*LC*LC+JA
            A[5,2]=JW; A[5,5]=iw+JW
            # centripetal terms and gravity
            axb,azb=-om*om*rx,-om*om*rz; axf,azf=-om*om*px-u[3]**2*LC*cF,-om*om*pz-u[3]**2*LC*sF; axr,azr=om*om*px+u[4]**2*LC*cR,om*om*pz-u[4]**2*LC*sR
            b[0]=-mb*axb-ma*(axf+axr); b[1]=-mt_*g-mb*azb-ma*(azf+azr)
            b[2]=-mb*(-rz*axb+rx*(azb+g))-ma*(-pz*axf+px*(azf+g))-ma*(pz*axr-px*(azr+g))
            b[3]=-ma*LC*(-sF*axf+cF*(azf+g)); b[4]=-ma*LC*(sR*axr+cR*(azr+g))
            # motors with friction, end stops
            tw=qw*(uu[0]+uu[1])-qf*(2.*math.tanh(wl/.05)+.04*wl); tF=gF_*uu[2]-qf*(.8*math.tanh(dF/.05)+.15*dF); tR=gR_*uu[3]-qf*(.8*math.tanh(dR/.05)+.15*dR)
            qF,qR=C.STOW-q[3]+phi,C.STOW-q[4]-phi
            if qF<0: tF-=800*qF+8*dF
            elif qF>C.QMAX: tF-=800*(qF-C.QMAX)+8*dF
            if qR<0: tR-=800*qR+8*dR
            elif qR>C.QMAX: tR-=800*(qR-C.QMAX)+8*dR
            b[2]+=tw+tF-tR; b[3]-=tF; b[4]-=tR; b[5]+=tw
            # tyres
            touch(q[0],q[1],C.R,Xr,Hr,n,down,cn); Fw=0.
            for j in range(2):
                d,nx,nz=cn[j]
                if d<=0: br[j]=0.; continue
                dty=max(dty,d); vn=u[0]*nx+u[1]*nz; ff_=25.5*(d*1e3)**1.331; t_=1.
                if nz<.99999 and nz>.02: t_=0.                                                                # on a nosing: the folded tread (sim/model.py, tread_law)
                elif nz>=.99999:
                    sb=9.
                    for i_ in range(1,n+1):
                        s_=(Xr[i_]-C.RN-q[0]) if down else q[0]-Xr[i_]-C.RN
                        if s_>=0.: sb=min(sb,s_)
                    t_=min(sb/.05,1.); t_=t_*t_*(3-2*t_)
                if t_<1.:
                    fe=np.interp(d,EX,EF)+5.4e5*max(d-EX[-1],0.); N_=max(qt*2*((1-t_)*fe+t_*ff_)-qd*2*160.*math.sqrt(((1-t_)*fe+t_*ff_)/max(ff_,.01))*vn,0.)
                    if t_<.5 and k*dt>.3:
                        ie=0; ge=9.
                        for i_ in range(1,n+1):
                            if abs(Xr[i_]-q[0])<ge: ge=abs(Xr[i_]-q[0]); ie=i_
                        out[39]=max(out[39],N_/2)
                        if N_/2>pk[ie]: q0_=max(pk[ie]-400.,0.); pk[ie]=N_/2; out[42]+=(max(pk[ie]-400.,0.)-q0_)/100.
                else: N_=qt*2*ff_*max(1.-qd*.00284*vn/max(d,.0005),0.)
                ox,oz=-nx*(C.R-d),-nz*(C.R-d); tx,tz=nz,-nx; vt=(u[0]+u[5]*oz)*tx+(u[1]-u[5]*ox)*tz
                br[j]=clamp(br[j]+vt*h,-mu*N_/KB,mu*N_/KB); ft=clamp(-KB*br[j]-CB*vt,-mu*N_,mu*N_)
                Fx,Fz=N_*nx+ft*tx,N_*nz+ft*tz; b[0]+=Fx; b[1]+=Fz; b[5]+=Fx*oz-Fz*ox-.0015*N_*math.tanh(u[5]/.1); Fw+=math.hypot(Fx,Fz)
            if mem[0]==1 and mem[12]==0 and mem[14]>.15 and Fw<20.: out[13]+=h       # off the edge: hopping
            fm+=al*(Fw/2-fm); out[28]=max(out[28],fm); out[29]=max(out[29],Fw/2)
            # front tip: rolls forward, locks backward; rear tip: carries only
            for w in range(2):
                if w==0: jx,jz=-C.L*sF,C.L*cF; x_,z_=q[0]+px+C.L*cF,q[1]+pz+C.L*sF; vx,vz=u[0]-om*pz+u[3]*jx,u[1]+om*px+u[3]*jz
                else: jx,jz=C.L*sR,C.L*cR; x_,z_=q[0]-px-C.L*cR,q[1]-pz+C.L*sR; vx,vz=u[0]+om*pz+u[4]*jx,u[1]-om*px+u[4]*jz
                touch(x_,z_,C.TR,Xr,Hr,n,down,cn); Gx=Gz=0.; air[w]+=h
                for j in range(2):
                    d,nx,nz=cn[j]
                    if d<=0:
                        if w==0: br[2+j]=0.
                        continue
                    dtp=max(dtp,d); vn=vx*nx+vz*nz
                    if air[w]>.02 and k*dt>.3: out[34]=max(out[34],-vn); out[35]+=max(-vn-.13,0.)            # landing speed of a tip
                    air[w]=0.; N_=max(KT*d-CT*vn,0.); Fx,Fz=N_*nx,N_*nz
                    if w==0:
                        ox,oz=-nx*C.TR,-nz*C.TR; tx,tz=nz,-nx; vt=(vx-u[3]*oz)*tx+(vz+u[3]*ox)*tz
                        br[2+j]=clamp(br[2+j]+vt*h,-mt*N_/KB,0.); ft=clamp(-Kc*br[2+j]-Cc*min(vt,0.),0.,mt*N_)
                        Fx+=ft*tx; Fz+=ft*tz; b[3]+=ft*(-tx*oz+tz*ox)
                    b[0]+=Fx; b[1]+=Fz; Gx+=Fx; Gz+=Fz
                    if w==0: b[2]+=-Fx*pz+Fz*px; b[3]+=Fx*jx+Fz*jz
                    else: b[2]+=Fx*pz-Fz*px; b[4]+=Fx*jx+Fz*jz
                a=q[3] if w==0 else q[4]; sg=1. if w==0 else -1.
                ff[w,0]+=al*(sg*Gx*math.cos(a)+Gz*math.sin(a)-ff[w,0]); ff[w,1]+=al*(-sg*Gx*math.sin(a)+Gz*math.cos(a)-ff[w,1])
                out[18+w]=max(out[18+w],math.hypot(ff[w,0],ff[w,1])); out[20+w]=max(out[20+w],abs(ff[w,0])); out[22+w]=max(out[22+w],abs(ff[w,1])); out[26+w]=max(out[26+w],math.hypot(Gx,Gz))
            for i_ in range(6):
                for j_ in range(i_): A[j_,i_]=A[i_,j_]
            solve6(A,b)
            for j in range(6): u[j]+=b[j]*h; q[j]+=u[j]*h
        if k*dt>.3: tye=max(tye,dty)
        out[9]=max(out[9],dty); out[16]=max(out[16],dtp); out[30]=max(out[18],out[19])*.6
        phi=q[2]; cph,sph=math.cos(phi),math.sin(phi)
        for fr in (.35,.5,.65,.8,.93):
            out[31]=min(out[31],gap(q[0]+C.PX*cph+fr*C.L*math.cos(q[3]),q[1]+C.PX*sph+fr*C.L*math.sin(q[3]),Xr,Hr,n,down)-.014,gap(q[0]-C.PX*cph-fr*C.L*math.cos(q[4]),q[1]-C.PX*sph+fr*C.L*math.sin(q[4]),Xr,Hr,n,down)-.014)
        out[17]=max(-out[31],0.)
        out[2]=max(out[2],phi); out[3]=min(out[3],phi)
        if rec.shape[0]>0 and k%5==0 and nr<rec.shape[0]:
            rec[nr,:19]=s; rec[nr,19:23]=uu; rec[nr,23:38]=mem[:15]; rec[nr,38]=dty; rec[nr,39]=dtp; rec[nr,40]=out[17]; rec[nr,41]=math.hypot(ff[0,0],ff[0,1]); rec[nr,42]=math.hypot(ff[1,0],ff[1,1]); rec[nr,43]=fm; nr+=1
        if mem[0]==1 and mem[12]==0 and .05<mem[14]<.36 and not down: vmin=min(vmin,u[0])
        i=int(mem[1])
        if i!=iold: out[36]+=max(.32-vmin,0.) if vmin<8 else 0.; vmin=9.
        if i!=iold: out[37]+=max(tye-.0068,0.); tye=0.
        if i!=iold: tlast=k*dt; iold=i; prog=0.
        if mem[0]==1: prog=max(prog,mem[14] if down else 1-mem[14]/max(C.notch(Xk,Hk,min(i,n))[1],.1))
        out[0]=i-1; out[1]=k*dt; out[12]=prog
        if q[0]>goal or i>imax+1 or (i==imax+1 and mem[0]==1): out[10]=0; break
        if mem[18]>maxtry: out[10]=6; break
        if phi>1.6 or phi<-1.3: out[10]=2; break
        if k*dt-tlast>tmax: out[10]=10 if mem[17]>0 else 3; break
        if i<=n and not down and q[1]<Hr[i-1]+.2 : out[10]=4; break
        if not (q[0]==q[0]): out[10]=9; break
        out[10]=5
    out[5:9]=np.sqrt(sq/(k+1)); out[11]=mem[18]; out[15]=tlast
    return nr

class PFlight(Flight):
    isdown=False
    def __init__(s,rise,tread,n=6,jitter=0.,seed=0,ns=3):
        s.rise,s.tread,s.n,s.ns=rise,tread,n,ns; s.X=np.array([0.]+[1+i*tread for i in range(n)]); s.geom(jitter,seed); s.know(); s.set()
    def geom(s,jitter,seed): s.H=np.array([i*s.rise for i in range(s.n+1)]); s.Xr,s.Hr=truth(s.rise,s.tread,s.n,jitter,seed,down=False)
    def set(s,mass=34.65,zc=.024,xc=0.,mu=.8,x=.6,y=0.,yaw=0.):
        f=M0_/MB; s.bp=np.array([mass/M0_,xc*f,ZB+(Z0-zc)*f,mu,1.,1.,1.,1.,1.,1.,1.,1.,1.]); s.u=np.zeros(6); s.q=np.array([x,s.Hr[0]+C.R-.0035,0.,math.asin((C.TR-C.R+.0037)/C.L),math.asin((C.TR-C.R+.0037)/C.L),0.])
        s.par=dict(mass=mass,zc=zc,xc=xc,mu=mu,x=x,y=y,yaw=yaw); return s
    def sample(s,rng,w=1.,cargo=None):
        "the task's randomisation and the twin's own uncertainty: inertia, tyre, bearings, torque of the motors"
        Flight.sample(s,rng,w,cargo); u=lambda a,b: math.exp(math.log(a)+(math.log(b)-math.log(a))*(.5+.5*w*rng.uniform(-1,1)))
        s.bp[4:]=u(.75,1.33),u(.7,1.43),u(.3,3.),u(.4,1.5),u(.92,1.087),u(.92,1.087),u(.92,1.087),float(rng.uniform()<.15),u(.5,.95); s.bp[3]*=1-.2*w*rng.uniform(); return s
    def at(s,i,dx=-.03,phi=.1,yaw=0.,y=0.):
        s.q[:3]=max(C.notch(s.X,s.H,i)[0]+dx,s.Xr[i-1]+.008),s.Hr[i-1]+.2935,phi; s.q[3],s.q[4]=C.STOW-2.+phi,C.STOW-1.5-phi; s.u[0]=.15; s.u[5]=.15/.2935
    def run(s,P,T=40.,rec=0,goal=None,imax=99,i0=1,maxtry=99,tmax=14.):
        P=np.atleast_2d(P); P=np.repeat(P,3,0) if len(P)==1 else P; R_=np.zeros((rec,44)); out=np.zeros(43)
        k=prollout(s.q,s.u,s.bp,P,s.Xk,s.Hk,s.Xr,s.Hr,TL,s.n,34.65,T,.002,s.ns,s.nb,R_,out,goal or s.X[s.n]+.9,imax,i0,maxtry,tmax,s.isdown)
        return out,R_[:k]
class PDown(PFlight):
    isdown=True
    def geom(s,jitter,seed):
        rng=np.random.default_rng(seed); j=lambda: float(rng.uniform(-jitter,jitter)) if jitter else 0.
        s.H=np.array([(s.n-i)*s.rise for i in range(s.n+1)]); s.Xr,s.Hr=s.X.copy(),s.H.copy()
        for k in range(s.n): s.Xr[k+1]+=(j() if k else 0.); s.Hr[k]+=j()
    def at(s,k,dx=.0,phi=-.1,yaw=0.,y=0.):
        "at the foot of riser k-1, both legs where the last step left them (dx: from there)"
        a0=C.notch(np.array([0.,1.,2.]),np.array([0.,s.rise]),1)[1]; x=s.Xr[k-1]-C.RN+C.RE*math.sin(a0)+dx; z=s.Hr[k-1]+.2895
        aF=-math.asin(min((z-s.Hr[k]+C.PX*math.sin(phi)-C.TR)/C.L,.985)); aR=.1-math.asin(max(min((z-s.Hr[max(k-3,0)]-C.PX*math.sin(phi)-C.TR)/C.L,1.),-1.))
        s.q[:3]=x,z,phi; s.q[3],s.q[4]=aF,aR
