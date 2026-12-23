# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""Compiled whole-flight rollouts: controller, actuator limits, delay, sensor errors, MuJoCo, and what the hardware has to stand."""
import os
from fast import *
import ctl as C
from ctl import control, clamp, SEEDU, GN
from ctld import control_down, SEEDD, GD
from grip import grip,stand,NG,MUMIN
from ctlb import control_back, control_climb, control_tail, SEEDB, GB, NB
_b=[f for f in (os.path.join(HERE,'back.npy'),os.path.join(HERE,'tables','back.npy')) if os.path.exists(f)]
BACK=np.load(_b[0]) if _b else SEEDB[None]; BACK=np.hstack([BACK,np.repeat(SEEDB[None,BACK.shape[1]:],len(BACK),0)])      # the way down, tail first: also the way back from a step that failed
OUT=['steps','time','phi_max','phi_min','lean','rmsL','rmsR','rmsF','rmsB','tyre','reason','repeats','prog','hop','yaw','t_last','tip_depth','body_depth','tipF_N','tipR_N','alongF','alongR','acrossF','acrossR','sideF','sideR','rawF','rawR','wheel_N','wheel_raw','tipwheel_N','link','rawside','peak','over_rule','over_loading','over_time','v_land','landings']
WHY=['','fell sideways','turned over','stuck','fell back','time','','','','nan','gave up, safe','back on its tread','refused','arms touch']

VIEW=float(os.environ.get('VIEW','1'))                      # factor on the errors of the edges as the map gives them (0: the old way, every edge +-10 mm once and for all)
TYREC=os.environ.get('TYREC','')                       # folder for the recordings of the tyres at the nosings
CLUTCH=float(os.environ.get('CLUTCH','3'))                 # N m s/rad: the locked one-way clutch of the front tip (3: model.py, creeps 50 mm/s at 100 N)
@njit(cache=True)
def gap(x,z,X,H,n,down):
    """distance of a point from the stairs (edges with radius RN) and the floor"""
    g=z
    for i in range(1,n+1):
        px,pz=(x-X[i]+C.RN,z-H[i-1]+C.RN) if down else (X[i]+C.RN-x,z-H[i]+C.RN)
        g=min(g,math.hypot(max(px,0.),max(pz,0.))+min(max(px,pz),0.)-C.RN)
    return g

MW,IW,JW=2*5.367,2*.234,.06; MB,IB,ZB=21.75,.60,-.0479; MA,IA,LC,JA=1.081,.0261,.2766,.03; M0_,Z0=34.646,.022612   # masses of sim/model.py, December 22
@njit(cache=True,fastmath=True,error_model="numpy")
def solve6(A,b):
    n=6
    for k in range(n):                                                 # Cholesky in place
        s=A[k,k]
        for j in range(k): s-=A[k,j]*A[k,j]
        A[k,k]=math.sqrt(s)
        for i in range(k+1,n):
            s=A[i,k]
            for j in range(k): s-=A[i,j]*A[k,j]
            A[i,k]=s/A[k,k]
    for i in range(n):
        s=b[i]
        for j in range(i): s-=A[i,j]*b[j]
        b[i]=s/A[i,i]
    for i in range(n-1,-1,-1):
        s=b[i]
        for j in range(i+1,n): s-=A[j,i]*b[j]
        b[i]=s/A[i,i]

@njit(cache=True)
def tipmass(phi,aF,aR,w,nx,nz,M):
    """mass of the robot at the tip of arm w along (nx,nz), 1/(J M^-1 J^T), in the plane, wheels free to roll"""
    kf=M/M0_; mw,iw,mb,ib,ma,ia=MW*kf,IW*kf,MB*kf,IB*kf,MA*kf,IA*kf; A=np.zeros((6,6)); b=np.zeros(6); c,sn=math.cos(phi),math.sin(phi); rx,rz=-ZB*sn,ZB*c; px,pz=C.PX*c,C.PX*sn
    sF,cF,sR,cR=math.sin(aF),math.cos(aF),math.sin(aR),math.cos(aR); A[0,0]=A[1,1]=mw+mb+2*ma; A[2,0]=-mb*rz; A[2,1]=mb*rx; A[2,2]=ib+mb*(rx*rx+rz*rz)+2*ma*C.PX**2+2*JA+JW
    A[3,0]=-ma*LC*sF; A[3,1]=ma*LC*cF; A[3,2]=ma*LC*(sF*pz+cF*px)-JA; A[3,3]=ia+ma*LC*LC+JA; A[4,0]=ma*LC*sR; A[4,1]=ma*LC*cR; A[4,2]=ma*LC*(sR*pz-cR*px)+JA; A[4,4]=ia+ma*LC*LC+JA; A[5,2]=JW; A[5,5]=iw+JW
    for i in range(6):
        for j in range(i): A[j,i]=A[i,j]
    b[0],b[1]=nx,nz
    if w==0: b[2]=-nx*pz+nz*px; b[3]=nx*-C.L*sF+nz*C.L*cF
    else: b[2]=nx*pz-nz*px; b[4]=nx*C.L*sR+nz*C.L*cR
    J=b.copy(); solve6(A,b); return 1/(J@b)

@njit(cache=False)
def rollout(ma,da,qpos,qvel,ctrl,damp,sens,ix,tl,P,Xk,Hk,Xr,Hr,n,M,T,dt,nb,rec,out,goal,imax,i0,maxtry,tmax,way,ns,tyr,tread):
    """X, H: k as the controller knows them, r real. nb: errors of pitch, lean, speed (factor, noise), torque delay (steps), height, seed"""
    np.random.seed(int(nb[6])); lag=int(nb[4])
    # VIEW: the controller starts with two risers from the map and reads the next two again from every notch, .3 s after it got there, with the errors autonomy measured by replaying a climb through its simulated
    # sensors and map (22 Dec, one climb, 20 looks; normal distribution, drawn anew every time): next riser -24, 18 mm, the one after -19, 20 mm, the difference 19 mm; next tread against the axle -1, 10 mm; the rise
    # after it 0, 4 mm. Before the first step (its table and dbg/see2.py): riser 1 -4, 16 mm, riser 2 24 mm; heights 13, their difference 5 mm. BIAS=0: the mean is taken out in the map.
    # The robot's own place comes from the wheels, whose speed is wrong by nb[2]. What it feels at rest it keeps (ctl.look, felt). nb[13]: from this step on the camera shows nothing
    view=nb[10]>0. and way==0; est=np.zeros(14); nan=np.nan; mem=np.zeros(110); x00=qpos[0]; kx_=1.+nb[2] if view else 1.; ger=nb[10]; bi_=nb[14]; tv_=0.; own=np.zeros(12); jx_=ox_=xj_=0.; tj_=-1.; th_=hs_=-1.; tg_=xh_=hq_=0.
    if view:
        Xk=Xk.copy(); Hk=Hk.copy(); a=(np.random.normal()*.012-.004*bi_)*ger; b=np.random.normal()*.013*ger; c=(x00+(Xr[1]-x00)*kx_); d=(Xr[min(2,n)]-Xr[1])*kx_
        C.first(Xk,Hk,n,c+a+np.random.normal()*.011*ger,c+d+a+np.random.normal()*.021*ger,Hr[1]+b,Hr[min(2,n)]+b+np.random.normal()*.005*ger,est)
        if i0>1:                                              # put down in the middle of a flight: it has felt the risers up to here
            for j in range(1,i0): Xk[j]=x00+(Xr[j]-x00)*kx_+np.random.normal()*.002; Hk[j]=Hr[j]
            est[0]=(Xr[i0-1]-Xr[1])/(i0-2)*kx_ if i0>2 else .32*kx_+np.random.normal()*.008; est[1]=1/.005**2; est[2]=Hr[i0-1]/(i0-1); est[3]=1/.004**2; est[4]=Xk[i0-1]; est[5]=0.; est[6]=0.; est[9]=-.02*bi_*ger; est[10]=1/.009**2
            for j in range(i0,n+1): Xk[j]=Xk[j-1]+est[0]; Hk[j]=Hk[j-1]+est[2]
    gs_=np.zeros(NG); gr=np.zeros(NG); gr[34]=nb[16]; low_=stay=xs_=zs_=0.; down=way==1; back=way==2      # 0 up, 1 down nose first, 2 down tail first
    mem[96:110]=est; est=mem[96:110]; mem[81]=1. if i0>1 else 0.; mem[1]=i0; mem[19]=Xk[i0-1]-Xr[i0-1] if i0>1 and way==0 and not view else 0.; mem[20]=Xk[i0-2]-Xr[i0-2] if i0>2 and way==0 and not view else 0.; mo_=0.; tau=np.zeros(4); s=np.zeros(19); N=int(T/dt); sq=np.zeros(4); tq=np.zeros((16,4)); nr=0; ff=np.zeros((2,3)); fw=np.zeros(4); fm=np.zeros(2)
    nt=0; pk=np.zeros(n+2); el=np.zeros(2); xe=np.zeros(2); dpo=np.zeros(4); air=np.ones(4); tdt=np.full(4,-9.); dv=np.zeros(4); vl_=np.zeros(4); tp=np.zeros((2,3,2))       # touch-downs of the tip wheels: time in the air, when, compression by the speed; last places of the tips
    out[:]=0; out[3]=9; out[31]=9; prog=0.; fd_=0.; still=0.; tlast=0.; iold=i0; al=dt/ns*2*math.pi*15; al=al/(1+al); al1=dt/ns*2*math.pi*100; al1=al1/(1+al1); rt=np.zeros((2,3)); fq=np.zeros((2,6)); blow=np.zeros(2); u=np.zeros(4)
    for k in range(N):
        w,x,y,z=qpos[3],qpos[4],qpos[5],qpos[6]
        r00,r10,r20=1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)
        r21,r22=2*(y*z+w*x),1-2*(x*x+y*y)
        r01,r11=2*(x*y-w*z),1-2*(x*x+z*z)
        yaw=math.atan2(r10,r00) if r22>0 else math.atan2(-r01,r11)
        phi=math.atan2(r20,r22); lean=math.asin(clamp(-r21,-1.,1.))
        s[0],s[1],s[2]=x00+(qpos[0]-x00)*kx_,qpos[1],qpos[2]+nb[5]
        s[3],s[4],s[5]=qvel[0]*(1+nb[2])+np.random.normal()*nb[3],qvel[1],qvel[2]+np.random.normal()*nb[3]
        if nb[21]!=0.:                                        # on purpose: the pose in the map jumps by nb[19] m along, nb[25] m sideways and nb[20] rad, at once or within nb[23] s, at the time nb[21] (s); -1, -2: when it
            j=int(mem[1])                                         # waits before step nb[22], when it crosses it. nb[26], nb[27]: creeping all the time, m/s along and sideways. Until nb[24] s after the jump the map shows the stairs where they were before
            if tj_<0. and ((nb[21]==-1. and j==int(nb[22]) and mem[0]==0 and mem[5]>.5) or (nb[21]==-2. and j==int(nb[22]) and mem[0]==1 and mem[14]<.6 and mem[12]==0) or (nb[21]>0. and k*dt>nb[21])): tj_=k*dt; xj_=qpos[0]
            if tj_>=0.:
                jx_=min((k*dt-tj_)/nb[23],1.) if nb[23]>0. else 1.
                if mem[0]==0 and k*dt-tj_<max(3.,nb[23]+1.): out[110]=max(out[110],abs(qpos[0]-xj_))      # how far it went within the next 3 s while it should stand (a new step included)
        else: jx_=0.
        jl_=jx_*nb[19]+nb[26]*k*dt; s[1]+=jx_*nb[25]+nb[27]*k*dt
        s[0]+=jl_
        s[6],s[7],s[8],s[9],s[10],s[11]=phi+nb[0],-qvel[4],-lean+nb[1],qvel[3],yaw,r20*qvel[3]+r21*qvel[4]+r22*qvel[5]
        s[12],s[13],s[14],s[15],s[16],s[17],s[18]=qpos[ix[2]],qpos[ix[3]],qvel[ix[6]],qvel[ix[7]],qvel[ix[4]],qvel[ix[5]],k*dt
        s[10]+=jx_*nb[20]
        if nb[18]>0.:
            s[11]+=nb[16]/.03*.00035      # the gyro's zero, .02 deg/s (1 sigma)
            C.reckon(s,own,s[3]*math.cos(yaw)+s[4]*math.sin(yaw),s[4]*math.cos(yaw)-s[3]*math.sin(yaw),dt,C.rests(mem))
        ox_=s[0]-x00-(qpos[0]-x00)*kx_-(0. if nb[18]>0. else jl_)      # what the robot's own count has drifted
        cl=0 if mem[1]<2 else 2 if mem[1]>=n else 1
        if down and not (nb[15]>0. and gr[0]<3): control_down(s,P[cl],mem,Xk,Hk,n,M,dt,tau)
        elif nb[15]>0. and gr[0]<3:                           # is the ground slippery? 1: asks and refuses, 2: asks and climbs all the same
            grip(s,gr,M,dt,tau); tlast=k*dt
            out[66]=max(out[66],abs(qpos[0]-x00)); out[67]=max(out[67],abs(phi)); out[68]=k*dt; out[64]=gr[4]; out[65]=gr[5]
            if gr[0]>=3 and nb[15]<2. and out[64]<MUMIN: out[10]=12; break
        elif back:
            if P.shape[1]>NB: control_tail(s,P[cl],mem,Xk,Hk,n,M,dt,tau)
            else: control_back(s,P[cl],mem,Xk,Hk,n,M,dt,tau)
        else:
            if nb[30]>0. and mem[1]<=n:                          # asked to stop, for nb[30] s: nb[29] s after the friction test, or (nb[29] = -step.u) in the middle of that crossing, at a share u of its contact angle
                tg_+=dt
                if th_<0. and (nb[29]>0. and tg_>=nb[29] or nb[29]<0. and mem[0]==1 and mem[12]==0. and int(mem[1])==int(-nb[29]) and mem[14]<=(-nb[29]-int(-nb[29]))*C.notch(Xk,Hk,int(mem[1]))[1]):
                    th_=k*dt; xh_=qpos[0]; mem[68]=1.; out[88]=10*mem[1]+mem[0]; out[80]=-1.
                if th_>=0. and mem[68]>0.:
                    if hs_<0.:
                        hq_=hq_+dt if mem[0]==0 and (mem[25]>0. and mem[2]+mem[3]>3. or mem[69]>0.) and abs(qvel[0])<.03 else 0.
                        if hq_>.3: hs_=k*dt; out[80]=hs_-.3-th_; out[81]=qpos[0]-xh_; xh_=qpos[0]      # it stands: how long and how far that took
                    else:
                        out[89]=max(out[89],abs(qpos[0]-xh_)); tlast=k*dt
                        if k*dt-hs_>nb[30]: mem[68]=0.
            if nb[8]>0. and fd_==0. and mem[0]==1 and int(mem[1])==int(nb[8]) and mem[14]<nb[9] and mem[5]>.05: mem[12]=1.; mem[9]+=1; mem[18]+=1; fd_=1e-6
            if view:
                j=int(mem[1])
                see=j<=n and mem[0]==0 and est[7]!=j and (mem[81]>0. if j==1 else abs(C.notch(Xk,Hk,j)[0]-s[0]-mem[15])<.035) and abs(s[3])<.15 and not (nb[13]>0. and j>=nb[13])
                tv_=tv_+dt if see else 0.
                if tv_>.3:
                    a=np.random.normal()*.0135*ger; a1=nb[11] if j+1>=4 else 0.; a2=nb[11] if j+2>=4 else 0.; h=nb[12] if j==4 else 0.; h1=nb[12] if j==3 else 0.; tv_=0.      # a1, a2, h: faults on purpose, the map wrong from riser 4 on
                    u1=-jx_*nb[19] if tj_>=0. and k*dt-tj_<nb[24] else 0.; C.look(Xk,Hk,n,j,est,u1+s[0]+(Xr[min(j+1,n)]-qpos[0])*kx_+a+a1+(np.random.normal()*.012-.024*bi_)*ger,u1+s[0]+(Xr[j+2]-qpos[0])*kx_+a+a2+(np.random.normal()*.015-.019*bi_)*ger if j+2<=n else nan,
                           Hr[min(j,n)]-Hr[j-1]+h+(np.random.normal()*.010-.001*bi_)*ger,Hr[min(j+1,n)]-Hr[min(j,n)]+h1+np.random.normal()*.0045*ger if j+1<=n else nan)
                    if rec.shape[0]>0: print('look',k*dt,j,'own place',int(1e3*(s[0]-Xk[j])),'errors: riser felt',int(1e3*(Xk[j]-x00-(Xr[j]-x00)*kx_)),'next',int(1e3*(Xk[min(j+1,n)]-x00-(Xr[min(j+1,n)]-x00)*kx_)),'tread',int(1e3*(est[0]-.32)),'rise',int(1e3*(est[2]-Hr[n]/n)),'bias',int(1e3*est[9]))
            t81=mem[81]; t84=mem[84]
            if not stand(s,gs_,gr,M,dt,tau,mem,C.notch(Xk,Hk,1)[0],Hk[1]): control_climb(s,P[cl],mem,Xk,Hk,n,M,dt,tau)
            if view and rec.shape[0]>0 and (t81!=mem[81] or t84!=mem[84]): print('touched' if t81!=mem[81] else 'fell short',k*dt,'riser 1',int(1e3*(Xk[1]-x00-(Xr[1]-x00)*kx_)),'2',int(1e3*(Xk[2]-x00-(Xr[2]-x00)*kx_)))
            if view:
                if mo_==0. and mem[0]==1 and mem[1]<=n:      # how wrong the place of the next edge was when the front tip stood on it (mm, + too far): first step, largest of the others; the riser it felt
                    j=int(mem[1]); e_=(Xk[min(j+1,n)]-ox_-(x00+(Xr[min(j+1,n)]-x00)*kx_))*1e3
                    if rec.shape[0]>0: print('rest',k*dt,j,'next',int(e_))
                    if j==1: out[61]=e_
                    elif j<n and abs(e_)>abs(out[62]): out[62]=e_
                    e_=(Xk[j]-ox_-(x00+(Xr[j]-x00)*kx_))*1e3
                    if abs(e_)>abs(out[63]): out[63]=e_
                mo_=mem[0]
        tq[k%16]=tau
        if stay>0. and nb[17]<0.: tq[:]=0.
        if k>=lag: u[:]=tq[(k-lag)%16]
        else: u[:]=0
        for j in range(4):
            if not (u[j]==u[j]): out[10]=9; return nr
            wj=qvel[ix[4+j]]; f=abs(wj)*60/(2*math.pi)*2; m=int(f); lim=tl[m]+(f-m)*(tl[m+1]-tl[m]) if m<len(tl)-1 else 0.
            if u[j]*wj>0: u[j]=clamp(u[j],-lim,lim)
            u[j]=clamp(u[j],-120.,120.); ctrl[j]=u[j]; sq[j]+=u[j]**2; out[33]=max(out[33],abs(u[j]))
        damp[ix[8]]=nb[7] if qvel[ix[8]]<0 else .0005
        aF,aR=C.STOW-qpos[ix[2]]+phi,C.STOW-qpos[ix[3]]-phi; cph,sph=math.cos(phi),math.sin(phi)
        d=e=b=-1.; cy,sy=math.cos(yaw),math.sin(yaw)
        for sub in range(ns):
            tread_step(ma,da,tread,el,xe)
            if k*dt>.3:
                if max(el[0],el[1])>out[39]:                    # the largest force on an edge: when (t, time in the mode), mode and step, axle height above the tread below and distance from the nosing, speeds
                    j=int(mem[1]); out[52]=k*dt; out[53]=mem[5]; out[54]=10*j+mem[0]; out[55]=mem[14]; out[56]=qvel[0]; out[57]=qvel[2]; out[58]=qpos[0]-Xr[min(j,n)]; out[59]=qpos[0]-Xr[min(max(j-1,1),n)]
                out[39]=max(out[39],el[0],el[1]); out[40]=max(out[40],xe[0],xe[1])               # one main wheel on an edge: load, compression; the largest net force off the edges
                for j in range(2): out[41]=max(out[41],math.sqrt(sens[3*j]**2+sens[3*j+1]**2+sens[3*j+2]**2) if el[j]==0. else 0.)
            # what the parts have to stand (sensors: 6 x force, then 10 x distance)
            d_=max(-sens[18],-sens[19]) if k*dt>.3 else 0.; d=max(d,d_); out[9]=max(out[9],d); e=max(e,-sens[20],-sens[21],-sens[22],-sens[23]); out[16]=max(out[16],e); b=max(b,-sens[24],-sens[25],-sens[26],-sens[27],-sens[28]); out[17]=max(out[17],b)
            out[13]+=dt/ns if mem[0]==1 and mem[12]==0 and mem[14]>.15 and abs(sens[0])+abs(sens[2])+abs(sens[3])+abs(sens[5])<20. else 0.    # off the edge: hopping
            cy,sy=math.cos(yaw),math.sin(yaw)
            # every contact of the tyres with a nosing or riser, step by step: t, depth L R, load L R, angle of the contact from straight below, edge
            if k*dt>.3 and max(el[0],el[1])>0.:                                                  # how far the peaks at every single edge are above 400 N, together (x 100 N)
                g_=9.; ie=0
                for i_ in range(1,n+1):
                    if abs(Xr[i_]-qpos[0])<g_: g_=abs(Xr[i_]-qpos[0]); ie=i_
                if max(el[0],el[1])>pk[ie]: q0_=max(pk[ie]-400.,0.); pk[ie]=max(el[0],el[1]); out[42]+=(max(pk[ie]-400.,0.)-q0_)/100.
            if tyr.shape[0]>nt+1 and k*dt>.3 and max(xe[0],xe[1])>0.:
                g_=9.; ie=0; ae=0.
                for i_ in range(1,n+1):
                    px,pz=(qpos[0]-Xr[i_]+C.RN,qpos[2]-Hr[i_-1]+C.RN) if down else (Xr[i_]+C.RN-qpos[0],qpos[2]-Hr[i_]+C.RN); h_=math.hypot(px,pz)
                    if h_<g_: g_=h_; ie=i_; ae=math.degrees(math.atan2(px,pz))
                nt+=1; q_=tyr[nt]; q_[0]=k*dt+sub*dt/ns; q_[1]=xe[0]; q_[2]=xe[1]; q_[3]=el[0]; q_[4]=el[1]; q_[5]=ae; q_[6]=ie; tyr[0,0]=nt
            # overlap of each tip wheel against a real one (86A): under load d_F = 1.7 mm (F/383 N)^(2/3), 1.3 times that on a nosing; for 50 ms after a touch-down
            # also what the landing's energy presses in, d_v = .92 mm (m/.45 kg)^.4 (v/.5 m/s)^.8, m: half of the tip's mass along the normal (two wheels)
            for j in range(2):
                a=(aF,aR)[j]; sg=1. if j==0 else -1.; ph_=math.atan2(2*(qpos[4]*qpos[6]-qpos[3]*qpos[5]),1-2*(qpos[4]**2+qpos[5]**2)); a_=C.STOW-qpos[ix[2+j]]+sg*ph_
                px_=qpos[0]*cy+qpos[1]*sy; tx=px_+sg*(C.PX*math.cos(ph_)+C.L*math.cos(a_)); tz=qpos[2]+sg*C.PX*math.sin(ph_)+C.L*math.sin(a_); nose=1.; nx,nz=0.,1.; best=1e9; wx_=qpos[0]+(tx-px_)*cy
                tp[j,2]=tp[j,1]; tp[j,1]=tp[j,0]; tp[j,0,0]=tx; tp[j,0,1]=tz
                for i_ in range(1,n+1):
                    px,pz=(wx_-Xr[i_]+C.RN,tz-Hr[i_-1]+C.RN) if down else (Xr[i_]+C.RN-wx_,tz-Hr[i_]+C.RN); g_=math.hypot(max(px,0.),max(pz,0.))
                    if px>0. and g_<.06 and g_<best:
                        best=g_; nx,nz=(1. if down else -1.)*px/g_,max(pz,0.)/g_
                        if pz>0.: nose=1.3
                for h in range(2):
                    c_=2*j+h; q=6+3*c_; dp=max(-sens[20+c_],0.); F_=math.sqrt(sens[q]**2+sens[q+1]**2+sens[q+2]**2); t_=k*dt+sub*dt/ns
                    if dp<=0.: air[c_]+=dt/ns; dpo[c_]=0.; continue
                    if air[c_]>0. and t_>.3:
                        v_=max(-((tp[j,1,0]-tp[j,2,0])*nx+(tp[j,1,1]-tp[j,2,1])*nz)*ns/dt,0.); tdt[c_]=t_; vl_[c_]=v_; dv[c_]=.92e-3*(.5*tipmass(ph_,(aF,aR)[0],(aF,aR)[1],j,nx,nz,M)/.45)**.4*(v_/.5)**.8; out[37]=max(out[37],v_); out[38]+=1
                    air[c_]=0.; dF_=.0017*nose*(F_/383.)**(2/3.); lim=(dF_**2.5+dv[c_]**2.5)**.4 if t_-tdt[c_]<.05 else dF_; ex=dp-lim
                    if t_>.3:
                        if ex>out[34]:                                # the worst overlap: when, tip wheel, load now, overlap, last landing speed, time since the landing, mode and edge, share of it from the landing, on a nosing
                            out[34]=ex; out[43]=t_; out[44]=c_; out[45]=F_; out[46]=dp*1e3; out[47]=vl_[c_]; out[48]=t_-tdt[c_]; out[49]=10*mem[1]+mem[0]; out[50]=dv[c_]*1e3; out[51]=nose
                        if F_>15.: out[60]=max(out[60],ex)            # really loaded; below 15 N the rubber would be .2 mm deep: what is left there is the contact model
                        if dp>=dpo[c_]: out[35]=max(out[35],ex)       # only while it is being pressed in
                        if ex>1e-5: out[36]+=dt/ns
                    dpo[c_]=dp
            for j in range(2):                                      # at the arm's root: moment that bends it in the wheels' plane (what the drive holds), sideways, force along it; each raw and through 100 Hz
                q=ix[9+2*j]; q1=ix[10+2*j]; ex_=(1. if j==0 else -1.)*math.cos(C.STOW); ez_=math.sin(C.STOW)
                for h,F_ in ((0,sens[q1+1]),(1,ez_*sens[q1]-ex_*sens[q1+2]),(2,ex_*sens[q]+ez_*sens[q+2])):
                    rt[j,h]+=al1*(F_-rt[j,h])
                    if k*dt>.3:
                        out[82+h]=max(out[82+h],abs(F_)); out[85+h]=max(out[85+h],abs(rt[j,h]))
                        if h==2:                                    # along, 100 Hz: front arm, rear arm; where the most of its limit: time, 10 x step + mode, arm
                            if abs(rt[j,2])*(1. if j==0 else 600./570.)>max(out[93],out[94]*600./570.): out[90]=k*dt; out[91]=10*int(mem[1])+mem[0]; out[92]=j
                            out[93+j]=max(out[93+j],abs(rt[j,2]))
            for j in range(2):
                a=(aF,aR)[j]; sg=1. if j==0 else -1.; q=6+6*j
                Fx,Fy,Fz=-(sens[q]+sens[q+3]),-(sens[q+1]+sens[q+4]),-(sens[q+2]+sens[q+5])
                fwd=Fx*cy+Fy*sy; ff[j,0]+=al*(sg*fwd*math.cos(a)+Fz*math.sin(a)-ff[j,0]); ff[j,1]+=al*(-sg*fwd*math.sin(a)+Fz*math.cos(a)-ff[j,1]); ff[j,2]+=al*(-Fx*sy+Fy*cy-ff[j,2])
                # short blows, everything through 100 Hz: at each tip along the arm, across it in its plane, sideways; the inner wheel's own share (at the rear the whole tip: omni-wheels have gaps)
                Gx,Gy,Gz=(-sens[q+3],-sens[q+4],-sens[q+5]) if j==0 else (Fx,Fy,Fz); fi=Gx*cy+Gy*sy
                for h,F_ in ((0,sg*fwd*math.cos(a)+Fz*math.sin(a)),(1,-sg*fwd*math.sin(a)+Fz*math.cos(a)),(2,-Fx*sy+Fy*cy),(3,sg*fi*math.cos(a)+Gz*math.sin(a)),(4,-sg*fi*math.sin(a)+Gz*math.cos(a)),(5,-Gx*sy+Gy*cy)): fq[j,h]+=al1*(F_-fq[j,h])
                if k*dt>.3:
                    sd,pl,rm=abs(fq[j,2]),abs(fq[j,1]),abs(rt[j,1]); so=abs(u[2+j])<=60.
                    co=abs(fq[j,5])/260.+math.hypot(fq[j,3],fq[j,4])/570.; r1=max(sd/260.,rm/95.,pl/(480. if so else 350.),co); r2=max(sd/520.,rm/190.,pl/(570. if so else 420.))
                    out[95]=max(out[95],r2); out[96+j]=max(out[96+j],pl); out[98+j]=max(out[98+j],sd); out[100+j]=max(out[100+j],co); out[102+j]=max(out[102+j],rm)
                    if r1>out[105]: out[105]=r1; out[106]=k*dt; out[107]=10*int(mem[1])+mem[0]; out[108]=j; out[109]=0. if r1==sd/260. else 1. if r1==rm/95. else 3. if r1==co else 2.
                    if r1>1. and blow[j]==0.: blow[j]=1.; out[104]+=1
                    elif r1<.7: blow[j]=0.
                q_=math.sqrt(ff[j,0]**2+ff[j,1]**2+ff[j,2]**2); i_=int(mem[1])      # where: time, 10 x step + mode (0 on the tread, 1 crossing; step n+1: landing), axle against that nosing, arm (0 front)
                if q_>max(out[18],out[19]): out[72]=k*dt; out[73]=10*i_+mem[0]; out[74]=qpos[0]-Xr[min(i_,n)]; out[75]=j
                if abs(ff[j,2])>max(out[24],out[25]): out[76]=k*dt; out[77]=10*i_+mem[0]; out[78]=qpos[0]-Xr[min(i_,n)]; out[79]=j
                out[18+j]=max(out[18+j],math.sqrt(ff[j,0]**2+ff[j,1]**2+ff[j,2]**2)); out[20+j]=max(out[20+j],abs(ff[j,0])); out[22+j]=max(out[22+j],abs(ff[j,1])); out[24+j]=max(out[24+j],abs(ff[j,2]))
                out[26+j]=max(out[26+j],math.sqrt(Fx*Fx+Fy*Fy+Fz*Fz)); out[32]=max(out[32],abs(-Fx*sy+Fy*cy))
                Fw=math.sqrt(sens[3*j]**2+sens[3*j+1]**2+sens[3*j+2]**2); fm[j]+=al*(Fw-fm[j]); out[28]=max(out[28],fm[j]); out[29]=max(out[29],Fw)
                for h in range(2):
                    fw[2*j+h]+=al*(math.sqrt(sens[q+3*h]**2+sens[q+3*h+1]**2+sens[q+3*h+2]**2)-fw[2*j+h]); out[30]=max(out[30],fw[2*j+h])
        # the arms against the body: below 90 deg they are free of each other, mast and bays (cad/sweep.py), whatever they do; above it, or with the tips' axles nearer than 84 mm (control/arms.py), the climb has failed
        bF=C.STOW-qpos[ix[2]]; bR=C.STOW-qpos[ix[3]]; d_=math.hypot(2.*C.PX+C.L*(math.cos(bF)+math.cos(bR)),C.L*(math.sin(bF)-math.sin(bR))); out[111]=d_ if k==0 else min(out[111],d_)
        if d_<.084 or max(bF,bR)>.5*math.pi: out[10]=13; break
        for fr in (.35,.5,.65,.8,.93):
            out[31]=min(out[31],gap(qpos[0]+C.PX*cph+fr*C.L*math.cos(aF),qpos[2]+C.PX*sph+fr*C.L*math.sin(aF),Xr,Hr,n,down)-.014,gap(qpos[0]-C.PX*cph-fr*C.L*math.cos(aR),qpos[2]-C.PX*sph+fr*C.L*math.sin(aR),Xr,Hr,n,down)-.014)
        out[2]=max(out[2],phi); out[3]=min(out[3],phi); out[4]=max(out[4],abs(lean)); out[14]=max(out[14],abs(yaw))
        if rec.shape[0]>0 and k%5==0 and nr<rec.shape[0]:
            rec[nr,:19]=s; rec[nr,19:23]=u; rec[nr,23:38]=mem[:15]; rec[nr,38]=d; rec[nr,39]=e; rec[nr,40]=b; rec[nr,41]=math.hypot(ff[0,0],ff[0,1]); rec[nr,42]=math.hypot(ff[1,0],ff[1,1]); rec[nr,43]=max(fm[0],fm[1]); nr+=1
        i=int(mem[1])
        if i!=iold: tlast=k*dt; iold=i; prog=0.
        out[69]=mem[92]      # treads it rolled down before it was caught
        if mem[0]==1: prog=max(prog,mem[14] if down or back else 1-mem[14]/max(C.notch(Xk,Hk,min(i,n))[1],.1))
        out[0]=n-i if back else i-1; out[1]=k*dt; out[12]=prog
        if back:
            if qpos[0]<goal or i<imax-1 or (i==imax-1 and mem[0]==1): out[10]=0; break
        elif qpos[0]>goal or i>imax+1 or (i==imax+1 and mem[0]==1): out[10]=0; break
        if fd_>0. and mem[32]==0. and mem[0]==0:
            fd_+=dt
            if fd_>1.: out[10]=11; break
        if mem[18]>maxtry: out[10]=6; break
        if abs(lean)>.6 or abs(yaw)>.8: out[10]=1; break
        if phi>1.6 or phi<-1.3 or r22<0: out[10]=2; break
        still=still+dt if mem[17]>0 and mem[0]==0 and abs(s[7])<.3 and abs(s[3])<.12 else 0.
        if still>4. and nb[17]==0.: out[10]=10; break                          # stopped on purpose and stands
        if nb[17]!=0.:                                        # and does it stay there? nb[17]: s it is watched for; < 0: with the power off
            if still>2. and stay==0.: stay=dt; xs_=qpos[0]; zs_=qpos[2]
            if stay>0.:
                stay+=dt; tlast=k*dt; out[70]=max(out[70],abs(qpos[0]-xs_)); out[71]=max(out[71],zs_-qpos[2])
                if stay>abs(nb[17]): out[10]=10; break
        if k*dt-tlast>tmax: out[10]=3; break
        low_=low_+dt if i<=n and i>0 and not down and qpos[2]<Hr[i-1]+.2 else 0.
        if low_>(.4 if view else 0.): out[10]=4; break          # rolled back and not caught on the tread below
        out[10]=5
    if th_>=0. and hs_<0.: out[81]=qpos[0]-xh_      # asked to stop, but it did not stand again: how far it went
    out[5:9]=np.sqrt(sq/(k+1)); out[11]=mem[18]; out[15]=tlast
    return nr

def truth(rise,tread,n,jitter,seed,landing=2.4,down=True):
    rng=np.random.default_rng(seed); j=lambda: float(rng.uniform(-jitter,jitter)) if jitter else 0.
    end=(n-1)*tread+landing+((n-1)*tread if down else 0.); X=[1-.0]; H=[0.]
    X=[0.]
    for i in range(n):
        a=i*tread+(j() if i else 0.); b=end-(i*tread+j() if down else 0.); X.append(1+a); H.append((i+1)*rise+j())
    return np.array(X),np.array(H)

class Flight(Sim):
    isdown=False
    def __init__(s,rise,tread,n=6,jitter=0.,seed=0,dt=.002):
        Sim.__init__(s,rise,tread,n,jitter=jitter,seed=seed,down=False,dt=dt)
        s.X=np.array([0.]+[1+i*tread for i in range(n)]); s.H=np.array([i*rise for i in range(n+1)]); s.Xr,s.Hr=truth(rise,tread,n,jitter,seed,down=False)
        s.jit=(jitter,seed)
        import mujoco as mj; m,d=s.m,s.d; s.ptr=(m._address,d._address); s.sens=d.sensordata; s.know()
        mj.mj_resetData(m,d); WD.place(s.r,s.h,.5,0,0); s.q0=d.qpos.copy()
    def set(s,mass=35.3,zc=.024,xc=0.,mu=.8,x=.6,y=0.,yaw=0.,load=0.):
        "mass: with its load; load: kg in the belly drawers, 140 mm below the axle; zc, xc: centre of mass of the empty robot below and before the axle"
        m,d,r=s.m,s.d,s.r; k=(mass-load)/s.mass0
        m.body_mass[:]=s.base[0]*k; m.body_inertia[:]=s.base[1]*k; m.body_ipos[:]=s.base[2]
        b=r.bid['base']; f=s.mass0/s.mb; m.body_ipos[b,2]+=(s.zc0-zc)*f; m.body_ipos[b,0]+=xc*f
        if MAST>0.: m.body_ipos[b,2]+=.51*.12/m.body_mass[b]; m.body_inertia[b][:2]+=.51*(.37**2-.25**2)      # the mast is up
        if load>0.:
            a,c=m.body_mass[b],m.body_ipos[b].copy(); z=np.array([0.,0.,-.14]); q=(z-c)*a/(a+load); h=a*load/(a+load)*(z-c)**2      # the load belongs to the body
            m.body_ipos[b]=(a*c+load*z)/(a+load); m.body_mass[b]=a+load; m.body_inertia[b]+=[h[1]+h[2],h[0]+h[2],h[0]+h[1]]
        mujoco.mj_setConst(m,d)
        for n in ('wheelL','wheelR'):
            A=m.body_invweight0[r.bid[n],0]; m.geom_solref[r.gid[n]]=-M.TYRE['K']*A,-M.TYRE['B']*A
            m.geom_friction[r.gid[n],0]=mu
        for n in ('tipF','tipR','tipFi','tipRi'): m.geom_friction[r.gid[n],0]=min(mu,.85)
        r.mass=mass; mujoco.mj_resetData(m,d); d.qpos[:]=s.q0; d.qpos[0]=x; d.qpos[1]=y; d.qpos[3:7]=[math.cos(yaw/2),0,0,math.sin(yaw/2)]
        s.par=dict(mass=mass,zc=zc,xc=xc,mu=mu,x=x,y=y,yaw=yaw,load=load)
        return s
    def at(s,i,dx=-.03,phi=.1,yaw=0.,y=0.):
        "stand on tread i-1 in front of nosing i, arms up"
        q=s.d.qpos; q[0]=max(C.notch(s.X,s.H,i)[0]+dx,s.Xr[i-1]+.008); q[1]=y; q[2]=s.Hr[i-1]+.2935; s.d.qvel[0]=.15; s.d.qvel[s.ix[4]]=s.d.qvel[s.ix[5]]=.15/.2935
        a,b,c,d=math.cos(yaw/2),math.sin(yaw/2),math.cos(-phi/2),math.sin(-phi/2); q[3:7]=[a*c,-b*d,a*d,b*c]
        q[s.ix[2]],q[s.ix[3]]=2.0,1.5; s.i0=i
    def goal(s): return s.X[s.n]+.9
    def tread_(s):
        "the edge law's view of this model (fast.tread_step)"
        if not hasattr(s,'_tr'):
            q=s.d.qpos.copy(); v=s.d.qvel.copy(); p=s.m.body_ipos.copy(); g=s.m.geom_pos.copy(); mujoco.mj_resetData(s.m,s.d); WD.place(s.r,s.h,.5,0,0); s.d.qpos[2]-=.004; s._tr=tread_args(s.r); mujoco.mj_resetData(s.m,s.d); s.d.qpos[:]=q; s.d.qvel[:]=v
            s.m.body_ipos[:]=p; s.m.geom_pos[:]=g; mujoco.mj_setConst(s.m,s.d); mujoco.mj_resetData(s.m,s.d); s.d.qpos[:]=q; s.d.qvel[:]=v      # place() puts the mast up and with it the body's centre of mass to its nominal height: until 23 Dec 2026, 08:57 UTC every climb of cl.py lost the random height and the cargo's place here
        s._tr[15][:]=[-s.m.geom_solref[s.r.gid[n],0]/M.TYRE['K'] for n in ('wheelL','wheelR')]; return s._tr
    def check(s):
        """Everything the seed drew, read back from the model that is about to be stepped: mass, centre of mass and inertia of the whole robot, friction in the contact, risers, treads, nosings, tyre law, start. Stops with an
        error when one differs. (Until 23 Dec 2026 a call after the draw put the centre of mass back, and every climb since 22 Dec was counted with the wrong robot.)"""
        m,p,b,E=s.m,s.par,s.r.bid['base'],[]
        def c(what,have,want,tol):
            have,want=np.atleast_1d(np.asarray(have,float)),np.atleast_1d(np.asarray(want,float))
            if not (np.abs(have-want)<=tol).all(): E.append('%s: %s in the model, %s drawn'%(what,np.round(have,5).tolist(),np.round(want,5).tolist()))
        q=mujoco.MjData(m); mujoco.mj_forward(m,q); X=q.ximat.reshape(-1,3,3)[1:]; me=p['mass']-p['load']
        com=lambda M_,I_: (M_[1:,None]*(q.xpos[1:]+np.einsum('nij,nj->ni',q.xmat.reshape(-1,3,3)[1:],I_[1:]))).sum(0)/M_[1:].sum()-q.xpos[1]
        c0=com(s.base[0],s.base[2]); want=np.array([c0[0]+p['xc'],c0[1],-p['zc']])*me; want[2]+=(.51*.12 if MAST>0. else 0.)-.14*p['load']       # empty robot, mast up, cargo 140 mm below the axle in the middle
        c('mass (kg)',m.body_mass[1:].sum(),p['mass'],1e-6); c('centre of mass (m)',com(m.body_mass,m.body_ipos),want/p['mass'],2e-6)
        k=me/s.base[0][1:].sum(); I=s.base[1]*k; mb=s.base[0][b]*k
        if MAST>0.: I[b,:2]+=.51*(.37**2-.25**2)
        if p['load']>0.:
            r=np.array([0.,0.,-.14])-s.base[2][b]-np.array([p['xc'],0.,(s.zc0-p['zc'])])*s.mass0/s.mb-np.array([0.,0.,.51*.12/mb if MAST>0. else 0.]); I[b]+=mb*p['load']/(mb+p['load'])*(r@r-r*r)
        c('inertia of the bodies (kg m2)',m.body_inertia[1:],I[1:],1e-6)
        q.qpos[:]=s.d.qpos; q.qpos[2]-=.006; mujoco.mj_forward(m,q); g=[s.r.gid[n] for n in ('wheelL','wheelR')]; F=[q.contact[i].friction[0] for i in range(q.ncon) if q.contact[i].geom1 in g or q.contact[i].geom2 in g]
        c('friction of the tyres in the contact',F or [-1.],p['mu'],1e-9); c('friction of the tips',[m.geom_friction[s.r.gid[n],0] for n in ('tipF','tipR','tipFi','tipRi')],min(p['mu'],.85),1e-9)
        w=np.array([-1],np.int32); ray=lambda x,z,dx,dz: mujoco.mj_ray(m,q,np.array([x,.7,z]),np.array([dx,0.,dz]),None,1,-1,w)
        if not s.isdown:
            i=np.arange(1,s.n+1); c('height of the treads (m)',[9.-ray(s.Xr[j]+.1,9.,0.,-1.) for j in i],s.Hr[1:],2e-5); c('place of the risers (m)',[s.Xr[j]-.1+ray(s.Xr[j]-.1,s.Hr[j]-.05,1.,0.) for j in i],s.Xr[1:],2e-5)
            c('nosing, 2 mm below its top (m behind the riser)',[ray(s.Xr[j]-.1,s.Hr[j]-.002,1.,0.)-.1 for j in i],C.RN-math.sqrt(C.RN**2-(C.RN-.002)**2),2e-4)
            t,h=truth(s.rise,s.tread,s.n,*s.jit,down=False); c('risers of this seed',s.Xr,t,0.); c('treads of this seed',s.Hr,h,0.)
        T=s.tread_(); A=[m.body_invweight0[s.r.bid[n],0] for n in ('wheelL','wheelR')]; tr=s.r.tread
        if M.TREAD!=os.environ.get('TREAD',M.TREAD) or tr.name!=M.TREAD: E.append('tyre law: %s in the model, %s asked for'%(tr.name,os.environ.get('TREAD')))
        c('tyre, scale of the law',[T[15],-m.geom_solref[tr.g][:,0]/M.TYRE['K']],[A,A],1e-9); c('tyre, force on an edge (N)',T[22],M.EDGE_F*float(os.environ.get('STIFF','1')),0.); c('tyre, travel on an edge (m)',T[21],M.EDGE_X,0.)
        if not hasattr(s,'i0'): y=s.d.qpos; c('start x, y, heading',[y[0],y[1],2*math.atan2(y[6],y[3])],[p['x'],p['y'],p['yaw']],1e-9)
        if E: raise RuntimeError('the model is not what was drawn. '+' | '.join(E))
        s.drawn=[x.copy() for x in (m.body_mass,m.body_ipos,m.body_inertia,m.geom_friction,m.geom_solref)]
    def same(s):
        "after a climb: nothing of it has changed on the way"
        m=s.m
        if not all(np.array_equal(x,y) for x,y in zip(s.drawn,(m.body_mass,m.body_ipos,m.body_inertia,m.geom_friction,m.geom_solref))): raise RuntimeError('masses, friction or tyre changed during the climb')
    def know(s,ex=0.,eh=0.,z=0.,pitch=0.,lean=0.,vs=0.,vn=0.,lag=0,seed=0,rng=None):
        "what the controller gets wrong: edges +-ex, the rest see rollout"
        s.Xk=s.Xr.copy(); s.Hk=s.H.copy()
        if ex:
            s.Xk[1:]+=rng.uniform(-ex,ex,s.n); s.Xm=s.Xk.copy()
            if not os.environ.get('RAW'): s.Xk=C.regular(s.Xk)      # RAW=1: every edge as measured
        s.nb=np.array([pitch,lean,vs,vn,lag,z,seed,CLUTCH,0.,0.,VIEW,0.,0.,float(os.environ.get('BLIND','0')),float(os.environ.get('BIAS','1')),float(os.environ.get('GRIP','1')),float(rng.normal()*.03 if rng is not None else 0.),float(os.environ.get('STAY','0'))]+[float(os.environ.get(k,v)) for k,v in (('RECK','1'),('JX','0'),('JY','0'),('JW','0'),('JK','4'),('JC','0'),('STALE','0'),('JS','0'),('CX','0'),('CY','0'),('NOGO','0'),('HOLDAT','0'),('HOLD','0'))],float); 
        if os.environ.get('JUMP'):                            # block D of the proof: one jump of the localisation at any moment, creeping all the time
            g=np.random.default_rng([seed,7]); a,b=g.uniform(0,2*math.pi,2); q=g.uniform(.05,.5); s.nb[19:28]=[q*math.cos(a),math.radians(g.uniform(-5,5)),g.uniform(0,30),0,0,2.,q*math.sin(a),.01*math.cos(b),.01*math.sin(b)]
        return s      # last two: step and contact angle at which it is made to give up (tests of the way back)
    def sample(s,rng,w=1.,cargo=None):
        "the randomisation of the task; w: its width. Start: the axle .8 to 1.0 m before the first riser (.62 to .82 until 23 Dec, 08:10 UTC: there the front tip could swing against the riser in the friction test)"
        u=lambda a,b:.5*(a+b)+w*.5*(b-a)*rng.uniform(-1,1); lo=float(rng.integers(0,3))*2.*(w>.3); r1=math.radians(1)
        lo=float(os.environ.get('LOAD',lo if cargo is None else cargo)); me=35.3*u(.98,1.02)                      # 0, 2 or 4 kg in the belly drawers; the empty robot 35.3 kg +-2 %
        if os.environ.get('SKEW') and w>.3: lo=float(rng.choice([0.,2.,4.,4.])); sk=rng.uniform()**2                   # training: more of the heavy and slippery ones
        else: sk=None
        s.set(mass=me+lo,load=lo,zc=u(.016,.032),xc=u(-.008,.008),mu=(lambda m:float(os.environ.get('MU',m)) if sk is None else .58+.32*sk)(u(.6,.9)),x=u(.18,.38)+(.22 if s.isdown==1 else s.X[s.n]+.05 if s.isdown==2 else -.18),y=u(-.1,.1),yaw=math.radians(u(-5,5))); s.par['cargo']=lo
        if os.environ.get('START'): q=s.par['cargo']; s.set(**{**{k:x for k,x in s.par.items() if k!='cargo'},'x':1.-float(os.environ['START'])}); s.par['cargo']=q      # the axle just so far before the first riser (.8: the nearest allowed)
        if os.environ.get('MUR'): a,b=[float(v) for v in os.environ['MUR'].split(',')]; q=rng.bit_generator.state; mu=float(np.random.default_rng(int(1e6*s.par['mu'])).uniform(a,b)); s.set(**{**{k:x for k,x in s.par.items() if k!='cargo'},'mu':mu}); s.par['cargo']=lo      # friction from another range, all else the same
        s.Mk=35.3 if not os.environ.get('WEIGH') else (me+lo)*(1+float(os.environ['WEIGH'])*w*np.random.default_rng(int(1e6*me)).uniform(-1,1))      # what the controller takes for its mass: always the empty robot; WEIGH=.05: weighed to 5 %
        return s.know(.010*w,0.,u(-.005,.005),u(-r1,r1),u(-r1,r1),u(-.03,.03),.03*w,int(rng.integers(2,4)) if w>.3 else 1,int(rng.integers(1<<30)),rng)
    def run(s,P,T=40.,rec=0,goal=None,imax=99,i0=1,maxtry=99,tmax=30.):
        P=np.atleast_2d(P); P=np.repeat(P,3,0) if len(P)==1 else P
        if s.isdown==0: P=np.hstack([C.grow(P)[:,:C.NP],np.repeat(BACK[:1],3,0)])
        n=s.n; s.tyr=np.zeros((int(T/s.m.opt.timestep) if TYREC else 1,8)); R_=np.zeros((rec,44)); out=np.zeros(112)
        s.tread_()
        if hasattr(s,'par'): s.check()
        k=rollout(*s.ptr,s.d.qpos,s.d.qvel,s.d.ctrl,s.m.dof_damping,s.sens,s.ix,TL,P,s.Xk,s.Hk,s.Xr,s.Hr,n,getattr(s,'Mk',34.65),T,s.m.opt.timestep*s.sub,s.nb,R_,out,goal or s.goal(),imax,i0,maxtry,tmax,int(s.isdown),s.sub,s.tyr,s.tread_()); s.tyr=s.tyr[1:1+int(s.tyr[0,0])]
        if hasattr(s,'par'): s.same()
        return out,R_[:k]
class Down(Flight):
    isdown=True
    def __init__(s,rise,tread,n=6,jitter=0.,seed=0,dt=.002):
        rng=np.random.default_rng(seed); j=lambda: float(rng.uniform(-jitter,jitter)) if jitter else 0.
        T=WD.Terrain(); s.rise,s.tread,s.n=rise,tread,n; x0=-3.
        s.X=np.array([0.]+[1+i*tread for i in range(n)]); s.H=np.array([(n-i)*rise for i in range(n+1)]); s.Xr,s.Hr=s.X.copy(),s.H.copy()
        for k in range(n):
            e=s.X[k+1]+(j() if k else 0.); t=s.H[k]+j(); T.box((x0+e)/2,0,(e-x0)/2,1.2,t,0.,k,.009); s.Xr[k+1]=e; s.Hr[k]=t
        xml,s.h=T.out(); s._build(xml,dt); s.jit=(jitter,seed)
        import mujoco as mj; m,d=s.m,s.d; s.ptr=(m._address,d._address); s.sens=d.sensordata; s.know()
        mj.mj_resetData(m,d); WD.place(s.r,s.h,.3,0,0); s.q0=d.qpos.copy()
    def at(s,k,dx=.0,phi=-.1,yaw=0.,y=0.):
        "at the foot of riser k-1, both legs where the last step left them (dx: from there)"
        a0=C.notch(np.array([0.,1.,2.]),np.array([0.,s.rise]),1)[1]; x=s.Xr[k-1]-C.RN+C.RE*math.sin(a0)+dx; z=s.Hr[k-1]+.2895
        aF=-math.asin(min((z-s.Hr[k]+C.PX*math.sin(phi)-C.TR)/C.L,.985)); aR=.1-math.asin(max(min((z-s.Hr[max(k-3,0)]-C.PX*math.sin(phi)-C.TR)/C.L,1.),-1.))
        q=s.d.qpos; q[0]=x; q[1]=y; q[2]=z
        a,b,c,d=math.cos(yaw/2),math.sin(yaw/2),math.cos(-phi/2),math.sin(-phi/2); q[3:7]=[a*c,-b*d,a*d,b*c]
        q[s.ix[2]],q[s.ix[3]]=C.STOW+phi-aF,C.STOW-phi-aR
def show(R_,ev=.1,t0=0,t1=99):
    last=None; nxt=0
    for r in R_:
        t=r[18]; md=(int(r[23]),int(r[24]),int(r[25]),int(r[26]))
        if t<t0 or t>t1: continue
        if t>=nxt or md!=last:
            nxt=t+ev; last=md; a=math.degrees
            wF=C.STOW-r[12]+r[6]; wR=C.STOW-r[13]-r[6]
            tf=(r[0]+C.PX*math.cos(r[6])+C.L*math.cos(wF),r[2]+C.PX*math.sin(r[6])+C.L*math.sin(wF)); tr=(r[0]-C.PX*math.cos(r[6])-C.L*math.cos(wR),r[2]-C.PX*math.sin(r[6])+C.L*math.sin(wR))
            print('%5.2f %s i%d F%d R%d x %.3f z %.3f v %5.2f phi %5.1f om %5.2f a %4.1f tipF %.3f %.3f tipR %.3f %.3f tau %4.0f %4.0f %4.0f %4.0f yaw %.1f roll %.1f tyre %.1f tip %.1f body %.1f | N %.0f %.0f w %.0f'%(t,'prep ' if md[0]==0 else 'CROSS',md[1],md[2],md[3],r[0],r[2]-.297,r[3],a(r[6]),r[7],a(r[37]),*tf,*tr,*r[19:23],a(r[10]),a(r[8]),*(r[38:41]*1e3),*r[41:44]))

class Back(Flight):
    """down, tail first: starts on the landing with the nose towards uphill, rolls backwards"""
    isdown=2
    def goal(s): return s.X[1]-.9
    def set(s,*a,**k):
        Flight.set(s,*a,**k); q=s.d.qpos; q[2]=s.q0[2]+s.Hr[s.n]; return s
    def at(s,i,dx=0.,phi=.2,yaw=0.,y=0.,v=-.25):
        "just come down onto tread i, both tips a little above their treads"
        q,qv=s.d.qpos,s.d.qvel; x=(C.notch(s.X,s.H,i+1)[0] if i<s.n else s.X[i]+.12)+dx; z=s.Hr[i]+.2985; q[0]=x; q[1]=y; q[2]=z; qv[0]=v; qv[s.ix[4]]=qv[s.ix[5]]=v/.2935
        a,b,c,d=math.cos(yaw/2),math.sin(yaw/2),math.cos(-phi/2),math.sin(-phi/2); q[3:7]=[a*c,-b*d,a*d,b*c]
        for j,sg in ((2,1.),(3,-1.)):
            aw=0.
            for aw in np.linspace(.35,-1.5,75):                    # lowered until it is 6 mm above the tread
                tx,tz=x+sg*(C.PX*math.cos(phi)+C.L*math.cos(aw)),z+sg*C.PX*math.sin(phi)+C.L*math.sin(aw)
                if min(tz-C.level(s.Xr,s.Hr,s.n,tx+e) for e in (-.055,0.,.055))<C.TR+.012: break
            q[s.ix[j]]=C.STOW+sg*phi-aw
        s.i0=i
    def run(s,P,T=40.,rec=0,goal=None,imax=0,i0=None,maxtry=99,tmax=30.): return Flight.run(s,P,T,rec,goal,imax,s.n if i0 is None else i0,maxtry,tmax)
