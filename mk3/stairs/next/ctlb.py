# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""Stairs down, tail first: the way up run backwards, one nosing at a time, from rest to rest. The robot has turned round on the landing. The nose stays 40-50 degrees up.
The front leg stands on the tread above and is dragged along: its clutch does not let it roll back, so its load brakes. The rear leg swings out past the edge below and
lands two treads down as soon as it can reach (wheel 13-20 degrees over the edge); from there both legs carry a planned share of the weight and set the sinking speed."""
import math, numpy as np
from numba import njit
from ctl import *
from ctl import control
from ctl import clamp, interp, arms, level, soft, land, wheels, ends, notch, FRIC
BACKA=0      # rad
TAKE=.12; FP=1; FPA=.80; FPX=.012
TW_=6.          # s it may wait for a step before it sets down and begins again
# table over (contact angle on the nosing / the one in the notch below; entry 0: in the notch ... 8: on the edge): speed backwards m/s, share of the weight on the legs, nose-up pitch rad, share of the legs' load on the front one (added to what the pitch needs)
GB=['hold','kv','kp','kd','kz','vz0','slow','brk1','brk2','t_set','kpL','kdL','v0','pmax','cz','Nmax','press','lead','vprep','clr','one','lift','kx','shT','gain','brkp','phm','ph0','kom','cap','nfu']
GB0=np.array([.035, 150., 70., 12., 600., .06, .6, 16., 60., .10, 160., 16., .15, 110., 60., 330., 25., 6., .10, .032, .0, 30., 4., 1., 80., 80., .95, .30, 10., .85, 20.])
SEEDB=np.concatenate([[.10,.10,.12,.14,.16,.16,.15,.12,.10],[.60,.75,.80,.80,.75,.70,.60,.30,.10],[.25,.35,.50,.65,.75,.80,.80,.65,.45],[0.]*9,GB0]).astype(float)
# memory: 0 mode (0 on the tread, 1 over the edge) 1 edge 2 front leg stands 3 rear leg stands 4 time at rest 5 time in the mode 9 repeats 14 angle 16 height correction 26 sets down 17 gave up 18 repeats in all 28 what the wheels have learnt to hold

@njit(cache=True)
def control_back(s,P,mem,X,H,n,M,dt,tau):
    """X[1..n], H[0..n]: nosings and heights of the flight, rising in the direction the nose points; the robot moves towards smaller x."""
    x,z,v,vz,phi,om=s[0],s[2]+mem[16],s[3],s[5],s[6],s[7]; dF,dR=s[14],s[15]; W=M*G
    hold,kv,kp,kd,kz,vz0,slow,brk1,brk2,t_set,kpL,kdL,v0,pmax,cz,Nmax,press,lead,vprep,clr,one,lift,kx,shT,gain,brkp,phm,ph0,kom,cap,nfu=[P[4*NK+k] for k in range(31)]
    aF,tfx,tfz,vF,gF,aR,trx,trz,vR,gR=arms(s); lF,lR=L*math.cos(aF),L*math.cos(aR)
    i=int(mem[1]); mem[5]+=dt; a=0.; hF,hR=z+tfz-TR-level(X,H,n,x+tfx),z+trz-TR-level(X,H,n,x+trx); pr=.8; V=0.; al=0.
    # a leg stands when it does not go down any more although it is pushed: the map's height only says where to expect that (+-35 mm). The difference is remembered while it stands
    hF-=mem[20]; hR-=mem[21]
    mem[22]=mem[22]+dt if mem[2]==0 and mem[23]>1. and abs(vF)<.06 and abs(hF)<.035 else max(mem[22]-dt,0.); mem[24]=mem[24]+dt if mem[3]==0 and mem[25]>1. and abs(vR)<.06 and abs(hR)<.035 else max(mem[24]-dt,0.)
    if mem[22]>.02: mem[2]=1.; mem[20]+=hF; hF=0.; mem[22]=0.
    elif mem[2]==1 and hF>.015: mem[2]=0.; mem[20]=0.
    if mem[24]>.02: mem[3]=1.; mem[21]+=hR; hR=0.; mem[24]=0.
    elif mem[3]==1 and hR>.015: mem[3]=0.; mem[21]=0.
    if mem[2]==1: mem[20]+=clamp(hF,-.02,.0)*min(dt/.05,1.)
    if mem[3]==1: mem[21]+=clamp(hR,-.02,.0)*min(dt/.05,1.)
    if i<1:                                                   # down: roll away backwards, the nose comes down
        pr=0.; T=clamp(60.*(-.3-v),-14.,10.)+clamp(-12.*phi-8.*om,-20.,20.)
        tF=gF+land(10.,vF,hF,v0,cz)*lF-2*(dF-om)+soft(vF,hF,v0,cz,lF); tR=gR-clamp(100.*(.35-aR),-30.,30.)-8.*dR
    else:
        up=False; tb=brk2 if mem[3]==1 else clamp(brkp*(min(phm,P[2*NK+8]+ph0) if mem[0]==0 else phm)-brkp*phi-kom*om+W*.024*math.sin(phi),0.,60.)      # braking lifts the nose, only the rear leg holds against it: without it as much as the pitch allows
        if mem[0]==0:                                         # ---- on tread i: to the edge, nose up, the rear leg swings out
            pr=interp(P[2*NK:3*NK],0.) if i<n else min(interp(P[2*NK:3*NK],0.),.52); xh=X[i]+hold      # with the front tip on the landing itself the arm's end stop allows 30 degrees
            vr=clamp(kx*(xh-x),-vprep,vprep); mem[28]=clamp(mem[28]+60.*(vr-v)*dt,-12.,12.); T=kv*(vr-v)+FRIC*clamp(vr/.03,-1.,1.)+mem[28]; up=mem[3]==0 or (i>1 and (abs(v)<.12 or mem[5]>1.2 or x<X[i]+.03))
            T=clamp(T,-brk1,tb); V=0.
            ok=abs(x-xh)<.015 and abs(v)<.06 and -.12<phi-pr<.3 and abs(om)<.4 and mem[2]==1
            mem[4]=mem[4]+dt if ok else max(mem[4]-dt,0.)
            if abs(v)<.05 and x>X[i]+.01: mem[16]+=clamp(H[i]+R-SINK-z,-.03,.03)*min(dt/.1,1.)      # stands on a known tread
            if mem[5]>TW_+(4. if i==n else 0.) and mem[26]==0. and mem[17]==0: mem[26]=1e-6; mem[9]+=1; mem[18]+=1; mem[17]=1. if mem[9]>=2 else 0.      # waits for something that does not come: both legs down, at rest, then once more; twice was enough
            if (mem[26]>0 or mem[17]>0) and x>X[i]-.004:
                mem[26]+=dt; mem[4]=0.; xh=X[i]+hold+.02; pr=.25; up=False; vr=clamp(kx*(xh-x),-vprep,vprep); T=clamp(kv*(vr-v)+FRIC*clamp(vr/.03,-1.,1.)+mem[28],-brk1,tb)
                if mem[26]>2. and mem[17]==0: mem[26]=mem[5]=mem[28]=0.; mem[2]=mem[3]=mem[20]=mem[21]=0.
            if mem[4]>t_set or x<X[i]-.004: mem[0]=1; mem[26]=0.; mem[4]=mem[5]=mem[28]=0.          # over the edge already: the crossing's own rules are the ones that hold it there
        else:                                                 # ---- over the edge
            xn,a0=notch(X,H,i); a=math.asin(clamp((X[i]+RN-x)/RE,0.,1.)) if x>xn else a0; u=a/a0; al=a if x>xn+.01 else 0.
            vr=-interp(P[0:NK],u); sh=interp(P[NK:2*NK],u); pr=interp(P[2*NK:3*NK],u); zg=H[i-1]+R-SINK
            gp=min(math.hypot(x-X[i]-RN,z-H[i]+RN)-RE,z-zg) if x<X[i]+RN else 0.
            vs=min(vr,min(v,0.)*slow)*math.tan(min(a,1.1)) if x>xn+.01 else -vz0-3.*max(z-zg,0.)          # sinking speed that goes with the speed along the nosing
            if x>xn+.01: vs=max(vs,-vz0-lead*max(z-zg,0.))      # and gets slow before the tread below
            if mem[3]==1: V=clamp(sh*W+kz*(vs-vz),0.,cap*(1.-clamp(5.*(abs(s[8])-.03),0.,.4))*W)*(1.-clamp(gain*(gp-.004),0.,.8))
            if a>.06: mem[28]=clamp(mem[28]+300.*(vr-v)*dt,-20.,40.)
            T=kv*(vr-v)+FRIC*clamp(vr/.03,-1.,1.)+mem[28]; T=clamp(T,-brk1,tb)
            up=mem[3]==0 and a<.6
            if z<zg+.008 and x<xn+.03: mem[1]=i-1; mem[0]=0; mem[4]=mem[5]=mem[28]=0.; mem[16]=0.; mem[9]=0.
        pr=min(pr,math.asin(clamp((L*.90+TR+level(X,H,n,x+tfx)-z)/PX,.1,.98)))      # the front leg must reach its tread: without it nothing brakes
        if mem[2]==0. and mem[3]==0.: mem[29]=phi+.1*om           # the wanted pitch moves at 1.2 rad/s at most: thrown up the nose lifts the tip off
        rt=clamp((pr-mem[29])/.05,-1.2,1.2); mem[29]+=rt*dt; pr=mem[29]
        # over the edge the front tip belongs on the tread i+1, right behind its edge: only there the arm is flat enough for the clutch to hold (it brakes while |v| > tan(arm) x sinking speed).
        # Nose up at 50 degrees it does not reach that far: then it is lifted and waits above it; on the tread below it would only spread and push
        wait=False; aFw=0.; dF_=dF-om
        if FP>0. and mem[0]==1 and i<n and a<FPA:
            hw=z+PX*math.sin(phi)-H[i+1]-TR; aFw=-math.asin(clamp((hw-.02)/L,-1.,1.)); rx=PX*math.cos(phi)+math.sqrt(max(L*L-hw*hw,0.))
            if x+rx<X[i+1]+FPX: wait=True; mem[2]=0.; mem[20]=0.; mem[22]=0.
        Mp=(kp if mem[0]==1 else kpL)*(pr-phi)+(kd if mem[0]==1 else kdL)*(rt-om)-shT*T+W*.024*math.sin(phi); ef,er=max(tfx,.08),max(-trx,.08)
        if mem[2]==1 and mem[3]==1 and not up:
            NF=(V*er+Mp)/(ef+er); NR=(V*ef-Mp)/(ef+er)
            if NF<0.: NF=0.; NR=-Mp/er
            if NR<0.: NR=0.; NF=Mp/ef
        elif mem[2]==1: NF=min(Mp/ef,nfu) if mem[0]==1 else Mp/ef; NR=5.      # while the rear leg reaches for its tread the wheels brake and the nose rises by that: the front leg only follows, its push would help the fall
        else: NF=press; NR=one*V-Mp/er if mem[3]==1 else 5.
        NF=clamp(NF,min(press,max(8.,(W*.024*math.sin(phi)+8.*(pr+.1-phi))/ef)) if mem[0]==0 else 8.,Nmax); NR=clamp(NR,0.,Nmax)
        if mem[2]==1: tF=gF+land(NF,vF,hF,v0,cz)*lF-2.*(dF-om)+soft(vF,hF,v0,cz,lF)
        elif wait: tF=gF-clamp(120.*(aFw-aF),-60.,60.)-7.*dF_                        # held just above the tread ahead until it reaches over its edge
        else: tF=gF-7.*(dF-om-min(v0+5.*max(hF-.01,0.),1.2)/max(lF,.1))           # comes down at a set speed
        px,pz=x-PX*math.cos(phi),z-PX*math.sin(phi)            # pivot of the rear arm: how far down may it hang?
        i_=i-1 if mem[0]==1 or up else i-1; at=-1.45
        if i_>=1:
            d,h=px-X[i_],pz-H[i_]; g_=math.hypot(d,h); th=math.atan2(h,d)-math.asin(clamp(clr/max(g_,.05),0.,1.))      # just past the nosing below
            at=-th if L*math.cos(th)>d+TR+.008 else -math.asin(clamp((h-TR-clr)/L,-1.,1.))
            at=max(at,-math.asin(clamp((pz-H[i_-1]-TR+.03)/L,-1.,1.)) if L*math.cos(th)>d+TR+.008 else -1.5)
        else: at=-math.asin(clamp((pz-H[0]-TR+.03)/L,-1.,1.))
        if mem[3]==1 and not up: tR=gR+land(NR,vR,hR,v0,cz)*lR-2.*(dR+om)+soft(vR,hR,v0,cz,lR)
        else: tR=gR-clamp(60.*(at-aR),-lift,lift)-10.*(dR+om)
    mem[14]=a; mem[12]=1. if mem[2]==1 and mem[3]==1 else 0.; mem[23]=tF-gF; mem[25]=tR-gR
    wheels(s,T,al,pmax,tau); ends(s,tF,tR,tau)

NB=4*NK+len(GB)                                               # length of this controller's table
@njit(cache=False)
def control_climb(s,P,mem,X,H,n,M,dt,tau):
    """The way up (ctl.control); a step that fails is gone back down with the controller above, the same as for the way down. P: the climber's table and then this one's (NB).
    memory: 0-31 as in ctl.py, 32 on the way back down, 33-64 the memory of the way down"""
    if mem[32]==0.:
        control(s,P,mem,X,H,n,M,dt,tau)
        if mem[0]==1 and mem[12]>0 and mem[14]<BACKA:         # the climber has just given this step up; low over the notch it settles back by its own rules
            mem[32]=1.; mem[33:65]=0.; mem[33]=1.; mem[34]=mem[1]; mem[33+17]=1.; mem[33+29]=s[6]
    if mem[32]>0.:
        i=int(mem[1]); m=mem[33:65]; q=s.copy(); q[0]+=mem[15]; q[2]+=mem[16]; Y=X.copy()          # what it has measured at rest: this nosing is where the map says, the ones behind as they were found
        if i>1: Y[i-1]+=mem[15]-mem[19]
        if i>2: Y[i-2]+=mem[15]-mem[20]
        control_back(q,P[NP:],m,Y,H,n,M,dt,tau); mem[14]=m[14]; mem[2]=2*m[2]; mem[3]=2*m[3]; mem[5]+=dt
        mem[4]=mem[4]+dt if m[0]==0 and abs(s[3])<.05 and abs(s[7])<.3 else 0.
        if mem[4]>.4 or (m[0]==0 and m[5]>4.):                # it stands on the tread below, on both legs: from there once more
            mem[32]=mem[0]=mem[4]=mem[5]=mem[12]=mem[29]=0.; mem[3]=mem[2]=2; mem[25]=1e-6

@njit(cache=False)
def control_tail(s,P,mem,X,H,n,M,dt,tau):
    """The way down, tail first: to the edge as in control_back's mode 0, over it and to rest in the notch below with the climber's own way back from a step (ctl.control, mem[12]).
    P: the climber's table (NP) and then control_back's (NB). memory: 0-31 as in ctl.py, 32: 0 to the edge, 1 over it and to rest; 33-64 control_back's"""
    m=mem[33:65]; i=int(mem[1])
    if mem[32]==0.:
        if m[1]!=i: m[:]=0.; m[1]=i; m[29]=s[6]; m[9]=mem[9]; m[2]=1. if mem[2]==2 else 0.; m[3]=1. if mem[3]==2 else 0.
        control_back(s,P[NP:],m,X,H,n,M,dt,tau); mem[0]=0.; mem[14]=m[14]; mem[17]=m[17]; mem[18]=m[18]
        if m[1]<i: mem[1]=m[1]
        elif i>=1 and m[0]==1 and m[14]>TAKE:                 # it is over the edge and rolls
            t=mem[18]; mem[:32]=0.; mem[0]=1.; mem[1]=i; mem[2]=2.; mem[3]=2.; mem[12]=1.; mem[18]=t; mem[6]=m[14]; mem[32]=1.
    elif i>=1:
        b=mem[17]; control(s,P,mem,X,H,n,M,dt,tau); mem[17]=b
        if mem[0]==0 and mem[25]>0.:
            mem[4]=mem[4]+dt if abs(s[3])<.05 and abs(s[7])<.3 and s[2]<H[i-1]+R+.01 else 0.
            if mem[4]>.25 or mem[25]>1.4: mem[32]=0.; mem[4]=0.; mem[0]=0.; mem[25]=0.; mem[1]=i-1.; mem[9]=0.; mem[18]=0.
