# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""Stairs up: from rest to rest, one nosing at a time. Planar references over the contact angle of the wheel on the nosing it climbs."""
import math, numpy as np
from numba import njit
import spec as S
MM=1e-3
R,RN,PX,L,TR=S.R_FREE*MM,.009,S.PIVOT_X*MM,S.ARM_L*MM,S.TIP_R*MM
STOW,QMAX=math.radians(S.STOW_DEG),math.radians(S.STOW_DEG-S.MIN_DEG)
SINK=.0025; RE=R+RN-SINK; G=9.81; ARM_G=.23
NK=9
KNOT=np.array([1.,.86,.72,.58,.45,.33,.22,.11,0.])      # contact angle / contact angle in the notch
# parameters: a 4 x NK table (axle speed m/s, vertical force of front tip and rear tip N, nose-up pitch rad) and these
GN=['delta','a_rel','a_rr','kv','kp','kd','wF','phi_tol','v_app','cg','aR_up','kT','brake','press','t_set','kpL','kdL','v0','dphi','pmax','cz','aFr','kwp','kwd','wmax','kA','lift','sld','kz','ki','lx','lf','lv','lw','d0','ktr','ks','tb','tp','kg','amax','rl','tbp','fd','cn','ae']
G0=np.array([.024, .40, .10, 160., 60., 12., .25, .25, .20, .5, .6, .0, 45., 20., .12, 90., 16., .20, 0., 110., 80., .15, 25., 5., 10., .3, 15., 2.5, 0., 0., 300., 90., 300., 0., .012, 1., .8, 10., 20., 60., .85, .022, 8., .02, 0., .05])
SEEDU=np.concatenate([[.25,.35,.4,.45,.5,.5,.45,.4,.3],[110,100,90,70,40,10,0,0,0],[190,185,175,165,150,130,100,0,0],[0,.17,.3,.42,.5,.55,.6,.6,.6],G0]).astype(float)
NP=4*NK+len(GN); DEEP=.334; T_RAMP=.08; T_PUSH=12.; T_WAIT=6.; TRIES=2; STALL=.85; AGAIN=.2; CLR=.026; RO=.15; RT=80; RD=10; WC=12; NM=.15; NO=.15; NK_=3; LP=28; VS=1.06; VL=1.06; MG=.02; PN=9.; PR=.95; TN=15.; CATCH=1; FA=0.; VF=9.; TF=0.; FW=99.; CL=.010; RZ=9.; GZ=20.; NC=.03; VD=.34; ND=1.; FAR=.08; RL=99.; KEEP=1.; SW=2.5; OS=.5; KL=0.; OL=1.2; DF=.16; TS=8.; PF=8.; GT=.015; GU=1.; OG=40.; OM=.3; OT=25.; TV=.04; PP=1.2; LQ=1.3; LA=.19; DN=45; FQ=1; FM=2.; VB,VBA,VBK=9.,3.,0.; VGO=0.; HOLD=.03; RAISE=2.5; FRIC=1.6; LR=.15; LU=.6; MP=.01; VR=.8; TH=.75; T2=1.5; KU=150.; HP=120.; HW=20.; NF=.011          # FRIC: what the drive loses in its bearings (N m, both wheels)
# state: x y z v vy vz phi om roll rollrate yaw w qF qR dF dR wl wr t (phi, om: nose up; yaw: from the direction of the flight)
# memory: 0 mode(0 prepare,1 cross) 1 edge i 2 front arm(0 up,1 coming down,2 stands) 3 rear arm(the same) 4 time at rest 5 time in the mode 6 smallest angle
#         7,8 time each arm has stood 9 repeats at this edge 10,11 stall counters 12 retreating 13 how far the raised rear arm leans forward 18 repeats in all 19, 20 x corrections of the last two edges 21 vertical force the arms add (learnt: load) 22 riser nearer than drawn 23 pitch at rest minus wanted pitch (learnt) 25 how long it has been setting itself down 14 contact angle 15,16 corrections of x and z found at rest 17 gave up

@njit(cache=True,error_model='numpy',fastmath=True)
def clamp(x,a,b): return a if x<a else b if x>b else x

@njit(cache=True,error_model='numpy',fastmath=True)
def notch(X,H,i):
    """axle x where the wheel stands on tread i-1 and touches nosing i; contact angle there"""
    a=math.acos(clamp((R-SINK+RN-(H[i]-H[i-1]))/RE,-1.,1.))
    return X[i]+RN-RE*math.sin(a),a

@njit(cache=True,error_model='numpy',fastmath=True)
def ik(fx,fz):
    """nose-up pitch and body angle of the front arm that put its tip at (fx,fz) from the axle"""
    u=math.hypot(fx,fz); umax=PX+L-.0015
    if u>umax: fx*=umax/u; fz*=umax/u; u=umax
    cg=clamp((u*u+PX*PX-L*L)/(2*u*PX),-1.,1.)
    phi=math.atan2(fz,fx)+math.acos(cg)
    return phi,math.atan2(fz-PX*math.sin(phi),fx-PX*math.cos(phi))-phi

@njit(cache=True,error_model='numpy',fastmath=True)
def interp(tab,u):
    if u>=KNOT[0]: return tab[0]
    for k in range(1,NK):
        if u>=KNOT[k]:
            f=(KNOT[k-1]-u)/(KNOT[k-1]-KNOT[k]); return tab[k-1]+f*(tab[k]-tab[k-1])
    return tab[NK-1]

@njit(cache=True,error_model='numpy',fastmath=True)
def level(X,H,n,x):
    """height of the drawn stairs at x (the higher one within 20 mm)"""
    h=-9.
    for e in (-.02,.02):
        k=0
        for i in range(1,n+1):
            if x+e>X[i]: k=i
        h=max(h,H[k])
    return h

@njit(cache=True,error_model='numpy',fastmath=True)
def passes(d,hz,v,phi,om,T):
    """How far the front tip will stay off the next riser when the arm rises now (m). d: axle to riser, hz: axle above the tread on that riser, T: time until the tip is as high as
    the nosing. Nose and wheels go on as they are: where the pivot will be then, and the arm from there to the height of the nosing"""
    p=phi+om*T; q=clamp((-hz-PX*math.sin(p))/L,-1.,1.)
    return d-v*T-PX*math.cos(p)-L*math.sqrt(1.-q*q)-TR

@njit(cache=True,error_model='numpy',fastmath=True)
def arms(s):
    """world angles, tips from the axle, vertical speeds of the tips, gravity torques: front, rear"""
    phi,om,vz=s[6],s[7],s[5]; c,sn=math.cos(phi),math.sin(phi)
    aF,aR=STOW-s[12]+phi,STOW-s[13]-phi; cF,cR=math.cos(aF),math.cos(aR)
    return (aF,PX*c+L*cF,PX*sn+L*math.sin(aF),vz+PX*c*om+L*cF*(om-s[14]),-G*ARM_G*cF,
            aR,-PX*c-L*cR,-PX*sn+L*math.sin(aR),vz-PX*c*om-L*cR*(s[15]+om),-G*ARM_G*cR)

@njit(cache=True,error_model='numpy',fastmath=True)
def soft(vtz,gap,v0,cz,lever):
    """torque that keeps a tip from landing hard: it may sink at v0 near the ground, faster far above it"""
    return -cz*max(-vtz-min(v0+4.*max(gap-.018,0.),1.2),0.)*max(lever,.08)

@njit(cache=True,error_model='numpy',fastmath=True)
def land(F,vtz,gap,v0,cz):
    """a small push F on a tip, taken away while the tip still falls: it lands at about v0 whatever pushes; a loaded leg (above 70 N) keeps its force"""
    r=-vtz/min(v0+4.*max(gap-.018,0.),1.2); return F*(1.-clamp((70.-F)/25.,0.,1.)*clamp(2.*r-1.,0.,1.)) if F>0 else F

@njit(cache=True,error_model='numpy',fastmath=True)
def wheels(s,T,al,pmax,tau):
    """drive torque T on both, heading straight up the flight, slip limited; al: slope of the axle's path"""
    v,vz,om,w=s[3],s[5],s[7],s[11]
    T=.5*clamp(T,-2*pmax,2*pmax); Td=.5*clamp(26.*w+60.*clamp(s[10]+clamp(1.0*s[1],-.1,.1),-.3,.3),-25.,25.)
    lim=.22+.15*abs(v); vt=v*math.cos(al)+vz*math.sin(al)
    for j in range(2):
        sg=1. if j==0 else -1.
        sl=(R-SINK)*(s[16+j]-om)-vt+sg*w*.09; t=T+sg*Td
        if abs(sl)>lim: t-=40*(sl-math.copysign(lim,sl))
        tau[j]=clamp(t,-120.,120.)

@njit(cache=True,error_model='numpy',fastmath=True)
def ends(s,tF,tR,tau):
    if s[12]>QMAX-.04: tF-=300*(s[12]-QMAX+.04)
    if s[13]>QMAX-.04: tR-=300*(s[13]-QMAX+.04)
    tau[2],tau[3]=clamp(tF,-120.,120.),clamp(tR,-120.,120.)

# what is learnt of the flight, est (14 numbers): 0 tread, 1 its weight (1/m2), 2 rise, 3 its weight, 4 last riser felt, 5 height of the axle at the last rest, 6 step it belongs to, 7 step last looked at,
# 8 the next riser as last seen, 9 how much the map shows the next riser too far (learnt from the risers felt; the map of today: -.02), 10 its weight
SJ,SA,SB,SV,ST,SH,SQ,SR=.0045,.025,.020,.018,.019,.011,.0055,.006     # 1 sigma (m): how evenly stairs are built; tread and riser from afar; bias of the map; next riser in the map; depth of the tread after it; height of the next tread against the axle; rise from the next tread to the one after; tread between two risers felt
@njit(cache=True,error_model='numpy')
def first(X,H,n,mx1,mx2,mh1,mh2,est):
    """what is known of the flight before the first step, from the map at rest .6 m before it, as the map has it: risers 1 and 2, treads 1 and 2"""
    est[:]=0.; est[0]=clamp(mx2-mx1,.22,.42); est[1]=1/SA**2; est[2]=.15*mh1+.85*(mh2-mh1); est[3]=1/SQ**2; est[10]=1/SB**2; X[1]=mx1; H[1]=.3*mh1+.7*est[2]
    for j in range(2,n+1): X[j]=X[j-1]+est[0]; H[j]=H[j-1]+est[2]
@njit(cache=True,error_model='numpy')
def rests(mem):
    "it stands for longer: given up, or asked to stop (from outside), in a notch or before the first riser"
    return mem[0]==0 and (mem[17]>0 or mem[68]>0 and (mem[25]>0 or mem[69]>0))
@njit(cache=True,error_model='numpy')
def reckon(s,o,v,vy,dt,stopped):
    """The robot's own place, height and heading, counted from the wheels, the inertia and the gyro since the start. The climber knows nothing else: when the localisation corrects itself, a robot that holds a place
    in the MAP drives there. s[0], s[1], s[2], s[10]: the pose as the map has it now, replaced here; v, vy: speed along and across the robot, s[5] up, s[11] turning. o: own x, y, z, heading; map minus own x; started; mean
    speeds. stopped: it has given up, or it was asked to stop, and stands (rests): then what the sensors creep while nothing moves is not counted. Without that a stop of 10 min turned its own heading
    by the gyro's zero, .02 deg/s, and it fell sideways when it went on"""
    x=s[0]
    if o[5]==0.: o[0],o[1],o[2],o[3],o[5]=s[0],s[1],s[2],s[10],1.
    else:
        for j,q in ((6,v),(7,s[11]),(8,s[5])): o[j]+=min(dt/.3,1.)*(q-o[j])
        if not (stopped and abs(o[6])<.01 and abs(o[7])<.02 and abs(o[8])<.01):
            o[3]+=s[11]*dt; c,sn=math.cos(o[3]),math.sin(o[3]); o[0]+=(v*c-vy*sn)*dt; o[1]+=(v*sn+vy*c)*dt; o[2]+=s[5]*dt
    c,sn=math.cos(o[3]),math.sin(o[3]); o[4]=x-o[0]
    s[0],s[1],s[2],s[10],s[3],s[4]=o[0],o[1],o[2],o[3],v*c-vy*sn,v*sn+vy*c
@njit(cache=True,error_model='numpy')
def look(X,H,n,i,est,mx1,mx2,mh1,mr):
    """at rest in the notch of step i, .3 s after it got there: the map shows the next two risers (mx1, mx2), the height of the next tread above the present one (mh1) and the rise from there to the tread
    after it (mr); nan: there is none. To be called only with fresh readings of the front camera: without them the front tip stays up, and in the end the robot stands on both arms and says so"""
    if i>=n or est[7]==i or not mx1==mx1: return
    if i>1 and abs(mx1-est[9]-X[i]-est[0])>FAR: return      # not the stairs it has felt so far (a map from before a correction of the pose, or a step it cannot take): as good as no reading
    est[7]=i; est[11]=est[8]; est[8]=mx1
    if mx2==mx2: w=1/ST**2; est[0]=(est[1]*est[0]+w*clamp(mx2-mx1,est[0]-.06,est[0]+.06))/(est[1]+w); est[1]+=.5*w      # half: what two looks have in common
    if mr==mr: w=1/SQ**2; est[2]=(est[3]*est[2]+w*mr)/(est[3]+w); est[3]+=.5*w
    place(X,H,n,i,est)
    v=SJ**2+1/est[3]; k=v/(v+SH**2); H[i]=H[i-1]+est[2]+k*(mh1-est[2])
    for j in range(i+1,n+1): H[j]=H[j-1]+est[2]
@njit(cache=True,error_model='numpy')
def place(X,H,n,i,est):
    v=SJ**2+1/est[1]; k=v/(v+SV**2+1/est[10]); p=X[i]+est[0]; X[i+1]=p+k*(est[8]-est[9]-p) if est[7]==i else p
    for j in range(i+2,n+1): X[j]=X[j-1]+est[0]
@njit(cache=True,error_model='numpy')
def felt(X,H,n,i,est,mem,z):
    """at rest in the notch of step i (control has just gone from mode 0 to mode 1): the riser is where the wheels stand against it. Treads and rises learnt that way count more than the map"""
    X[i]-=mem[15]; mem[15]=0.
    if est[6]==i-1 and i>1:
        w=1/SR**2; est[0]=(est[1]*est[0]+w*clamp(X[i]-est[4],est[0]-.03,est[0]+.03))/(est[1]+w); est[1]+=w
        w=1/SR**2; est[2]=(est[3]*est[2]+w*clamp(z-est[5],est[2]-.02,est[2]+.02))/(est[3]+w); est[3]+=w
        if est[7]==i-1 or est[7]==i: b=(est[11] if est[7]==i else est[8])-X[i]; w=1/SV**2; est[9]=(est[10]*est[9]+w*clamp(b,-.06,.06))/(est[10]+w); est[10]+=w
    est[4]=X[i]; est[5]=z; est[6]=i
    if i<n: place(X,H,n,i,est)

@njit(cache=True,error_model='numpy',fastmath=True)
def control(s,P,mem,X,H,n,M,dt,tau):
    """X[1..n], H[0..n]: nosings and tread heights as drawn; P: parameters; writes tau (wheelL wheelR armF armR)."""
    x,z,v,phi,om=s[0]+mem[15],s[2]+mem[16],s[3],s[6],s[7]
    dF,dR=s[14],s[15]
    delta,a_rel,a_rr,kv,kp,kd,wF,phi_tol,v_app,cg,aR_up,kT,brake,press,t_set,kpL,kdL,v0,dphi,pmax,cz,aFr,kwp,kwd,wmax,kA,lift,sld,kz,ki,lx,lf,lv,lw,d0,ktr,ks,tb,tp,kg,amax,rl,tbp,fd,cn,ae=[P[4*NK+k] for k in range(46)]
    aF,tfx,tfz,vF,gF,aR,trx,trz,vR,gR=arms(s); lF,lR=L*math.cos(aF),L*math.cos(aR)
    a0_=1.; i=int(mem[1]); mem[5]+=dt; mem[7]+=dt; mem[8]+=dt; T=0.; a=0.
    if CATCH>0 and 1<i<=n and z<H[i-1]+R-SINK-.05 and x<X[i-1]-.02 and mem[96+1]>0.:      # it rolled back over the edge behind and is on its way to the tread below: catch it there, both arms down, and stay
        i-=1; mem[1]=i; mem[0]=mem[4]=mem[5]=mem[12]=mem[30]=mem[13]=mem[15]=mem[19]=mem[20]=mem[22]=mem[24]=mem[27]=mem[29]=0.; mem[2]=mem[3]=2; mem[7]=mem[8]=1.; mem[25]=1e-6; mem[17]=1; mem[92]+=1
    hF,hR=z+tfz-TR-level(X,H,n,x+tfx),z+trz-TR-level(X,H,n,x+trx)
    if i>n:                                                   # on the landing: roll on, both arms down
        T=clamp(60.*(.3-v),-8.,8. if v>.1 else 14.)+clamp(-12.*phi-8.*om,-25.,25.);     # the wheels first of all damp the body's swinging (it hangs about 30 mm below the axle, more with cargo): a strong hold on the speed drives it
        up=clamp(60*(0.-phi)-12*om,-30.,30.)
        tF=gF+land(25.,vF,hF,v0,cz)*lF+max(up,0.)*min(land(1.,vF,hF,v0,cz),1.)-2*(dF-om)+soft(vF,hF,v0,cz,lF)
        if x>X[n]+.62 and phi<.25: mem[3]=1                    # the rear tip only where the landing is under it
        if mem[3]>=1: tR=gR+land(25.,vR,hR,v0,cz)*lR+max(-up,0.)-2*(dR+om)+soft(vR,hR,v0,cz,lR)
        else: tR=gR-clamp(100*(.35-aR),-40,40)-8*dR
    else:
        xn,a0=notch(X,H,i); a0_=a0
        k=min(i+1,n)
        E=mem[96:110]; known=E[1]>0.                            # E: what is learnt of the flight on the way (first, look, felt); without it the edges are taken as given
        Tm=E[0] if known else (X[n]-X[1])/(n-1) if n>1 else .32                    # tread of the whole flight: a single one is only known to +-20 mm
        far=known and i==1 and E[7]<1.                          # before the first look from the notch the tread is only known to +-30 mm: the arms wait in the posture for a usual one
        if i<n and Tm>DEEP and not known: k=i                   # deep flights: the tread after the next is out of reach, the front tip stands on the one ahead. Never decided on what the map says (known): stairs that deep are not climbed at all
        mg=(MG if i==1 else .010) if known else 0.            # the edge ahead is only known to 10 (first step) or 6 mm (1 sigma), and too near is worse than too far: a tip 5 mm behind the edge slips off it
        fx=mg*(k>i)+(X[i]+clamp(X[i+1]-X[i],.29,.325)+delta if far and k>i else X[i+1]+delta if k>i and known else min(X[i+1],X[i]+Tm+.012)+delta if k>i else min(X[i]+.32,xn+.545) if i==n else min(X[i]+.32,min(xn+.545,X[i+1]-TR-.004-3.*delta)))-xn; fz=H[k]+TR-(H[i-1]+R-SINK)      # the front tip's place, seen from the notch
        pL,bL=ik(fx,fz); wL=bL+pL; pT=pL+dphi
        zc_=H[i-1]+R-SINK
        if i>2:                                               # not more nose-up than what lets the rear tip land on its tread
            hz,xr=zc_-H[i-2]-TR,xn-X[i-2]+mem[20]-.035
            if PX*math.cos(pT)+math.sqrt(max(L*L-(hz-PX*math.sin(pT))**2,0.))>xr:
                lo,hi=-.1,pT
                for _ in range(6):
                    pT=.5*(lo+hi)
                    if PX*math.cos(pT)+math.sqrt(max(L*L-(hz-PX*math.sin(pT))**2,0.))>xr: hi=pT
                    else: lo=pT
                pT=lo
        aRm=math.asin(clamp((H[i-1]+TR+.03-z+PX*math.sin(phi))/L,-1.,1.))       # the raised rear arm stays above tread i-1
        aFm=math.asin(clamp((H[k]+TR+.035-z-PX*math.sin(phi))/L,-1.,1.))        # the raised front arm above tread i+1
        # the rear tip swings in on an arc, and the body turns against the swinging arm: where would it land?
        aRl=-math.asin(clamp((z-PX*math.sin(phi)-H[max(i-2,0)]-TR)/L,-1.,1.))
        pp_=phi+clamp(.3*om,-.2,.2)-(.10*max(aR-aRl,0.) if mem[3]<2 else 0.)
        h_=z-PX*math.sin(pp_)-H[max(i-2,0)]-TR
        miss=i>2 and mem[0]==0 and x-PX*math.cos(pp_)-math.sqrt(max(L*L-h_*h_,0.))<X[i-2]-mem[20]+(.004 if mem[3]>0 else .012)-(0. if mem[5]<4. else .03 if mem[3]==0 else .2)      # after 4 s: try it, a tip that misses its tread is raised again
        if mem[0]==0:                                         # ---- into the notch, body down, arms on their places
            a=a0 if x>xn-.02 else 0.
            if mem[68]>0. and mem[25]==0. and mem[17]==0 and (mem[4]>t_set or mem[5]>T_WAIT): mem[25]=1e-6; mem[4]=0.      # asked to stop (mem[68], from outside): no new crossing, both arms down, until it may go on. Not a failed try
            if mem[25]==0 and mem[5]>T_WAIT+(4. if i==1 else 0.) and mem[17]==0:      # it waits for something that does not come: both arms down, then once more from the beginning
                mem[25]=1e-6; mem[9]+=1; mem[18]+=1
                if mem[9]>=TRIES: mem[17]=1                    # twice was enough: it stays on both arms and says so
            if mem[25]>0 and mem[17]==0:
                mem[25]+=dt if (abs(v)<.05 and abs(phi-pT)<.2) or mem[5]>4. else 0.
                if mem[25]>1.5 and mem[68]==0.:
                    fits=KEEP>0. and i>1 and (not known or i>=n or E[7]==i) and mem[2]==2 and mem[3]==2 and abs(phi-pT)<.12 and abs(xn-x)<.025 and abs(z+tfz-H[k]-TR)<.03 and x+tfx>X[k]+.004 and abs(z+trz-H[max(i-2,0)]-TR)<.03 and (i==2 or x+trx>X[i-2]-mem[20]+.002)
                    if fits: mem[25]=mem[5]=mem[13]=mem[22]=mem[4]=0.      # both tips happen to stand where they belong: go on from here
                    else: mem[25]=mem[2]=mem[3]=mem[5]=mem[13]=mem[22]=mem[23]=0.
            low=mem[2]==0 and z+tfz-TR-H[k]<.02 and x+tfx+TR>X[k]-.16 and (i>1 or (known and mem[81]>=1))    # the front tip is still below its tread with the riser close: up first, everything else later
            bk=.03 if low and mem[9]>0 else 0.                # after a failed try: it swings forward while it rises and would throw the robot off the riser. Stand back, and push with no more than 50 N
            down=mem[25]>0 or mem[17]>0                        # both tips to the ground, whatever the pitch, and the wheels hold the place
            xh=X[max(i-1,0)]-mem[19]+HOLD                      # just past the edge it has crossed
            if mem[31]>0 and not low: mem[31]=0.
            d=xn-x; free=not (mem[2]==2 and mem[3]==2)
            feel=known and ((i==1 and mem[81]==0.) or (i>1 and mem[81]<i and mem[5]>FW and mem[30]==0 and mem[25]==0 and mem[17]==0 and free))                 # the first riser is only known from the map, to +-25 mm: the wheels look for it before a tip comes down
            # rolling back towards the edge behind with the nose up and no arm on the ground: both arms down at once, nothing else can stop it
            if i>1 and mem[30]==0 and mem[25]==0 and mem[17]==0 and mem[3]<2:
                mem[89]=mem[89]+dt if v<-.07 and x<X[i-1]-mem[19]+.05+.15*max(-v,0.) and phi>pT+.12 else max(mem[89]-dt,0.)
                if mem[89]>.03: mem[25]=1e-6; mem[89]=0.; mem[18]+=1; mem[90]+=1
            if mem[5]<.02 or mem[30]>0 or mem[25]>0:
                mem[82]=mem[83]=mem[87]=mem[95]=0.
                if i>1: mem[86]=0.
            if known and (feel or (i>1 and mem[81]<i and mem[30]==0 and mem[25]==0)):      # later risers: only when one stops the wheels before its place
                mem[82]+=min(dt/.1,1.)*(v-mem[82]); mem[87]+=min(dt/.1,1.)*(mem[85]-mem[87]) if d<(DF if feel else .12) else 0.
                mem[83]=mem[83]+dt if d<(DF if feel else .12) and (feel or d>.008) and abs(mem[82])<.015 and mem[87]>3.+FRIC else 0.
                mem[95]=mem[95]+dt if i>1 and free and mem[5]>SW and .004<d<.035 and abs(mem[82])<.01 else 0.      # it leans on a riser that is a little nearer than thought: the push only lifts the nose (15 deg), and the rear tip then misses its tread
                if mem[83]>.12 or mem[95]>.5:
                    mem[81]=i; X[i]-=d; xn-=d; d=0.; mem[82]=mem[83]=mem[86]=mem[87]=mem[24]=mem[22]=mem[95]=0.; feel=False
                    if i<n: place(X,H,n,i,E)
            up=kpL*(pT-phi)-kdL*om+KL*(max(-om-OL,0.)-max(om-OL,0.))      # the arms turn the body, but not faster than OL: what swings lands hard
            mem[93]=min(mem[93]+4.*dt,PF) if feel and d<DF and abs(mem[82])<.02 and abs(v)<.15 and mem[5]>1. else max(mem[93]-12.*dt,0.)      # it stands although it should creep on: is that the first riser? Push harder; what does not give way is one
            if not free:                                      # both tips stand and hold the pitch: creep on until the riser stops it: that is where the nosing is
                vr=clamp(sld*d+.05,.07,v_app); T=clamp(kv*(vr-v),-brake,T_PUSH+clamp(-300.*(v+.03),0.,40.))+FRIC*clamp(vr/.03,-1.,1.)-clamp(OG*(om-OM),0.,OT)      # the rear tip is light and may be in the air: the drive must not throw the nose up, the tip would come down hard
            elif d>.06 and bk==0.:                                       # rolling on to the next riser: braking would throw the nose down, the riser stops it without that
                vr=clamp(sld*d+.05,.07,v_app); T=clamp(kv*(vr-v),-tb-tbp*clamp(2.*(phi+.15*om-pT),0.,1.5),T_PUSH)+FRIC*clamp(vr/.03,-1.,1.)+clamp(kwp*(pT-phi)-kwd*om,-wmax,wmax)+mem[93]
            else:                                             # no arm to hold the pitch: the wheels hold place and pitch together, a little short of the riser
                ex_=xn-d0-bk+mem[22]+(.02*clamp(.3*(mem[5]-2.5),0.,1.) if SW>50. or mem[81]<i else 0.)-x      # takes long: up against the riser, so that the rear tip gets over its tread
                if feel: mem[86]=min(mem[86]+.05*dt,.09); ex_+=mem[86]-.012      # creeps on until the first riser stops it
                T=lx*clamp(ex_,-.12,.06)-lv*v+lf*(pT+mem[23]-phi)-lw*om
                if low and mem[31]>0: T=lx*clamp(ex_,-.12,.06)-lv*v+HP*(mem[70]-phi)-HW*om      # the front tip rises past the next nosing: the nose stays where it was until it is over, a falling nose pushes the tip forward against the riser
                T=clamp(T,-tb-tbp*clamp(2.*(phi+.15*om-pT),0.,1.5),tp);
                T+=mem[93]; T+=FRIC*clamp(T/1.5,-1.,1.)
                if abs(ex_)<.08 and abs(v)<.15: mem[23]=clamp(mem[23]-ktr*ex_*dt,-.35,.35)    # the pitch at which it stands still by itself (its load is never quite in the middle)
                mem[24]+=min(dt/.15,1.)*(T-mem[24])            # the noise of the speed must not look like a riser
                if mem[24]>2.5 and abs(v)<.02 and ex_>-.02 and d<.05: mem[22]=max(mem[22]-.04*dt,-.03)               # the riser is nearer than drawn: do not lean on it
                elif mem[24]<1.: mem[22]=min(mem[22]+.04*dt,0.)      # nothing stops the wheels: back to the drawn place
            if i>1 and x<X[i-1]-mem[19]+(.024 if mem[30]==0 else 0.): T=max(T,clamp(kv*(.12-v),0.,25.)*clamp((1.-phi-.2*om)/.3,0.,1.))      # never back over the edge behind
            if down and d>.02: T=max(T,clamp(kv*(clamp(sld*d+.05,.07,v_app)-v),0.,DN)*(1. if mem[3]==2 and phi<1.2 else clamp((1.-phi-.2*om)/.3,0.,1.)))      # arriving from a failed step: stop before the edge behind
            if ND>0. and i>1 and mem[30]==0 and mem[3]<2 and phi>pT+.05 and x>X[i-1]-mem[19]+.024: T=max(T-clamp(OG*(om-OM),0.,OT),min(T,0.))      # no rear tip on the ground yet: driving on throws the nose up, the front tip comes off its tread, slips back over the edge and falls on it
            mem[13]=0. if mem[3]>0 else mem[13] if mem[30]>T2 else clamp(mem[13]+ks*dt*(phi+.3*om-pT-.08),0.,2.2)   # nose too high: the raised rear arm leans forward, its weight lets the nose sink
            aRm=min(aRm+mem[13],max(1.45-phi,aRm))            # never over the body: above 90 deg the arms meet each other and the mast
            if mem[30]>0:                                     # just over an edge: the front tip still stands on the tread ahead. On it the wheels can brake (their torque would only throw the nose), and the nose comes down slowly
                mem[30]+=dt; tl=max(pT+.05,.45); tl=max(tl,math.acos(clamp((X[k]-NC-TR-L-x)/PX,.70,1.))) if NC<.5 and k>i else tl
                wt=mem[30]>T2                                 # it does not get clear: stand 12 mm further back and lift the nose, that is 25 to 35 mm more room. Never up without the check: if this does not help either, it stays where it stands and says so
                if wt: tl+=.15; xh-=.012
                to=max(tl,mem[29]-1.5*dt); to=min(to,mem[29]+.6*dt) if wt else to; rt=(to-mem[29])/dt; mem[29]=to
                T=clamp(900.*(xh-x)-350.*v,-45. if hF<(.012 if TS==0. else .025) and mem[10]>0. else -10.,30.)
                mem[71]=clamp(mem[71]+KU*(to-phi)*dt,0.,40.); U=clamp(60.*(to-phi)+9.*(rt-om)+mem[71]-T,0.,80.)
                clear=passes(X[k]-x,z-H[k],mem[88],phi,om,max(H[k]-z-tfz,0.)/VR)>(MP if mem[30]<TH else .5*MP)      # the front tip gets past the next nosing when the arm rises
                mem[88]+=min(dt/.04,1.)*(v-mem[88])            # one noisy sample of the speed must not end this: still rolling, the rising arm meets the next riser and pushes the robot off its tread
                if abs(mem[88])<.04 and phi<tl+.12 and (phi>tl-.06 or NC>.5) and -LR<om<LU and (clear or k==i): mem[70]=min(mem[29],phi+.05); mem[30]=mem[29]=mem[2]=mem[5]=mem[10]=mem[71]=0.; mem[31]=1.
            fs=30.*min(1.,.3+mem[5]/.4) if i==1 else 30.; ft=20.; ra=clamp(kA*(kwp*(pT-phi)-kwd*om),-15.,15.)      # raised arms swing against the body's rotation
            if mem[30]>0:
                mem[94]=mem[94]+1 if hF<.03 and -vF<.1 else 0          # it is sent down at .25 m/s or more and does not go: it stands, even if pitch and map (1 deg are 9 mm) say that there is air below it
                if (hF<.004 and (VD>9. or -vF<.12)) or (TS>0. and mem[94]>TS): mem[10]=1.      # the drawing alone does not count: 1 deg of pitch are 9 mm, and brake and arm would then throw the tip down
                if mem[10]>0. and hF<.03: tF=gF+land(8.,vF,hF,v0,cz)*lF+U*clamp(lF/max(tfx,.2),0.,1.)-2*(dF-om)+soft(vF,hF,v0,cz,lF)
                elif VD>9.: tF=gF-7*(dF-om-min(.25+5.*max(hF-.01,0.),1.)/max(lF,.1))
                else: tF=gF-12*(dF-om-max(min(.25+5.*max(hF-.01,0.),VD)+min(s[5]+PX*math.cos(phi)*om,0.),.05)/max(lF,.1))+soft(vF,hF,VD,cz,lF)      # the nose stood too high: the tip comes down at a set speed first
            elif mem[2]==0:                                     # raised, clear of the nosing it has to pass over
                w=max(wL+aFr,min(aFm,wL+aFr+.2))
                hz=z+tfz-H[k]-TR; near=RZ<9. and -.075<hz<-.015 and x+tfx+TR>X[k]-.03       # beside the next nosing, and the map does not know to 10 mm whether it gets past: slowly there, a touch must not become a blow
                if low and mem[31]>0: tF=gF-(GZ if near else 8.)*(dF-om+min(RZ if near else RAISE,8.*(w-aF)))      # steadily: thrown up it would push the robot back
                elif low: tF=gF-clamp(120*(w-aF),-30.,min(70.,8.+50.*L*abs(math.sin(aF))) if bk>0. else 70.)-3*(dF-om)+(min(ra,0.) if bk==0. else 0.)
                else: tF=gF-clamp(120*(w-aF),-fs,fs)-7*(dF-om)+ra+soft(vF,hF,v0,cz,lF)
                if (d<.03 and abs(aF-w)<.12 and phi<pT+phi_tol and abs(v)<.15 and not feel and (not known or i>=n or E[7]==i)) or (down and not low): mem[2]=1; mem[10]=0
            else:
                g=z+tfz-H[k]-TR
                if known and i<n and k>i and not down and g<-.06 and x+tfx<X[k]+.12:      # it fell past the edge: that edge is further away than the map said
                    X[k]=max(X[k],x+tfx+.03); mem[2]=0; mem[10]=0; mem[84]+=1
                elif ND>0. and known and i<n and k>i and not down and mem[2]==2 and mem[7]>.3 and g<-.018 and x+tfx<X[k]+.006 and mem[35]!=k:      # it hangs on the corner of the nosing instead of standing on the tread: as soon as the nose rises, it falls off
                    X[k]=max(X[k],x+tfx+.012); mem[2]=0; mem[10]=0; mem[84]+=1; mem[35]=k      # once per step: a pitch 1 deg wrong looks the same, and the edge would wander out of reach
                if mem[2]==1:                                 # down at a set speed until something stops it
                    vd=min(v0+4.*max(g-.018,0.),1.0)
                    hang=pp_<pT-.15 and mem[5]>1.2             # the nose hangs too low for the rear arm: only this one can lift it
                    if mem[3]<2 and not down and not hang: vd=clamp(6.*(g-.03),-.3,1.)       # waits 30 mm above its tread until the rear tip stands: the weights of the two arms balance
                    if NF<9. and known and k>i and not down and x+tfx<X[k]+NF: vd=clamp(6.*(g-.03)+PX*math.cos(phi)*om,-1.,1.)      # the nose is still up and the tip short of its tread: it waits above the nosing until the nose has brought it over; lower, it would run into the riser as the nose falls
                    tF=gF-7*(dF-om-vd/max(lF,.1))
                    mem[10]=mem[10]+1 if (mem[3]==2 or hang or down) and g<.035 and -vF<.4*vd and om<OS else 0      # (a rising nose also stops the tip: that is not the ground)
                    mem[36]=mem[36]+dt if mem[3]==2 and .02<g<.06 and abs(vF)<.08 and abs(om)<.15 and vd>.05 else 0.      # sent down and quite still for .4 s: it stands, the map had this tread too low
                    if mem[10]>4 or g<-.012 or mem[36]>.4: mem[2]=2; mem[7]=mem[36]=0.
                    elif aF<wL-.25: mem[2]=0
                else:
                    f=min(mem[7]/T_RAMP,1.)
                    tF=gF+land(4+f*(press-4),vF,g,v0,cz)*lF+f*max(up,0.)-2*(dF-om)+soft(vF,g,v0,cz,lF)
                    if g>.06 or g<-.045 or (mem[3]==0 and mem[7]>1.5 and abs(phi-pT)>.12): mem[2]=0      # (it stands alone and holds the nose up: its clutch does not let it back)
                    if down and g<.06: mem[2]=2
            if mem[3]==0:
                tR=gR-clamp(100*(max(aR_up-phi,aRm)-aR),-ft,ft)-6*(dR+om)-ra+soft(vR,hR,v0,cz,lR)
                if pp_<pT+phi_tol+.04*clamp(mem[5]-2.,0.,3.) and pp_>pT-.2 and abs(d)<.05 and abs(om)<1.5 and abs(v)<.12 and not miss or (down and mem[30]==0): mem[3]=1; mem[11]=0
            else:
                g=z+trz-H[max(i-2,0)]-TR
                if mem[3]==1:
                    vd=min(v0+5.*max(g-.018,0.),1.6)
                    if miss and not down:                                  # nose too high: wait above, then up again
                        vd=clamp(4.*(g-.12),-.6,1.)
                        if g>.10: mem[3]=0
                    tR=gR-7*(dR+om-vd/max(lR,.1))
                    mem[11]=mem[11]+1 if g<(GT if i>1 else .035) and -vR<.4*vd and om>-OS else 0       # the tread behind has carried the wheels, its height is known: higher up nothing but its own swing has stopped the tip
                    if mem[11]>4 or g<-.012: mem[3]=2; mem[8]=0.
                else:
                    f=min(mem[8]/T_RAMP,1.) if mem[2]==2 else 0.
                    if mem[2]<2: mem[8]=0.
                    tR=gR+land(4+f*(press-4),vR,g,v0,cz)*lR+max(f,.3)*max(-up,0.)-2*(dR+om)+soft(vR,g,v0,cz,lR)
                if mem[3]==2 and mem[2]<2 and i>1 and g>GU: mem[3]=1; mem[11]=0
                if ((g<-.05 and i>1) or (i>2 and mem[3]==2 and x+trx<X[i-2]-mem[20]-.012)) and not down: mem[3]=0                   # slipped off its tread: again
            ok=mem[2]==2 and mem[3]==2 and abs(phi-pT)<.14 and abs(om)<.4 and abs(v)<.045 and (abs(d)<.03 or (known and i>1 and -.08<d<0. and mem[87]>3.+FRIC and abs(mem[82])<.015)) and abs(dF-om)*lF<TV and abs(dR+om)*lR<TV and not down      # and both tips really stand: none is still on its way down. A riser further away than drawn counts as soon as it stops the wheels
            mem[4]=mem[4]+dt if ok else max(mem[4]-dt,0.)
            if mem[4]>t_set and mem[68]==0.:                  # at rest in the notch: now it is known where the nosing is
                mem[15]+=d; mem[22]=0.; mem[16]=H[i-1]+R-SINK-s[2]
                if known: felt(X,H,n,i,E,mem,s[2])
                mem[0],mem[4],mem[5],mem[6]=1,0.,0.,a0
        else:                                                 # ---- over the nosing
            a=math.asin(clamp((X[i]+RN-x)/RE,-1.,1.)) if x>xn else a0
            u=a/a0; f=min(mem[5]/T_RAMP,1.)
            mem[6]=min(mem[6],a)
            vr=(VS if i<n else VL)*interp(P[0:NK],u)*(1.+AGAIN*mem[9]);      # after a failed try: faster
            fF=interp(P[NK:2*NK],u); fR=interp(P[2*NK:3*NK],u); pr=f*interp(P[3*NK:4*NK],u)+(1-f)*(pT-pL)+pL
            if mem[12]>0:                                     # it did not go: back into the notch, slowly, on the rear arm
                vr=-clamp(.04+.8*(x-xn),-.1,.15); um=max(u,.45); fF=interp(P[NK:2*NK],um); fR=interp(P[2*NK:3*NK],um); pr=interp(P[3*NK:4*NK],um)+pL; mem[3]=2
            e_=(vr if mem[12]==0 else min(vr,-.05))*math.tan(a)-s[5]                             # the arms carry the robot over: they also keep its climbing speed, whatever it weighs
            gp=math.hypot(x-X[i]-RN,z-H[i]+RN)-RE                # how far the wheels are off the nosing: the arms must not lift them off, they drive
            if mem[12]==0 and a>.3 and (gp<.003 or e_<0.): mem[21]=clamp(mem[21]+ki*e_*dt,-40.,90.)
            if mem[12]>0: mem[26]=clamp(mem[26]+1500.*e_*dt,-60.,120.)     # on the way back both arms let it down slowly: what is left of the speed in the notch would throw it over the edge behind
            df=clamp(kz*e_+mem[21],-90.,130.) if mem[12]==0 else clamp(700.*e_-15.+mem[26],-120.,220.*clamp(1.-.4*(mem[5]-2.),0.,1.)); w_=.35 if mem[2]>0 else 0.
            if mem[12]>0: c_=clamp(1.-3.*(phi+RO*om-pr-.1),0.,1.); fF*=c_; w_*=c_      # and never lifts a nose that is too high already
            fF,fR=press+f*(fF+w_*df-press),press+f*(max(fR+(1-w_)*df*min(1.,fR/60.),0.)-press) if fR>0 else press+f*(fR-press)
            if mem[12]>0: c_=max(1.-clamp(80.*(min(gp,z-zc_)-.004),0.,.7),clamp((-s[5]-VF)/.1,0.,1.)); fF*=c_; fR*=c_      # the wheels have to touch something to brake
            if mem[12]>0 and phi>.45: fR*=clamp(1.+(om+RL)/1.5,.35,1.)      # the rear arm turns the nose down; too fast, and the front tip hits the tread hard
            if mem[12]==0:
                c_=1.-clamp(kg*(gp-.002),0.,.8); sm=max(fF,0.)+max(fR,0.); c_=min(c_,amax*M*G/max(sm,1.)); fF*=c_; fR*=c_
                dn=clamp(cn*(v*math.sin(a)-s[5]*math.cos(a)),-120.,160.) if gp<.03 else 0.      # against the speed towards the nosing: the folded tread stops nothing softly
                wn=1. if mem[3]==0 else w_
                fF=max(fF+wn*dn,0.) if mem[2]>0 else fF
                if fF>press: fF=press+(fF-press)*clamp(1.-NK_*(phi+NO*om-pr-NM),0.,1.)      # the nose is already too high and rising: no more lift from the front tip
                fR=max(fR+(1.-wn)*dn,0.) if mem[3]>0 else fR
            if mem[12]>0 and mem[2]>0 and z+tfz-H[k]-TR<-.05: fF=press      # back down, and the front tip fell to the tread below: it only holds the nose
            if i>1 and mem[12]==0 and mem[3]>0:                     # the rear tip nears the riser in front of it: its load goes over to the wheels bit by bit, not at once
                fR*=clamp((X[i-1]-mem[19]+mem[15]-x-TR-rl-.06*max(v,0.)-trx)/max(fd,.002)+.15,0.,1.)
            up=kp*(pr-phi)-kd*om
            T=FRIC*clamp(vr/.03,-1.,1.)+kv*(vr-v)+f*cg*R*M*G*math.sin(a)+kT*up
            if mem[12]>0: mem[28]=clamp(mem[28]+400.*(vr-v)*dt,-90.,40.); T+=mem[28]; T=min(T,max(RT*(PR-phi)-RD*om,-TN))      # the wheels give way slowly until it rolls back; no more braking than the pitch allows, it throws the nose up. Nose very high: they even drive back a little, that brings it down, and only then the front tip can brake
            if mem[12]==0: T=min(T,max(80.*(PN-phi-.25*om),0.))      # no more drive than the rising nose allows
            if a<.35 and mem[12]==0: T-=clamp(VBK*(v-VB-VBA*a),0.,60.)            # faster near the top than the last bit of height needs (1.72 a, with reserve): brake here, where the front arm can hold the nose; behind the edge only the next riser stops it
            if LP>0. and mem[12]==0 and mem[3]==0 and i>1 and a<LA and v<1.72*a+.05: T=max(T,LP*clamp((LQ-phi-.1*om)/.1,0.,1.)*clamp((1.72*a+.05-v)/.1,0.,1.))      # the last degrees, no arm can help and there is not enough speed: the wheels push it over, the nose may rise for that
            if TF<90. and mem[12]==0 and i>1 and .1<a<.6 and v<1.72*a+.03: T=max(T,-TF-150.*max(phi+.1*om-PP,0.))      # not fast enough for the rest: whatever the nose does, no braking now (it would stop just below the top and drop back)
            if FA>0. and mem[12]==0 and (i==3 or i==5) and mem[9]==0 and a<FA and a>.12: T=min(T,-20.)      # TEST: the wheels fail, it has to go back from near the top
            if a<a_rel*a0 and (i==n or HOLD==0.): mem[2]=0
            if a<a_rr*a0 and mem[12]==0: mem[3]=0
            mem[10]=mem[10]+dt if mem[12]==0 and a<.62*a0 and abs(v)<.12 and mem[3]>0 and X[max(i-1,0)]-mem[19]+mem[15]-x-TR-trx<.06 else 0.
            if mem[10]>.12: mem[3]=0                               # it stands still past the steep part: the rear tip is caught at the riser in front of it
            if i>1 and mem[3]==0 and mem[12]==0 and STALL>0.:          # too slow for the rest of the height: v = 1.72 a carries it over the top, the wheels' torque alone the last 5 degrees. Then back at once, while the rear arm still has time to come down
                mem[27]=mem[27]+dt if v<STALL*1.72*(a-.10) else 0.
            if VGO>0. and i>1 and mem[3]>0 and mem[12]==0 and mem[91]==0. and X[i-1]-mem[19]+mem[15]-x-TR-rl-.06*max(v,0.)-trx<.03:      # the last moment both arms still stand: is it fast enough to get over the top without the rear one?
                mem[91]=max(v,.001)/(1.72*max(a,.05))              # 1: the speed that lifts it over the top by itself, without the wheels
                if mem[91]<VGO: mem[12]=1; mem[91]=0.; mem[5]=mem[26]=mem[27]=mem[28]=0.; mem[9]+=1; mem[18]+=1      # no: back down on both arms
                if mem[9]>=TRIES: mem[17]=1
            if i>1 and mem[3]>0 and mem[12]==0:                              # before the rear arm lies on the nosing behind or its tip runs into the riser: lift it
                ex,ez=X[i-1]-mem[19]+mem[15]-x,H[i-1]-z       # nosing i-1 from the axle, as measured one step ago
                bx,bz=-PX*math.cos(phi),-PX*math.sin(phi); c_=((ex-bx)*(trz-bz)-(ez-bz)*(trx-bx))/L      # distance of the nosing from the arm's middle line
                if (c_>-.021-.04*clamp(v-.4,0.,.3) and trx<ex<bx) or (trz-TR<ez and trx>ex-TR-rl-.06*max(v,0.)): mem[3]=0
            if mem[2]==0 and mem[3]==0: T+=clamp(kwp*(pr-phi)-kwd*om,-wmax,wmax)     # no arm stands: the wheels hold the pitch
            clear=1.; wm=99.
            if mem[12]>0 and i>1:                             # on the way back the rear arm reaches past the nosing behind to the tread below that: it must not lie on the edge
                px,pz=x-PX*math.cos(phi)-X[i-1]+mem[19]-mem[15],z-PX*math.sin(phi)-H[i-1]; g_=max(math.hypot(px,pz),.05); aRc=-math.atan2(pz,px)+math.asin(clamp(CLR/g_,0.,1.))
                if px>0.:
                    wm=.5+WC*max(aR-aRc,0.)              # and comes near it slowly
                    if aR<aRc+.02: clear=0.
            wait=False
            if FQ>0. and mem[12]>0 and i<n and k==i+1 and a<.80:      # on the way back the front tip belongs on the tread i+1, right behind its edge: only there the arm is flat enough for the clutch to hold. Until the nose is low enough for that it waits above it
                hw=z+PX*math.sin(phi)-H[k]-TR; aFw=-math.asin(clamp((hw-.02)/L,-1.,1.)); wait=x+PX*math.cos(phi)+math.sqrt(max(L*L-hw*hw,0.))<X[k]+.012+FM*mg
            if wait: tF=gF-clamp(120.*(aFw-aF),-60.,60.)-7.*(dF-om)
            elif mem[2]>0: tF=gF+land(fF,vF,hF,v0,cz)*(lF+.5*(TR-L*math.sin(aF)))+max(up,0.)-2*(dF-om)+soft(vF,hF,v0,cz,lF)
            else: tF=gF-clamp(100*(wF-aF),-30,30)-6*(dF-om)+(clamp(kA*up,-40.,40.) if mem[3]==0 else 0.)+soft(vF,hF,v0,cz,lF)      # the raised arm swings against the body's rotation
            if clear==0.: tR=gR-clamp(120.*(aRc-aR),-30.,60.)-8.*(dR+om)
            elif mem[3]>0: tR=gR+land(fR,vR,hR,v0,cz)*lR+max(-up,0.)-2*(dR+om)+soft(vR,hR,v0,cz,lR)-15.*max(dR+om-wm,0.)
            else:
                tR=gR-clamp(100*(max(aR_up-phi,aRm)-aR),-lift,lift)-6*(dR+om)
                pp=clamp(60.*(phi-PP)+12.*om,0.,50.) if phi>PP else 0.       # about to turn over backwards: the rear arm comes down as a prop, no more drive
                if pp>0: tR=gR+pp; T=min(T,0.)-.5*pp
            if (a<ae and (mem[12]==0 or x>X[i]+.08)) or (a<.12 and mem[5]>1.5 and mem[12]==0):
                if i<n and HOLD>0. and mem[2]>0: mem[30]=1e-6; mem[29]=phi; mem[10]=mem[94]=0.
                mem[82]=mem[83]=mem[86]=mem[87]=mem[89]=mem[71]=0.; mem[88]=v; mem[31]=0.; mem[1]=i+1; mem[0]=0; mem[2]=mem[3]=0; mem[4]=mem[5]=0.; mem[20]=mem[19]; mem[19]=mem[15]; mem[15]=0.; mem[13]=mem[22]=mem[27]=mem[91]=0.; mem[9]=0      # over it
            elif mem[12]==0 and (mem[27]>.02 or (a>mem[6]+.10 and v<-.03) or (mem[5]>3.5 and a>.35*a0)):
                mem[12]=1; mem[5]=mem[26]=mem[27]=mem[28]=0.; mem[9]+=1; mem[18]+=1; mem[21]=min(mem[21]+30.,90.)    # retreat, then again with more force. Never from near the top: there it falls over backwards, going on is safer
                if mem[9]>=TRIES: mem[17]=1
            elif mem[12]>0:
                mem[29]=mem[29]+dt if a>.985*a0 and abs(s[5])<.04 and abs(v)<.06 else 0.
                if a>.985*a0 and (z<zc_+.008 or mem[29]>.3):          # back in the notch: down there, not only above it
                    mem[0]=mem[4]=mem[5]=mem[12]=mem[29]=mem[91]=0.; mem[3]=mem[2]=2; mem[25]=1e-6      # both tips stay on the ground until the robot is at rest: the front one cannot roll back
    mem[14]=a; mem[85]=T
    wheels(s,T,a if mem[0]==1 and (mem[12]==0 or a<.93*a0_) else 0.,pmax,tau); ends(s,tF,tR,tau)

def regular(X,sj=.003,sm=.006,far=.018):
    """The edges of a flight as the controller should use them. X[1..n]: each measured once (error sm). Stairs are built evenly (sj), so every edge is
    drawn towards the straight line through all of them; what lies further off than `far` is a really uneven step and is kept."""
    X=np.array(X,float); n=len(X)-1
    if n<3: return X
    k=np.arange(1,n+1.); line=np.polyval(np.polyfit(k,X[1:],1),k); r=X[1:]-line; w=sj*sj/(sj*sj+sm*sm)
    q=np.clip(r,-far,far); X[1:]=line+w*q+(r-q); return X

def grow(P):
    "parameter tables saved before the last three parameters existed"
    P=np.atleast_2d(np.asarray(P,float)); d=NP-P.shape[1]
    return np.hstack([P,np.repeat(G0[None,len(G0)-d:],len(P),0)]) if d>0 else P
