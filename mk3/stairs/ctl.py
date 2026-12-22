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
NP=4*NK+len(GN); DEEP=.334; T_RAMP=.08; T_PUSH=12.; FRIC=1.6          # FRIC: what the drive loses in its bearings (N m, both wheels)
# state: x y z v vy vz phi om roll rollrate yaw w qF qR dF dR wl wr t (phi, om: nose up; yaw: from the direction of the flight)
# memory: 0 mode(0 prepare,1 cross) 1 edge i 2 front arm(0 up,1 coming down,2 stands) 3 rear arm(the same) 4 time at rest 5 time in the mode 6 smallest angle
#         7,8 time each arm has stood 9 repeats at this edge 10,11 stall counters 12 retreating 13 how far the raised rear arm leans forward 18 repeats in all 19, 20 x corrections of the last two edges 21 vertical force the arms add (learnt: load) 22 riser nearer than drawn 23 pitch at rest minus wanted pitch (learnt)14 contact angle 15,16 corrections of x and z found at rest 17 gave up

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

@njit(cache=True,error_model='numpy',fastmath=True)
def control(s,P,mem,X,H,n,M,dt,tau):
    """X[1..n], H[0..n]: nosings and tread heights as drawn; P: parameters; writes tau (wheelL wheelR armF armR)."""
    x,z,v,phi,om=s[0]+mem[15],s[2]+mem[16],s[3],s[6],s[7]
    dF,dR=s[14],s[15]
    delta,a_rel,a_rr,kv,kp,kd,wF,phi_tol,v_app,cg,aR_up,kT,brake,press,t_set,kpL,kdL,v0,dphi,pmax,cz,aFr,kwp,kwd,wmax,kA,lift,sld,kz,ki,lx,lf,lv,lw,d0,ktr,ks,tb,tp,kg,amax,rl,tbp,fd,cn,ae=[P[4*NK+k] for k in range(46)]
    aF,tfx,tfz,vF,gF,aR,trx,trz,vR,gR=arms(s); lF,lR=L*math.cos(aF),L*math.cos(aR)
    i=int(mem[1]); mem[5]+=dt; mem[7]+=dt; mem[8]+=dt; T=0.; a=0.
    hF,hR=z+tfz-TR-level(X,H,n,x+tfx),z+trz-TR-level(X,H,n,x+trx)
    if i>n:                                                   # on the landing: roll on, both arms down
        T=clamp(kv*(.3-v),-30.,30.)+clamp(-kwp*max(phi,0.)*.3-kwd*om,-wmax,wmax); up=clamp(60*(0.-phi)-12*om,-30.,30.)
        tF=gF+land(25.,vF,hF,v0,cz)*lF+max(up,0.)*min(land(1.,vF,hF,v0,cz),1.)-2*(dF-om)+soft(vF,hF,v0,cz,lF)
        if x>X[n]+.62 and phi<.25: mem[3]=1                    # the rear tip only where the landing is under it
        if mem[3]>=1: tR=gR+land(25.,vR,hR,v0,cz)*lR+max(-up,0.)-2*(dR+om)+soft(vR,hR,v0,cz,lR)
        else: tR=gR-clamp(100*(.35-aR),-40,40)-8*dR
    else:
        xn,a0=notch(X,H,i)
        k=min(i+1,n)
        Tm=(X[n]-X[1])/(n-1) if n>1 else .32                    # tread of the whole flight: a single one is only known to +-20 mm
        if i<n and Tm>DEEP: k=i                                # deep flights: the tread after the next is out of reach, the front tip stands on the one ahead
        fx=(min(X[i+1],X[i]+Tm+.012)+delta if k>i else min(X[i]+.32,xn+.545) if i==n else min(X[i]+.32,min(xn+.545,X[i+1]-TR-.004-3.*delta)))-xn; fz=H[k]+TR-(H[i-1]+R-SINK)      # the front tip's place, seen from the notch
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
            d=xn-x; free=not (mem[2]==2 and mem[3]==2)
            up=kpL*(pT-phi)-kdL*om
            if not free:                                      # both tips stand and hold the pitch: creep on until the riser stops it: that is where the nosing is
                vr=clamp(sld*d+.05,.07,v_app); T=clamp(kv*(vr-v),-brake,T_PUSH)+FRIC*clamp(vr/.03,-1.,1.)
            elif d>.06:                                       # rolling on to the next riser: braking would throw the nose down, the riser stops it without that
                vr=clamp(sld*d+.05,.07,v_app); T=clamp(kv*(vr-v),-tb-tbp*clamp(2.*(phi+.15*om-pT),0.,1.5),T_PUSH)+FRIC*clamp(vr/.03,-1.,1.)+clamp(kwp*(pT-phi)-kwd*om,-wmax,wmax)
            else:                                             # no arm to hold the pitch: the wheels hold place and pitch together, a little short of the riser
                ex_=xn-d0+mem[22]+.02*clamp(.3*(mem[5]-2.5),0.,1.)-x      # takes long: up against the riser, so that the rear tip gets over its tread
                T=lx*clamp(ex_,-.12,.06)-lv*v+lf*(pT+mem[23]-phi)-lw*om
                T=clamp(T,-tb-tbp*clamp(2.*(phi+.15*om-pT),0.,1.5),tp); T+=FRIC*clamp(T/1.5,-1.,1.)
                if abs(ex_)<.08 and abs(v)<.15: mem[23]=clamp(mem[23]-ktr*ex_*dt,-.35,.35)    # the pitch at which it stands still by itself (its load is never quite in the middle)
                mem[24]+=min(dt/.15,1.)*(T-mem[24])            # the noise of the speed must not look like a riser
                if mem[24]>2.5 and abs(v)<.02 and ex_>-.02 and d<.05: mem[22]=max(mem[22]-.04*dt,-.03)               # the riser is nearer than drawn: do not lean on it
                elif mem[24]<1.: mem[22]=min(mem[22]+.04*dt,0.)      # nothing stops the wheels: back to the drawn place
            if i>1 and x<X[i-1]-mem[19]+.024: T=max(T,clamp(kv*(.12-v),0.,25.))      # never back over the edge behind
            mem[13]=clamp(mem[13]+ks*dt*(phi+.3*om-pT-.08),0.,2.2) if mem[3]==0 else 0.   # nose too high: the raised rear arm leans forward, its weight lets the nose sink
            aRm=min(aRm+mem[13],max(2.3-phi,aRm))
            fs=30.*min(1.,.3+mem[5]/.4) if i==1 else 30.; ft=20.; ra=clamp(kA*(kwp*(pT-phi)-kwd*om),-15.,15.)      # raised arms swing against the body's rotation
            if mem[2]==0:                                     # raised, clear of the nosing it has to pass over
                w=max(wL+aFr,min(aFm,wL+aFr+.2))
                low=z+tfz-TR-H[k]<.02 and x+tfx+TR>X[k]-.16 and i>1    # still below its tread with the riser close: up first, everything else later
                if low: tF=gF-clamp(120*(w-aF),-30.,70.)-3*(dF-om)+min(ra,0.)
                else: tF=gF-clamp(120*(w-aF),-fs,fs)-7*(dF-om)+ra+soft(vF,hF,v0,cz,lF)
                if d<.03 and abs(aF-w)<.12 and phi<pT+phi_tol and abs(v)<.15: mem[2]=1; mem[10]=0
            else:
                g=z+tfz-H[k]-TR
                if mem[2]==1:                                 # down at a set speed until something stops it
                    vd=min(v0+4.*max(g-.018,0.),1.0)
                    if mem[3]<2: vd=clamp(6.*(g-.03),-.3,1.)       # waits 30 mm above its tread until the rear tip stands: the weights of the two arms balance
                    tF=gF-7*(dF-om-vd/max(lF,.1))
                    mem[10]=mem[10]+1 if mem[3]==2 and g<.035 and -vF<.4*vd else 0
                    if mem[10]>4 or g<-.012: mem[2]=2; mem[7]=0.
                    elif aF<wL-.25: mem[2]=0
                else:
                    f=min(mem[7]/T_RAMP,1.)
                    tF=gF+land(4+f*(press-4),vF,g,v0,cz)*lF+f*max(up,0.)-2*(dF-om)+soft(vF,g,v0,cz,lF)
                    if g>.06 or g<-.045 or (mem[3]==0 and mem[7]>.8 and abs(phi-pT)>.12): mem[2]=0      # (it stands alone and holds the nose up: its clutch does not let it back)
            if mem[3]==0:
                tR=gR-clamp(100*(max(aR_up-phi,aRm)-aR),-ft,ft)-6*(dR+om)-ra+soft(vR,hR,v0,cz,lR)
                if pp_<pT+phi_tol+.04*clamp(mem[5]-2.,0.,3.) and pp_>pT-.2 and abs(d)<.05 and abs(om)<1.5 and abs(v)<.12 and not miss: mem[3]=1; mem[11]=0
            else:
                g=z+trz-H[max(i-2,0)]-TR
                if mem[3]==1:
                    vd=min(v0+5.*max(g-.018,0.),1.6)
                    if miss:                                  # nose too high: wait above, then up again
                        vd=clamp(4.*(g-.12),-.6,1.)
                        if g>.10: mem[3]=0
                    tR=gR-7*(dR+om-vd/max(lR,.1))
                    mem[11]=mem[11]+1 if g<.035 and -vR<.4*vd else 0
                    if mem[11]>4 or g<-.012: mem[3]=2; mem[8]=0.
                else:
                    f=min(mem[8]/T_RAMP,1.) if mem[2]==2 else 0.
                    if mem[2]<2: mem[8]=0.
                    tR=gR+land(4+f*(press-4),vR,g,v0,cz)*lR+max(f,.3)*max(-up,0.)-2*(dR+om)+soft(vR,g,v0,cz,lR)
                if (g<-.05 and i>1) or (i>2 and mem[3]==2 and x+trx<X[i-2]-mem[20]-.012): mem[3]=0                   # slipped off its tread: again
            ok=mem[2]==2 and mem[3]==2 and abs(phi-pT)<.14 and abs(om)<.4 and abs(v)<.045 and abs(d)<.03 and mem[17]==0
            mem[4]=mem[4]+dt if ok else max(mem[4]-dt,0.)
            if mem[4]>t_set:                                  # at rest in the notch: now it is known where the nosing is
                mem[15]+=d; mem[22]=0.; mem[16]=H[i-1]+R-SINK-s[2]
                mem[0],mem[4],mem[5],mem[6]=1,0.,0.,a0
        else:                                                 # ---- over the nosing
            a=math.asin(clamp((X[i]+RN-x)/RE,-1.,1.)) if x>xn else a0
            u=a/a0; f=min(mem[5]/T_RAMP,1.)
            mem[6]=min(mem[6],a)
            vr=interp(P[0:NK],u); fF=interp(P[NK:2*NK],u); fR=interp(P[2*NK:3*NK],u); pr=f*interp(P[3*NK:4*NK],u)+(1-f)*(pT-pL)+pL
            if mem[12]>0:                                     # it did not go: back into the notch, slowly, on the rear arm
                vr=-.15; um=max(u,.45); fF=interp(P[NK:2*NK],um); fR=interp(P[2*NK:3*NK],um); pr=interp(P[3*NK:4*NK],um)+pL; mem[3]=2
            e_=vr*math.tan(a)-s[5]                             # the arms carry the robot over: they also keep its climbing speed, whatever it weighs
            gp=math.hypot(x-X[i]-RN,z-H[i]+RN)-RE                # how far the wheels are off the nosing: the arms must not lift them off, they drive
            if mem[12]==0 and a>.3 and (gp<.003 or e_<0.): mem[21]=clamp(mem[21]+ki*e_*dt,-40.,90.)
            df=clamp(kz*e_+(mem[21] if mem[12]==0 else -15.),-90. if mem[12]==0 else -120.,130.); w_=.35 if mem[2]>0 else 0.
            fF,fR=press+f*(fF+w_*df-press),press+f*(max(fR+(1-w_)*df*min(1.,fR/60.),0.)-press) if fR>0 else press+f*(fR-press)
            if mem[12]==0:
                c_=1.-clamp(kg*(gp-.002),0.,.8); sm=max(fF,0.)+max(fR,0.); c_=min(c_,amax*M*G/max(sm,1.)); fF*=c_; fR*=c_
                dn=clamp(cn*(v*math.sin(a)-s[5]*math.cos(a)),-120.,160.) if gp<.03 else 0.      # against the speed towards the nosing: the folded tread stops nothing softly
                wn=1. if mem[3]==0 else w_
                fF=max(fF+wn*dn,0.) if mem[2]>0 else fF
                fR=max(fR+(1.-wn)*dn,0.) if mem[3]>0 else fR
            if mem[12]>0 and mem[2]>0 and z+tfz-H[k]-TR<-.05: fF=press      # back down, and the front tip fell to the tread below: it only holds the nose
            if i>1 and mem[12]==0 and mem[3]>0:                     # the rear tip nears the riser in front of it: its load goes over to the wheels bit by bit, not at once
                fR*=clamp((X[i-1]-mem[19]+mem[15]-x-TR-rl-.06*max(v,0.)-trx)/max(fd,.002)+.15,0.,1.)
            up=kp*(pr-phi)-kd*om
            T=FRIC*clamp(vr/.03,-1.,1.)+kv*(vr-v)+f*cg*R*M*G*math.sin(a)+kT*up
            if a<a_rel*a0: mem[2]=0
            if a<a_rr*a0 and mem[12]==0: mem[3]=0
            mem[10]=mem[10]+dt if mem[12]==0 and a<.62*a0 and abs(v)<.12 and mem[3]>0 else 0.
            if mem[10]>.12: mem[3]=0                               # it stands still past the steep part: the rear tip is caught at the riser in front of it
            if i>1 and mem[3]>0 and mem[12]==0:                              # before the rear arm lies on the nosing behind or its tip runs into the riser: lift it
                ex,ez=X[i-1]-mem[19]+mem[15]-x,H[i-1]-z       # nosing i-1 from the axle, as measured one step ago
                bx,bz=-PX*math.cos(phi),-PX*math.sin(phi); c_=((ex-bx)*(trz-bz)-(ez-bz)*(trx-bx))/L      # distance of the nosing from the arm's middle line
                if (c_>-.021 and trx<ex<bx) or (trz-TR<ez and trx>ex-TR-rl-.06*max(v,0.)): mem[3]=0
            if mem[2]==0 and mem[3]==0: T+=clamp(kwp*(pr-phi)-kwd*om,-wmax,wmax)     # no arm stands: the wheels hold the pitch
            if mem[2]>0: tF=gF+land(fF,vF,hF,v0,cz)*(lF+.5*(TR-L*math.sin(aF)))+max(up,0.)-2*(dF-om)+soft(vF,hF,v0,cz,lF)
            else: tF=gF-clamp(100*(wF-aF),-30,30)-6*(dF-om)+(clamp(kA*up,-40.,40.) if mem[3]==0 else 0.)+soft(vF,hF,v0,cz,lF)      # the raised arm swings against the body's rotation
            if mem[3]>0: tR=gR+land(fR,vR,hR,v0,cz)*lR+max(-up,0.)-2*(dR+om)+soft(vR,hR,v0,cz,lR)
            else:
                tR=gR-clamp(100*(max(aR_up-phi,aRm)-aR),-lift,lift)-6*(dR+om)
                pp=clamp(60.*(phi-1.05)+12.*om,0.,50.) if phi>1.05 else 0.       # about to turn over backwards: the rear arm comes down as a prop, no more drive
                if pp>0: tR=gR+pp; T=min(T,0.)-.5*pp
            if a<ae: mem[1]=i+1; mem[0]=0; mem[2]=mem[3]=0; mem[4]=mem[5]=0.; mem[20]=mem[19]; mem[19]=mem[15]; mem[15]=0.; mem[13]=mem[22]=0.; mem[9]=0      # over it
            elif mem[12]==0 and ((a>mem[6]+.10 and v<-.03) or mem[5]>3.5):
                mem[12]=1; mem[5]=0.; mem[9]+=1; mem[18]+=1; mem[21]=min(mem[21]+30.,90.)    # retreat, then again with more force: three times
                if mem[9]>3: mem[17]=1
            elif mem[12]>0 and (a>.985*a0 or mem[5]>4.):
                mem[0]=mem[2]=mem[3]=mem[4]=mem[5]=mem[12]=0.
    mem[14]=a
    wheels(s,T,a,pmax,tau); ends(s,tF,tR,tau)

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
