# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""Is the ground slippery? Asked before the first step, with the robot's own signals only: IMU, motor torque (current), wheel speed. The robot stands before the stairs, arms anywhere. Both wheels drive forward and back in
turn, NPU pulses of about .08 s, so hard that the tyres slip on anything below about .78; the drive then keeps the slip small. While a tyre slips it pushes with friction x load, and the robot answers with the acceleration
friction x g, whatever its mass. So the friction is read from the acceleration of its centre of mass (speed of the axle plus the rocking of the body, ZC), forward and backward apart, their mean: the slope of the ground drops
out. Not quite half of it (1-ACC) comes from the torque against the mass with half the cargo: the errors of the two differ, that steadies it, and what the cargo does to one it does to the other the other way round. The speed v must come from the inertia during the test, not from the slipping wheels.
The length of a pulse is chosen at its start so that the robot comes back to its place, on a slope too. It measures the ground under the tyres, before the stairs. A wet tread higher up cannot be seen from below."""
import math, numpy as np
from numba import njit
from ctl import clamp, wheels, ends, arms, R, SINK, G, FRIC, ARM_G, STOW, TR, PX, L
FRICT=2.; ARMS=.6; MUT=.78; TSK=.024; IWH=.528; HALF=2.; MUMIN=.66; NG=90      # friction in the drive, arms, friction it tries for, left out at the start of a pulse (slip has to turn round), inertia of both wheels with their drives, half the cargo, lowest friction it climbs on
NPU=11; VPU=.29; MUP=.64; TPMIN=.066; TPMAX=.120; ZC=.0232; ACC=.55; KB=.10; SWING=1.0; KA=3.1; SCA=.988; SCF=.988                       # pulses, speed at the end of one, friction expected, shortest and longest time, centre of mass below the axle, share of the acceleration, scales
# g: 0 phase (0 comes to rest, 1 pulses, 2 comes to rest, 3 done) 1 time in it 2 pulse 3 time in the pulse 4 friction measured 5 share of the time with slip 6, 7 arms 8 place 9-11 last torques 12 speed, smoothed 13 torque x time 14 time counted
# 15 wheel speed when counting began 16-20 n, t, tt, y, ty (straight line through the speed) 19->21 bouncing 22, 23 arms at the start 24-27 slope x weight, weight: forward, back 28-31 force x time, time: forward, back 32 friction from the acceleration 33 from the force
# 34 set from outside: error of the torque (simulation only) 35 length of the pulse 36 torque against the slope of the ground 37 time it has been calm 38 time when the arms began to swing out 39 turning speed of the body, smoothed 40 tests broken off 41 not measured: the body swung too far, twice
# 42-47 smoothed: speed, body's turning speed, the same times cos, force x time, torque x time, gravity's lever x time 48-53 their values at the start of the window 54-61 sums of the first fit, 62-69 of the second 70 windows 71 steps in this one 72 raw force x time, 73 torque x time, 74 lever x time, 75 wheels
# 76-79 what the robot finds out about itself in the pulses: 1 / mass, height of its centre of mass, inertia of the body, first moment (weight x lever) of the body
CAL=np.array([.56334,.30293,.4566,-8.1926,2.528,-.21267,-.0099382]); SELF=np.array([[.01,.09,.0408],[-.05,.25,.0872],[.5,1.6,1.026],[-10.,25.,4.55]])      # friction from: 1, acceleration, force and those four; bounds of the four and the usual
@njit(cache=True,error_model='numpy')
def sol3(a,b,c,d,e,f,x,y,z,g,i):
    "least squares, three unknowns: matrix a b c / b d e / c e f, right side x y z; the first two unknowns to g[i], g[i+1]"
    D=a*(d*f-e*e)-b*(b*f-c*e)+c*(b*e-c*d)
    if abs(D)<1e-14: return False
    g[i]=(x*(d*f-e*e)-b*(y*f-e*z)+c*(y*e-d*z))/D; g[i+1]=(a*(y*f-e*z)-x*(b*f-c*e)+c*(b*z-c*y))/D; return True
@njit(cache=True,error_model='numpy')
def self_(g,v,phi,om,w,T,dt):
    """What the robot is, from the shaking of the pulses: how much torque and force it takes to change its speed (mass), how much the axle gives way when the body swings below it (height of the centre of mass), how much torque it takes to turn the body
    (inertia, first moment). All of it goes into the friction: a low centre of mass bounces the robot differently, and the tyres slip less."""
    tq=T-FRICT*math.tanh(w/.3); c=math.cos(phi)
    if g[71]==0. and g[70]==0.: g[42]=v; g[43]=om; g[44]=om*c; g[75]=w; g[45]=g[46]=g[47]=g[72]=g[73]=g[74]=0.
    g[73]+=tq*dt; g[72]=(g[73]-IWH*(w-g[75]))/(R-SINK); g[74]+=G*math.sin(phi)*dt
    for i,q in ((42,v),(43,om),(44,om*c),(45,g[72]),(46,g[73]),(47,g[74])): g[i]+=.33*(q-g[i])      # all smoothed alike: then the equations still hold
    if g[71]==0. and g[70]==0.: g[48:54]=g[42:48]
    g[71]+=1.
    if g[71]>=10.:
        q=dt*10.; dv,dw,dc,F,Tq,gs=g[42]-g[48],g[43]-g[49],g[44]-g[50],g[45]-g[51],g[46]-g[52],g[47]-g[53]+c*(g[42]-g[48]); g[48:54]=g[42:48]; g[70]+=1.; g[71]=0.
        g[54]+=F*F; g[55]+=F*dc; g[56]+=F*q; g[57]+=dc*dc; g[58]+=dc*q; g[59]+=F*dv; g[60]+=dc*dv; g[61]+=q*dv                  # speed = force / mass - height x turning of the body + slope
        g[62]+=dw*dw; g[63]+=dw*gs; g[64]+=dw*q; g[65]+=gs*gs; g[66]+=gs*q; g[67]+=dw*Tq; g[68]+=gs*Tq; g[69]+=q*Tq         # torque = inertia x turning + first moment x (gravity + acceleration) + slope
@njit(cache=True,error_model='numpy')
def grip(s,g,M,dt,tau):
    v,phi,om=s[3],s[6],s[7]; w=.5*(s[16]+s[17])-om; m=M+HALF
    if g[8]==0.: g[6],g[7],g[8],g[22],g[23],g[12]=s[12],s[13],s[0],s[12],s[13],v
    g[12]+=.3*(v-g[12])
    g[1]+=dt; g[21]+=min(dt/.1,1.)*(abs(s[5])-g[21]); ex=clamp(s[0]-g[8],-.05,.05); fold=g[0]==0 and g[38]==0. or g[0]>=2 and g[1]>.35
    if fold:                                                  # arms folded, it stands: the body hangs so that it balances the slope of the ground. g[36]: the torque for that. Law from the equations of motion (LQR, checked for a centre of mass 17 to 36 mm below the axle)
        g[36]=clamp(g[36]-150.*ex*dt,-6.,6.); hold=clamp(g[36]-222.*ex-131.*g[12]-20.*phi,-20.,20.)
        if g[0]==0 and (g[1]>.9 and abs(ex)<.015 and abs(g[12])<.05 and abs(om)<.25 and g[21]<.045 or g[1]>3.): g[38]=g[1]
    else: hold=clamp(g[36]-300.*ex-300.*g[12]-90.*phi-6.*om,-20.,20.)
    if g[0]<=1 and g[38]>0.:                                  # then both arms swing out and up, like wings: folded, their tips would hit the ground when the body rocks. On a slope one lower, the other higher: their weight takes over what the body balanced
        q=clamp(g[36]/KA,-.85,.85); g[6]+=clamp(STOW-ARMS+clamp(q,-.85,.55)-g[6],-3.*dt,3.*dt); g[7]+=clamp(STOW-ARMS-clamp(q,-.55,.85)-g[7],-3.*dt,3.*dt)
    elif g[0]>=2:                                             # over: the arms go back to where they were. As long as the body swings the tips stay 30 mm above the ground; then slowly down
        g[37]=g[37]+dt if abs(phi)<.35 and abs(om)<(.25 if g[37]<.5 else .45) else 0.; calm=g[37]>.5      # calm: for half a second; less would do it near the end of every swing, and the tip came down with 1.2 m/s
        for j in range(2):
            sg=1. if j==0 else -1.; low=math.asin(clamp((TR+.03-R+SINK-sg*PX*math.sin(phi+.08*om))/L,-1.,1.)); g[6+j]+=clamp((g[22+j] if calm else min(g[22+j],STOW+sg*phi-low))-g[6+j],-4.*dt,(.5 if calm else 2.)*dt)
    T=hold+FRIC*clamp(hold/1.5,-1.,1.)
    if g[0]==0 and g[38]>0. and (g[1]>g[38]+.25 and abs(g[12])<.08 and abs(om)<.4 and abs(s[14])+abs(s[15])<.4 or g[1]>g[38]+1.): g[0]=1; g[1]=dt; g[2]=g[3]=0.; g[8]=s[0]
    if g[0]==1:
        k=int(g[2]); sg=1. if k%2==0 else -1.
        if g[3]==0.: g[35]=clamp(((0. if k==NPU-1 else VPU)-sg*clamp(3.*(s[0]-g[8]),-.15,.15)-sg*g[12])/(MUP*G),TPMIN,TPMAX)      # its length, set at its start: to a speed that brings the robot back to its place
        far=abs(phi+.1*om)>SWING                               # the body swings too far: stop, with what the pairs so far have given, or once more from the beginning
        if g[3]>=g[35] or far:      # a pulse is over: what the ground gave
            j=0 if k%2==0 else 1
            if g[16]>(4. if not far else 12.):
                D=g[16]*g[18]-g[17]*g[17]; W=D/g[16]; g[24+2*j]+=sg*(g[16]*g[20]-g[17]*g[19])/D*W; g[25+2*j]+=W
                g[28+2*j]+=sg*(g[13]-IWH*(w-g[15]))/(R-SINK); g[29+2*j]+=g[14]
            for q in (3,13,14,16,17,18,19,20): g[q]=0.
            g[2]+=1.; k+=1; sg=-sg; g[35]=clamp(((0. if k==NPU-1 else VPU)-sg*clamp(3.*(s[0]-g[8]),-.15,.15)-sg*g[12])/(MUP*G),TPMIN,TPMAX)
            if far and k<6:
                g[0]=g[1]=g[2]=g[38]=g[39]=0.; g[40]+=1.; g[24:34]=0.; g[42:80]=0.; g[8]=s[0]
                if g[40]>1.: g[0]=2; g[4]=0.; g[41]=1.          # not measured: not climbed
            elif k==NPU or far:
                g[2]=k=NPU
                g[32]=.5*(g[24]/max(g[25],1e-9)+g[26]/max(g[27],1e-9))/G*SCA; g[33]=.5*(g[28]/max(g[29],1e-9)+g[30]/max(g[31],1e-9))/(m*G)*SCF*(1.+g[34])
                n_=g[70]*(10.*dt)**2; ok=sol3(g[54],g[55],g[56],g[57],g[58],n_,g[59],g[60],g[61],g,76) and sol3(g[62],g[63],g[64],g[65],g[66],n_,g[67],g[68],g[69],g,78); g[77]=-g[77]
                if not ok or g[70]<15.: g[76:80]=SELF[:,2]      # too short a shaking: the usual robot
                g[4]=CAL[0]+CAL[1]*g[32]+CAL[2]*g[33]
                for j in range(4): g[76+j]=clamp(g[76+j],SELF[j,0],SELF[j,1]); g[4]+=CAL[3+j]*g[76+j]
                g[0]=2; g[1]=0.
        if k<NPU and g[0]==1:
            g[39]+=dt/.15*(om-g[39]); e_=sg*(g[39]+2.5*phi)      # this pulse turns the body further away (e_ > 0) or back: less or more torque. While the tyre slips the acceleration does not depend on it
            T0=(MUT*m*G*(R-SINK)+MUT*G*IWH/(R-SINK))*clamp(1.-KB*e_,.88,1.2); T=sg*T0; g[3]+=dt
            self_(g,v,phi,om,w,.5*(g[10]+g[11]),dt)
            if g[3]>TSK:
                if g[14]==0.: g[15]=w
                g[13]+=.5*(g[10]+g[11])*dt-math.copysign(FRICT,w)*dt; g[14]+=dt; y=v+ZC*math.cos(phi)*om; t=g[3]; g[16]+=1.; g[17]+=t; g[18]+=t*t; g[19]+=y; g[20]+=t*y
    if g[0]==2 and (g[1]>1.5 or g[4]>=MUMIN and g[1]>.06 and abs(phi)<.7 and abs(om)<2.5): g[0]=3      # good: the climber takes over as soon as the body is calm
    yaw=clamp(26.*s[11]+60.*clamp(s[10],-.3,.3),-10.,10.) if g[0]!=1 else 0.; sl=0.
    for j in range(2):
        t=.5*T+(yaw if j==0 else -yaw)*.5
        if g[0]==1:
            sl=(R-SINK)*(s[16+j]-om)-v
            sm=.12+clamp(-.06*sg*(g[39]+2.5*phi),0.,.2)
            if sl*sg>sm: t-=sg*min(40.*(sl*sg-sm),.6*abs(T0)); g[5]+=.5*dt
        tau[j]=clamp(t,-120.,120.)
    g[11],g[10],g[9]=g[10],g[9],tau[0]+tau[1]
    a=STOW-s[12]+phi; b=STOW-s[13]-phi
    ends(s,-G*ARM_G*math.cos(a)+80.*(g[6]-s[12])-5.*s[14],-G*ARM_G*math.cos(b)+80.*(g[7]-s[13])-5.*s[15],tau)

@njit(cache=True,error_model='numpy')
def stand(s,g,g0,M,dt,tau,mem,xn,h):
    """Asked to stop (mem[68], from outside) while it still rolls over the ground to the first riser: it stops there and then, arms spread as before the pulses because the body rocks, and stands as after the friction test.
    g: numbers of its own, g0: those of the friction test, xn: axle in the first notch, h: height of the first tread. True: it does that now, the climber has to wait"""
    if mem[68]==0. or mem[1]!=1. or mem[0]!=0. or mem[81]>0. or mem[25]>0. or mem[17]>0. or (mem[69]==0. and xn-s[0]<.06):
        if mem[69]!=0.: mem[69]=0.; mem[2:6]=0.; mem[7]=mem[8]=0.      # it may go on: the climber starts from the beginning
        return False
    if mem[69]==0.:
        mem[69]=-dt; g[:]=g0; g[0]=g[1]=0.; g[38]=1e-6; g[6],g[7]=s[12],s[13]; g[8]=s[0]+.15*s[3]; g[12]=s[3]
        if g0[22]==0.: g[22],g[23]=s[12],s[13]
        g[22]=min(g[22],STOW-math.asin(clamp((h+.06+TR-R+SINK)/L,-1.,1.)))      # so near to the stairs the front tip is over the first tread (h): it stays 60 mm above it, the body still rocks a little. The rear tip comes down
    if mem[69]<0.:                                            # -time so far: until the body is calm
        mem[69]-=dt; g[1]=min(g[1],.9)
        if mem[69]<-.3 and abs(g[12])<.08 and abs(s[7])<.4 and abs(s[6])<.2 or mem[69]<-4.: mem[69]=1.; g[0]=3.; g[1]=0.; g[8]=s[0]      # stays where it is now
    grip(s,g,M,dt,tau); return True
