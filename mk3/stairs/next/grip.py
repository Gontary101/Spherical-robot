# not proven, work in progress: state of 23 Dec 01:08 UTC, see ../../handoff/stairs.md; the released files are one folder up
"""Is the ground slippery? Asked before the first step, with the robot's own signals only: motor torque (current), wheel speed, IMU. The robot stands before the stairs with both arms raised. Both wheels drive forward and back in
turn, five pulses of 40, 80, 80, 80 and 40 ms, so hard that the tyres slip on anything below about .7; the drive then keeps the slip small. While a tyre slips it pushes with friction x load, and what it pushes with is the motor torque less
what spins the wheels up. The pulses cancel: the robot comes to rest again within a few cm of its place. Load: the empty robot and half the cargo (+-2 kg: +-5 %).
It measures the ground under the tyres, before the stairs. A wet tread higher up cannot be seen from below."""
import math, numpy as np
from numba import njit
from ctl import clamp, wheels, ends, arms, R, SINK, G, FRIC, ARM_G, STOW
FRICT=2.; ARMS=.6; MUT=.78; TP=.040; TSK=.014; IWH=.528; HALF=2.; MUMIN=.60; NG=24      # friction it tries for, length of a pulse, left out at its start (slip has to turn round), inertia of both wheels with their drives, half the cargo, lowest friction it climbs with. ARMS: angle of the raised arms above the horizontal; FRICT: what the drives lose (N m, both wheels), known from their own run-out
# g: 0 phase (0 comes to rest, 1 pulses, 2 comes to rest, 3 done) 1 time in it 2 sum of force x time 3 time counted 4 friction measured 5 share of the time with slip 6, 7 arms 8 place 9-14 last torques 15 wheel speed at the start of a pulse 16, 17 torque x time, time of this pulse 18 pulse 19 bouncing 20, 21 where the arms were
@njit(cache=True,error_model='numpy')
def grip(s,g,M,dt,tau):
    v,phi,om=s[3],s[6],s[7]; w=.5*(s[16]+s[17])-om; m=M+HALF
    if g[8]==0.: g[6],g[7],g[8],g[20],g[21]=s[12],s[13],s[0],s[12],s[13]
    if g[0]<=1:                                               # both arms swing out and up, like wings: folded, their tips would hit the ground when the body rocks
        for j in (6,7): g[j]+=clamp(STOW-ARMS-g[j],-3.*dt,3.*dt)
    elif g[4]<MUMIN:                                          # refused: the arms go back to where they were and the robot stays
        for j in (6,7): g[j]+=clamp(g[j+14]-g[j],-2.*dt,2.*dt)
    g[1]+=dt; hold=clamp(300.*clamp(g[8]-s[0],-.05,.05)-300.*v-90.*phi-6.*om,-20.,20.); T=hold+FRIC*clamp(hold/1.5,-1.,1.)
    g[19]+=min(dt/.1,1.)*(abs(s[5])-g[19])      # still bouncing on its tyres?
    if g[0]==0 and g[1]>.4 and abs(v)<.08 and abs(om)<.25 and g[19]<.045 and abs(g[6]-STOW+ARMS)<.01 and abs(s[14])+abs(s[15])<.4: g[0]=1; g[1]=dt; g[18]=-1
    if g[0]==1:
        k=int(min(g[1]/TP+1.,9.))//2 if g[1]<8*TP else 5; sg=1. if k%2==0 else -1.; t0=max(2*k-1,0)*TP
        if k!=g[18] or k==5:                                  # a pulse is over: what the ground gave
            if g[17]>0.: F=abs(g[16]-IWH*(w-g[15]))/(R-SINK); g[2]+=F; g[3]+=g[17]
            g[18]=k; g[16]=g[17]=0.; g[15]=w
        if k==5: g[0]=2; g[1]=0.; g[4]=g[2]/max(g[3],1e-9)/(m*G); g[8]=s[0]
        else:
            T0=MUT*m*G*(R-SINK)+MUT*G*IWH/(R-SINK); T=sg*T0
            if g[1]-t0>TSK: g[16]+=.5*(g[10]+g[11])*dt-math.copysign(FRICT,w)*dt; g[17]+=dt
            else: g[15]=w
    if g[0]==2 and g[1]>(.06 if g[4]>=MUMIN else 1.5): g[0]=3      # good: the climber takes over at once
    yaw=clamp(26.*s[11]+60.*clamp(s[10],-.3,.3),-10.,10.) if g[0]!=1 else 0.; sl=0.
    for j in range(2):
        t=.5*T+(yaw if j==0 else -yaw)*.5
        if g[0]==1:
            sl=(R-SINK)*(s[16+j]-om)-v
            if sl*sg>.12: t-=sg*min(40.*(sl*sg-.12),.6*abs(T0)); g[5]+=.5*dt/(8*TP)
        tau[j]=clamp(t,-120.,120.)
    g[11],g[10],g[9]=g[10],g[9],tau[0]+tau[1]
    a=STOW-s[12]+phi; b=STOW-s[13]-phi
    ends(s,-G*ARM_G*math.cos(a)+80.*(g[6]-s[12])-5.*s[14],-G*ARM_G*math.cos(b)+80.*(g[7]-s[13])-5.*s[15],tau)

