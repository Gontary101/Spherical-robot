# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""Stairs down, nose first, from rest to rest: the way up mirrored and run backwards. Rest at the foot of the riser behind; the nose goes down 30-50 degrees, the rear
leg on the level above; over the edge; the front leg lands two levels below; both legs together carry a planned share of the weight and set the sinking speed, their
split keeps the pitch, the wheels brake as long as the edge gives them grip. Same layout of parameters as ctl.py."""
import math, numpy as np
from numba import njit
import ctl as C
from ctl import *
from ctl import clamp, interp, arms, level, soft, wheels, ends, FRIC
# table over (contact angle on the edge / the one at which the lower level is touched; 1: touch down ... 0: on the edge): axle speed m/s, share of the weight on the legs,
# largest sinking speed m/s, nose-up pitch rad
GD=['delta','V0','one','kv','kp','kd','kz','vtd','v_app','cg','phi0','brake','cd','t_set','kpL','kdL','v0','pmax','cz','zs','Nmax','kx','shT','phr','a_F','wFu','lx','lf','lv','lw','tb','tp','ptol','Vt']
GD0=np.array([.012, 120., .3, 160., 90., 14., 500., .12, .25, .0, -.70, 35., 2., .10, 60., 10., .30, 110., 60., .05, 330., 3., 1., -.20, .22, -.60, 200., 60., 200., 8., 8., 15., .15, 20.])
SEEDD=np.concatenate([[.40,.45,.5,.5,.5,.42,.32,.20,.12],[1.25,1.3,1.3,1.2,1.1,.9,.3,.1,.1],[.2,.3,.4,.5,.5,.4,.3,.3,.3],[-.35,-.45,-.55,-.65,-.72,-.75,-.75,-.75,-.70],GD0]).astype(float)
# memory: 0 mode (0 on the tread, 1 over the edge) 1 edge k 2 front leg (0 up, 1 coming down, 2 stands) 3 rear leg stands 4 time at rest 5 time in the mode 9 (0 settle, 1 tilt) 16 height correction 22 where it stands while the nose goes down

@njit(cache=True)
def control_down(s,P,mem,E,H,n,M,dt,tau):
    """E[1..n]: edges, H[0..n]: heights of the levels, falling."""
    x,z,v,vz,phi,om=s[0],s[2]+mem[16],s[3],s[5],s[6],s[7]
    dF,dR=s[14],s[15]; W=M*G
    delta,V0,one,kv,kp,kd,kz,vtd,v_app,cg,phi0,brake,cd,t_set,kpL,kdL,v0,pmax,cz,zs,Nmax,kx,shT,phr,a_F,wFu,lx,lf,lv,lw,tb,tp,ptol,Vt=[P[4*NK+k] for k in range(34)]
    aF,tfx,tfz,vF,gF,aR,trx,trz,vR,gR=arms(s); lF,lR=L*math.cos(aF),L*math.cos(aR)
    k=int(mem[1]); mem[5]+=dt; a=0.; KP,KD=kpL,kdL
    hF,hR=z+tfz-TR-level(E,H,n,x+tfx),z+trz-TR-level(E,H,n,x+trx); down=True; V=V0
    if k>n:                                                   # at the bottom: roll on, both legs light
        T=clamp(kv*(.3-v),-15,15)+FRIC; pr=0.
    else:
        Xc=E[k]-RN; a0=math.acos(clamp((R-SINK+RN-(H[k-1]-H[k]))/RE,-1.,1.)); xl=Xc+RE*math.sin(a0)
        a=min(math.asin(clamp((x-Xc)/RE,0.,1.)),a0)
        if mem[0]==0:
            xs=E[k]-delta; far=xs-x>.05
            if mem[9]==0:                                     # ---- settle on the tread, both legs down
                pr=phr; vr=clamp(kx*(xs-x),0.,v_app) if far else 0.
                T=clamp(kv*(vr-v),-brake if mem[2]==2 and mem[3]==1 else -tb,tp)+FRIC*clamp(vr/.03,-1.,1.)      # hard braking only when both legs stand and take its reaction
                ok=not far and abs(v)<.05 and abs(om)<.4
                mem[4]=mem[4]+dt if ok else max(mem[4]-dt,0.)
                if mem[4]>t_set or (not far and mem[5]>2.5): mem[16]=H[k-1]+R-SINK-s[2]; mem[9]=1; mem[4]=mem[5]=0.; mem[2]=0; mem[22]=min(x,xs)         # at rest: its height is known
                if a>.10: mem[9]=1; mem[2]=0; mem[22]=xs
            else:                                             # ---- nose down: the front leg goes up, the rear leg pushes, the wheels hold the place in front of the edge
                pr=phi0; V=Vt; down=False
                T=clamp(lx*(mem[22]-x)-lv*v+lf*(pr-phi)-lw*om,-tb,tp); T+=FRIC*clamp(T/1.5,-1.,1.)
                if (abs(phi-pr)<ptol and abs(om)<.6) or a>.16 or (mem[5]>2.5 and abs(om)<.3 and phi<-.3): mem[0],mem[5]=1,0.
        else:                                                 # ---- over the edge and down
            u=a/a0; f=min(mem[5]/T_RAMP,1.); KP,KD=kp,kd; down=a>a_F
            vr=interp(P[0:NK],u); pr=interp(P[3*NK:4*NK],u); sh=interp(P[NK:2*NK],u); vl=interp(P[2*NK:3*NK],u)
            vr=max(vr,min(2.*(Xc-x-.02),v_app))                # still in front of the edge: go there, the table's speed counts from the edge on
            zg=H[k]+R-SINK; h=z-zg                            # height still to go down
            vs=min(vl,vtd+max(h,0.)*vl/zs)                    # wanted sinking speed: slow at the end
            if x<xl-.02: vs=min(vs,max(v,.05)*math.tan(min(a,1.2))+.03)
            V=clamp(Vt+f*(sh*W-Vt)+f*sh*kz*(-vs-vz),0.,1.6*W)
            T=clamp(kv*(vr-v)-cg*R*max(W-V,0.)*math.sin(a),-brake if mem[2]==2 else -tb,tp)+FRIC*clamp(vr/.03,-1.,1.)
            if x>xl-.02 and z<zg+.008: mem[1]=k+1; mem[0]=mem[9]=0; mem[4]=mem[5]=0.
    mem[14]=a
    # what the legs have to turn the body with: the wanted torque, less what the drive does, plus the body's own weight
    Mp=KP*(pr-phi)-KD*om-shT*clamp(T,-2*pmax,2*pmax)+W*.024*math.sin(phi)
    ef,er=max(tfx,.05),max(-trx,.05); mem[3]=1 if hR<.012 or (mem[3]==1 and hR<.02) else 0
    if not down: mem[2]=0
    elif mem[2]==0: mem[2]=1
    if mem[2]==1 and hF<.006: mem[2]=2
    elif mem[2]==2 and hF>.02: mem[2]=1
    if mem[2]==2 and mem[3]==1:
        NF=(V*er+Mp)/(ef+er); NR=(V*ef-Mp)/(ef+er)
        if NF<0.: NF=0.; NR=-Mp/er
        if NR<0.: NR=0.; NF=Mp/ef
    elif mem[2]==2: NF=one*V+Mp/ef; NR=15.
    elif mem[3]==1: NR=one*V-Mp/er; NF=15.
    else: NF=NR=15.
    NF=clamp(NF,0.,Nmax); NR=clamp(NR,0.,Nmax)
    if mem[2]==0: tF=gF-clamp(100*(wFu-aF),-30,30)-6*(dF-om)+soft(vF,hF,v0,cz,lF)
    elif mem[2]==1: tF=gF+15.*lF-7*(dF-om-(min(v0+4.*max(hF-.012,0.),1.4))/max(lF,.12))
    else: tF=gF+NF*lF-cd*dF+soft(vF,hF,v0,cz,lF)
    tR=gR+NR*lR-cd*dR+soft(vR,hR,v0,cz,lR)
    wheels(s,T,-a,pmax,tau); ends(s,tF,tR,tau)
