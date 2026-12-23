"""Every behaviour of the stack by itself, with somebody close by: 0.5, 0.9 or 1.5 m of air to the robot, in front, behind or beside, standing there
or walking up to it at 0.5 to 1.3 m/s, just when the behaviour begins. Mark: no case in which the robot's own motion takes air away from
the person while there is less than 0.25 m of it (person held still, robot moved, summed over the time it is below; 10 mm for the noise of standing).
    peopletest.py <n> [first] [behaviour]      NOGATE=1: without stack._gate, to see that the test finds what it is there
    for; FRONT=1: they all walk up from the front"""
import sys; import os; sys.path.insert(0,os.environ.get('AUT',os.path.join(os.path.dirname(os.path.abspath(__file__)),'..')))
import numpy as np, math, time, navworlds, fast
from planner import ARMS,BALL,Caps
from mission import Mission
from simworld import KinSim
from stack import Autonomy
n,first=int(sys.argv[1]),int(sys.argv[2]) if len(sys.argv)>2 else 0; only=sys.argv[3] if len(sys.argv)>3 else None
WHAT=('drive','turn','escape','back','start','follow','edge','rim','raw'); A=np.array(ARMS); RP=.24
_a=np.linspace(0,2*np.pi,24,endpoint=False); VERTS=np.concatenate([np.c_[RP*np.cos(_a),RP*np.sin(_a),np.full(24,z)] for z in (-.87,.87)]).ravel()
air=lambda x,y,th,p: fast.gap(x,y,math.cos(th),math.sin(th),p[0],p[1],RP,BALL,A)[0]
class Walker:
    """In from 2.5 m farther out to the place asked for, there at `t1`; stands, or walks on at the robot, up to 5 cm of air, and off again after 3 s."""
    def __init__(s,spot,u,v,t1,up): s.v,s.up,s.spot,s.u,s.t=v,up,spot,u,0.; s.from_=spot+u*2.5; s.t0=t1-2.5/v; s.end=None; s.robot=None; s.dyn=[dict(p=s.from_.copy(),z=.87,v=np.zeros(2),attentive=True)]; s.specs=[dict(name='ped0',verts=VERTS,quat=(1,0,0,0),pos=(*s.from_,.87))]
    def step(s,dt,xy):
        p=s.dyn[0]['p']; s.t+=dt
        if s.t<s.t0: d=0*s.u
        elif s.t<s.t0+2.5/s.v: d=-s.u
        elif not s.up: d=0*s.u
        elif s.end is None:
            d=s.aim-p; r=np.linalg.norm(d); d=d/max(r,1e-6)
            if air(*s.robot,p+d*s.v*dt)<.05 or r<.05: s.end,d=s.t,0*s.u
        else: d=s.u if s.t>s.end+3 else 0*s.u
        s.dyn[0]['v']=d*s.v; p+=d*s.v*dt; return np.array([[*p,.87]])
R=[]; t0=time.time()
for k in range(first,first+n):
    r=np.random.default_rng(9000+k); what=only or WHAT[k%len(WHAT)]; d=(.5,.9,1.5)[k//len(WHAT)%3]; side=(0,math.pi,math.pi/2,-math.pi/2)[r.integers(4)]+r.uniform(-.35,.35); up=bool(k//(3*len(WHAT))%3) or what=='start'
    if 'FRONT' in os.environ: side,up=float(r.uniform(-.35,.35)),True
    v=float(r.uniform(.5,1.3)); u=np.array([math.cos(side),math.sin(side)]); s=.5
    while air(0,0,0,u*s)<d: s+=.01
    t1={'start':2.6}.get(what,3.6); t1=max(t1,2.5/v+.3); B=9.7; W=[(-B,0,.1,B,3.2,0),(B,0,.1,B,3.2,0),(0,B,B,.1,3.2,0),(0,-B,B,.1,3.2,0)]; st=[]
    for _ in range(4):
        q=r.uniform(-6,6,2)
        if np.hypot(*q)>2.6 and np.hypot(*(q-np.clip(q@u,0,6)*u))>1.2: W.append((*q,.2,.2,1.5,r.uniform(0,3)))
    if what=='edge': st=[(1.5+3,0,3,6,0,.10)]; Caps.allow(120)
    else: Caps.allow(35)
    if what=='rim': st=[(-3.7,0,5,8,0,1.0)]                       # the ground ends 1.3 m in front of the robot
    w=navworlds.World('p',navworlds._wall_specs(W),(0,0),0.,(0.,0.),steps=st,peds=Walker(u*s,u,v,t1,up),seed=k); pw=w.peds; z0=float(w.ground(0,0)); pw.aim=u*s*0+r.uniform(-.4,.4)*np.array([-u[1],u[0]])
    ground=w.ground; step=pw.step; pw.step=lambda dt,xy: step(dt,xy)+[0,0,float(ground(*pw.dyn[0]['p']))]
    sim=KinSim(w); au=Autonomy(odometry=sim.odo,seed=k); m=Mission(au); gate=au._gate
    if 'NOGATE' in os.environ: au._gate=lambda a,b,way=None: (a,b)
    if what!='start': au.start=None
    pose=lambda: (*sim.plane_xy(),sim.s['yaw']); pw.robot=pose(); go=False; low=9.; own=worst=0.; c=dict(v=0.,w=0.,hold=True,request=None); hit=None; ran=0.; close=0.; tr=[]
    V,O=float(r.uniform(-.5,1.5)),float(r.uniform(-2,2))
    while sim.t<t1+7:
        if not go and sim.t>=(t1-.05 if what!='start' else 0):
            go=True; a=side+r.uniform(-.4,.4); g=np.array([math.cos(a),math.sin(a)])
            if what in('drive','start'): au.go_to(4.5*g)
            if what=='turn': au.go_to((.05,0),heading=float(r.uniform(-math.pi,math.pi)),r=.4)
            if what in('escape','back'): au.go_to(4.5*g)
            if what=='escape': au.escape=dict(t=sim.t,d=.8,T=6.,h=side,why='test')
            if what=='back': au.back=dict(t=sim.t,p=au.pos[:2].copy(),v=.3 if math.cos(side)>0 else -.3,w=0.)
            if what=='follow': m.follow()
            if what=='edge': au.go_to((4.5,0))
            if what=='rim': au.go_to((.6,4.) if r.random()<.5 else (3.,0.))
            if what=='raw': au.go_to(4.5*g); au._behave=lambda p: au._out(V,O)
        new=m.step(sim.sense()) if what=='follow' else au.step(sim.sense()); sim.let(au, new)
        for cc in (c,new):
            p0,q0=pose(),pw.dyn[0]['p'].copy(); sim.advance(cc['v'],cc['w'],.05,hold=cc['hold'],request=cc['request']); p1=pw.robot=pose()
            x,y=air(*p0,q0),air(*p1,q0); low=min(low,air(*p1,pw.dyn[0]['p'])); ran+=abs(sim.s['v'])*.05
            if min(x,y)<.25: own=min(own+y-x,0.); close+=.05
            else: own=0.
            if own<worst: worst=own; tr.append((round(sim.t,2),round(y,3),round(own,3),au.state,round(sim.s['v'],2),round(sim.s['w'],2)))
            if air(*p1,pw.dyn[0]['p'])<0 and y<x-.001 and hit is None: hit=round(sim.t,2)
        c=new
    bad=worst<-.010; left=float(np.hypot(*(au._goal_odom()[0]-au.pos[:2]))) if au.goal else 0.
    R.append((what,bad,hit is not None,worst,low,ran,au.slowed,au.walled))
    print('%3d %-6s air %.1f at %4.0f deg %s %.2f m/s | own motion %4.0f mm, least air %5.2f, drove %.1f m, held for people %.1f s, for the map %d | left %.1f %s%s'%(k,what,d,math.degrees(side),'walks up' if up else 'stands  ',v,1e3*worst,low,ran,au.slowed,au.walled,left,'TOUCHED ' if hit else '','BAD %s'%tr[-3:] if bad else ''),flush=True)
for q in WHAT:
    S=[a for a in R if a[0]==q]
    if S: print('%-6s %3d cases, %d in which the robot took away air below 0.25 m, %d touched by it; drove %.1f m on the mean, held %.1f s'%(q,len(S),sum(a[1] for a in S),sum(a[2] for a in S),np.mean([a[5] for a in S]),np.mean([a[6] for a in S])))
print('all %d cases: %d bad, %d touched; %.0f s'%(len(R),sum(a[1] for a in R),sum(a[2] for a in R),time.time()-t0))
