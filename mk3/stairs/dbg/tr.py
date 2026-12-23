"""MuJoCo trace of one randomised flight: params seed t0 t1 dt rise tread up|down"""
import sys,os; D=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))+'/'; sys.path.insert(0,D)
from roll import *
import os
if os.environ.get('PLANAR'): from plan import PFlight as Flight, PDown as Down
tab,sd,t0,t1,dt,r,t,up=sys.argv[1],int(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4]),float(sys.argv[5]),float(sys.argv[6])*1e-3,float(sys.argv[7])*1e-3,sys.argv[8]=='up'
P=C.grow(np.load(tab)) if up else np.atleast_2d(np.load(tab)); P=np.repeat(P,3,0) if len(P)==1 else P
f=(Flight if up else Back if sys.argv[8]=='back' else Down)(r,t,n=int(os.environ.get("N","6")),jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.)
if os.environ.get("FAULT"): k_,v_=os.environ["FAULT"].split(","); v_=float(v_); f.set(**{**{k:x for k,x in f.par.items() if k!="cargo"},"mu":v_}) if k_=="mu" else (f.Xk if k_=="X" else f.Hk).__setitem__(slice(4,None),(f.Xk if k_=="X" else f.Hk)[4:]+v_)
if os.environ.get('PLANAR'): f.bp[4:]=1.; f.bp[11]=0.
o,R=f.run(P,T=t1,rec=9000); print(f.par,'steps',o[0],WHY[int(o[10])]); last=-9
for q in R:
    if q[18]<t0 or q[18]-last<dt-1e-6: continue
    last=q[18]; i=int(q[24]); X=f.Xr[min(i,f.n)]; h=f.Hr[max(i-1,0)]; ph=q[6]; aF,aR=C.STOW-q[12]+ph,C.STOW-q[13]-ph; c,s=math.cos(ph),math.sin(ph)
    print('%6.2f %s%d %d%d x %4.0f h %4.0f v %+.2f vz %+.2f a %3.0f pitch %3.0f om %+.1f lean %+.1f| tipF %4.0f %4.0f tipR %5.0f %4.0f | T %4.0f slip %+.2f F %4.0f R %4.0f | NF %4.0f NR %4.0f wheel %4.0f'%(q[18],('p','C')[int(q[23])],i,q[25],q[26],(q[0]-X)*1e3,(q[2]-h)*1e3,q[3],q[5],math.degrees(q[37]) if 0 else math.degrees(q[23+14]) ,math.degrees(ph),q[7],math.degrees(q[8]),(q[0]-X+C.PX*c+C.L*math.cos(aF))*1e3,(q[2]-h+C.PX*s+C.L*math.sin(aF)-C.TR)*1e3,(q[0]-X-C.PX*c-C.L*math.cos(aR))*1e3,(q[2]-h-C.PX*s+C.L*math.sin(aR)-C.TR)*1e3,q[19]+q[20],.29*(q[16]+q[17])/2-.29*q[7]-math.hypot(q[3],q[5]),q[21],q[22],q[41],q[42],q[43]))
