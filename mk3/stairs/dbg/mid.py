import sys; D=__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__)))+'/'; sys.path.insert(0,D)
from plan import *
P=C.grow(np.load(sys.argv[1])); r,t,i,sd=float(sys.argv[2])*1e-3,float(sys.argv[3])*1e-3,int(sys.argv[4]),int(sys.argv[5]); f=PFlight(r,t,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); f.at(i,dx=-.03,phi=.2)
o,R=f.run(P,T=10.,imax=i,i0=i,maxtry=0,tmax=5.5,rec=6000); print('progress',o[0]-i+1,o[12],WHY[int(o[10])],'edge',o[39]); last=-9
for q in R:
    if q[18]-last<.1-1e-6 or q[18]<float(sys.argv[6]): continue
    last=q[18]; j=int(q[24]); X=f.Xr[i]; h=f.Hr[i-1]; ph=q[6]; aF,aR=C.STOW-q[12]+ph,C.STOW-q[13]-ph; c,s=math.cos(ph),math.sin(ph)
    print('%5.2f %s%d %d%d x %4.0f h %4.0f v %+.2f vz %+.2f pitch %3.0f om %+.1f | tipF %4.0f %4.0f tipR %5.0f %4.0f | T %4.0f F %4.0f R %4.0f'%(q[18],'C' if q[23] else 'p',j,q[25],q[26],(q[0]-X)*1e3,(q[2]-h)*1e3,q[3],q[5],math.degrees(ph),q[7],(q[0]+C.PX*c+C.L*math.cos(aF)-X)*1e3,(q[2]+C.PX*s+C.L*math.sin(aF)-h-C.TR)*1e3,(q[0]-C.PX*c-C.L*math.cos(aR)-X)*1e3,(q[2]-C.PX*s+C.L*math.sin(aR)-h-C.TR)*1e3,q[19]+q[20],q[21],q[22]))
