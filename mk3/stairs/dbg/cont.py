"""cont.py table seed what(38 tyre 39 tip 40 body) [law by TREAD]: where in the climb is the largest overlap"""
import sys,os; D=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))+'/'; sys.path.insert(0,sys.path[0]+'/..')
from roll import *
P=C.grow(np.load(sys.argv[1])); P=np.repeat(P,3,0) if len(P)==1 else P; sd=int(sys.argv[2]); c=int(sys.argv[3]); f=Flight(.1286,.32,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.)
o,R=f.run(P,T=60.,rec=30000); print(f.par,WHY[int(o[10])]); k=np.argsort(-R[:,c])[:1][0]
for j in range(max(k-24,0),min(k+25,len(R)),4):
    q=R[j]; i=int(q[24]); X=f.Xr[min(i,f.n)]; h=f.Hr[max(i-1,0)]; ph=q[6]; aF,aR=C.STOW-q[12]+ph,C.STOW-q[13]-ph; co,s=math.cos(ph),math.sin(ph)
    print('%6.3f %s%d %d%d back %d x %4.0f h %4.0f v %+.2f vz %+.2f pitch %3.0f om %+.1f | aF %3.0f aR %3.0f tipF %4.0f %4.0f tipR %5.0f %4.0f | F %4.0f R %4.0f NF %4.0f NR %4.0f | overlap %.2f %.2f %.2f'%(q[18],('p','C')[int(q[23])],i,q[25],q[26],q[35],(q[0]-X)*1e3,(q[2]-h)*1e3,q[3],q[5],math.degrees(ph),q[7],math.degrees(aF),math.degrees(aR),(q[0]-X+C.PX*co+C.L*math.cos(aF))*1e3,(q[2]-h+C.PX*s+C.L*math.sin(aF)-C.TR)*1e3,(q[0]-X-C.PX*co-C.L*math.cos(aR))*1e3,(q[2]-h-C.PX*s+C.L*math.sin(aR)-C.TR)*1e3,q[21],q[22],q[41],q[42],q[38]*1e3,q[39]*1e3,q[40]*1e3))
