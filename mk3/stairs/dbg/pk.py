import sys; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
from roll import *
# pk.py rise tread n table seed t0 t1: fine trace of the edge contacts
r,t,n,tab,sd,t0,t1=float(sys.argv[1])*1e-3,float(sys.argv[2])*1e-3,int(sys.argv[3]),sys.argv[4],int(sys.argv[5]),float(sys.argv[6]),float(sys.argv[7])
import roll; roll.TYREC='x'
P=C.grow(np.load(tab)); f=Flight(r,t,n=n,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); o,R=f.run(P,T=80.,rec=40000); y=f.tyr
print({k:round(float(v),3) for k,v in f.par.items()})
for q in R:
    if t0<=q[18]<=t1:
        j=np.argmin(abs(y[:,0]-q[18])) if len(y) else 0; e=y[j] if len(y) and abs(y[j,0]-q[18])<.003 else np.zeros(8)
        i=int(q[24]); s=(q[0]-f.Xr[min(i,n)]-C.RN)*1e3
        print('%.3f mode %d i %d behind edge %6.1f mm | z over tread %6.1f v %+.2f vz %+.2f pitch %5.1f om %+.1f lean %4.1f | T %4.0f %4.0f F %4.0f R %4.0f | edge %d L %5.0f N %4.1f mm  R %5.0f N %4.1f mm a %5.1f'%(q[18],q[23],i,s,(q[2]-f.Hr[min(i,n)]-.297)*1e3,q[3],q[5],math.degrees(q[6]),q[7],math.degrees(q[8]),q[19],q[20],q[21],q[22],e[6],e[3],e[1]*1e3,e[4],e[2]*1e3,e[5]))
