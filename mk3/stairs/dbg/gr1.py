"""gr1.py n seed0 [lo hi]: the friction test alone, friction drawn from lo to hi (.3 to 1.0): what it measures, how far the robot moves"""
import sys,os; os.environ['GRIP']='2'; sys.path.insert(0,sys.path[0]+'/..')
from roll import *
n,s0=int(sys.argv[1]),int(sys.argv[2]); lo,hi=[float(v) for v in sys.argv[3:5]] if len(sys.argv)>4 else (.3,1.); P=C.SEEDU; R=[]
for q in range(n):
    f=Flight(.1286,.32,n=7,jitter=.005,seed=s0+q); rng=np.random.default_rng(s0+q); f.sample(rng,1.); mu=float(np.random.default_rng(s0+q+77).uniform(lo,hi)); f.set(**{**{k:x for k,x in f.par.items() if k!='cargo'},'mu':mu})
    o,r=f.run(P,T=2.9,rec=1500); R.append((mu,o[64],o[65],o[66]*1e3,math.degrees(o[67]),o[68],f.par['load']))
    if n<9: print('friction %.2f measured %.2f slip %.2f moved %.0f mm pitch %.0f deg time %.2f load %.0f'%R[-1],'| tip wheel raw %.0f N, landing %.2f m/s, body %.1f mm'%(o[30],o[37],o[17]*1e3))
R=np.array(R); d=R[:,1]-R[:,0]; k=R[:,0]<.70; print('n %d; friction below .70: error mean %+.3f sigma %.3f, range %+.3f..%+.3f | above: measured %.2f..%.2f | moved at most %.0f mm, pitch %.0f deg, time %.1f..%.1f s'%(n,d[k].mean(),d[k].std(),d[k].min(),d[k].max(),R[~k,1].min() if (~k).any() else 0,R[~k,1].max() if (~k).any() else 0,R[:,3].max(),R[:,4].max(),R[:,5].min(),R[:,5].max()))
if os.environ.get('LIST'): print(R[np.argsort(R[:,0])].round(3))
