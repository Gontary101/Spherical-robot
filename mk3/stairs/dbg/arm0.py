import sys; D=__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__)))+'/'; sys.path.insert(0,D)
from roll import *
R_=C.R; P=C.grow(np.load(sys.argv[1])); g_=dict(zip(GN,P[1][36:])); print({k:round(float(v),3) for k,v in g_.items()})
f=Flight(.1286,.32,n=7,jitter=.005,seed=int(sys.argv[2])); f.sample(np.random.default_rng(int(sys.argv[2])),1.); o,R=f.run(P,T=float(sys.argv[4]),rec=9000)
last=0
for q in R:
    if q[18]<float(sys.argv[3]) or q[18]-last<.0195: continue
    last=q[18]; i=int(q[24]); x,z,phi=q[0],q[2],q[6]; X,H=f.Xk,f.Hk; xn,a0=C.notch(X,H,i); k=min(i+1,f.n); fx=X[i+1]+g_['delta']-xn; fz=H[k]+C.TR-(H[i-1]+R_-C.SINK); pL,bL=C.ik(fx,fz); wL=bL+pL
    aF=C.STOW-q[12]+phi; aFm=math.asin(C.clamp((H[k]+C.TR+.035-z-C.PX*math.sin(phi))/C.L,-1.,1.)); w=max(wL+g_['aFr'],min(aFm,wL+g_['aFr']+.2))
    print('%.2f mode %d arm %d | aF %.1f target %.1f (wL %.1f aFm %.1f) deg | rate arm %.2f body %.2f | torque F %.1f | tip above its tread %.0f mm, x to riser %.0f'%(q[18],q[23],q[25],*np.degrees([aF,w,wL,aFm]),q[14],q[7],q[21],(z+C.PX*math.sin(phi)+C.L*math.sin(aF)-H[k]-C.TR)*1e3,(x+C.PX*math.cos(phi)+C.L*math.cos(aF)+C.TR-X[i+1])*1e3))
