"""retreat.py up-table back-table n seed0: a climb is given up on purpose at every angle; does it come back to its tread and stand? env LOAD MU"""
import sys,os; D=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))+'/'; sys.path.insert(0,sys.path[0]+'/..')
import roll; from roll import *
P=np.load(sys.argv[1]); b=np.load(sys.argv[2]); roll.BACK=np.hstack([b,np.repeat(SEEDB[None,b.shape[1]:],len(b),0)]); n,s0=int(sys.argv[3]),int(sys.argv[4]); tot=[0,0]
for A in eval(sys.argv[5]) if len(sys.argv)>5 else (45,35,25,18,12,8):
    S=[]
    for q in range(n):
        sd=s0+q; rng=np.random.default_rng(sd); f=Flight(.1286,.32,n=5,jitter=.005,seed=sd); f.sample(rng,1.); i=int(rng.integers(2,6)); f.at(i,dx=-.03,phi=.1); f.nb[8],f.nb[9]=i,math.radians(A)
        o,_=f.run(P,T=20.,i0=i,tmax=18.); S.append([o[10]==11,o[17]*1e3,o[39],o[41],math.degrees(o[4]),math.degrees(o[2]),o[30],o[10]])
    S=np.array(S); g=S[:,0]>0; tot[0]+=g.sum(); tot[1]+=n
    print('given up at %2d deg: %d of %d back on the tread | edge median %.0f worst %.0f, tread worst %.0f N, body %.1f mm, lean %.0f, pitch %.0f, tip wheel %.0f | others: %s'%(A,g.sum(),n,np.median(S[:,2]),S[:,2].max(),S[:,3].max(),S[:,1].max(),S[:,4].max(),S[:,5].max(),S[:,6].max(),[WHY[int(k)] for k in S[~g,7]]),flush=True)
print('together',tot)
