"""see1.py table seed out.npz: the poses of one climb (steps exactly 128.6 x 320), for see2.py"""
import sys,os; sys.path.insert(0,sys.path[0]+'/..')
from roll import *
P=np.load(sys.argv[1]); sd=int(sys.argv[2]); f=Flight(.1286,.32,n=7,jitter=0.,seed=sd); f.sample(np.random.default_rng(sd),1.); f.nb[2]=0.; f.nb[3]=0.; f.nb[0]=f.nb[1]=f.nb[5]=0.
q0=f.d.qpos.copy(); o,R=f.run(P,T=60.,rec=30000); print(WHY[int(o[10])],o[0],len(R))
np.savez(sys.argv[3],R=R,X=f.Xr,H=f.Hr,y0=q0[1])
