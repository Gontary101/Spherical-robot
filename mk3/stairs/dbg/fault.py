"""failures made on purpose: what does the robot do when a step cannot be done? table seed0 n"""
import sys,os; D=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))+'/'; sys.path.insert(0,D)
from roll import *
P=np.atleast_2d(np.load(sys.argv[1])); P=np.repeat(C.grow(P),3,0) if len(P)==1 else C.grow(P); s0,n=int(sys.argv[2]),int(sys.argv[3]); A=sys.argv[4:]
def edge(f,d): f.Xk[4:]+=d; f.nb[11]=d                               # the map is wrong from step 4 on
def height(f,d): f.Hk[4:]+=d; f.nb[12]=d                             # step 4 is higher than the map says by -d
def slip(f,d): f.set(**{**f.par_,'mu':d})                 # wet stairs
CASES={'map 60 mm too far':(edge,.06),'map 60 mm too near':(edge,-.06),'step 40 mm higher than drawn':(height,-.04),'step 40 mm lower than drawn':(height,.04),'friction .45':(slip,.45),'friction .35':(slip,.35)}
for name,(fn,v) in CASES.items():
    if A and not any(a in name for a in A): continue
    for q in range(n):
        f=Flight(.1286,.32,n=7,jitter=.005,seed=s0+q); f.sample(np.random.default_rng(s0+q),1.); f.par_={k:x for k,x in f.par.items() if k!='cargo'}; fn(f,v)
        o,_=f.run(P,T=90.); print('%-30s seed %d: %d+%.2f steps, %4.1f s, repeats %d, %-14s | body %.1f mm, lean %.0f, pitch %.0f..%.0f, tip wheel %.0f N, edge %.0f N'%(name,s0+q,o[0],o[12],o[1],o[11],WHY[int(o[10])] or 'to the end',o[17]*1e3,math.degrees(o[4]),math.degrees(o[3]),math.degrees(o[2]),o[30],o[39]),flush=True)
