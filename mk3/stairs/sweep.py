"""sweep.py rise tread table n seed0 'a=1 b=2' 'a=3' ... : the same climbs in full MuJoCo with different settings. env N, J, W"""
import sys; from roll import *; from cl import judge
import multiprocessing as mp
if os.environ.get('PLANAR'): from plan import PFlight as Flight
r,t,n,s0=float(sys.argv[1])*1e-3,float(sys.argv[2])*1e-3,int(sys.argv[4]),int(sys.argv[5]); NS=int(os.environ.get('N','7')); w=float(os.environ.get('W','1'))
def one(a):
    s,sd=a; tab=sys.argv[3]; kv=[x.split('=') for x in s.split()]
    for k,v in kv:
        if k=='table': tab=v
    P=C.grow(np.load(tab)); P=np.repeat(P,3,0) if len(P)==1 else P.copy()
    for k,v in kv:
        if k!='table': P[:,4*C.NK+GN.index(k)]=float(v)
    f=Flight(r,t,n=NS,jitter=.005*w,seed=sd); f.sample(np.random.default_rng(sd),w); o,_=f.run(P,T=.02 if sd<0 else 80.); return o
if __name__=='__main__':
    SS=sys.argv[6:]; Flight_=Flight
    try: one((SS[0],s0)) if n==1 else None
    except Exception as e: raise
    f=Flight(r,t,n=NS); f.sample(np.random.default_rng(0),w); f.run(C.grow(np.load(sys.argv[3])),T=.02)
    with mp.get_context('fork').Pool(int(os.environ.get('J','2'))) as pool:
        O=np.array(pool.map(one,[(s,s0+k) for s in SS for k in range(n)],chunksize=2)).reshape(len(SS),n,-1)
    for s,o in zip(SS,O):
        g=o[:,10]==0; e=np.maximum(o[:,0],1); b={}
        for x in o:
            for q in (judge(x)[1] if x[10]==0 else [WHY[int(x[10])]]): b[q]=b.get(q,0)+1
        print('%-34s %2d/%d up, %d valid, steps %.1f | above 400 N per edge %.2f, peak median %4.0f best %4.0f | tip wheel %3.0f | %.0f s | %s'%(s,g.sum(),n,sum(x[10]==0 and not judge(x)[1] for x in o),np.minimum(o[:,0]+o[:,12],NS).mean(),(o[:,42]/e).mean(),np.median(o[:,39]),o[:,39].min(),np.median(o[:,30]),o[g,1].mean() if g.any() else 0,b),flush=True)
