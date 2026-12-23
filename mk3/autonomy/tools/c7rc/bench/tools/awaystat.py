"""pushed over while it stands on a slope: does it roll away? awaystat.py PROCS n '(slopes)' 'A=..;B=..' ...   n random headings, pushes (PUSH="lo,hi,seconds" N, sideways or along; default 100 to 250 N for 0.4 s) and grounds
(mu 0.5 to 0.9); caught: stands on its arms again within 8 s of the push. Settings go to recover, LowLevel, Params or Drive."""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
NOISE=os.environ.get('NOISE')=='1'; CARGO=os.environ.get('CARGO'); LO,HI,TP=eval(os.environ.get('PUSH','100,250,.4'))
def job(x):
    st,G,k=x; LL=B.LL; import recover as RC
    for kv in filter(None,st.split(';')):
        n,v=kv.split('='); setattr(next(o for o in (RC,LL.LowLevel,LL.W.Params,LL.W.Drive) if hasattr(o,n)),n,eval(v))
    g=np.random.default_rng(9000+k); Y,F,mu=g.uniform(0,2*np.pi),g.uniform(LO,HI),g.uniform(.5,.9)
    L=B.run([(1.,0,0),(8.4,0,0,False,'unfold')],B.WD.slope(G),yaw=Y,mu=mu,on=True,noise=NOISE,seed=k,push=(1.,TP,-F,0),cargo=CARGO,until=lambda q:abs(q['v'])>8 or abs(q['pos'][0])>45)
    m=L['mode']; fell=bool((np.abs(L['lean'])>.5).any() or (m==B.MODES.index('getup')).any()); ok=int(m[-1])==B.MODES.index('drive') and L['speed'][-1]<.15 and L['t'][-1]>9
    f=L['speed']>.15; return st,G,k,fell,ok,float(np.hypot(L['x']-L['x'][0],L['y']-L['y'][0]).max()),L['speed'].max(),float(L['t'][np.flatnonzero(f)[-1]])-1. if ok and f.any() else 9.,L['fw'].max(),max(L['ff'].max(),L['fr'].max()),max(L.depth()[0])
if __name__=='__main__':
    n=int(a[2]); J=[(st,G,k) for st in a[4:] for G in eval(a[3]) for k in range(n)]
    with mp.Pool(int(a[1]),maxtasksperchild=1 if len(a)>5 else 16) as P: R=P.map(job,J,chunksize=1 if len(a)>5 else 4)
    print('pushes %g to %g N s |'%(LO*TP,HI*TP),B.M.tread_name(),'noise' if NOISE else '',CARGO or '',flush=True)
    for st in a[4:]:
        for G in eval(a[3]):
            Q=[r for r in R if r[0]==st and r[1]==G and r[3]]; C=[r for r in Q if r[4]]; q=lambda i,p: float(np.percentile([r[i] for r in C],p)) if C else 0.
            print('%-34s %2d deg: fell %2d of %d, caught %2d (%3.0f %%) | after %.1f/%.1f s, %.1f/%.1f m (median/90 %%) | all: up to %.1f m/s, wheel %.0f N tip %.0f N, depth %.1f mm | not: %s'%(st,G,len(Q),n,len(C),100*len(C)/max(len(Q),1),q(7,50),q(7,90),q(5,50),q(5,90),max([r[6] for r in Q]+[0]),max([r[8] for r in Q]+[0]),max([r[9] for r in Q]+[0]),max(r[10] for r in Q),[r[2] for r in Q if not r[4]][:12]),flush=True)
