# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""jump.py table [seeds] [processes]: the localisation corrects itself while the robot stands on a tread, waits before a step or crosses one: does it move? RECK=0: the climber follows the pose of the map, as until 22 Dec; 1: it counts its own way
(ctl.reckon). STALE=1: what the map says of the next steps is from before the correction, so it is wrong by the whole jump"""
import sys,os,math; sys.path.insert(0,sys.path[0]+'/..')
from roll import *
import cl
P=np.load(sys.argv[1]); SD=[int(v) for v in (sys.argv[2] if len(sys.argv)>2 else '11302,11309').split(',')]; J=int(sys.argv[3]) if len(sys.argv)>3 else 1
KIND=[('0.05 m',.05,0.,0.),('0.2 m',.2,0.,0.),('0.5 m',.5,0.,0.),('-0.2 m',-.2,0.,0.),('5 deg',0.,math.radians(5),0.),('0.2 m, 5 deg',.2,math.radians(5),0.),('creep 0.1 m in 10 s',.1,0.,10.)]
def case(a):
    rk,st,wh,(nm,jx,jy,jc),sd=a
    os.environ.update(RECK=str(rk),STALE=str(99*st),JX=str(jx),JY=str(jy),JC=str(jc),JK='4',JW={'stands':'40','waits':'-1','crosses':'-2','tests':'1.6'}[wh],STAY='60' if wh=='stands' else '0',BLIND='3' if wh=='stands' else '0')
    f=Flight(.1286,.32,n=7,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); o,_=f.run(P,T=120.); b=[k for k in cl.judge(o)[1]]
    return a,o,b
if __name__=='__main__':
    A=[(rk,st,wh,k,sd) for rk in (0,1) for wh in ('stands','waits','crosses') for st in ((0,1) if wh=='waits' and rk else (0,)) for k in KIND for sd in SD]
    if J>1:
        import multiprocessing as mp; case(A[0]); it=mp.get_context('fork').Pool(J).imap(case,A)
    else: it=map(case,A)
    T=[]
    for a,o,b in it:
        T.append((o,b)); (rk,st,wh,(nm,_,_,_),_)=a
        if len(T)<len(SD): continue
        v,T=T,[]
        print('%-10s %-8s %-9s %-20s | '%('own count' if rk else 'map pose',wh,'old map' if st else '',nm)+' ; '.join('%s, moved %.0f mm%s'%({0:'to the end',10:'stays, safe'}.get(int(o[10]),WHY[int(o[10])]),1e3*o[70 if wh=='stands' else 110],', outside: '+','.join(b) if b else '') for o,b in v),flush=True)
