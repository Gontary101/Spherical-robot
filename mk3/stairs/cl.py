"""cl.py up|down rise tread table n seed0 [w] [name=value ...]: randomised climbs in full MuJoCo, one short line each, judged against every hard limit.
env N: number of steps (7), STIFF: factor on the tyres' stiffness, SUB: physics steps per control step, TYREC: folder for recordings of the tyres at the edges, QUIET: last line only"""
import sys; from roll import *
LIM=dict(body=(17,1e3,0.),tipwheel=(30,1,383.),tip=(None,1,515.),side=(None,1,80.),edge=(39,1,540.),tread=(41,1,1148.),over=(34,1e3,.15))
def judge(o):
    v=dict(body=o[17]*1e3,tipwheel=o[30],tip=max(o[18],o[19]),side=max(o[24],o[25]),edge=o[39],tread=o[41],over=o[34]*1e3); return v,[k for k in v if v[k]>LIM[k][2]+1e-6]
if __name__=='__main__':
    K=dict(a.split('=') for a in sys.argv if '=' in a); A=[a for a in sys.argv[1:] if '=' not in a]
    dn,r,t,n,s0,w=A[0]=='down',float(A[1])*1e-3,float(A[2])*1e-3,int(A[4]),int(A[5]),float(A[6]) if len(A)>6 else 1.; NS=int(os.environ.get('N','7')); q=os.environ.get('QUIET')
    P=np.atleast_2d(np.load(A[3])); P=P if dn else C.grow(P); P=np.repeat(P,3,0) if len(P)==1 else P.copy()
    for k,v in K.items(): P[:,4*C.NK+(GD if dn else GN).index(k)]=float(v)
    def one(k):
        f=(Down if dn else Flight)(r,t,n=NS,jitter=.005*w,seed=s0+k); f.sample(np.random.default_rng(s0+k),w); o,_=f.run(P,T=.02 if k<0 else 80.); g=o[10]==0; v,b=judge(o); p=f.par
        if k<0: return
        if TYREC: np.savez_compressed('%s/%s_%dx%d_%d.npz'%(TYREC,A[0],round(r*1e4),round(t*1e3),s0+k),tyr=f.tyr.astype(np.float32),ok=g,mass=p['mass'],mu=p['mu'],Xr=f.Xr,Hr=f.Hr)
        return o,b,g,'%d %-5s %d+%.2f %4.1fs | edge %4.0f N %4.1f mm | tread %4.0f | tip wheel %3.0f tip %3.0f side %2.0f over %.2f v %.2f | body %.1f | pitch %3.0f..%2.0f lean %3.1f | rms %2.0f | m %.1f mu %.2f %s'%(s0+k,'VALID' if g and not b else 'ok' if g else 'BAD',o[0],o[12],o[1],v['edge'],o[40]*1e3,v['tread'],v['tipwheel'],v['tip'],v['side'],v['over'],o[37],v['body'],math.degrees(o[3]),math.degrees(o[2]),math.degrees(o[4]),max(o[5:9]),p['mass'],p['mu'],','.join(b) if g else WHY[int(o[10])])
    J=int(os.environ.get('J','1'))
    if J>1:
        import multiprocessing as mp; one(-1); pool=mp.get_context('fork').Pool(J); it=pool.imap(one,range(n))                       # compiled once, then forked
    else: it=map(one,range(n))
    ok=va=0; W=[]; bad={}; ALL=[]
    for o,b,g,line in it:
        ok+=g; va+=g and not b; ALL.append(o)
        if g: W.append(o)
        for x in (b if g else [WHY[int(o[10])]]): bad[x]=bad.get(x,0)+1
        if not q: print(line,flush=True)
    if os.environ.get('SAVE'): np.save(os.environ['SAVE'],np.array(ALL))
    W=np.array(W) if W else np.zeros((1,42))
    print('%s %gx%g: %d of %d to the end, %d valid | completed: edge median %.0f worst %.0f N, tip wheel %.0f, side %.0f, over %.2f, body %.1f mm, %.1f s | not valid or failed: %s'%(A[3],r*1e3,t*1e3,ok,n,va,np.median(W[:,39]),W[:,39].max(),W[:,30].max(),W[:,24:26].max(),W[:,34].max()*1e3,W[:,17].max()*1e3,W[:,1].mean(),bad))
