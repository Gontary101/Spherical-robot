# getting up gently, falls included: the law's numbers (recover.RISE, FAST, SOFT, NEAR) against runs with the whole LowLevel.   cem3.py seed n gens out procs init.json   env SN
import os,sys,time,json; Z=sys.argv[:]; HERE=os.getcwd(); os.chdir(os.environ['SN']+'/bench/tools'); sys.argv=['release.py']; exec(open('release.py').read().split("if __name__=='__main__'")[0])
import recover as RC
INIT=Z[6] if len(Z)>6 else ''; INIT=INIT if INIT.startswith('/') or not INIT else os.path.join(HERE,INIT)
SCALE=np.array([6,6,4,10,3,6,1.5]*2+[1.0,1.0,.17])
def put(x): RC.RISE=np.array(x[:14]); RC.FAST,RC.SOFT,RC.NEAR=(abs(float(v)) for v in x[14:])
def end(N,f):
    """Where the landing ends: 0.05 s after the last time the bouncing robot was in the air (gaps up to 0.5 s between two bounces), at least 0.8 s after the first contact."""
    on=N.max(1)>5; i=int(np.argmax(on)); air=np.flatnonzero(~on[i:])+i; e=i
    for a in air:
        if a-e>int(.5/B.DT): break
        e=a
    return max(i+int(.8/B.DT),e+int(.05/B.DT)),i
def one(c,T=6.0):
    """(largest load after the landing raw and at 15 Hz, leans again, time until upright and quiet, path, turned)"""
    kind,s,mu,load=c; q=dict(noise=True,seed=s,mu=mu); H.clear()
    if load: q['cargo']='drawers'
    if kind=='fall': q['drop']=s
    else: q['tilt0']=kind
    B.modes('x','y',[(T,0,0,False,'unfold')],**q); L=H[-1]; N=np.stack([L['eL']+L['gL'],L['eR']+L['gR']],1); e,i=end(N,0) if kind=='fall' else (int(.1/B.DT),0); e=min(e,len(N)-2)
    k=1-math.exp(-2*math.pi*15*B.DT); u=np.zeros(2); F=[]
    for n in N: u=u+k*(n-u); F.append(u)
    l=np.abs(D(L['lean'])); near=(l[e:]<5); j=e+int(np.argmax(near)) if near.any() else len(l)-1; m=L['mode'].astype(int); up=np.flatnonzero((m!=B.MODES.index('getup'))&(np.arange(len(m))>e)); t=(up[0] if len(up) else len(m))*B.DT
    return float(N[e:].max()),float(np.array(F)[e:].max()),float(l[j:].max()),t,float(np.hypot(L['x'][e:]-L['x'][e],L['y'][e:]-L['y'][e]).max()),float(np.abs(D(L['yaw'][e:]-L['yaw'][e])).max()),(e*B.DT)
def cost(a):
    x,c=a; put(x); n,n15,again,t,path,yaw,e=one(c); return max(n-1150,0)/250+max(n15-1150,0)/250+max(again-8,0)/4+t/4+path/1.2+max(yaw-80,0)/20
def cases(g,n=8):
    q=np.random.default_rng(5000+g); return [('fall',int(q.integers(1000,10**6)),(.9,.6,.4,.8)[i%4],i%3==2) for i in range(n)]
if __name__=='__main__' and Z[1]!='show':
    rng=np.random.default_rng(int(Z[1])); n,el=int(Z[2]),8; mu=np.array(json.load(open(INIT))['x']); sd=.16*SCALE; P=mp.Pool(int(Z[5]))
    for g in range(int(Z[3])):
        X=mu+sd*rng.normal(size=(n,17)); X[0]=mu; t0=time.time(); K=cases(g); C=np.array(P.map(cost,[(x,c) for x in X for c in K],chunksize=2)).reshape(n,-1); c=C.mean(1)+.4*C.max(1); i=np.argsort(c); E=X[i[:el]]
        print('%d mean law %.2f best %.2f elite %.2f (%.0f s) %s'%(g,c[0],c[i[0]],c[i[:el]].mean(),time.time()-t0,np.round(C[0],1)),flush=True); mu=.3*mu+.7*E.mean(0); sd=.3*sd+.7*E.std(0)+.01*SCALE; json.dump(dict(cost=c[0],x=mu.tolist()),open(Z[4],'w'))
elif __name__=='__main__':
    # cem3.py show init.json|- first n procs
    if Z[2]!='-': put(json.load(open(Z[2] if Z[2].startswith('/') else HERE+'/'+Z[2]))['x'])
    K=[('fall',s,(.9,.6,.4)[s%3],c) for s in range(int(Z[3]),int(Z[3])+int(Z[4])) for c in (0,1)]
    with mp.Pool(int(Z[5])) as P: R=P.map(one,K,chunksize=1)
    for k,r in zip(K,R): print('fall #%d mu %.1f %s: raw %5.0f 15 Hz %5.0f leans again %3.0f t %.1f path %.2f yaw %4.0f landing until %.2f'%(k[1],k[2],'4 kg' if k[3] else '    ',*r))
    R=np.array(R); print('raw median %.0f, >1440 in %d; 15 Hz median %.0f max %.0f, >1440 in %d; again median %.0f, >15 in %d; path %.2f; yaw median %.0f of %d'%(np.median(R[:,0]),(R[:,0]>1440).sum(),np.median(R[:,1]),R[:,1].max(),(R[:,1]>1440).sum(),np.median(R[:,2]),(R[:,2]>15).sum(),np.median(R[:,4]),np.median(R[:,5]),len(R)))
