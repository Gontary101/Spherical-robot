"""How fast may it go over low edges?   edgespeed.py PROCS out.json [heights mm] [speeds m/s] [lift] [exact] [rows] [far] [feel] [blow=m/s] [yaws=(deg,..)] [rep=n] [one] [up]
One edge, or three 0.5 m apart (up, down, up, or the other way round), straight or 30 deg askew (yaws: others; the second wheel comes down from the first one's hop on the edge itself where track * tan(angle) / v is the time of the hop), 0 or 4 kg, noisy late sensors, a map as noisy as in the town and 20 mm off (exact: the true one), without any
speed law; rows: the three 0.3 and 0.6 m apart, far: also 1.2 m; one: the single edge only, up: only up; feel: with Ride.BLOW, the first blow slows it down, blow: to that speed, and the detector sees nothing (the tips are lifted for what the detector sees; lift: for every edge above 4 mm). Prints per height and speed what the parts get; again and never as in release.py: again has to be 0 where edges are common."""
import json
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
LIFT,EXACT,BLOW="lift" in a,"exact" in a,"feel" in a; NS=((1,.5),(3,.3),(3,.6),(3,1.2))[:4 if "far" in a else 3] if "rows" in a else ((1,.5),(3,.5))[:1 if 'one' in a else 2]; YS,REP=(0,30),1; HS=eval(a[3]) if len(a)>3 else (6,8,10,12,14,16,18); VS=eval(a[4]) if len(a)>4 else (.3,.5,.7,1.,1.5,2.)
B.LL.RD.v_edge=lambda e,*_:np.full(np.shape(e),9.); B.LL.LowLevel.V_DRAG=B.LL.LowLevel.V_OWN=9.; B.LL.RD.Ride.limit=lambda self:self.V_BLOW if BLOW and self.hit else 9.
if LIFT: B.LL.RD.GATE=.004
for q in a:
    if q[:5]=='yaws=': YS=eval(q[5:])
    if q[:4]=='rep=': REP=int(q[4:])
    if q[:5]=='blow=': B.LL.RD.Ride.V_BLOW=float(q[5:]); B.LL.RD.GATE=1.
def world(h,n,up,yaw,D=.5):
    c,s,T=np.cos(yaw),np.sin(yaw),B.WD.Terrain(); box=lambda x0,x1: T.box(c*(x0+x1)/2,s*(x0+x1)/2,(x1-x0)/2,7.,h,yaw)
    for x0,x1 in ([(0,8.)] if up else [(-12.,0)]) if n==1 else ([(0,D),(2*D,8.)] if up else [(-12.,0),(D,2*D)]): box(x0,x1)
    return T.out()
def job(x):
    h,v,n,up,yaw,kg,D,k=(*x,*(.5,0)[len(x)-6:])[:8]; x0=-(1.2+.6*v+v*v*.5); y=np.radians(yaw)
    W=world(h/1e3,n,up,y,D); seed=int(h*100+v*10+n+D*70-35)+1000*up+(7001*k+13*int(yaw) if k else 0); m=None if EXACT else ((-.02,.02)[seed%2],seed)
    L=B.run([(.5,0,0),(2.5+(1.2+v*v*.5+3.)/v,v,0)],W,x=x0,seen=m,until=lambda q:q['pos'][0]>(n-1)*D/np.cos(y)+.9,noise=True,seed=seed,mu=.8,cargo='drawers' if kg else None)
    b=L.blows(); F=L.loads(); w=L.wheel(); k=np.abs(L['x']-(n-1)*D/2)<.3+(n-1)*D/2
    return dict(h=h,v=v,n=n,up=up,yaw=yaw,kg=kg,real=float(np.abs(L['v'][k]).max(initial=0)),D=D,hits=max(B.often(L[k],600.) for k in ('eL','eR')),over=bool(L['x'][-1]>(n-1)*D+.5),fell=B.fell(L)[1],again=b['again'],share=max(b['side'],b['across'],b['inner']),never=b['never'],N=b['N'],flat=w['flat'][0],edge=w['edge'][0],front=F[1],rear=F[2],side=F[3],body=1e3*float(L.depth()[0][2]) if L.depth()[0][2]<1 else float(L.depth()[0][2]),lean=float(np.degrees(np.abs(L['lean']).max())))
if __name__=='__main__':
    J=[(h,v,n,up,yaw,kg,D,k) for k in range(REP) for v in VS for h in HS for n,D in NS for up in ((True,) if 'up' in a else (True,False)) for yaw in YS for kg in (0,4)]
    with mp.Pool(int(a[1]),maxtasksperchild=20) as P: R=[(r,open(a[2]+'l','a').write(json.dumps(r,default=float)+'\n'))[0] for r in P.imap_unordered(job,J)]
    json.dump(R,open(a[2],'w'),default=float)
    for name,f in (('all',lambda r:True),('one edge',lambda r:r['n']==1),('three',lambda r:r['n']==3),('up first',lambda r:r['up']),('down first',lambda r:not r['up']),('straight',lambda r:r['yaw']==0),('30 deg',lambda r:r['yaw']>0),('4 kg',lambda r:r['kg']>0)):
        print('== %s: runs with an "again" / largest share of again / of never / N: front tip 15 Hz, edge, flat'%name)
        for h in HS: print('%2d mm '%h,' | '.join('%.1f: %d/%d %.2f %.2f %4.0f %4.0f %4.0f'%(v,sum(r['again']>0 for r in Q),len(Q),max(r['share'] for r in Q),max(r['never'] for r in Q),max(r['front'] for r in Q),max(r['edge'] for r in Q),max(r['flat'] for r in Q)) for v in VS for Q in [[r for r in R if r['h']==h and r['v']==v and f(r)]] if Q))
    print('not over:',[(r['h'],r['v'],r['n'],r['up'],r['yaw'],r['kg']) for r in R if not r['over'] or r['fell']][:20],'body:',[(r['h'],r['v'],r['n'],r['body']) for r in R if r['body']>0][:20])
    for v in VS: print('asked %.1f: went at most %.2f (straight), %.2f (askew)'%(v,*(max([r['real'] for r in R if r['v']==v and f(r['yaw'])],default=0) for f in (lambda y:y==0,lambda y:y>0))))
