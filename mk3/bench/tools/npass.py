# edges it may and may not climb, noisy map 20 mm off: npass.py 'heights mm' seeds procs   env SN; afterwards 1 m back and a turn
import os,sys; Z=sys.argv[:]; os.chdir(os.environ['SN']+'/bench/tools'); exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
def go(a):
    h,up,s,climb=a; g=np.random.default_rng(70+s); e=(-20,20)[s%2]; yaw=B.rad(float(g.uniform(-25,25)) if s%3==0 else float(g.uniform(-5,5))); u=B.LL.LowLevel.step; A=[]; seen=[]
    def st(self,sx,v,w,dt,hh,*x,**k):
        if climb: self.climb_to=climb
        r=u(self,sx,v,w,dt,hh,*x,**k); A.append((sx['pos'][0],self.blocked,(self.foot.wall if self.foot.sure>.5 else None),sx['yaw'],self.mode,sx['v'])); return r
    B.LL.LowLevel.step=st; W=B.WD.kerb(h/1e3,x0=1.0,depth=4.0,yaw=yaw) if up else B.WD.kerb(h/1e3,x0=-4.0,depth=5.0,yaw=yaw,far=True)
    vel=(.35,.6,1.0)[s%3]; L=B.run([(1.0,0,0),(8.0 if vel>.3 else 12,vel,0),(3.0,-.35,0),(3.0,0,.8),(1.0,0,0)],W,noise=True,seed=s,mu=float(g.uniform(.6,.95)),hmap=B.WD.as_mapped(W[1],.005,(e/1e3,0.0),seed=1000*s+h))
    B.LL.LowLevel.step=u; x=max(q[0] for q in A); no=sum(q[1]=='not passable' for q in A)*B.DT; F,w,q=L.loads(),L.wheel(),L.blows(); xs=L['x'].max(); hi=[p[2] for p in A if p[2] is not None and p[4]=='drive']
    return h,'up' if up else 'down',s,vel,round(math.degrees(yaw)),x,no,A[-1][0],A[-1][1],(round(1e2*min(hi or [0])),round(1e2*max(hi or [0]))),round(F[1]),round(F[3]),round(max(F[4] if len(F)>4 else 0,0)),q['again'],round(q['never'],2),round(L.pen()[2] if hasattr(L,'pen') else -1,1),B.fell(L)[0],math.degrees(A[-1][3])
def show(a,t0,t1,n):
    u=B.LL.LowLevel.step; Q=[]
    def st(self,sx,v,w,dt,hh,*x,**k):
        r=u(self,sx,v,w,dt,hh,*x,**k); f=self.foot; Q.append((len(Q)*B.DT,sx['pos'][0],sx['v'],v,self.drive.v,f.wall,f.sure,self.ride.askew,-1 if f.dist is None else f.dist,-1 if f.low is None else f.low,self.mode,self.blocked,int(f.up[0]),int(f.up[1])))
        if Q[-1][0]>t1: raise KeyboardInterrupt
        return r
    B.LL.LowLevel.step=st
    try: go(a)
    except KeyboardInterrupt: pass
    for q in Q[int(t0/B.DT)::n]: print('%.2f x %.2f v %.2f cmd %.2f drive %.2f wall %.2f sure %.2f askew %.2f dist %.2f low %.2f %s %s up %d%d'%q)
if __name__=='__main__':
    if Z[1]=='show': show((int(Z[2]),Z[3]=='up',int(Z[4]),0),float(Z[5]),float(Z[6]),int(Z[7])); sys.exit()
    hs=[int(x) for x in Z[1].split(',')]; J=[(h,up,s,(float(Z[4]) if len(Z)>4 else 0)) for h in hs for up in (True,False) for s in range(*map(int,Z[2].split('-')))]
    with mp.Pool(int(Z[3])) as P:
        for r in P.imap(go,J): print('%d mm %s #%d %.2f m/s askew %d: farthest x %.2f, not passable %.1f s, ends x %.2f %s; wall at %s cm; front %d side %d edge %d again %d never %.2f body %.1f fell %d yaw %.0f'%r,flush=True)
