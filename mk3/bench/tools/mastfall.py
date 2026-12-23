"""does the raised mast touch the ground when the robot is pushed over? mastfall.py PROCS n '(slopes)' (random heading, push direction, 40 to 120 N s, speed 0 to 1.5 m/s)
NOSHAPE=1: the raised mast has no collision shape, how far does its head dip below the ground?"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
Z=[]; so=B.M.Robot.step; f6=np.zeros(6)
def st(self,n=1):
    so(self,n); g=self.gid['mast']; d=self.d; F=v=0.
    for i in range(d.ncon):
        if g in d.contact.geom[i]: B.M.mujoco.mj_contactForce(self.m,d,i,f6); F+=f6[0]
    x=d.geom_xmat[g].reshape(3,3)[:,2]*self.m.geom_size[g,1]; e=max((d.geom_xpos[g]+x,d.geom_xpos[g]-x),key=lambda p:np.linalg.norm(p-d.qpos[:3]))
    Z.append((e[2]-self.m.geom_size[g,0]-HT[0](e[0],e[1]),F,self.mast,e[2]))
B.M.Robot.step=st; HT=[None]
if os.environ.get('NOSHAPE'):
    i0=B.M.Robot.__init__
    def init(self,*x,**k):
        i0(self,*x,**k); g=self.gid['mast']; self.m.geom_contype[g]=self.m.geom_conaffinity[g]=0
    B.M.Robot.__init__=init
def job(x):
    G,k=x; g=np.random.default_rng(500+k); Y,A,I,mu,v=g.uniform(0,6.283),g.uniform(0,6.283),g.uniform(40,120),g.uniform(.5,.9),g.choice([0.,0.,.75,1.5]) if G==0 else 0.
    w=B.WD.slope(G) if G else B.WD.flat(); HT[0]=w[1]; Z.clear()
    L=B.run([(.5,0,0),(1.5,v,0),(5.,0,0,False,'unfold')],w,yaw=Y,mu=mu,on=True,seed=k,push=(1.8,.3,I/.3*math.cos(A),I/.3*math.sin(A)),until=lambda q:abs(q['v'])>8)
    z=np.array(Z); fell=bool((L['mode']==B.MODES.index('getup')).any()); i=int(np.argmin(z[:,0])); j=int(np.argmax(z[:,1])); hit=np.flatnonzero(z[:,1]>0)
    vh=-(z[hit[0]-1,3]-z[hit[0]-6,3])/.01 if len(hit) and hit[0]>6 else 0.
    return G,k,fell,z[i,0]*1e3,z[i,2]*1e3,z[j,1],vh,I
if __name__=='__main__':
    n=int(a[2]); J=[(G,k) for G in eval(a[3]) for k in range(n)]
    with mp.Pool(int(a[1])) as P: R=P.map(job,J,chunksize=1)
    q=sorted(-r[3] for r in R if r[2] and r[3]<0)
    if os.environ.get('NOSHAPE'): print('head below the ground in %d of %d falls: median %.0f mm, most %.0f mm, all %s'%(len(q),sum(r[2] for r in R),np.median(q or [0]),max(q or [0]),[round(x) for x in q]),[(r[0],r[1],round(-r[3]),'raised %.0f mm'%r[4]) for r in R if r[2] and r[3]<0])
    for G in eval(a[3]):
        Q=[r for r in R if r[0]==G and r[2]]; H=[r for r in Q if r[5]>0]
        print('%d deg: fell %d of %d, mast touches the ground in %d | not touching: closest %.0f mm, median %.0f mm | touching: raised by %s mm, at %s m/s, up to %s N (rigid)'%(G,len(Q),n,len(H),min([r[3] for r in Q if r[5]<=0] or [0]),np.median([r[3] for r in Q if r[5]<=0] or [0]),[round(r[4]) for r in H],[round(r[6],1) for r in H],[round(r[5]) for r in H]))
