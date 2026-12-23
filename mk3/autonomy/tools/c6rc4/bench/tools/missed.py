# low straight edges in flat ground crossed by the whole stack (kinematic): two plates of h1, h2 mm, four edges a run, 1.4 m apart, up to 40 deg askew; keeps what the map and tall_at show along the tyres
# missed.py seed runs out.npz [first]
import os,sys,math,time; Z=sys.argv[:]; A=os.environ['AUT']; sys.path[:0]=[A,A+'/tools']; import numpy as np, simworld as SW
import climb,ride
XS=np.arange(-.70,1.72,.02); YS=np.array([ride.HO,ride.YL[0],ride.YR[0],-ride.HO]); HS=(8,10,12,14,16,18,20,24,30); K=[]; old=SW.KinSim.advance; NOW=[None]
def adv(self,v,w,T,hold=False,request=None):
    r=old(self,v,w,T,hold,request); s=self.est_state()
    if self.height is None or NAV[0] is None: return r
    c,sn=math.cos(s['yaw']),math.sin(s['yaw']); a,b=XS[None,:],YS[:,None]; p=self.plane_xy(); ty=self.s['yaw']; ct,st=math.cos(ty),math.sin(ty); X,Y=s['pos'][0]+c*a-sn*b,s['pos'][1]+sn*a+c*b
    ter=NAV[0].terrain; i,j=ter.m.idx(X,Y); K.append((NOW[0],self.t,p[0],p[1],ty,self.v,(self.height(X,Y)-s['pos'][2]).astype(np.float32),self.w.ground(p[0]+ct*a-st*b,p[1]+st*a+ct*b).astype(np.float32),ter.tall_at[i,j],ter.sure[i,j])); return r
SW.KinSim.advance=adv
src=open(A+'/tools/drop.py').read().split("print('H %d mm %s: over the edge")[0]
src=src[:src.rindex('\n')] if not src.endswith('\n') else src
src=src.replace("R=[]; GL=[None]","""
def world(k):
    r=np.random.default_rng(7000*S0+k); h1,h2=(HS[q]/1e3 for q in r.permutation(len(HS))[:2]); a=r.uniform(-math.pi,math.pi); u=np.array([math.cos(a),math.sin(a)]); t=np.array([-u[1],u[0]]); b=math.radians(r.uniform(-40,40))
    d=np.array([math.cos(a+b),math.sin(a+b)]); st=[(*(u*(-2.1+.7)),.7,7,a,h1),(*(u*(.7+.7)),.7,7,a,h2)]; s=-d*3.7/math.cos(b); g=d*3.6/math.cos(b); NOW[0]=(k,h1,h2,a,b)
    w=navworlds.World('drop',navworlds._wall_specs([]),s,a+b,g,steps=st,mu=.8,seed=S0*100+k,tmax=T); return w,u,t,math.degrees(b),dict(v=1.0,sun=None,amp=0,loose=k%3,way=float(r.uniform(-math.pi,math.pi)))
R=[]; GL=[None]""",1)
sys.argv=['drop.py',Z[1],Z[2],'150','kin']+Z[4:5]
import atexit
def save(): np.savez_compressed(Z[3],rows=np.array([(*q[0],*q[1:6]) for q in K]),H=np.array([q[6] for q in K]),T=np.array([q[7] for q in K]),Q=np.array([q[8] for q in K],np.float32),U=np.array([q[9] for q in K],np.float32),XS=XS)
exec(compile(src,'drop','exec')); save()
