# what happens under the front tip: ev.py seed t0 t1 step   env SN
import os,sys; Z_=sys.argv[:]; os.chdir(os.environ['SN']+'/bench/tools'); sys.argv=['release.py']; src=open('release.py').read().split("if __name__=='__main__'")[0]; exec(src)
seed,t0,t1,st=int(Z_[1]),float(Z_[2]),float(Z_[3]),int(Z_[4]); Q=[]; uf=B.LL.LowLevel.step; RB=[]
u0=B.M.Robot.__init__
def ini(self,*a,**k): u0(self,*a,**k); RB.append(self)
B.M.Robot.__init__=ini
class Stop(Exception): pass
def step(self,s,v,w,dt,h,*a,**k):
    r=uf(self,s,v,w,dt,h,*a,**k); R=RB[-1]; t=R.d.time
    if t>t1: raise Stop
    if t>t0:
        i=mj.mj_name2id(R.m,mj.mjtObj.mjOBJ_GEOM,'tipFi'); o=mj.mj_name2id(R.m,mj.mjtObj.mjOBJ_GEOM,'tipFo') if mj.mj_name2id(R.m,mj.mjtObj.mjOBJ_GEOM,'tipFo')>=0 else i
        P=R.d.geom_xpos[i]; c,sn=math.cos(s['yaw']),math.sin(s['yaw']); X=np.array([-.04,-.02,0,.01,.02,.03,.04,.06,.08]); g=h(P[0]+c*X,P[1]+sn*X); f=np.zeros(6); F=0; n=np.zeros(3)
        for q in range(R.d.ncon):
            if i in R.d.contact.geom[q]: mj.mj_contactForce(R.m,R.d,q,f); F+=f[0]; n=R.d.contact.frame[q][:3]
        Q.append((t,P[0],1e3*(P[2]-.04),F,*n,s['v'],self.drive.v,*r[:3],s['pitch']*57.3,int(self.foot.up[0]),1e3*(self.foot.zt[0]-.07 if self.foot.zt[0] is not None else 0),self.wbc.f[2],*(1e3*g)))
    return r
B.LL.LowLevel.step=step; mj=B.M.mujoco
x=[c for c in cases('slabs',seed,1)][0]
try: getattr(B,x[1])('m','b',*x[2],**x[3])
except Stop: pass
Q=np.array(Q); print('t x tip-bottom(mm) N normal v vref tau wL wR arm pitch up ztop want | ground from tip -40 -20 0 10 20 30 40 60 80 mm')
for q in Q[::st]: print('%.3f %.3f %6.1f %5.0f (%.2f %.2f %.2f) %.2f %.2f %4.0f %4.0f %4.0f %5.1f %d %6.1f %4.0f |'%tuple(q[:16]),' '.join('%.0f'%g for g in q[16:]))
