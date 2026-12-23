"""landing speeds and depth of kerb runs: land.py 'name' ...; one line per run: result, and every touch-down over 0.3 m/s"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
cargo=os.environ.get('CARGO'); B.weighed(None,1.0,B.CARGO[cargo],0.0,0.0) if cargo else 0
mj=B.M.mujoco; st=B.M.Robot.step; S={}; oi=B.LL.LowLevel.__init__; H=[None]
def init(self,*a,**kk): oi(self,*a,**kk); H[0]=self
B.LL.LowLevel.__init__=init
def step(self,n=1):
    m,d=self.m,self.d; vz={}; v=np.zeros(6)
    for k in ('tipF','tipR'): mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_BODY,self.bid[k],v,0); vz[k]=v[3:].copy()
    st(self,n); t=d.time; hit={}
    for i in range(d.ncon):
        c=d.contact[i]
        for k in ('tipF','tipR'):
            if c.geom1 in (self.gid[k],self.gid[k+'i']) or c.geom2 in (self.gid[k],self.gid[k+'i']): hit[k]=max(hit.get(k,0),abs(float(vz[k]@c.frame[:3])))
    for k in ('tipF','tipR'):
        if k in hit:
            if t-S.get(k,-9)>.01 and t>.3: S.setdefault('L',[]).append((round(t,2),k[3],round(hit[k],2),H[0].mode[0],int(H[0].wbc.touch[k=='tipR'])))
            S[k]=t
B.M.Robot.step=step
for n in sys.argv[1:]:
    for j in B.jobs('kerbs10',None,0,cargo):
        if n in j[1][1]:
            S.clear(); B.show=lambda r: print('%s %s | %s | dep %s tip %s load %s peak %s'%('ok  ' if r['ok'] else 'FAIL',r['name'],r['value'],r['pen_mm'],r['tip'],r['loads'],r['tau_peak'])); r=B.one(j); L=S.get('L',[]); print('    landings %d, over 0.3 m/s: %s'%(len(L),sorted([x for x in L if x[2]>.3],key=lambda x:-x[2])[:8]))
