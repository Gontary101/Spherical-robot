"""full trace: lt.py part name t0 t1 every"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
part,name,t0,t1,ev=sys.argv[1],sys.argv[2],float(sys.argv[3]),float(sys.argv[4]),int(sys.argv[5]); cargo=os.environ.get('CARGO')
B.weighed(None,1.0,B.CARGO[cargo],0.0,0.0) if cargo else 0
st=B.M.Robot.step; H=[None]; oi=B.LL.LowLevel.__init__; N=[0]
def init(self,*a,**kk): oi(self,*a,**kk); H[0]=self
B.LL.LowLevel.__init__=init
def step(self,n=1):
    st(self,n); q=self.state(); LS=self.loads()[3]; t=q['t']; ll=H[0]; N[0]+=1
    if t0<=t<=t1 and LS>float(os.environ.get("SIDE",80)):
        c=ll.climb; w=ll.wbc; f=[self.contact_force(x) for x in ('wheelL','wheelR','tipF','tipR')]
        print('%.3f %s x %.3f v %.2f ph %.1f roll %.1f vz %.2f | touch %s hov %d up %s q %.2f %.2f dq %.1f %.1f | tau %s | F %s | f %s mu %.2f vref %.2f wref %.2f w %.2f slip %.2f %.2f'%(t,ll.mode,q['pos'][0],q['v'],-math.degrees(q['pitch']),math.degrees(q['roll']),q['vz'],[int(o) for o in w.touch],w.hovering,ll.foot.up,q['qF'],q['qR'],q['dF'],q['dR'],np.round(self.tau).astype(int),np.round(f).astype(int),np.round([w.f[0]+w.f[6],w.f[1]+w.f[7],w.f[2],w.f[4]]).astype(int),w.mu,ll.drive.v,ll.drive.w,q['w'],*w.slip))
B.M.Robot.step=step
for j in B.jobs(part,None,0,cargo):
    if name in j[1][1]: r=B.one(j); break
