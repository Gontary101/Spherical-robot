"""landing trace: ld.py part name t0 t1 arm(0/1)"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
part,name,t0,t1,k=sys.argv[1],sys.argv[2],float(sys.argv[3]),float(sys.argv[4]),int(sys.argv[5]); cargo=os.environ.get('CARGO')
B.weighed(None,1.0,B.CARGO[cargo],0.0,0.0) if cargo else 0
st=B.M.Robot.step; H=[None]; oi=B.LL.LowLevel.__init__
def init(self,*a,**kk): oi(self,*a,**kk); H[0]=self
B.LL.LowLevel.__init__=init
def step(self,n=1):
    st(self,n); q=self.state(); t=q['t']; ll=H[0]
    if t0<=t<=t1:
        c=ll.climb; w=ll.wbc; n=('tipF','tipR')[k]; g='FR'[k]
        print('%.3f %s on %s touch %d vn %.2f q %.3f dq %.2f ref %s tau %.0f F %.0f z %.3f ph %.1f v %.2f f %s'%(t,ll.mode,[int(o) for o in c.on],w.touch[k],w.vn[k],q['q'+g],q['d'+g],(ll.r_last.lift[k] if hasattr(ll,'r_last') else None),self.tau[2+k],self.contact_force(n),self.d.xpos[self.bid[n]][2],-math.degrees(q['pitch']),q['v'],w.f[2+2*k].round())+' x %.3f gap %.2f'%(c.along(q)[0]+math.cos(q['pitch'])*0+c.tip_x(q,k==0), 0) if c.line else '')
B.M.Robot.step=step
for j in B.jobs(part,None,0,cargo):
    if name in j[1][1]: r=B.one(j); break
