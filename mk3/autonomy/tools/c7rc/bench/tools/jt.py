"""trace a bench job: jt.py part 'name' t0 t1 every_ms [mass cg]"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
part,name,t0,t1,ev=sys.argv[1],sys.argv[2],float(sys.argv[3]),float(sys.argv[4]),float(sys.argv[5])*1e-3; cargo=os.environ.get("CARGO")
B.M.FRONT=os.environ.get('FRONT','skate'); B.weighed(None,1.0,B.CARGO[cargo],0.0,0.0) if cargo else 0; st=B.M.Robot.step; H=[None]; nx=[t0]; oi=B.LL.LowLevel.__init__
def init(self,*a,**k): oi(self,*a,**k); H[0]=self
B.LL.LowLevel.__init__=init
def step(self,n=1):
    st(self,n); q=self.state(); t=q['t']
    if t0<=t<=t1 and t>=nx[0] and H[0]:
        nx[0]=t+ev; ll=H[0]; c=ll.climb; f=ll.foot; i=getattr(c,'info',{}) if ll.mode=='climb' else {}
        tx=[self.d.xpos[self.bid[n]] for n in ('tipF','tipR')]; dd=self.depth()*1e3
        ed=c.along(q)[0] if c.line else 0
        print('%.3f x %.3f z %.3f v %.2f vz %.2f ph %.1f roll %.1f yaw %.0f %s al %.2f on %s%s gap %s ev %s stop %s | tipF %.3f %.3f tipR %.3f %.3f | tau %s dep %s dist %s %s %s'%(t,q['pos'][0],q['pos'][2],q['v'],q['vz'],-math.degrees(q['pitch']),math.degrees(q['roll']),math.degrees(q['yaw']),ll.mode,c.al,*[int(o) for o in c.on],i.get('gap'),[None if e is None else (round(e[0],3),e[2],e[3]) for e in i.get('ev',[])],i.get('stop') and round(i['stop'],3),tx[0][0],tx[0][2],tx[1][0],tx[1][2],self.tau.round().astype(int),dd.round(1),f.dist and round(f.dist,2),ll.blocked or '',('V',i.get('v') and round(float(i['v']),3),'busy',i.get('busy'),'cv',round(float(c.v),3),'plan',c.plan and (round(c.plan.X0,2),c.plan.N,c.plan.d), 'path',[tuple(int(u) for u in w) for w in i.get('path',[])])))
B.M.Robot.step=step
for j in B.jobs(part,None,0,cargo):
    if name in j[1][1]: r=B.one(j); break
