"""around the largest low-passed edge load: et.py 'name' ... (env N steps, W every)"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
H=[]; o=B.Log.__init__
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
B.Log.__init__=init
B.show=lambda r: print(r['name'],r['value'],'edge',r['edge'],'load',r['loads'])
J=[];uo=B.LL.LowLevel.step
def step(self,*a,**k):
    t=uo(self,*a,**k); r=getattr(self.climb,'info',{}) if self.mode=='climb' else {}; J.append((self.climb.v if self.mode=='climb' else self.drive.v, r.get('v'), list(self.climb.on))); return t
B.LL.LowLevel.step=step
for n in sys.argv[1:]:
    for j in B.jobs(os.environ.get('PART','kerbs10'),None,0,os.environ.get('CARGO')):
        if n in j[1][1]:
            H.clear(); J.clear(); B.one(j); L=H[0]; y=0; a=1-math.exp(-2*math.pi*15*B.DT); Y=[]
            for x in L['fe']: y+=a*(x-y); Y.append(y)
            i=int(np.argmax(Y)); N=int(os.environ.get('N',60)); w=int(os.environ.get('W',6))
            for k in range(max(i-N,0),min(i+N//4,len(Y)),w): print('  %.3f %s x %.3f z %.3f v %.2f vz %.2f ref %s ph %.1f fe %4.0f lp %4.0f fw %4.0f pen %.1f on %s tau %s'%(L['t'][k],B.MODES[int(L['mode'][k])],L['x'][k],L['z'][k],L['v'][k],L['vz'][k],'%.2f %s'%(J[k][0],J[k][1] if J[k][1] is None else round(J[k][1],2)),-B.deg(L['pitch'][k]),L['fe'][k],Y[k],L['fw'][k],L['pw'][k]*1e3,J[k][2],[round(float(L[q][k])) for q in ('tl','tr','tf','tb')]))
