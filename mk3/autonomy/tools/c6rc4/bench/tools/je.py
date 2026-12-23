"""tip overlap beyond the landing rule by > LIM mm, or body contact: je.py 'name' ..."""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
cargo=os.environ.get('CARGO'); LIM=float(os.environ.get('LIM',.25)); B.weighed(None,1.0,B.CARGO[cargo],0.0,0.0) if cargo else 0
mj=B.M.mujoco; H=[None]; oi=B.LL.LowLevel.__init__; ts=B.M.Robot.tip_sink; last=[-9]; nm={}
def init(self,*a,**kk): oi(self,*a,**kk); H[0]=self
B.LL.LowLevel.__init__=init
def tip_sink(self):
    o=ts(self); d=self.d; t=d.time; ll=H[0]
    names={g:n for n,g in self.gid.items()}
    body=[(names[g],round(-c.dist*1e3,1),np.round(c.frame[:3],1),np.round(c.pos,2)) for c in d.contact[:d.ncon] for g in (c.geom1,c.geom2) if self.part[g]==2 and c.dist<0]
    if t>.3 and (o[3]*1e3>LIM or body) and t-last[0]>.03:
        last[0]=t; q=self.state(); F=np.zeros(6)
        c=[(names[g],round(-c.dist*1e3,2),np.round(c.frame[:3],1),'touch-down %.0f ms ago, v %.2f m %.2f'%(1e3*(t-self.land.get((g,o_),[0,0,0,0])[1]),*self.land.get((g,o_),[0,0,0,0])[2:])) for c in d.contact[:d.ncon] for g,o_ in ((c.geom1,c.geom2),(c.geom2,c.geom1)) if self.part[g]==1]
        print('  %.3f %s x %.3f v %.2f ph %.1f roll %.1f new +%.2f | %s %s | on %s touch %s q %.2f %.2f dq %.1f %.1f tau %s'%(t,ll.mode,q['pos'][0],q['v'],-math.degrees(q['pitch']),math.degrees(q['roll']),o[3]*1e3,c,body,[int(x) for x in ll.climb.on],[int(x) for x in ll.wbc.touch],q['qF'],q['qR'],q['dF'],q['dR'],np.round(self.tau).astype(int)))
    return o
B.M.Robot.tip_sink=tip_sink
P=os.environ.get('PART','kerbs10')
for n in sys.argv[1:]:
    for j in B.jobs(P,None,0,cargo):
        if n in j[1][1]:
            last[0]=-9; r=B.one(j); print('%s %s | %s | dep %s tip %s load %s peak %s'%('ok  ' if r['ok'] else 'FAIL',r['name'],r['value'],r['pen_mm'],r['tip'],r['loads'],r['tau_peak']),flush=True)
