"""history of overlap and force of the tip geom at its worst moment: uo.py 'name' ... (env SUB=2: half the time step)"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
mj=B.M.mujoco; ts=B.M.Robot.tip_sink; H=[]; SUB=int(os.environ.get('SUB',1))
bx=B.M.build_xml
if SUB>1:
    B.M.build_xml=lambda *a,**k: bx(*a,**dict(k,timestep=.002/SUB))
    st=B.M.Robot.step
    def step(self,n=1):
        for i in range(n*SUB): st(self); (tip_sink(self) if i<n*SUB-1 else None)
    B.M.Robot.step=step
def tip_sink(self):
    o=ts(self); d=self.d; f=np.zeros(6); names={g:n for n,g in self.gid.items()}; C={}
    for i in range(d.ncon):
        c=d.contact[i]
        for g,ot in ((c.geom1,c.geom2),(c.geom2,c.geom1)):
            if self.part[g]==1:
                mj.mj_contactForce(self.m,d,i,f); a=C.setdefault(names[g],[0,0,ot,None]); a[0]=max(a[0],-c.dist*1e3); a[1]+=f[0]; a[3]=np.round(c.frame[:3],2)
    H.append((d.time,o[3]*1e3 if d.time>.3 else 0,C)); return o
B.M.Robot.tip_sink=tip_sink
for n in sys.argv[1:]:
    for j in B.jobs('kerbs10',None,0,None):
        if n in j[1][1]:
            H.clear(); r=B.one(j); i=max(range(len(H)),key=lambda i:H[i][1]); print(n,'worst +%.2f mm at %.3f s'%(H[i][1],H[i][0]))
            big=[h for h in H if h[1]>.15]; print('   steps over .15 mm: %d of %d'%(len(big),len(H)))
            for h in H[max(i-9*SUB,0):i+5*SUB]: print('   %.4f +%.2f '%h[:2],'  '.join('%s %.2f mm %4.0f N g%d %s'%(k,*v[:3],v[3]) for k,v in h[2].items() if 'F' in k or v[0]>.4))
