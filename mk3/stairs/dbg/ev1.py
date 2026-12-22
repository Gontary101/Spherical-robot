import sys; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
from roll import *
r,t,n,tab,sd,T,N=float(sys.argv[1])*1e-3,float(sys.argv[2])*1e-3,int(sys.argv[3]),sys.argv[4],int(sys.argv[5]),float(sys.argv[6]),int(sys.argv[7])
P=C.grow(np.load(tab)); f=Flight(r,t,n=n,jitter=.005,seed=sd); f.sample(np.random.default_rng(sd),1.); f.run(P,T=T); m,d=f.m,f.d; tr=f.r.tread; F6=np.zeros(6)
print('state at',T,'ctrl',np.round(d.ctrl,1),'x',d.qpos[0],'edges',np.round(f.Xr[1:4],4),'H',np.round(f.Hr[:4],4))
for k in range(N):
    tr.step(); print('%.3f z %.4f vz %+.3f'%(T+(k+1)*.002,d.qpos[2],d.qvel[2]))
    for i in range(d.ncon):
        g=d.contact.geom[i]; w=[x for x in g if x in tr.g]
        if not w: continue
        o=g[0] if g[1]==w[0] else g[1]; mujoco.mj_contactForce(m,d,i,F6); c=d.contact
        print('   %s %s%d kind %+.2f depth %5.1f mm N %6.0f | normal %5.1f deg | behind edge %6.1f y %4.0f z %6.1f | K %8.0f B %5.1f'%('LR'[list(tr.g).index(w[0])],{0:'floor',5:'bar',6:'box'}[m.geom_type[o]],o,tr.kind[i],-c.dist[i]*1e3,F6[0],math.degrees(math.atan2(abs(c.frame[i,0]),abs(c.frame[i,2]))),(c.pos[i,0]-f.Xr[2])*1e3,c.pos[i,1]*1e3,(c.pos[i,2]-f.Hr[2])*1e3,-c.solref[i,0],-c.solref[i,1]))
