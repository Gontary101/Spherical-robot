"""what the cargo feels when the speed command changes on flat ground: shock.py [noise 0|1]   the command goes from v to v2 with a m/s^2 (0: at once).
g: change of the chassis' velocity within 10 ms; tips: hardest contact (N, unfiltered) and how fast a tip met the ground"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp; WD=B.WD
def job(c):
    v,v2,a,nz,k=c; xml,f=WD.Terrain().out(); r=B.M.Robot(B.M.build_xml(xml,mu=.7)); WD.place(r,f,0.,0.,0.); ll=B.LL.LowLevel(); est,sen=B.E.Estimator(),B.M.Sensors(r,k); V=[];F=[];u=0.
    for i in range(int(7/B.DT)):
        s=est.update(sen.read(),ll.alpha) if nz else r.state(); t=i*B.DT; goal=v if .5<t<3.5 else v2 if t>=3.5 else 0.
        u=goal if not a or t<3.4 else u+max(-a*B.DT,min(a*B.DT,goal-u))
        r.apply(ll.step(s,u,0,B.DT,f)); r.step(); V.append(r.d.qvel[:3].copy()); F.append(r.loads()[1:3])
    V,F=np.array(V),np.array(F); g=np.linalg.norm(V[5:]-V[:-5],axis=1)/(5*B.DT)/9.81
    return c,g[1300:1740].max(),g[1740:].max(),F[1300:1740].max(),F[1740:].max(),np.percentile(g[1300:1740],99)
if __name__=='__main__':
    nz=int(sys.argv[1]) if len(sys.argv)>1 else 1; print(B.M.tread_name(),flush=True)
    for c in((1.45,1.01),(1.45,0.),(.5,1.45)):
        for a in(0,3.,2.,1.,.5): R=[job((*c,a,nz,k)) for k in range(2)]; print('%.2f -> %.2f at %.1f m/s2: steady %.2f g tips %d N | change %.2f g tips %d N'%(*c,a,max(r[1] for r in R),max(r[3] for r in R),max(r[2] for r in R),max(r[4] for r in R)),flush=True)
