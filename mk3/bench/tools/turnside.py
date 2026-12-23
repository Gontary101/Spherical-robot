"""largest side load of the tips (15 Hz) while turning on flat ground, by speed and turning rate: turnside.py PROCS '(v, ...)' '(w, ...)' '(mu, ...)' seeds [first seed]
(noisy sensors; each run: 1 s of rest, 4 s of the turn, a turn the other way, a stop)"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees; H=[]; lo=B.M.Robot.loads
def loads(self):
    x=lo(self); H.append(self.side()); return x
def side(self):
    F,f,d=np.zeros((4,3)),np.zeros(6),self.d; R=d.xmat[self.bid['base']].reshape(3,3)
    for i in range(d.ncon):
        k=self.carrier[d.contact.geom[i]].max()
        if k>=2: B.M.mujoco.mj_contactForce(self.m,d,i,f); F[k]+=(d.contact.frame[i].reshape(3,3).T@f[:3]*(1. if self.carrier[d.contact.geom[i,1]]>=0 else -1.))@R
    return F[2],F[3]
B.M.Robot.side=side; B.M.Robot.loads=loads
def job(x):
    v,w,mu,k=x; H.clear(); L=B.run([(1.,0,0),(4.,v,w),(4.,v,-w),(1.5,0,0)],mu=mu,noise=True,seed=k); F=np.array(H)[-len(L.a):]; q=1-math.exp(-2*math.pi*15*B.DT); y=np.zeros((2,3)); Y=[]
    for f in F: y=y+q*(f-y); Y.append(y)
    Y=np.array(Y); s=np.abs(Y[:,:,1]); i=s.argmax(0)
    return x,s.max(0),[Y[i[j],j,2] for j in (0,1)],[L['t'][n] for n in i],D(np.abs(L['w']).max()),np.abs(L['v']).max(),D(np.abs(L['lean']).max()),L.loads(),np.percentile(s,99,axis=0)
if __name__=='__main__':
    n0=int(a[6]) if len(a)>6 else 0; J=[(v,w,mu,k) for v in eval(a[2]) for w in eval(a[3]) for mu in eval(a[4]) for k in range(n0,n0+int(a[5]))]
    with mp.Pool(int(a[1]),maxtasksperchild=4) as P: R=P.map(job,J,chunksize=1)
    print(B.M.tread_name(),'| over 90 N in %d of %d'%(sum(r[1].max()>90 for r in R),len(R)))
    for v in eval(a[2]):
        for w in eval(a[3]):
            Q=[r for r in R if r[0][:2]==(v,w)]; b=max(Q,key=lambda r:r[1].max()); j=int(b[1].argmax())
            print('v %.1f m/s, %.2f rad/s: side front %3.0f, rear %3.0f N (99 %% of the time below %.0f, %.0f) | worst: %s with %.0f N upwards at %.2f s, mu %.1f | reached %.1f m/s %.0f deg/s, lean %.1f'%(v,w,max(r[1][0] for r in Q),max(r[1][1] for r in Q),max(r[8][0] for r in Q),max(r[8][1] for r in Q),('front','rear')[j],b[2][j],b[3][j],b[0][2],max(r[5] for r in Q),max(r[4] for r in Q),max(r[6] for r in Q)))
