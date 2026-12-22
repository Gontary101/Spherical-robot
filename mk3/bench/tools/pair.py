"""the three largest side loads of the tips in each street run, with what the same tip carries in the arm's plane at that moment, and where they come from:
pair.py PROCS kind 'seeds' v        (15 Hz low-pass on the force vector of each tip in the body's axes; MAST=0: mast down)
normal: part of the side force from the direction of the contacts (it leans on an edge or a slope), friction: the rest; slip: speed of the tip sideways"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees; R_=[]; H=[]; lo=B.M.Robot.loads; o=B.Log.__init__; W=B.LL.W
def loads(self):
    """per tip (front, rear): force on it in the body's axes, side force out of the contacts' normals, contacts, sideways speed of the tip"""
    F,N,n,f,d=np.zeros((4,3)),np.zeros(4),np.zeros(4),np.zeros(6),self.d; R=d.xmat[self.bid['base']].reshape(3,3)
    for i in range(d.ncon):
        k=self.carrier[d.contact.geom[i]].max()
        if k>=2:
            B.M.mujoco.mj_contactForce(self.m,d,i,f); g=1. if self.carrier[d.contact.geom[i,1]]>=0 else -1.; C=d.contact.frame[i].reshape(3,3)
            F[k]+=C.T@f[:3]*g; N[k]+=C[0]@R[:,1]*f[0]*g; n[k]+=1
    s=self.state(); w=d.cvel[self.bid['base']]; v=[]
    for q,front in ((s['qF'],True),(s['qR'],False)):
        x,z=W.tip_xz(q,front); p=d.xpos[self.bid['base']]+R@np.array([x,0,z]); u=d.qvel[:3]+np.cross(R@d.qvel[3:6],p-d.xpos[self.bid['base']]); v.append(u@R[:,1])
    R_.append((*F[2],N[2],n[2],v[0],*F[3],N[3],n[3],v[1])); return lo(self)
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
B.M.Robot.loads=loads; B.Log.__init__=init
def job(x):
    kind,seed,v=x; R_.clear(); H.clear(); B.street('street','x',seed,kind,v,noise=True); L=H[0]; F=np.array(R_)[-len(L.a):]; q=1-math.exp(-2*math.pi*15*B.DT); y=np.zeros(12); Y=[]
    for f in F: y=y+q*(f-y); Y.append(y)
    Y=np.array(Y); e=[np.abs(Y[:,1]),np.abs(Y[:,7])]; out=[]
    while len(out)<3:
        k=int(e[1].max()>e[0].max()); i=int(e[k].argmax()); z=Y[i,6*k:6*k+6]; j=max(i-25,0); arm=L['qR' if k else 'qF'][i]
        out.append((k,e[k][i],math.hypot(z[0],z[2]),abs(z[3]),abs(z[1]-z[3]),D(arm),D(W.STOW-arm),L['t'][i],z[5],D(L['w'][i]),D(L['w'][j]),L['v'][i],D(L['pitch'][i]),D(L['lean'][i]),F[i,6*k+4],np.hypot(*Y[i,[0+6*(1-k),2+6*(1-k)]])))
        for b in e: b[max(i-150,0):i+150]=0
    return seed,out,max(np.hypot(Y[:,0],Y[:,2])),max(np.hypot(Y[:,6],Y[:,8]))
if __name__=='__main__':
    with mp.Pool(int(a[1])) as P: R=P.map(job,[(a[2],s,float(a[4])) for s in eval(a[3])],chunksize=1)
    print(B.M.tread_name(),'mast',B.MAST)
    for seed,O,f,r in R:
        print('#%d in plane at most: front %.0f N, rear %.0f N'%(seed,f,r))
        for q in O: print('   %-5s side %3.0f N with %3.0f N in plane (normal %3.0f, friction %3.0f) | arm q %.0f, %.0f deg under its zero | %.2f s, slip %.2f m/s, yaw rate %.0f (50 ms before %.0f) deg/s, v %.2f, pitch %.1f, lean %.1f | contacts %d, other tip %.0f N'%(('front','rear')[q[0]],*q[1:]))
