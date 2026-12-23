"""the three largest side loads of the tips in each street run, with what the same tip carries in the arm's plane at that moment, and where they come from:
pair.py PROCS kind 'seeds' v ['BESIDE=9;kw=10;kyaw=30' ...]      (15 Hz low-pass on the force vector of each tip in the body's axes; MAST=0: mast down)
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
    kind,seed,v,st=x; R_.clear(); H.clear()
    for kv in filter(None,st.split(';')):
        k,z=kv.split('='); q=[c for c in (B.LL.C.Footing,B.LL.W.Params) if hasattr(c,k)][0]; setattr(q,k,float(z))
    n=B.street('street','x',seed,kind,v,noise=True); L=H[0]; F=np.array(R_)[-len(L.a):]; q=1-math.exp(-2*math.pi*15*B.DT); y=np.zeros(12); Y=[]
    for f in F: y=y+q*(f-y); Y.append(y)
    Y=np.array(Y); e=[np.abs(Y[:,1]),np.abs(Y[:,7])]; out=[]
    while len(out)<3:
        k=int(e[1].max()>e[0].max()); i=int(e[k].argmax()); z=Y[i,6*k:6*k+6]; j=max(i-25,0); arm=L['qR' if k else 'qF'][i]
        out.append((k,e[k][i],math.hypot(z[0],z[2]),abs(z[3]),abs(z[1]-z[3]),D(arm),D(W.STOW-arm),L['t'][i],z[5],D(L['w'][i]),D(L['w'][j]),L['v'][i],D(L['pitch'][i]),D(L['lean'][i]),F[i,6*k+4],np.hypot(*Y[i,[0+6*(1-k),2+6*(1-k)]])))
        for b in e: b[max(i-150,0):i+150]=0
    return seed,out,max(np.hypot(Y[:,0],Y[:,2])),max(np.hypot(Y[:,6],Y[:,8])),st,D(np.abs(L['pitch']).max()),D(np.abs(L['roll']).max()),n['num']['v'],n['wheel']['edge'][0],bool(n['num']['over']) or bool(n['num']['lost']),n['wheel']['edge_n'][0],n['wheel']['km'],n['pen_mm'][2],n['loads'],n['wheel']['edge'][1]
if __name__=='__main__':
    T=a[5:] or ['']
    with mp.Pool(int(a[1]),maxtasksperchild=1) as P: R=P.map(job,[(a[2],s,float(a[4]),st) for st in T for s in eval(a[3])],chunksize=1)
    print(B.M.tread_name(),'mast',B.MAST)
    for r in R:
        print('%s #%d in plane at most: front %.0f N, rear %.0f N | pitch %.1f, lean %.1f, edge %.0f N, body %.1f mm'%(r[4],r[0],r[2],r[3],*r[5:7],r[8],r[12]))
        for q in r[1]: print('   %-5s side %3.0f N with %3.0f N in plane (normal %3.0f, friction %3.0f) | arm q %.0f, %.0f deg under its zero | %.2f s, slip %.2f m/s, yaw rate %.0f (50 ms before %.0f) deg/s, v %.2f, pitch %.1f, lean %.1f | contacts %d, other tip %.0f N'%(('front','rear')[q[0]],*q[1:]))
    for st in T:
        Q=[r for r in R if r[4]==st]; s=sorted((r[1][0][1] for r in Q),reverse=True)
        print('== %-24s side N %s, over 90 in %d of %d | pitch most %.1f, lean %.1f | %.2f m/s | edge most %.0f N (15 Hz: %.0f), over %.0f N %d times in %.2f km | front in plane %.0f N, rear %.0f | body %.1f mm | fell %d'%(st or 'as it is',' '.join('%.0f'%x for x in s),sum(x>90 for x in s),len(Q),max(r[5] for r in Q),max(r[6] for r in Q),np.mean([r[7] for r in Q]),max(r[8] for r in Q),max(r[14] for r in Q),B.EDGE[0],sum(r[10] for r in Q),sum(r[11] for r in Q),max(r[2] for r in Q),max(r[3] for r in Q),max(r[12] for r in Q),sum(r[9] for r in Q)))
