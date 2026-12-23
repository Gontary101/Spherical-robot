"""a flush joint, or one of h mm, between two boxes against plain ground: load and height of the axle while the robot rolls over it (is the law of the tread continuous there?)"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp; WD=B.WD
def go(gap,h,v):
    T=WD.Terrain().box(-2,0,2,1.5,.05).box(2+gap,0,2,1.5,.05+h); xml,f=T.out(); r=B.M.Robot(B.M.build_xml(xml,mu=.7)); WD.place(r,f,-.9,0.,0.); ll=B.LL.LowLevel(); W=[];Z=[];K=[];X=[]
    for i in range(int((.5+1.5/v+.3)/B.DT)):
        s=r.state(); r.apply(ll.step(s,v if i*B.DT>.5 else 0,0,B.DT,lambda x,y: .05+h*(np.asarray(x)+0*np.asarray(y)>0))); r.step(); q=r.state(); w=B.wheels(r); W.append(np.array(w[1:3])+w[3:]); Z.append(q['pos'][2]); X.append(q['pos'][0]); K.append([max([r.tread.kind[i] for i in range(r.d.ncon) if r.gid[g] in r.d.contact.geom[i]],default=-1) for g in('wheelL','wheelR')])
    W,Z,X,K=map(np.array,(W,Z,X,K)); a=(X>-.6)&(X<-.3); b=np.abs(X)<.2
    print('gap %.0f mm, step %.0f mm, %.1f m/s: load on plain ground %.0f..%.0f, over the joint %.0f..%.0f N; axle height before %.2f, over the joint %.2f..%.2f mm; kinds seen %s'%(gap*1e3,h*1e3,v,W[a].min(),W[a].max(),W[b].min(),W[b].max(),1e3*Z[a].mean(),1e3*Z[b].min(),1e3*Z[b].max(),sorted({round(float(k),1) for k in K[b].ravel()})),flush=True)
for v in (.3,1.):
    for g,h in((0,0),(.005,0),(.010,0),(0,.002),(0,-.002)): go(g,h,v)
