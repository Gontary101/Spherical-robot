import numpy as np
from scipy import ndimage as ndi
z=np.load("pts.npz")
def height(p,c=0.5):
    q=np.floor((p[:,:2]-p[:,:2].min(0))/c).astype(int); w=q[:,0].max()+1; k=q[:,1]*w+q[:,0]
    o=np.lexsort((p[:,2],k)); ks=k[o]; a=np.flatnonzero(np.r_[True,ks[1:]!=ks[:-1]]); n=np.diff(np.r_[a,len(ks)])
    g=np.full((q[:,1].max()+1)*w,np.nan); g[ks[a]]=p[o,2][a+(0.05*n).astype(int)]
    G=g.reshape(-1,w); F=np.where(np.isfinite(G),G,9.); F=ndi.percentile_filter(F,20,size=9); 
    return p[:,2]-np.minimum(np.where(np.isfinite(G),G,F),F+0.35)[q[:,1],q[:,0]]
def cam(p,eye,at,f,W,H):
    d=np.array(at,float)-eye; d/=np.linalg.norm(d); r=np.cross(d,[0,0,1]); r/=np.linalg.norm(r); u=np.cross(r,d)
    v=p-np.array(eye); s=v@d; return W/2+f*(v@r)/s, H/2-f*(v@u)/s, s
def ortho(p,c,s,W,H,a=0.0):
    ca,sa=np.cos(a),np.sin(a); x,y=p[:,0]-c[0],p[:,1]-c[1]; return W/2+s*(ca*x-sa*y), H/2-s*(sa*x+ca*y), 200-p[:,2]
def splat(x,y,s,col,W,H,bg,size=2):
    Z=np.full(W*H,np.inf,np.float32); I=np.tile(np.array(bg,np.float32),(W*H,1))
    o=np.argsort(-s); x,y,s,col=x[o],y[o],s[o],col[o]
    for dx in range(size):
        for dy in range(size):
            i,j=np.floor(x).astype(int)+dx,np.floor(y).astype(int)+dy; k=(i>=0)&(i<W)&(j>=0)&(j<H)&(s>0.3)
            q=j[k]*W+i[k]; n=np.full(W*H,np.inf,np.float32); n[q]=s[k]; c=np.zeros((W*H,3),np.float32); c[q]=col[k]
            m=n<Z-1e-3; Z[m]=n[m]; I[m]=c[m]
    return I.reshape(H,W,3),Z.reshape(H,W)
def edl(I,Z,k=1.4,r=(2,4),rel=True):
    f=np.isfinite(Z); L=np.where(f,np.log2(np.where(f,Z,1)) if rel else Z/8,30.); s=0
    for d in r:
        for dy,dx in ((0,d),(0,-d),(d,0),(-d,0),(d,d),(-d,-d),(d,-d),(-d,d)): s=s+np.maximum(0,L-np.roll(L,(dy,dx),(0,1)))
    q=np.exp(-k*12*s/(8*len(r))) if rel else np.exp(-k*s/(8*len(r)))
    return np.where(f[...,None],I*np.clip(q,.22,1)[...,None],I)
