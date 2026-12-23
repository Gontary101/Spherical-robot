"""Edges missed or invented per 100 m by one or two maps, and the speed they allow against the truth (recordings of pavetown.py). Older than ride.seen."""
import numpy as np,sys
def tyres(H): return np.stack([H[:,:2].mean(1),H[:,2:4].mean(1)],1)                 # (n,2,X)
def q8(t,m=4):
    c=np.cumsum(t,2); q=np.zeros_like(t); q[:,:,m:-m]=(c[:,:,2*m:]-2*c[:,:,m:-m]+c[:,:,:-2*m])/m; q[:,:,:m]=0; q[:,:,-m:]=0; return q
def slope(q,n=31): p=np.pad(q,((0,0),(0,0),(n//2,n//2)),mode='edge'); return q-np.median(np.lib.stride_tricks.sliding_window_view(p,n,2),3)
def load(f):
    z=np.load(f); R,H,T=z['rows'],z['H'][:,:4],z['T'][:,:4]; k=(np.abs(R[:,6])>.05)&(R[:,7]>0); return R[k],H[k],T[k],z['XS']
def peaks(a,XS,thr,lo=-.3,hi=1.45):
    """list of (x, height) of the edges in one profile (2,X)"""
    out=[]; m=np.abs(a).max(0); j=np.flatnonzero((m>thr)&(XS>lo)&(XS<hi))
    if len(j)==0: return out
    for g in np.split(j,np.flatnonzero(np.diff(j)>3)+1): i=g[np.argmax(m[g])]; out.append((XS[i],m[i]))
    return out
if __name__=='__main__':
    for f in sys.argv[1:]:
        R,H,T,XS=load(f); q,t=slope(q8(tyres(H))),slope(q8(tyres(T))); way=np.abs(np.hypot(np.diff(R[:,1],append=R[-1,1]),np.diff(R[:,2],append=R[-1,2]))); W=way[way<1].sum()
        near=(XS>.1)&(XS<.7); a,b=np.abs(q).max(1),np.abs(t).max(1)
        # judged where it matters: 0.1 to 0.7 m ahead, each place of the way once (weighted with the way)
        print('%-22s %4.0f m'%(f,W),end=' ')
        for e in (10,15,20): 
            tr=[[p for p in peaks(t[i],XS,e/1e3,.1,.7)] for i in range(len(t))]
            hit=np.array([sum(any(abs(XS[x]-p[0])<.09 and a[i,x]>max(.6*p[1],.010) for x in np.flatnonzero(near|((XS>0)&(XS<.8)))) for p in P) for i,P in enumerate(tr)]); n=np.array([len(P) for P in tr])
            print('| true >= %d mm: seen %.0f %% of %d'%(e,100*hit.sum()/max(n.sum(),1),n.sum()),end=' ')
        for g in (10,12,14,15,16,18):
            inv=0; last=None
            for i in range(len(q)):
                c,s=np.cos(R[i,3]),np.sin(R[i,3])
                for x,h in peaks(q[i],XS,g/1e3,.1,.5):
                    if b[i][np.abs(XS-x)<.12].max()<.5*h:
                        p=(R[i,1]+c*x,R[i,2]+s*x)
                        if last is None or np.hypot(p[0]-last[0],p[1]-last[1])>.3: inv+=1; last=p
            print('| invented > %d: %.0f/100 m'%(g,100*inv/W),end=' ')
        print()
