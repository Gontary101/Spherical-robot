import numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
Z=np.load('/tmp/claude-0/s/525340786753/scratchpad/film/test/pad.npz'); ks=sorted({int(n.split('|')[0]) for n in Z.files if not n.startswith('env')})
def cut(v,t,y):
    p=v[t]; s=p[:,:,1]-y; m=(s.min(1)<0)&(s.max(1)>0); L=[]
    for q,d in zip(p[m],s[m]):
        e=[q[i]+(q[j]-q[i])*d[i]/(d[i]-d[j]) for i,j in((0,1),(1,2),(2,0)) if d[i]*d[j]<0]
        if len(e)==2: L.append([(e[0][0],e[0][2]),(e[1][0],e[1][2])])
    return L
from matplotlib.collections import LineCollection as LC
f,A=plt.subplots(1,len(ks),figsize=(6*len(ks),6))
for ax,k in zip(np.atleast_1d(A),ks):
    N=[n.split('|')[1] for n in Z.files if n.startswith(f'{k}|') and n.endswith('_L|c') and 'crown' in n]; y0=None
    for n in N:
        c=Z[f'{k}|{n}|c']; y0=c[1,3]+.0885*np.sign(np.median((Z[f'{k}|{n}|a']-c[:3,3])@c[:3,1]))
        ax.add_collection(LC(cut(Z[f'{k}|{n}|a'],Z[f'{k}|{n}|t'],y0),color='#ccc',lw=.8)); ax.add_collection(LC(cut(Z[f'{k}|{n}|b'],Z[f'{k}|{n}|t'],y0),color='k',lw=1))
    if y0 is None: continue
    for n in Z.files:
        if n.startswith('env') and n.endswith('v'):
            v=Z[n]; 
            if v[:,1].min()<y0<v[:,1].max(): ax.add_collection(LC(cut(v,Z[n[:-1]+'t'],y0),color='r',lw=1))
    p=np.concatenate([Z[f'{k}|{n}|b'][np.linalg.norm(Z[f'{k}|{n}|b']-Z[f'{k}|{n}|a'],axis=1)>5e-4] for n in N]); m=(p[:,0].min()+p[:,0].max())/2; z=p[:,2].min(); ax.set_xlim(m-.06,m+.06); ax.set_ylim(z-.03,z+.09); ax.set_aspect('equal'); ax.set_title(f'frame {k}, y {y0:.3f}')
plt.tight_layout(); plt.savefig('/tmp/claude-0/s/525340786753/scratchpad/film/test/pad.png',dpi=60)
