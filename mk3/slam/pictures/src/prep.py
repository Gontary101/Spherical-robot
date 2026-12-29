import sys, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

z=np.load("keep/out/t111n111_k.npz",allow_pickle=True); a=np.load("keep/out/t111n111_Lown.npz"); w=np.load("keep/out/t111n111_Lw3b.npz")
n=np.r_[0,np.cumsum(z["kf_n"])]; X=z["kf_x"]
print(len(n)-1,len(a["T"]),len(w["T"]),X.shape)
i=np.repeat(np.arange(len(n)-1),z["kf_n"])
r=np.linalg.norm(X[:,:2],axis=1)
def lay(T): return np.einsum("nij,nj->ni",T[i][:,:3,:3].astype(np.float32),X)+T[i][:,:3,3].astype(np.float32)
np.savez("pts.npz",own=lay(a["T"]),odo3=lay(w["odo"]),fix3=lay(w["T"]),i=i,r=r.astype(np.float32))
for q in (a,w): print(q["loops"][:,:4].round(2)[:20])
