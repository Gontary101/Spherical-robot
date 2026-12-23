# the map of drive 271 as version 3 made it: pts.npz (own, i) and h.npy (height above the ground) for d.py
import numpy as np
z=np.load("keep/out/t271_k.npz"); a=np.load("keep/out/t271_L.npz"); n=np.r_[0,np.cumsum(z["kf_n"])]; X=z["kf_x"]; T=a["T"]
print("keyframes",len(n)-1,len(T),"points",len(X),"way %.0f m"%a["way"][-1],"s %.0f"%(z["t"][-1]-z["t"][0]), {k:a[k].shape for k in a.files})
i=np.repeat(np.arange(len(n)-1),z["kf_n"]); own=np.einsum("nij,nj->ni",T[i][:,:3,:3].astype(np.float32),X)+T[i][:,:3,3].astype(np.float32)
np.savez("pts.npz",own=own,i=i,r=np.linalg.norm(X[:,:2],axis=1).astype(np.float32))
from ren import height
np.save("h.npy",height(own))
