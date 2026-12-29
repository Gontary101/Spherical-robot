import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import numpy as np, loops as L
from PIL import Image
z=np.load("keep/out/t111n111_k.npz",allow_pickle=True); a=np.load("keep/out/t111n111_Lown.npz"); n=np.r_[0,np.cumsum(z["kf_n"])]; way=a["way"]; X=z["kf_x"]
def piece(c):
    k=np.flatnonzero(np.abs(way-way[c])<=5); k=k[np.abs(k-c)<60]; return L.Piece([a["odo"][i] for i in k],[X[n[i]:n[i+1]] for i in k],int(np.argmin(np.abs(k-c))),way[c])
row=[r for r in range(len(a["loops"])) if a["loops"][r,0]==129 and a["loops"][r,1]==687][0]
D=a["loops_D"][row]; print(a["loops"][row].round(2), "way", way[129], way[687])
p,q=piece(129),piece(687)
M=p.B@D@L.inv(q.B)                    # frame of q in the frame of p
print({k:getattr(v,"shape",type(v)) for k,v in vars(p).items()})
np.savez("pieces.npz",M=M,**{f"p_{k}":v for k,v in vars(p).items() if hasattr(v,"shape")},**{f"q_{k}":v for k,v in vars(q).items() if hasattr(v,"shape")})
