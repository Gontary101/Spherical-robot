import numpy as np
from PIL import Image
from ren import *
h=np.load("h.npy"); i=z["i"]; m=(h>.25)&(z["r"]<14); W=H=1300; s=22
for n in ("odo3","fix3"):
    p=z[n]; out=np.zeros((H,W,3),np.float32)+np.array((13,17,22),np.float32)
    for sel,c in ((i<330,(57,150,230)),(i>590,(240,130,50))):
        k=m&sel; x,y,_=ortho(p[k],(-4,28),s,W,H); a=x.astype(int); b=y.astype(int); q=(a>=0)&(a<W)&(b>=0)&(b<H)
        d=np.bincount(b[q]*W+a[q],minlength=W*H).reshape(H,W); d=np.minimum(d/6,1)[...,None]; out+=d*np.array(c,np.float32)*.85
    Image.fromarray(out.clip(0,255).astype(np.uint8)).save(n+".png")
