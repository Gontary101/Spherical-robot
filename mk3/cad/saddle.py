"""Section the actual saddle by planes in local coordinates for tessellation.
Extra cut faces are kept, conservative for sampled unsigned clearances.
"""
import numpy as np
import body as B
import light_flex as F
import cadquery as cq
from clearance_copy import volume
from tri import tri

def saddle_copy(shape, count):
    local=B.rot_y(B.c2(shape),F.OUTLETS['R'])
    parts=[]
    x=np.r_[228.,np.linspace(238.05,251.95,count+1),253.]
    z=np.linspace(-1.01,1.01,count+1)
    for i,j in zip(x,x[1:]):
        for a,b in zip(z,z[1:]):
            p=local.intersect(F.box(i,j,55.,62.,a,b))
            for s in p.Solids():
                if not s.isValid(): raise ValueError('bad section')
                parts.append(F.place('R',s))
    out=cq.Compound.makeCompound(parts)
    delta=volume(out)-volume(shape)
    print('saddle partition',len(parts),'volume',volume(shape),'delta',delta,flush=True)
    if abs(delta)>1.e-3:raise ValueError(delta)
    return out
if __name__=='__main__':
    q=F.place('R',F.local('R')[0]['flex_saddle'])
    for n in (3,6,9):
        try:
            s=saddle_copy(q,n)
            for tol in (.1,.05):
                v,f=tri(s,tol)
                print('pass',tol,len(f),flush=True)
            break
        except Exception as e:
            print(e,flush=True)
