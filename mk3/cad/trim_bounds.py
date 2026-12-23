"""Conservative separation screen for a deformed T10 plate and a Fourier T6 shell.

Lengths in mm. The sign of a negative radial bound does not establish overlap.
"""
import math
import numpy as np


def controls(x):
    """Quadratic Bernstein controls. Last two axes are nodes and coordinates."""
    count = x.shape[-2]
    edges = {6: [(0,1),(1,2),(2,0)],
             10: [(0,1),(1,2),(2,0),(0,3),(2,3),(1,3)]}[count]
    # T10 ordering from calc_drop.strain and T6 from wheel_fe._dn.
    y = x.copy()
    for k,(i,j) in enumerate(edges,count-len(edges)):
        y[...,k,:] = 2*x[...,k,:]-.5*(x[...,i,:]+x[...,j,:])
    return y


def harmonics(moved):
    """128 angles beginning at zero measured positive from x towards z."""
    f = np.fft.rfft(moved,axis=0)/128.
    if len(moved)!=128 or not np.isfinite(f).all() or abs(f[41:]).max()>1e-8:
        raise ValueError("invalid or unresolved wheel harmonics")
    f = f[:41]
    f[1:] *= 2.
    return f


def shell_floor(f,tri,plate_top,n=3600,skip=3.):
    """For each angular interval, bound r of shell elements near enough axially.

    Other elements have at least skip mm of axial separation. Use the same
    value in separation(). Each angular series includes the axial play.
    """
    fc = controls(f[:,tri,:])
    low_y = fc[0,:,:,1].real - abs(fc[1:,:,:,1]).sum(0)
    keep = low_y.min(1)<=plate_top+skip+1e-7
    if not keep.any():
        raise ValueError("all elements excluded by axial screen")
    radial = fc[...,0][:,keep,:].reshape(len(f),-1)
    k = np.arange(len(f))
    err = ((k*k) @ abs(radial)) * ((2*math.pi/n)**2/8) + 1e-7
    # Error of secant interpolation <= sup|r''| h^2/8.
    r = np.empty(n)
    for i in range(0,n,128):
        angles = np.arange(i,min(n,i+128))*(2*math.pi/n)
        q = (np.exp(1j*np.outer(angles,k)) @ radial).real
        r[i:i+len(q)] = (q-err).min(axis=1)
    return np.minimum(r,np.roll(r,-1)),tri[keep]


def separation(x,tet,floor,spread=.6,skip=3.):
    """Lower bound by element. Unknown axial proximity counts as zero axial gap."""
    if not 0.<spread<90. or skip<=0 or not np.isfinite(floor).all() or floor.min()<=0:
        raise ValueError("invalid gap parameters")
    delta = math.radians(spread)
    far = min(float(floor.min())*math.sin(delta),skip)
    bounds = np.full(len(tet),far)
    m = len(floor)
    for i in range(0,len(tet),8192):
        pts = controls(x[tet[i:i+8192]])[:,:,[0,2]]
        radius = np.linalg.norm(pts,axis=2).max(1)
        for j in np.flatnonzero(radius+far>=floor.min()):
            p = pts[j]
            a = math.atan2(*p.mean(0)[::-1])
            u = (np.arctan2(p[:,1],p[:,0])-a+math.pi)%(2*math.pi)-math.pi
            # A cone of width < pi containing every control contains its convex hull.
            if u.max()-u.min() >= math.pi or (p==0.).all(1).any():
                small = floor.min()
            else:
                lo = math.floor((a+u.min()-delta-1e-10)*m/(2*math.pi))
                hi = math.floor((a+u.max()+delta+1e-10)*m/(2*math.pi))
                small = floor[np.arange(lo,hi+1)%m].min()
            bounds[i+j] = min(far,small-radius[j]-1e-7)
    if not np.isfinite(x).all() or not np.isfinite(bounds).all() or not len(tet):
        raise ValueError("invalid plate or separation")
    return bounds


def interior(z,q):
    """Find a strict T6 interior witness. Failure to find one proves nothing."""
    p = controls(q)
    if np.any((z<p.min(0))|(z>p.max(0))):
        return False
    s,t = 1/3,1/3
    for _ in range(15):
        u = 1-s-t
        shape = np.array([u*(2*u-1),s*(2*s-1),t*(2*t-1),4*s*u,4*s*t,4*t*u])
        residual = shape@q-z
        d = np.array([[1-4*u,4*s-1,0,4*(u-s),4*t,-4*t],
                      [1-4*u,0,4*t-1,-4*s,4*s,4*(u-t)]])
        jac = (d@q).T
        if np.linalg.det(jac)<=1e-10:
            return False
        if np.linalg.norm(residual)<1e-8:
            return min(u,s,t)>1e-6
        s,t = np.array([s,t])-np.linalg.solve(jac,residual)
    return False


def witnesses(x,tet,bounds,f,tri,corner):
    """Upper bound by actual node/corner pairs, plus strict interior checks."""
    which = np.unique(tet[bounds<=max(1.,bounds.min()+.6)])
    m = x[which]
    v = np.stack([np.hypot(m[:,0],m[:,2]),m[:,1]],axis=1)
    w = np.exp(1j*np.outer(np.arctan2(m[:,2],m[:,0]),np.arange(len(f))))
    radial = (w@f[:,corner,:]).real
    d = np.linalg.norm(v-radial,axis=1)
    j = d.argmin()
    inside = None
    ids,inv = np.unique(tri,return_inverse=True)
    for k in np.unique(tet[bounds<=0.]):
        a = np.searchsorted(which,k)
        q = (w[a]@f[:,ids].reshape(len(f),-1)).real.reshape(-1,2)[inv.reshape(-1,6)]
        s = controls(q)
        test = np.flatnonzero(((s.min(1)<=v[a])&(s.max(1)>=v[a])).all(1))
        if any(interior(v[a],q[i]) for i in test):
            inside = int(k)
            break
    return float(d[j]),int(which[j]),v[j],radial[j],inside
