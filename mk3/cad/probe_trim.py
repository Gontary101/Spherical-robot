"""Left plate against a loaded wheel. Use a separate mesh cache per profile. No release verdict."""
import argparse
import math
from unittest.mock import patch

import numpy as np

import body as B
import calc_room as C
from plate_trim import Trim
from plate_gap import corrected,NEEDED
import trim_bounds as T


class Capture(C.Frame):
    def response(self, loads, nl):
        # Keep exactly the responses from this solve. Same reference as Frame.flex.
        u,c = super().response(loads,nl)
        self.responses = u[:,:,:nl]
        return u,c

    def loaded(self,q):
        disp = self.responses@q
        ends = np.unique(self.el["cross"])
        n = ends[self.X[ends,1]>45]
        r = self.X[n]-C.O
        A = np.zeros((3*len(n),6))
        for i,w in enumerate(np.eye(3)):
            A[i::3,i] = 1.
            A[:,3+i] = np.cross(w,r).ravel()
        ref = np.linalg.lstsq(A,disp[n].ravel(),rcond=None)[0]
        moved = self.X+disp-ref[:3]-np.cross(ref[3:],self.X-C.O)
        # Compare reference fit with the stock interface diagnostic.
        x,u = self.edge_nodes
        n = np.unique(self.T)
        p = self.X[n]
        r = np.hypot(p[:,0],p[:,2])
        ids = n[(r>=242.)&(p[:,0]>0.)&(p[:,2]<-150.)&(p[:,1]>62.)&(p[:,1]<65.01)]
        assert len(ids) and np.array_equal(self.X[ids],x)
        assert np.allclose(moved[ids],x+u@q,rtol=0.,atol=1e-6)
        return moved


def check(x,tet,f,tri,corner):
    top = max(T.controls(x[tet[i:i+8192]])[:,:,1].max() for i in range(0,len(tet),8192))
    print("PA11 and core sections, plate top y",len(tri),top,flush=True)
    for n in [3600,14400]:
        low,selected = T.shell_floor(f,tri,top,n=n)
        b = T.separation(x,tet,low)
        raw,k,v,h,inside = T.witnesses(x,tet,b,f,selected,corner)
        lo = float(b.min())
        print("angle step",360/n,"shell triangles kept",len(selected),"plate tets",len(tet),flush=True)
        print("  lower radial screen",lo,"corrected",corrected(lo) if lo>=0. else "unresolved",flush=True)
        print("  upper node / PA11 corner",raw,"corrected",corrected(raw),"node",k,"plate ry",v,"shell ry",h,flush=True)
        print("  strict interior witness at plate node",inside,flush=True)
        if lo>raw+1e-6:
            raise RuntimeError("bounds out of order")
    if inside is not None or raw<NEEDED:
        print("Below target or overlapping in this model.",flush=True)
        return 2
    if lo<NEEDED:
        print("Bounds inconclusive. A negative lower screen does not prove overlap.",flush=True)
        return 3
    print("Separates in this one radial screen only. Full acceptance still needed.",flush=True)
    return 0


def cases(matrix):
    """Two combinations of mass, height and shell. Offsets and pitches in mm and degrees."""
    if not matrix:
        return [(45, 155, False)]
    pitch = (75, 60, 90, 105, 45, 120, 135, 30, 150, 15, 165, 0, 180)
    return [(t, y, soft) for soft in (False, True) for y in (155, 142) for t in pitch]


def profile(variant):
    if variant == "stock":
        return dict(blank_radius=246.)
    if variant == "relief":
        return dict(trim=Trim(246.))
    if variant == "broad":
        return dict(trim=Trim(246., start=18., end=26.))
    if variant == "uniform":
        return dict(blank_radius=244.5)
    raise ValueError(variant)


def main(variant, matrix=False):
    draw, options = B.side_plate, profile(variant)
    print("diagnostic", variant, "left plate", flush=True)
    radius = options.get("blank_radius", 246.)
    with patch.object(B, "side_plate", lambda: draw(**options)), \
            patch.object(C.calc_ring, "R_PLATE", radius), patch.object(B, "R_PLATE", radius):
        pl = Capture().flex(C.STN, capture_edge=True)
    print("frame nodes", len(pl.X), "stations", len(pl.st), flush=True)
    wheels = C.wheels(nominal_only=not matrix)
    for H in wheels:
        H.G = C.rim(H, pl)
    codes = []
    for pitch, y, soft in cases(matrix):
        H = wheels[int(soft)]
        mass, height = (C.C.M_FULL, C.C.DROP_FULL) if soft else (C.I.M_ROBOT, C.C.DROP)
        o = H.load(y, tuple(1500*t for t in C.C.normal(y)), 0.)
        r = C.stop(H, pl, y, mass, height, math.radians(pitch), dict(o, U=H.m.U.copy(), pk=H.m.pk.copy()))
        r["c"].bend(r["ways"])
        print("plate", pitch, y, "soft", int(soft), flush=True)
        print("force N", r["P"], "rim sum", r["N"].sum(), flush=True)
        codes.append(check_wheel(H, r, pl.loaded(r["q"]), pl.T))
        print("gap code", codes[-1], flush=True)
    del pl.responses
    return 2 if 2 in codes else max(codes)


def check_wheel(H,r,x,tet):
    shell = H.m
    tri = shell.T[np.isin(shell.reg,[0,6])]
    X = shell.X
    index = np.arange(len(X))
    kind = np.zeros(len(X),int)
    l = C.Landed(r)
    moved = np.array([X+l.moved(a,index,kind,X) for a in 2*math.pi*np.arange(128)/128])
    f = T.harmonics(moved)
    dist,corner = H.tree.query([C.W.RI,C.W.Y_S0])
    assert dist<1e-6
    return check(x,tet,f,tri,corner)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("variant",choices=["stock", "relief", "broad", "uniform"])
    p.add_argument("--matrix", action="store_true", help="52 left-side cases instead of the nominal 45 degree drop")
    raise SystemExit(main(**vars(p.parse_args())))
