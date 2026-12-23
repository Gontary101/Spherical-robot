"""
Crown pad on the ground: plane strain, large deflection, contact (CalculiX, neo-Hooke). Cells and blocks as in wheel.CELL, seat rigid.
    python3 mk3/cad/wheel_crown.py      # F(deflection) with a strut, then with a cell over the contact point, then on the nosing of a stair; about 4 min
wheel.CROWN_F holds the result that calc_wheel.py uses.
"""
import math
import os
import subprocess
import sys
import tempfile

import gmsh
import numpy as np


def cells(ri,ro,p,w,k,half,phase=0.0,N=None):
    """list of polygons (closed) of voids: between neighbouring '<' struts. angular pitch p/rm"""
    rm=(ri+ro)/2; dth=p/rm if N is None else 2*math.pi/N; n=int(half/dth)
    out=[]
    for i in range(-n,n):
        a0=(i+phase)*dth; a1=a0+dth
        def off(r): return k*(1-abs(r-rm)/((ro-ri)/2))
        rs=[ri,rm,ro]
        L=[(r,a0+(off(r)+w/2)/r) for r in rs]; R=[(r,a1+(off(r)-w/2)/r) for r in rs[::-1]]
        out.append(L+R)
    return out


def run(rs=275.,base=1.6,ri=None,ro=290.,rs2=292.,rt=297.,p=10.,w=1.8,k=4.,W=36.,frac=.68,E=15.,dmax=6.,half=22.,h=1.0,phase=0.,fr=0.0,fil=0.8,keep=False,ns=10,edge=None):
    ri=ri or rs+base
    gmsh.initialize(["-nt","1"],interruptible=False); gmsh.option.setNumber("General.Terminal",0)
    o=gmsh.model.occ; H=math.radians(half)
    def sect(r0,r1):
        c=o.addPoint(0,0,0); P=[o.addPoint(r*math.sin(a),-r*math.cos(a),0) for r,a in ((r0,-H),(r0,H),(r1,H),(r1,-H))]
        l=[o.addCircleArc(P[0],c,P[1]),o.addLine(P[1],P[2]),o.addCircleArc(P[2],c,P[3]),o.addLine(P[3],P[0])]
        return (2,o.addPlaneSurface([o.addCurveLoop(l)]))
    A=sect(rs,rs2); T=sect(rs2,rt)
    V=[]
    for poly in cells(ri,ro,p,w,k,H*0.985,phase):
        P=[o.addPoint(r*math.sin(a),-r*math.cos(a),0) for r,a in poly]
        l=[o.addLine(P[i],P[(i+1)%len(P)]) for i in range(len(P))]
        V.append((2,o.addPlaneSurface([o.addCurveLoop(l)])))
    A,_=o.cut([A],V); o.fragment(A,[T]); o.removeAllDuplicates(); o.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeMax",h); gmsh.option.setNumber("Mesh.MeshSizeMin",h/3)
    gmsh.model.mesh.generate(2); gmsh.model.mesh.setOrder(2)
    tags,xyz,_=gmsh.model.mesh.getNodes(); X=xyz.reshape(-1,3); pos=np.zeros(int(tags.max())+1,int); pos[tags.astype(int)]=np.arange(len(tags))
    Els=[]; 
    for (d,t) in gmsh.model.getEntities(2):
        et,_,en=gmsh.model.mesh.getElements(2,t)
        if 9 in list(et): Els.append(en[list(et).index(9)].reshape(-1,6).astype(int))
    area=0
    gmsh.finalize()
    T6=np.vstack(Els)
    Pn=X[pos[T6]]; cen=Pn[:,:3].mean(1); rc=np.hypot(cen[:,0],cen[:,1])
    d1=Pn[:,1]-Pn[:,0]; d2=Pn[:,2]-Pn[:,0]; ar=(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/2
    T6[ar<0]=T6[ar<0][:,[0,2,1,5,4,3]]
    core=(rc>ri)&(rc<ro); dens=np.abs(ar[core]).sum()/(H*(ro**2-ri**2))
    ids=np.unique(T6); XY=X[pos[ids]]; r=np.hypot(XY[:,0],XY[:,1])
    outer=set(ids[r>rt-1e-3]); inner=ids[r<rs+1e-3]
    nb=int(ids.max())+1
    tmp=tempfile.mkdtemp()
    Wg=rt*math.sin(H)*1.05; m=80; y0=-rt-0.002
    G=[(-Wg+2*Wg*i/(2*m),y0-j*2.0) for i in range(2*m+1) for j in range(3)]
    if edge:                                                                   # nosing of a stair: 90 deg, rounded with this radius, pointing at the axle
        La=edge*math.pi/4; m=60; G=[]
        for i in range(2*m+1):
            q=(La+14.0)*(i/m-1); a=math.copysign(min(abs(q),La)/edge,q); t=max(abs(q)-La,0)*math.sqrt(.5)
            G+=[((edge-j*.5)*math.sin(a)+math.copysign(t,q),y0-edge+(edge-j*.5)*math.cos(a)-t) for j in range(3)]
    gid=lambda i,j: nb+1+3*i+j
    with open(tmp+"/p.inp","w") as f:
        f.write("*NODE\n"+"".join(f"{i},{q[0]:.6f},{q[1]:.6f},0\n" for i,q in zip(ids,XY))+"".join(f"{nb+1+i},{q[0]:.6f},{q[1]:.6f},0\n" for i,q in enumerate(G)))
        sf=[]; e=1
        for nm,sel in (("C",rc<rs2),("B",rc>=rs2)):
            f.write(f"*ELEMENT,TYPE=CPE6,ELSET={nm}\n")
            for t in T6[sel]:
                f.write(f"{e},"+",".join(map(str,t))+"\n")
                for s,(a,b) in enumerate(((0,1),(1,2),(2,0)),1):
                    if t[a] in outer and t[b] in outer: sf.append((e,s))
                e+=1
        f.write("*ELEMENT,TYPE=CPE8R,ELSET=G\n"); g0=e
        for i in range(0,2*m,2):
            f.write(f"{e},"+",".join(map(str,(gid(i,2),gid(i+2,2),gid(i+2,0),gid(i,0),gid(i+1,2),gid(i+2,1),gid(i+1,0),gid(i,1))))+"\n"); e+=1
        for nm,EE in (("C",E),("B",E*frac)):
            G_=EE/2/1.45; K=EE/3/(1-.9)
            f.write(f"*MATERIAL,NAME={nm}\n*HYPERELASTIC,NEO HOOKE\n{G_/2:.5f},{2/K:.5f}\n*SOLID SECTION,ELSET={nm},MATERIAL={nm}\n{W}\n")
        f.write(f"*MATERIAL,NAME=G\n*ELASTIC\n2e5,.3\n*SOLID SECTION,ELSET=G,MATERIAL=G\n{W}\n")
        f.write("*SURFACE,NAME=SL\n"+"".join(f"{a},S{b}\n" for a,b in sf)+"*SURFACE,NAME=MA\n"+"".join(f"{x},S3\n" for x in range(g0,e)))
        f.write("*SURFACE INTERACTION,NAME=I\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n50.,0.02\n"+(f"*FRICTION\n{fr},20.\n" if fr else "")+"*CONTACT PAIR,INTERACTION=I,TYPE=SURFACE TO SURFACE\nSL,MA\n")
        f.write("*NSET,NSET=GN\n"+"".join(f"{nb+1+i},\n" for i in range(len(G)))+"*NSET,NSET=IN\n"+"".join(f"{i},\n" for i in inner))
        f.write("*BOUNDARY\nIN,1,2\nGN,1,2\n*STEP,NLGEOM,INC=300\n*STATIC\n0.05,1.,1e-5,%g\n*BOUNDARY\nGN,2,2,%g\n*NODE PRINT,NSET=GN,TOTALS=ONLY,FREQUENCY=1\nRF\n*NODE FILE,FREQUENCY=1\nU\n*EL FILE,FREQUENCY=1\nS,E\n*END STEP\n"%(1./ns,dmax))
    q=subprocess.run(["ccx","p"],cwd=tmp,capture_output=True,text=True,env={**os.environ,"OMP_NUM_THREADS":"1"})
    ts=[0.];F=[0.]; L=open(tmp+"/p.dat").read().split("\n")
    for i,l in enumerate(L):
        if "total force" in l:
            v=[x for x in L[i+1:i+4] if x.strip()][0].split(); ts.append(float(l.split("time")[1])); F.append(abs(float(v[1])))
    blk=None; mx=[]; U={}
    for l in open(tmp+"/p.frd"):
        if l.startswith(" -4"): blk=l.split()[1]
        elif l.startswith(" -3"): blk=None
        elif l.startswith(" -1") and blk=="TOSTRAIN" and int(l[3:13])<=nb: mx.append(max(abs(float(l[13+12*k:25+12*k])) for k in range(3)))
        elif l.startswith(" -1") and blk=="DISP": U[int(l[3:13])]=[float(l[13+12*k:25+12*k]) for k in range(2)]
    if len(ts)<3: print(q.stdout[-800:])
    subprocess.run(["rm","-r",tmp])
    if keep: np.savez("crown.npz",T=T6,ids=ids,XY=XY,U=np.array([U.get(i,(0,0)) for i in ids]))
    return np.array(ts)*dmax,np.array(F),dens,(np.percentile(mx,99.5) if mx else 0),len(ids)
if __name__ == "__main__":
    import wheel as W
    c = W.CELL
    base = dict(rs=W.SEAT, base=c["r0"] - W.SEAT, ro=c["r1"], rs2=c["r1"] + c["band"], rt=297.0, p=2 * math.pi * (c["r0"] + c["r1"]) / 2 / c["N"], w=c["w"], k=c["k"], W=34.6, E=W.E_TPU, half=14.0)
    for phase in (0.0, 0.5):
        d, F, _, e, n = run(**base, dmax=6.0, h=2.0, ns=8, phase=phase)
        print(f"flat ground, phase {phase}: largest strain {e:.3f}; " + ", ".join(f"{x:.2f} mm {y:.0f} N" for x, y in zip(d, F)))
    # the walls of the cells touch from 9 mm on (no contact between them here)
    d, F, _, e, n = run(**base, dmax=8.3, h=1.4, ns=8, phase=0.5, edge=4.0)
    print(f"nosing of a stair, R 4: largest strain {e:.3f}; " + ", ".join(f"{x:.2f} mm {y:.0f} N" for x, y in zip(d, F)))
    # folded solid at 10.0 mm: 12 mm of rubber (22 - base, two walls, band and block = 12.0) on the edge, line contact; shell behind it 0.0506 MPa/N (wheel_fe.Hemisphere, a = 12)
    for P in (468.0, 540.0, 900.0):
        q, E_ = P / 34.6, W.E_TPU * 0.825 / 0.75
        b = math.sqrt(4 * q * 4.0 / (math.pi * E_))
        print(f"folded pad on that nosing, {P:.0f} N: {10.0 + q / (math.pi * E_) * (2 * math.log(48.0 / b) - 1):.1f} mm, shell {0.0506 * P:.0f} MPa")
