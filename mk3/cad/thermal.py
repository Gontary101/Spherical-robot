"""Steady heat balance for the stationary computer and its machined plate."""
import math
import numpy as np
import shapely
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve
import body as B
import iface as I

K = 130.              # W/(m K) purchase minimum for the 7075-T651 blank
H = 8.                # black anodised metal to room air, with radiation
HI = 13.              # fan mixed inner faces, with radiation
UA_BOWL = .53 / (1 / 6 + 1 / 8)
UA_CORE = .15 / (1 / 6 + 1 / 8) + 2.0
DENSITY, CP = 1.05, 1005.        # kg/m3 at 60 C, sea level and J/(kg K)

def geometry(plate):
    # Final drilled assembly. Taking the envelope at y=64.95 mm excludes
    # the vertical part of the arch, which isn't a second 5 mm sheet.
    from base import box
    face = I.PL_OUT - .05
    pl = plate.intersect(box(-300, 300, 50, face, -300, 300))
    v, f = pl.tessellate(.3)
    t = np.array([a.toTuple() for a in v])[np.asarray(f)]
    t = t[(abs(t[:,:,1]-face)<.01).all(1)][:,:,(0,2)]
    return shapely.unary_union([shapely.Polygon(q) for q in t]).buffer(.01)

def cover():
    sho = B.tile2(*B.SHO_R, *B.SHO)
    pk = shapely.Polygon(B.arc(232, -139, -41) + B.arc(160, -41, -139))
    top = B.tile2(B.R0_, B.RC1, *B.TOP, c=6.)
    bot = B.tile2(B.R0_, B.R_BOT, *B.BOT)
    return top, shapely.unary_union([pk,sho,top,bot,shapely.Point(0,0).buffer(60)])

def solve(g, src, *, ambient=40., step=2., shift=(0.,0.), fan=None, k=K, h=H, hi=HI, floor=True, sealed=False):
    """Source tuples contain the footprint, W into the sheet, W to air.
    Air from the first source enters the housing if fan is set in L/s.
    It flows core -> housing -> bowl. All air nodes are solved together.
    """
    top, covered = cover()
    if min(step,k,h,hi)<=0. or not np.isfinite([step,k,h,hi,ambient,*shift]).all():
        raise ValueError("invalid physical data")
    grid = np.arange(-math.ceil(249./step),math.ceil(249./step)+1)*step
    X,Z = np.meshgrid(grid+shift[0],grid+shift[1],indexing="ij")
    on = shapely.contains_xy(g,X,Z)
    i = np.full(X.shape,-1); i[on] = np.arange(on.sum())
    n = on.sum()
    # Pocket paths are straight here, conservative where the actual
    # cutters have rounded inside corners. Include rim seat and journal.
    thin = np.logical_or.reduce([shapely.contains_xy(shapely.Polygon(p),X,Z) for p in B.POCKETS])
    radius = np.hypot(X-B.S.PIVOT_X,Z)
    thin |= (radius>21.) & (radius<30.)
    seat = (np.hypot(X,Z)>B.R_FLANGE[0]-.2)&(np.hypot(X+B.S.PIVOT_X,Z)>60.)
    t = I.PL_OUT-I.PL_IN-np.maximum(B.D_POCKET*thin,(B.T_WEB+.1)*seat)
    x, z = X[on], Z[on]
    bowl, core, box = n, n+1, n+2
    count = n + (3 if fan is not None else 2)
    a = (step/1000)**2
    r,c,v = [],[],[]
    b = np.zeros(count)
    def add(u,w,G):
        u,w,G = np.broadcast_arrays(u,w,G)
        r.append(u.ravel());c.append(w.ravel());v.append(G.ravel())
    def tie(u,w,G):
        u,w,G = np.broadcast_arrays(u,w,G)
        add(u,u,G);add(w,w,G);add(u,w,-G);add(w,u,-G)
    for axis in (0,1):
        p,q = (slice(None,-1),slice(None)),(slice(1,None),slice(None))
        if axis:p,q=p[::-1],q[::-1]
        m = on[p] & on[q]
        h1,h2 = t[p][m],t[q][m]
        tie(i[p][m],i[q][m],k*.001*2*h1*h2/(h1+h2))
    # No extra area for screw holes, edges, turned flanges or spokes.
    tie(i[on],core,h*a)
    tie(i[on][~shapely.contains_xy(covered,x,z)],bowl,h*a)
    for node,G in ((bowl,UA_BOWL),(core,UA_CORE)):
        add(node,node,G);b[node]=ambient*G
    def area(rect):
        x0,x1,z0,z1=rect
        def inside(x,lo,hi):return np.maximum(0.,np.minimum(x+step/2,hi)-np.maximum(x-step/2,lo))
        return inside(x,x0,x1)*inside(z,z0,z1)
    cuts=[]
    for j,(rect,power,air)in enumerate(src):
        area1=area(rect)
        if not area1.sum():raise ValueError('heat source misses plate')
        b[:n]+=power*area1/area1.sum()
        b[box if fan is not None and j==0 else bowl]+=air
        cuts.append(area1>0.)
    if fan is not None:
        if not math.isfinite(fan) or fan<0 or (sealed and fan>0):raise ValueError('invalid through-flow')
        cover_area = (top.area-(0. if sealed else 40.**2))*1e-6
        wall_area = top.length*(B.Y_LID-B.YO)*1e-6-0.001
        bare_area = (top.difference(g).area-(0. if sealed else math.pi*B.AIR_IN**2))*1e-6
        def U(thick):return 1/(1/hi+thick/.20+1/h)
        tie(box,bowl, (U(.0015)*cover_area+U(.0013)*wall_area))
        tie(box,core,U(.0013)*bare_area)
        if floor:
            hot=shapely.contains_xy(top,x,z) & ~cuts[0]
            tie(i[on][hot],box,(1/(1/hi+.0013/.2))*a)
        # Treat all exhaust as recirculated. Transfer enthalpy in the
        # actual flow direction. Credit no fresh air from this circuit.
        G=fan*1.e-3*DENSITY*CP
        for node,up in ((bowl,box),(core,bowl),(box,core)):
            add(node,node,G)
            add(node,up,-G)
    A=sp.coo_matrix((np.concatenate(v),(np.concatenate(r),np.concatenate(c))),shape=(count,count)).tocsc()
    y=spsolve(A,b)
    loss=UA_BOWL*(y[bowl]-ambient)+UA_CORE*(y[core]-ambient)
    residual=sum(p+q for _,p,q in src)-loss
    if not abs(residual)<1e-6:raise ArithmeticError(residual)
    return [float(y[:n][valid].max()) for valid in cuts],tuple(float(q)for q in y[n:]),float(residual)

# 5 W carrier and NVMe including allowance for the fan, 2.5 W router,
# 1 W interfaces. Add 1 W for conversion loss and consumption dispersion.
AUXILIARY = 9.5
FLOW = 1.0               # L/s installed. Must be measured with the wheel on.
T_J401 = 60.0
T_ORIN = 99.0
PAD_AREA = .04**2
FILM_K_W = .010
PAD_M2K_W = .80e-4       # D5470 effective impedance, includes BOTH contacts
MODULE_K_W = .131


def path_resistance():
    # Bound conduction through the block using only the 40 x 40 footprint.
    return MODULE_K_W + FILM_K_W + (B.BLOCK_T*.001/160. + PAD_M2K_W)/PAD_AREA


def computer(g, power, *, fan=FLOW, half=None, **options):
    if half is None:
        half = B.NX_HALF
    z = B.Z_J
    src = [((-half, half, z+4., z+44.), power, AUXILIARY),
           ((-40., 26., -112., -75.), .5, 1.5)]
    (tn,_),(tb,tr,ti),res = solve(g,src,fan=fan,**options)
    return dict(plate=tn, bowl=tb, body=tr, housing=ti,
                junction=tn+power*path_resistance(), imbalance=res)


def bounds(g, power, **options):
    """Enclose uncertainty in hot floor coupling and spread across block.

    A smaller footprint heats the sheet more, full spread gives another
    air/board result. Neither an unverified extra heatsink on the carrier
    nor a guessed contact coefficient is required for a pass.
    """
    corners = [computer(g,power,floor=floor,half=half,**options)
               for floor in (True,False) for half in (20.,B.NX_HALF)]
    return {k:max(c[k] for c in corners) for k in corners[0]}
