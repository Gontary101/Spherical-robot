# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""Fast rollouts: MuJoCo stepped from compiled code. One Sim per stair geometry; masses, friction, start are changed in place."""
import sys,os,re,math,ctypes,glob
HERE=os.path.dirname(os.path.abspath(__file__)); MK=os.path.join(HERE,'mk3') if os.path.isdir(os.path.join(HERE,'mk3')) else os.path.dirname(os.path.dirname(HERE))
sys.path[:0]=[MK,MK+'/sim',MK+'/control']
import numpy as np, mujoco, numba
from numba import njit
import spec as S, model as M, worlds as WD
_lib=ctypes.CDLL(glob.glob(os.path.dirname(mujoco.__file__)+'/libmujoco.so*')[0])
_st=_lib.mj_step; _st.argtypes=[ctypes.c_size_t,ctypes.c_size_t]; _st.restype=None
mj_step=_st
def _f(n,*a): f=getattr(_lib,n); f.argtypes=[ctypes.c_size_t]*2+list(a); f.restype=None; return f
F1,F2,F3,F4,F5,F6,F7,F8,F9,FA,FC=[_f(n) for n in ('mj_fwdKinematics','mj_makeM','mj_factorM','mj_collision','mj_makeConstraint','mj_island','mj_projectConstraint','mj_transmission','mj_sensorPos','mj_implicit','mj_checkPos')]
FB=_f('mj_forwardSkip',ctypes.c_int,ctypes.c_int)
CF=_lib.mj_contactForce; CF.argtypes=[ctypes.c_size_t,ctypes.c_size_t,ctypes.c_int,ctypes.c_size_t]; CF.restype=None
@njit
def tread_step(ma,da,t,el,ex):
    """model.Tread.step() compiled: the same calls, the same law (M.tread_law). el, ex: load (N) and compression (m) of the left and right main wheel on an edge"""
    nc,geom,dist,pos,solref,solreff,solimp,excl,kind,wh,xpos,xmat,bod,ce,ax,A,gt,gs,gp,gm,gb,X,F,c,f6,FX,FF,LY,OV,fr,sl,cap=t
    F1(ma,da); F2(ma,da); F3(ma,da); F4(ma,da); n=nc[0]
    if n:
        for w in range(2):
            for j in range(3): ce[w,j]=xpos[bod[w],j]; ax[w,j]=xmat[bod[w],3*j+1]
        M_law(n,geom,dist,pos,solref,solreff,solimp,excl,kind,wh,ce,ax,A,gt,gs,gp,gm,gb,X,F,OV,c[1],c[2],c[3],c[4],c[5],FX,FF,LY,c[6],fr,sl)
        C_law(n,geom,dist,solref,solreff,excl,kind,cap,wh,A,c[7],c[8],c[9],c[3],c[4],c[5])
    F5(ma,da); F6(ma,da); F7(ma,da); F8(ma,da); F9(ma,da); FB(ma,da,1,0); FA(ma,da)
    el[:]=0; ex[:]=0
    for i in range(n):
        if 1<=kind[i]<1.5:
            CF(ma,da,i,f6.ctypes.data); w=0 if geom[i,0]==wh[0] or geom[i,1]==wh[0] else 1; el[w]+=f6[0]; ex[w]=max(ex[w],-dist[i])
M_law=M.tread_law; C_law=M.cap_law
def contacts(m,d):
    "views into MjData that stay valid: number of contacts and the fields of the first 200"
    want=np.array([d.ncon,d.ne,d.nf,d.nl,d.nefc],np.int32); a=np.ndarray((50000,),np.int32,(ctypes.c_char*200000).from_address(d._address)); k=[i for i in range(len(a)-5) if (a[i:i+5]==want).all()]
    if len(k)>1:                                                      # the same five numbers stand somewhere else too: which place follows another state?
        q=d.qpos.copy(); d.qpos[2]+=1.; mujoco.mj_forward(m,d); w2=np.array([d.ncon,d.ne,d.nf,d.nl,d.nefc],np.int32); k=[i for i in k if (a[i:i+5]==w2).all()]; d.qpos[:]=q; mujoco.mj_forward(m,d)
    assert d.ncon>2 and len(k)==1,('ncon not found',k,want); nc=a[k[0]:k[0]+1]; c=d.contact
    f=lambda x: np.ndarray((200,)+x.shape[1:],x.dtype,(ctypes.c_char*(x.strides[0]*200)).from_address(x.__array_interface__['data'][0]),0,x.strides)
    return [nc]+[f(x) for x in (c.geom,c.dist,c.pos,c.solref,c.solreffriction,c.solimp,c.exclude,c.frame)]
def tread_args(r):
    m,d,t=r.m,r.d,r.tread; mujoco.mj_forward(m,d); t.name=None; t.law(); C=contacts(m,d); E=float(os.environ.get('STIFF','1'))                   # STIFF=1.5: rubber stiffer for a few ms (assumed by the wheel agent)
    return tuple(C[:-1]+[np.zeros(200),t.g.astype(np.int64),d.xpos,d.xmat,t.b.astype(np.int64),np.zeros((2,3)),np.zeros((2,3)),np.zeros(2),m.geom_type,m.geom_size,d.geom_xpos,d.geom_xmat,m.geom_bodyid,M.EDGE_X,M.EDGE_F*E,np.array([M.EDGE_ZONE,M.EDGE_BAR,M.LAW['K'],M.LAW['B'],M.LAW['D0'],M.LAW['D1'],M.MESH_Y,M.CAP['K'],M.CAP['B'],M.CAP['D']]),np.zeros(6),t.flat[0],t.flat[1]*E,M.LOAD_Y,M.OVER,C[-1],np.sin(np.radians(M.SHOULDER['LEAN'])),t.cap.astype(np.int64)])
if os.environ.get('EDGE'):      # TREAD=low|best|high: the law of sim/model.py; other pads: EDGE=x2 (that edge law, force x2), EDGE=540/5.5 (straight line: 540 N at 5.5 mm). The flat law stays
    q=os.environ['EDGE']
    if q[0]=='x': M.EDGE_F=M.EDGE_F*float(q[1:])
    else: M.EDGE_X=np.arange(0.,.0205,.0005); M.EDGE_F=float(q.split('/')[0])/float(q.split('/')[1])*1e3*M.EDGE_X
if os.environ.get('FLAT'): M.FLAT_F=M.FLAT_F*float(os.environ['FLAT'])     # flat ground only
TL=np.array([S.torque_limit(r) for r in np.arange(0,260,.5)])        # torque limit against rpm
FG=('wheelL','wheelR','tipF','tipFi','tipR','tipRi'); BG=('armF','armR','belly','core','mast')
MAST=float(os.environ.get('MAST','1'))                                # 1: the LiDAR's mast is up (0.72 m above the ground), as the robot climbs: collision shape of the project (demo/film/takes.py), .51 kg 120 mm higher; 0: down
MASTG='<geom name="mast" type="capsule" fromto="0 0 0.24 0 0 0.375" size="0.033" group="3" friction="0.3" mass="0"/>'

if os.environ.get('SMALL'):                                          # optimiser only: fewer points on the tyre (0.1 mm off round) make the collisions 30 % cheaper
    M.wheel_mesh_vertices=lambda side,n=128,hard=False,f_=M.wheel_mesh_vertices: f_(side,n,True) if hard else " ".join('%.5f'%(c*1e-3) for r_,y in [(293,68),(295.5,71),(297,80),(297,92),(297,104)]+[(math.sqrt(S.R_SPHERE**2-y*y),y) for y in (125,128)] for k in range(n) for c in (r_*math.cos(2*math.pi*k/n),side*y,r_*math.sin(2*math.pi*k/n)))

class Sim:
    def __init__(s,rise,tread,n=6,landing=2.4,jitter=0.,seed=0,down=True,dt=.002):
        s.rise,s.tread,s.n=rise,tread,n
        xml,s.h=WD.stairs(rise,tread,n,landing=landing,jitter=jitter,seed=seed,down=down)
        s._build(xml,dt); s.end=1+(n-1)*tread+landing
    def _build(s,xml,dt):
        s.sub=int(os.environ.get('SUB','1')); dt=dt/s.sub                    # physics steps per control step; 4: finer check of the contacts
        # sensors for the net force and the deepest overlap of every part. Tip contact: the project's own (0.006 1); TIPC=0.004: stiffer one, for comparison only
        x=M.build_xml(xml,mu=.8,timestep=dt,visual=MASTG); SN=''.join('<contact name="f_%s" geom1="%s" num="1" reduce="netforce" data="force"/>'%(g,g) for g in FG)+''.join('<contact name="d_%s" geom1="%s" num="1" reduce="mindist" data="dist"/>'%(g,g) for g in FG+BG)
        for a in 'FR': x=re.sub(r'(<body name="arm%s"[^>]*>)'%a,r'\1<site name="root%s" size="0.004" group="5"/>'%a,x,count=1)       # what the arm carries at its root (pivot): force and moment there
        x=x.replace('</sensor>',''.join('<force name="rf%s" site="root%s"/><torque name="rm%s" site="root%s"/>'%(a,a,a,a) for a in 'FR')+'</sensor>')
        s.r=r=M.Robot(x.replace('<sensor>','<sensor>'+SN).replace('solref="0.006 1"','solref="%s 1"'%os.environ.get('TIPC','0.006'))); s.m,s.d=r.m,r.d
        m=s.m
        if MAST==0.: m.geom_contype[m.geom('mast').id]=m.geom_conaffinity[m.geom('mast').id]=0
        s.base=(m.body_mass.copy(),m.body_inertia.copy(),m.body_ipos.copy())
        s.mb=m.body_mass[r.bid['base']]
        # height of the whole robot's centre of mass, arms stowed
        d=s.d; mujoco.mj_resetData(m,d); mujoco.mj_forward(m,d); s.zc0=d.xpos[1][2]-d.subtree_com[1][2]; s.mass0=float(m.body_mass[1:].sum())
        q,v=r.jq,r.jv
        s.ix=np.array([q['wheelL'],q['wheelR'],q['armF'],q['armR'],v['wheelL'],v['wheelR'],v['armF'],v['armR'],v['tipF']]+[int(m.sensor(k).adr[0]) for k in ('rfF','rmF','rfR','rmR')],np.int64)
    def set(s,mass=34.65,zc=.024,xc=0.,mu=.8,x=.6,y=0.,yaw=0.):
        m,d,r=s.m,s.d,s.r; k=mass/s.mass0
        m.body_mass[:]=s.base[0]*k; m.body_inertia[:]=s.base[1]*k; m.body_ipos[:]=s.base[2]
        b=r.bid['base']; f=s.mass0/s.mb; m.body_ipos[b,2]+=(s.zc0-zc)*f; m.body_ipos[b,0]+=xc*f
        mujoco.mj_setConst(m,d)
        for n in ('wheelL','wheelR'):
            A=m.body_invweight0[r.bid[n],0]; m.geom_solref[r.gid[n]]=-M.TYRE['K']*A,-M.TYRE['B']*A
            m.geom_friction[r.gid[n],0]=mu
        for n in ('tipF','tipR','tipFi','tipRi'): m.geom_friction[r.gid[n],0]=min(mu,.85)
        r.mass=mass; r.energy=0.; mujoco.mj_resetData(m,d); d.qacc_warmstart[:]=0
        WD.place(r,s.h,x,y,yaw); s.d.qpos[2]-=.0055                         # it stands: pressed in by its weight, not dropped
        return s
    def sample(s,rng,x=.62):
        """The randomisation the task asks for."""
        u=rng.uniform
        return s.set(34.8*u(.95,1.05),u(.016,.032),u(-.008,.008),u(.6,.9),x+u(-.1,.1),u(-.1,.1),math.radians(u(-5,5)))
