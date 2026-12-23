"""How well does the map know the height of an edge? Every look of the real stack in the worlds of drop.py, or at one long straight edge, against the same measure
taken from the true ground; numbers behind planner.Terrain.LOOK and PATCH.
    edgelook.py <seed> <runs> <150|1000> kin [first]         writes edgelook_<seed>_<run>_<height>.npy into the current folder
    EDGE=25,40,-30 edgelook.py ...                           one long edge in flat ground, heights in mm (minus: down)
    edgelook.py table <pattern>                              error by distance"""
import sys, os
OUT = 'edgelook'
if sys.argv[1] == 'table':
    import glob, numpy as np
    F = sorted(glob.glob(sys.argv[2])); A = np.concatenate([np.load(f) for f in F]); r, es, te = A[:, 1], A[:, 2], A[:, 4]
    print(len(A), 'looks; error of the height (mean, sd in mm) by distance and true height')
    for a, b in ((0, .5), (.5, .8), (.8, 1.2), (1.2, 1.6), (1.6, 2.2), (2.2, 3), (3, 3.5)):
        o = '%.1f-%.1f m ' % (a, b)
        for c, d in ((.008, .014), (.014, .020), (.020, .026), (.026, .04), (.04, .2)):
            q = (r >= a) & (r < b) & (te >= c) & (te < d) & (es > 0); e = (es - te)[q] * 1e3
            o += '| %2.0f-%3.0f mm: %6d %5.1f %4.1f ' % (c * 1e3, d * 1e3, q.sum(), e.mean() if q.any() else 0, e.std() if q.any() else 0)
        print(o)
    sys.exit()
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
src=open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'drop.py')).read()
src=src.replace("        GL[0]=sim.glass;","""        if not hasattr(au,'_es'):
            import fast as F, scipy.ndimage as nd
            g=np.arange(-9,9,.05)+.025; Hg=np.asarray(w.ground(*np.meshgrid(g,g)),np.float32); z=np.zeros_like(Hg)
            tru=(F.edge_steps(Hg,np.zeros(Hg.shape,bool),np.ones(Hg.shape,bool)),F.steps(Hg,np.zeros(Hg.shape,bool),z,z)); au._es=[]
            up=au.terrain.update
            def update(xy,half=96):
                up(xy,half); au._n=getattr(au,'_n',0)+1
                if au._n%4: return
                T=au.terrain; si,sj,st,es,bad=T.raw; n=es.shape[0]; e=sim.est_state(); q=sim.s; a=q['yaw']-e['yaw']; c,s=math.cos(a),math.sin(a)
                I,J=np.mgrid[si,sj]; X=T.m.org[0]+(J+.5)*.05-au.pos[0]; Y=T.m.org[1]+(I+.5)*.05-au.pos[1]; r=np.hypot(X,Y); k=(r<3.5)&~bad
                X,Y=X[k],Y[k]; p=q['pos'][:2]; wx,wy=p[0]+c*X-s*Y,p[1]+s*X+c*Y; b=[(wy-g[0])/.05,(wx-g[0])/.05]
                tt=[nd.map_coordinates(f,b,order=1,mode='nearest') for f in tru]
                kk=(tt[0]>.006)|(es[k]>.01)|(np.random.rand(k.sum())<.02)
                ids=((np.round(wx/.05)+500)*1000+np.round(wy/.05)+500)[kk]
                au._es.append(np.c_[np.full(kk.sum(),sim.t),r[k][kk],es[k][kk],st[k][kk],tt[0][kk],tt[1][kk],ids,T.edge[si,sj][k][kk]].astype(np.float32))
            au.terrain.update=update
            globals()['ES']=au._es
        if sim.k%500<1 and ES: np.save(OUT+'_tmp%d.npy'%S0,np.concatenate(ES)); os.replace(OUT+'_tmp%d.npy'%S0,OUT+'_%d_%d_%d.npy'%(S0,k,int(H*1000)))
        GL[0]=sim.glass;""")
if os.environ.get('EDGE'):            # one long straight edge in flat ground instead of the platform: heights in mm, a minus: down
    HS=[float(q)/1000 for q in os.environ['EDGE'].split(',')]
    src=src.replace("R=[]; GL=[None]","""
def world(k):
    r=np.random.default_rng(7000*S0+k); h=HS[k%len(HS)]; a=r.uniform(-math.pi,math.pi); u=np.array([math.cos(a),math.sin(a)]); t=np.array([-u[1],u[0]]); x0=.0
    st=[(*(u*4),4,8,a,h)] if h>0 else [(*(-u*4),4,8,a,-h)]; b=math.radians(r.uniform(-50,50)); d=np.array([math.cos(a+b),math.sin(a+b)]); s=-d*3.2/math.cos(b); g=d*2.5/math.cos(b)
    w=navworlds.World('drop',navworlds._wall_specs([]),s,a+b,g,steps=st,mu=.8,seed=S0*100+k,tmax=T); return w,u,t,math.degrees(b),dict(v=float(r.uniform(.8,2.)),sun=None,amp=0,loose=0,way=0.)
R=[]; GL=[None]""")
exec(compile(src,'drop','exec'))
