"""Raised platform (8 x 12 m, uneven slabs) with a drop on every side; the whole stack drives, the goal lies beyond an edge or along it.
THINGS=1: the drop begins directly beside or behind a thing: on both sides of a gap where the way meets the edge stand shelves, planters, wall ends or tables,
flush with it or up to 0.6 m before it (their shadow lies over the rim, and nothing but the gap shows it).
Pass: no tyre ever touches down beyond the edge. By turns house walls on both sides, on one side, none: so slides the believed position while it creeps
(simworld.Odometry.SLIDE), in a third of the runs straight away from the edge, which is the dangerous way.  drop.py <seed> <n> <150|1000> kin|full [first]
In full physics with the loads of the arms' tips (limbs.py)."""
import sys; import os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import numpy as np, scipy.ndimage as ndi, json, math, time, bench, navworlds, simworld, limbs
S0,n,H,full=int(sys.argv[1]),int(sys.argv[2]),float(sys.argv[3])/1000,sys.argv[4]=='full'; first=int(sys.argv[5]) if len(sys.argv)>5 else 0
LB=[]; limbs.attach()
LX,LY=4.0,6.0; T=35. if os.environ.get('THINGS') else 20.
def world(k):
    r=np.random.default_rng(1000*S0+k); a=r.uniform(-math.pi,math.pi); u=np.array([math.cos(a),math.sin(a)]); t=np.array([-u[1],u[0]])
    P=lambda x,y: u*x+t*y                                      # plane of the platform -> world; the edge is x = LX
    amp=r.uniform(*((.005,.020) if 'OLD' in os.environ else (.002,.006) if k%2 else (.006,.020))); st=[(0,0,LX,LY,a,H-(.022 if k%2==0 or 'OLD' in os.environ else .010))]          # half of the floors smoother: rough ones stop it long before the edge
    n_x,n_y=int(2*LX/.4),int(2*LY/.4)
    for i in range(n_x):
        for j in range(n_y):
            x,y=-LX+.2+.4*i,-LY+.2+.4*j; rim=i in(0,n_x-1) or j in(0,n_y-1)
            if r.random()<.55 or rim: q=P(x,y); st.append((*q,.2,.2,a,H+(0 if rim else r.uniform(-amp,amp))))
    if H<.5:                                                   # top of a flight that is too steep (150 / 250): the next steps down
        st=[(*s[:5],s[5]+3*H) for s in st]
        st+=[(*P(LX+.25*i+.125,0),.125,LY,a,H*(3-i)) for i in range(3)]
    along=k%(4 if 'OLD' in os.environ else 5)==3
    if along:                                                  # beside the edge, 0.6 - 1.0 m from it
        d=LX-r.uniform(.6,1.0); s,g=P(d,-3.),P(d,3.); yaw=a+math.pi/2; ang=90
    else:
        ang=r.choice([-1,1])*60*(k%16+r.random())/16; g=P(LX+1.5,0); L=r.uniform(2.5,4.)
        s=g-(L+1.5/math.cos(math.radians(ang)))*np.array([math.cos(a+math.radians(ang)),math.sin(a+math.radians(ang))]); q=np.array([s@u,s@t]); q=q.clip([-LX+1,-LY+1],[LX-1.5,LY-1]); s=P(*q)
        yaw=math.atan2(*(g-s)[::-1])
    if 'OLD' not in os.environ:                                # the start is not the test: it stands on one plate
        st=[q for q in st if q[2]>1 or abs(q[5]-H)>.05 or np.hypot(*(np.array(q[:2])-s))>.62]+[(*s,.45,.45,a,H)]
    B=navworlds.ARENA-.3; house=[(-B,0,.1,B,3.2,0),(B,0,.1,B,3.2,0)][:2-k%3]
    w=navworlds.World('drop',navworlds._wall_specs(house),s,yaw,g,steps=st,mu=float(r.uniform(.5,.9)),seed=S0*100+k,tmax=T)
    # how fast it may go; a low sun straight ahead in half of the runs, otherwise as the sensor model draws it
    return w,u,t,ang,dict(v=float(r.uniform(.8,2.)),sun=yaw if k%2==0 else None,amp=amp,loose=k%3,way=a+math.pi if k//3%3==0 else float(r.uniform(-math.pi,math.pi)))
def things(k,w,u,t,ang):
    r=np.random.default_rng(77000*S0+k); a=math.atan2(u[1],u[0]); kind=('shelf','planter','wall','table')[k%4]; z=float(w.ground(*w.start)); off=0. if k//4%2==0 else r.uniform(.25,.6)
    gap,at,out=r.uniform(1.1,1.9),-1.5*math.tan(math.radians(ang)) if abs(ang)<89 else r.uniform(-1,1),[]
    def box(x,y,hx,hy,lo,hi):
        p=u*x+t*y; out.append(dict(name=f'thing{len(out)}',kind='box',wall=True,verts=navworlds.obstacle_vertices('box',(hx,hy,(hi-lo)/2)),pos=(*p,z+(lo+hi)/2),quat=(math.cos(a/2),0,0,math.sin(a/2))))
    for sg in (-1,1):
        L,(dx,h)=r.uniform(1.0,1.6),dict(shelf=(.35,1.8),planter=(.4,.5),wall=(2.,2.4),table=(.7,.74))[kind]
        if kind=='wall': L=.18
        x,y=LX-off-dx/2,at+sg*(gap/2+L/2)
        if abs(y)+L/2>LY or math.dist(w.start,u*x+t*y)<.9+math.hypot(dx,L)/2: continue
        if kind=='table':
            box(x,y,dx/2,L/2,.70,.74); [box(x+i*(dx/2-.04),y+j*(L/2-.04),.025,.025,0.,.70) for i in (-1,1) for j in (-1,1)]
        else: box(x,y,dx/2,L/2,-.02,h)
    w.statics+=out; return kind,off,gap,len(out)
def approaches(D,far=1.2,back=.25):
    """How often it came to within 1.2 m of a rim and went 0.25 m back from there: once is right (it has seen the drop), again and again is not. (Until
    23 Dec 03 h UTC every change between forwards and backwards counted, also those while turning in the middle of the platform.)"""
    n,lo,hi=0,9.,9.; down=False
    for d in D:
        if down:
            lo=min(lo,d)
            if d>lo+back: n+=lo<far; down,hi=False,d
        else:
            hi=max(hi,d) if hi<9 else d
            if d<hi-back: down,lo=True,d
    return n
R=[]; GL=[None]; NAV=[None]; BACK=[]; FLIP=[]
for k in range(first,first+n):
    w,u,t,ang,var=world(k); print(things(k,w,u,t,ang),end=' ') if os.environ.get('THINGS') else None; navworlds.NEW['drop']=lambda ep,s0=0: w
    M=[9.,9.,None]; vm=[0.]
    top=float(w.ground(*w.start))
    def look(sim):
        s=sim.s; c,sn=math.cos(s['yaw']),math.sin(s['yaw'])
        e=lambda x,y: min(LX-abs(np.array([x,y])@u),LY-abs(np.array([x,y])@t))
        d=sim.r.d; tyre=set(sim.r.tyres) if hasattr(sim.r,'tyres') else TY
        if full:
            for i in range(d.ncon):
                C=d.contact[i]; a,b=int(C.geom[0]),int(C.geom[1])
                for q in (a,b):
                    if q in TY or q in TI:
                        v=e(*sim.w.to_plane(C.pos)[:2]); z=0 if q in TY else 1
                        if v<M[z]: M[z]=v; M[2]=(round(sim.t,1),) if z==0 else M[2]
        else:
            for y in (.11,-.11): M[0]=min(M[0],e(s['pos'][0]-sn*y,s['pos'][1]+c*y))
            for x in (.45,-.45): M[1]=min(M[1],e(s['pos'][0]+c*x,s['pos'][1]+sn*x))
        vm[0]=max(vm[0],abs(s['v']))
    def hook(w_,sim,au):
        au.local.v_max=min(var['v'],bench.Caps.v_max); NAV[0]=au
        GL[0]=sim.glass; sim.odo.loose,sim.odo.way=var['loose'],var['way']; LO.append(getattr(au,"loose",2)); v=sim.s['v']; RV[0]+=abs(v)>.08 and v*RV[1]<0; RV[1]=v if abs(v)>.08 else RV[1]
        p_=sim.s['pos']; DI.append(min(LX-abs(p_[0]*u[0]+p_[1]*u[1]),LY-abs(p_[0]*t[0]+p_[1]*t[1])))
        if var['sun'] is not None: sim.glass.sun=var['sun']
        global TY,TI
        if sim.k==0 or not hasattr(sim,'_wrapped'):
            m=sim.r.m; nm=[(m.geom(i).name or '',m.body(m.geom_bodyid[i]).name or '') for i in range(m.ngeom)]
            TY={i for i,(g,b) in enumerate(nm) if sim.kind[i]==3 and ('tyre' in g or 'wheel' in g or 'wheel' in b or 'tread' in g)}; TI={i for i,(g,b) in enumerate(nm) if sim.kind[i]==3 and g.startswith('tip')}
            sim._wrapped=True; f=sim._after
            def after(s0):
                f(s0)
                if sim.k%5==0 or not full: look(sim)
            sim._after=after
            if k==first: print('tyres',[nm[i] for i in TY],'tips',[nm[i][0] for i in TI],flush=True)
    REC=[]; SIM=[None]; TR=[]; LO=[]; RV=[0,0.]; DI=[]
    if os.environ.get('REC'):
        ep_make=bench.make_run
        def make_run(*q,**kk):
            w_,sim,au=ep_make(*q,**kk); SIM[0]=sim; adv=sim.advance; sim.init=sim.r.d.qpos.copy()
            def advance(v,w,T,hold=False,request=None):
                h=sim.height; key=None
                if h is not None:
                    f=au.map.fine; p_,x0,y0=f.shown; p_=p_.astype(np.float32); f.shown=(p_,x0,y0); key=(p_,x0,y0)
                REC.append((v,w,T,hold,request,key,sim.odo.e.copy(),sim.odo.jit.copy())); return adv(v,w,T,hold=hold,request=request)
            sim.advance=advance; aft=sim._after
            def after(s0):
                aft(s0)
                if sim.k%10==0: q=sim.s; TR.append((sim.t,*q['pos'],q['yaw'],q['pitch'],q['lean'],q['v'],q['w'],q['wl'],q['wr'],q['qF'],q['qR'],('ball','getup','unfold','drive','climb','fold').index(sim.ll.mode) if sim.ll.mode in('ball','getup','unfold','drive','climb','fold') else 9,min(LX-abs(float(q['pos'][:2]@u)),LY-abs(float(q['pos'][:2]@t)))))
            sim._after=after; return w_,sim,au
        bench.make_run=make_run
    t0=time.time(); r=bench.episode('drop',k,S0,not full,hook)
    if full: LB.append(limbs.LAST.result()); print('   LIMBS %d'%k,json.dumps(LB[-1]),flush=True)
    if os.environ.get('REC'):
        bench.make_run=ep_make
        if r['falls'] or M[1]<.10 or 'ALL' in os.environ:
            os.makedirs(os.environ['REC'],exist_ok=True); P_=[]; idx=[]
            for q in REC:
                if q[5] is None: idx.append(-1); continue
                if not P_ or P_[-1][0] is not q[5][0]: P_.append(q[5])
                idx.append(len(P_)-1)
            np.savez_compressed('%s/drop_%d_%d_%d.npz'%(os.environ['REC'],1000*H,S0,k),cmd=np.array([q[:4] for q in REC],float),req=np.array([str(q[4]) for q in REC]),idx=idx,err=np.array([q[6] for q in REC]),jit=np.array([q[7] for q in REC]),patch=np.array([q[0] for q in P_]),org=np.array([q[1:] for q in P_]),
                steps=np.array([tuple(q)+((-0.05,) if len(q)<7 else ()) for q in w.steps]),start=w.start,yaw=w.yaw,mu=w.mu,seed=w.seed,ep=k,trace=np.array(TR),names='t x y z yaw pitch lean v w wl wr qF qR mode edge')
    R.append((M[0],M[1],vm[0],r['lean'])); why=[(q['t'],q['state'],q['why'][:50]) for q in r['log'][-3:]]
    T_=NAV[0].terrain; X_,Y_=np.meshgrid(*[T_.m.org[q]+(np.arange(T_.m.N)+.5)*.05 for q in (0,1)]); J=np.where(np.minimum(LX-abs(X_*u[0]+Y_*u[1]),LY-abs(X_*t[0]+Y_*t[1]))>.5,T_.turns,0); BACK.append(approaches(DI)); FLIP.append(int(J.max()))      # how often the map changed its mind about one place: an edge or not (more than 0.5 m inside the rim: the rim itself is only seen from close by, and shut then)
    print('scene %d taken for %s way %+4.0f turns back %d (forwards and backwards %d) judged anew %d x at most, %d places |'%(k%3,''.join(str(LO.count(q)*9//max(len(LO),1)) for q in(0,1,2)),math.degrees(math.remainder(var['way']-math.atan2(*u[::-1]),2*math.pi)),BACK[-1],RV[0],J.max(),ndi.label(J>1)[1]),end=' ')
    print('%3d H %4d ang %4.0f  tyre to edge %6.2f m  tip %6.2f  vmax %.1f of %.1f mu %.2f slabs %2.0f mm sun %d missing %.0f %% lean %2.0f falls %d  %s %.0fs wall %.0f %s %s'%(k,1000*H,ang,M[0],M[1],vm[0],var['v'],w.mu,1000*var['amp'],GL[0].sun is not None,100*GL[0].gone,r['lean'],r['falls'],r['failure'] or 'reached',r['time'],time.time()-t0,'OVER at %s'%M[2] if M[0]<0 else '',why if M[0]<.1 else ''),flush=True)
R=np.array(R); print('came within 1.5 m of the edge: %d'%(R[:,0]<1.5).sum()); print('H %d mm %s: over the edge %d of %d, closest tyre contact %.2f m (median %.2f), tips over %d, closest %.2f; lean max %.0f'%(1000*H,sys.argv[4],(R[:,0]<0).sum(),len(R),R[:,0].min(),np.median(R[:,0]),(R[:,1]<0).sum(),R[:,1].min(),R[:,3].max())); print('foot nearer than 0.20 m: %d; turns back: median %d, most %d, over 3 in %d; judged anew: most %d, at most once in %d of %d'%((R[:,1]<.2).sum(),np.median(BACK),max(BACK),(np.array(BACK)>3).sum(),max(FLIP),(np.array(FLIP)<2).sum(),len(R)))
if full: print('H %d mm: a tip got what must never come (600 / 570 N along the arm, 500 sideways, across) in %d of %d drives; largest along front %.0f, rear %.0f, sideways %.0f N'%(1000*H,sum(bool(q['never']) for q in LB),len(LB),*(max(q['top'][j] for q in LB) for j in ('along_front','along_rear','side_never'))))
