# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""town_rec.py seed set out.json: one seed of the proof once more on the town's staircase, recorded for the film (demo/record.py). Same friction, start and errors of sensors and map as the seed drew.
NOT the same: the town's steps are exact (the proof's are up to 5 mm uneven), and the robot has the film's masses without cargo. So it is judged by itself: first compiled with every limit, then in the town."""
import sys,os,json,math,hashlib,re,time; HERE=os.path.dirname(os.path.abspath(__file__)); REPO='/home/user/Spherical-robot/mk3'; seed,st,dst=int(sys.argv[1]),sys.argv[2],sys.argv[3]
os.environ['TREAD']='best'; os.environ['MUR']='.6,.9' if st=='n' else '.66,.75'
if st in ('p2','p4'): os.environ['LOAD']='4'
sys.path.insert(0,HERE); from roll import *; from cl import judge,why; from stairs import StairClimber; import mujoco; from collections import deque
sys.path+=[REPO+'/demo/world',REPO+'/demo']; import campus as CA, layout as LA; from record import Recorder; assert os.path.dirname(os.path.abspath(M.__file__))==HERE+'/mk3/sim',M.__file__
P=C.grow(np.atleast_2d(np.load(HERE+'/cma1.npy'))); P=np.repeat(P,3,0) if len(P)==1 else P
md=lambda f: hashlib.md5(open(f,'rb').read()).hexdigest()
f=Flight(LA.RISE,LA.RUN,n=LA.NSTEP,jitter=0.,seed=seed); f.sample(np.random.default_rng(seed),1.); p=dict(f.par); nb=f.nb.copy(); f.set(mass=f.mass0,zc=f.zc0,xc=0.,mu=p['mu'],x=p['x'],y=p['y'],yaw=p['yaw'],load=0.); f.par['cargo']=0.
o,_=f.run(P,T=80.); v,b=judge(o); print('compiled, the town\'s size of stairs, robot %.2f kg without cargo: %s, outside: %s | %s'%(f.par['mass'],WHY[int(o[10])] or 'to the end',b or 'nothing',{k:round(float(x),2) for k,x in v.items()}),flush=True)
if o[10]!=0 or b: sys.exit(2)
G=CA.geoms(); r=CA.robot(G,mu=p['mu']); m,d=r.m,r.d; h=CA.height(G); X0,Y0,Z0=LA.X_STAIR-1.,.5*sum(LA.STAIR_Y),LA.Z1; WD.place(r,h,X0+p['x'],Y0+p['y'],p['yaw'])
for n in ('wheelL','wheelR'): m.geom_friction[r.gid[n],0]=p['mu']
for n in ('tipF','tipR','tipFi','tipRi'): m.geom_friction[r.gid[n],0]=min(p['mu'],.85)
r.set_mast(M.MAST['UP']); r.mast_goal=1.; mujoco.mj_forward(m,d); DT=m.opt.timestep
import ast; src=open(REPO+'/autonomy/play.py').read(); T_=ast.parse(src).body; ns=dict(np=np,math=math,DT=DT); q_=[x for x in T_ if isinstance(x,ast.Assign) and getattr(x.targets[0],'id','')=='FOLDED']+[x for x in T_ if isinstance(x,ast.ClassDef) and x.name=='Loads']; assert len(q_)==2; exec(compile(ast.Module(q_,[]),'play.py','exec'),ns); W=ns['Loads'](r)      # the rule of every other take, taken out of play.py: importing that would load the driving controller, which does not drive here
g=np.random.default_rng(seed+1).normal; kx=1+nb[2]; n=LA.NSTEP; Xr=np.array([0.]+[1+i*LA.RUN for i in range(n)]); Hr=np.arange(n+1)*LA.RISE; x0=p['x']; at=lambda i: x0+(Xr[i]-x0)*kx; a,b_=g(0,.012)-.004,g(0,.013)
c=StairClimber(at(1)+a+g(0,.011),at(2)+a+g(0,.021),Hr[1]+b_,Hr[2]+b_+g(0,.005),n); late=deque([np.zeros(4)]*int(nb[4]))
info=dict(take='stairs',seed=seed,set=st,friction=round(p['mu'],3),mass_kg=round(float(m.body_mass[m.body_rootid==m.body('base').id].sum()),2),cargo_kg=0,note="friction, start and errors of seed %d of the proof, run again on the town's stairs with the film's masses and no cargo; not the proof's own run"%seed,
    driver='StairClimber (mk3/stairs/next), not the driving controller',md5={q:md(HERE+'/'+q) for q in ('ctl.py','ctlb.py','grip.py','stairs.py','params.json')},stairs='7 steps of %.1f x %.0f mm'%(LA.RISE*1e3,LA.RUN*1e3),proof='495 of 500 simulated climbs to the end, 1 fall: not proven')
R=Recorder(r,G,info=info); t0=time.time(); k=0; sq=np.zeros(4); lean=pit=0.; end=None; first=None; modes=[]; why_='out of time'
while k*DT<70.:
    q=r.state(); s=dict(q); bx=d.qpos[0]-X0; off=(bx-x0)*nb[2]
    s['pos']=np.array([bx+off,d.qpos[1]-Y0,d.qpos[2]-Z0+nb[5]]); s['swing'],s['roll']=q['swing']-nb[0],q['roll']+nb[1]; s['v']=q['v']*kx+g(0,nb[3]); s['vz']=q['vz']+g(0,nb[3])
    if c.wants_view:
        i,a=c.i,g(0,.0135); x=float(s['pos'][0]-bx)-off
        c.look(at(min(i+1,n))+a+g(0,.012)-.024+x,at(i+2)+a+g(0,.015)-.019 if i+2<=n else math.nan,Hr[i]-Hr[i-1]+g(0,.010)-.001,Hr[i+1]-Hr[i]+g(0,.0045) if i+1<=n else math.nan)
    late.append(c.step(s)); r.apply(late.popleft(),1.); r.step(); k+=1; t=k*DT; sq+=r.tau**2; W.step(r,t,d.xpos[m.body('base').id],c.mode)
    if not modes or modes[-1][1]!=c.mode: modes.append((round(t,2),c.mode))
    if first is None and c.mode=='cross': first=t
    lean,pit=max(lean,abs(q['lean'])),max(pit,abs(q['swing'])); R.tick(mast=r.mast,s=q)
    if c.refused or c.gave_up: why_='refused' if c.refused else 'gave up'; break
    if abs(q['lean'])>.6 or pit>1.6: why_='FELL'; break
    if end is None and c.done and bx>Xr[n]+.9: end=t      # what the proof calls 'to the end'
    if end is not None and t>end+1.: why_='to the end'; break
    if bx>Xr[n]+3.: why_='does not stop on the landing'; break
w=W.result(); info.update(modes=modes,loads=w,end=why_,steps=c.i-1,first_step_s=first,torque_rms=round(float(np.sqrt(sq/k).max()),1),pitch_deg=round(math.degrees(pit),1),lean_deg=round(math.degrees(lean),1),compiled_loads={q:round(float(x),2) for q,x in v.items()}); R.save(dst)
print('town: %s, %d steps, %.1f s (%.0f s to compute), first crossing at %s s, 0.9 m past the last riser at %s s, at x %.2f y %.2f z %.2f'%(why_,c.i-1,k*DT,time.time()-t0,first,end,*d.qpos[:3])); print('modes',modes[:3],'..',modes[-3:]); print('loads',w); print('scrapes',R.out['scrapes']); print('press',R.out['press']); print('controller files the recording names:',__import__('record').controller())
print('touch'); [print('  %-34s %s'%z) for z in sorted(R.out['touch'].items())]; print('torque rms %.1f, pitch %.1f, lean %.1f deg'%(info['torque_rms'],info['pitch_deg'],info['lean_deg'])); sys.exit(0 if why_=='to the end' else 1)
