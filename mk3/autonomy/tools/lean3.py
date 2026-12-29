"""Kerb approaches: is the edge in the planner's map at the latest 0.5 m before the first part of the robot (front tip) meets it?"""
import os, sys
sys.path.insert(0, os.environ.get("AUT", os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import numpy as np, math, time, navworlds, simworld, stack, planner
from perception import ElevationMap, Tracker
r=np.random.default_rng(int(sys.argv[1])); n=int(sys.argv[2]); H=[float(a)/1000 for a in sys.argv[3].split(',')]; wave=sys.argv[4]=='wave'; STRICT='strict' in sys.argv; FULL='full' in sys.argv; NOK='none' in sys.argv
for h in H:
  for up in ((1,0) if 'up' in sys.argv and 'down' in sys.argv or not {'up','down'}&set(sys.argv) else (1,) if 'up' in sys.argv else (0,)):
    K=[]; MISS=[]; TILT=[]; t0=time.time()
    for q in range(n):
        ang=r.choice([-1,1])*math.radians(45)*(q+r.random())/n; v=r.uniform(.5,2.0); wave=q%2==1 if sys.argv[4]=='mix' else sys.argv[4]=='wave'; a=r.uniform(0,2*math.pi)          # kerb normal a; heading a+ang
        x0=3.2/max(math.cos(ang),.5)
        s=np.array([-x0*math.cos(a+ang),-x0*math.sin(a+ang)]); c=np.array([math.cos(a),math.sin(a)])*2
        c=c if up else -c
        steps=[] if NOK else [(c[0],c[1],2.0,6.0,a,h)]
        hm=None
        if wave and not up and not NOK:            # the raised side: slabs of 0.4 m, up to 15 mm higher or lower than h, tilted neighbours; the last row before the edge at h
            n_=np.array([math.cos(a),math.sin(a)]); t_=np.array([-n_[1],n_[0]]); u_=np.array([math.cos(a+ang),math.sin(a+ang)])
            steps=[(-2*n_[0],-2*n_[1],2.,6.,a,h-.015),(-.2*n_[0],-.2*n_[1],.2,6.,a,h)]
            for i_ in range(1,10):
                for j_ in range(-11,12):
                    k=n_*(-.2-.4*i_)+t_*(.4*j_)
                    if abs(k[0]*u_[1]-k[1]*u_[0])<.9: steps.append((k[0],k[1],.2,.2,a,h+r.uniform(-.015,.015)))
        if wave: hm=navworlds.make('clutter',int(r.integers(1000)),500).hmap
        w=navworlds.World('k',navworlds._wall_specs([]),s,a+ang,np.zeros(2),hmap=hm,steps=steps,mu=.8,seed=int(r.integers(1e6)))
        print('ground mm along the way',[round(1000*float(w.ground(*(np.array([math.cos(a+ang),math.sin(a+ang)])*q_+.09*np.array([-math.sin(a+ang),math.cos(a+ang)]))))) for q_ in np.arange(-3,.4,.2)],len(steps)); sim=(simworld.Sim if FULL else simworld.KinSim)(w,0); tilt=0.; m=None; first=None; hist=[]
        while sim.t<(20 if FULL else 8):
            p=sim.sense(); pos=p['pos']
            if m is None: m=ElevationMap(pos[:2]); T=planner.Terrain(m); tr=Tracker()
            m.update(p['t'],pos,p['R'],np.array([0,0,stack.LIDAR_Z]),p['lidar'],np.concatenate(p['depth']),tr); T.update(pos[:2],96 if len(hist)%4==0 else 56)
            xy=sim.plane_xy(); th=sim.s['yaw'] if FULL else a+ang; tilt=max(tilt,abs(math.degrees(sim.s['lean']))); left=-(xy@[math.cos(a),math.sin(a)])                   # normal distance axle - edge
            along=left/math.cos(th-a); e=sim.odo.pose()[:2]-sim.s['pos'][:2]
            ok=0
            for o in (-.10,.10):
                
                P=xy+o*np.array([-math.sin(th),math.cos(th)]); L=-(P@[math.cos(a),math.sin(a)])/math.cos(th-a); P=P+L*np.array([math.cos(th),math.sin(th)])+e
                i,j=m.idx(*P); W=(slice(i-2,i+3),slice(j-2,j+3)); ok+=bool((T.edge[W]>0).any() or T.tall[W].any() or (T.rough[W]>0).any() and not STRICT)
            tr_=min(abs(float(w.ground(*(P-e+.07*np.array([math.cos(a),math.sin(a)])))-w.ground(*(P-e-.07*np.array([math.cos(a),math.sin(a)]))))),9)
            hist.append((along-planner.LENGTH,ok==2))
            if along-planner.LENGTH<0.05: break
            sim.height=(lambda x,y: w.ground(np.asarray(x),np.asarray(y))) if FULL else None; sim.est_state=(lambda: sim.s) if FULL else sim.est_state; sim.advance(v,float(np.clip(-2*math.remainder(th-a-ang,2*math.pi),-.5,.5)),.1)
        D=np.array([x for x,_ in hist]); O=np.array([o for _,o in hist]); 
        at=D>=.5; miss=not (at.any() and O[at][-1]); MISS.append((round(math.degrees(ang)),round(v,2),wave,'%.0f mm'%(1000*tr_))) if miss else 0; TILT.append(tilt); K.append((O[at][-1] if at.any() else False, D[O].max() if O.any() else 0, O[-1], D[~O].min() if (~O).any() else 9))
    K=np.array(K,float)
    print('%3.0f mm %-4s %s: known 0.5 m before contact %3.0f/%d, at contact %3.0f, first seen median %.2f m (worst 10 %%: %.2f)  %.0f s'%(1000*h,'up' if up else 'down',sys.argv[4],K[:,0].sum(),len(K),K[:,2].sum(),np.median(K[:,1]),np.quantile(K[:,1],.1),time.time()-t0),'largest lean median %.0f max %.0f deg'%(np.median(TILT),max(TILT)),'missed (deg, m/s, waves):',MISS,flush=True)
