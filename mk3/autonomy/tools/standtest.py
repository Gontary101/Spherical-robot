import sys,os; sys.argv=['drop.py','21','0','1000','full']; exec(open('drop.py').read().split("R=[]; GL=")[0])
import mujoco
for k in range(12):
    w,u,t,ang,var=world(k); sim=simworld.Sim(w); sim.odo.scan_noise(); sim.height=lambda x,y: w.ground(x,y)
    d,m=sim.r.d,sim.r.m; q0=[round(float(d.qpos[sim.r.jq[n]]),3) for n in('armF','armR')]
    for i in range(40): sim.advance(0,0,.05,hold=True)
    print(k,'slabs %2.0f mm arms'%(1e3*var['amp']),q0,'lean max %.0f falls %d mode %s'%(math.degrees(sim.max_tilt),sim.falls,sim.ll.mode),'pen',np.round(1e3*np.array(sim.pen),1),flush=True)
