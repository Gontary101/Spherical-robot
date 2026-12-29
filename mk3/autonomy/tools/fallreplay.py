"""Replays a recorded run without the planner: the same commands and the same height map to the low level, full physics, any version of control.
    AUT=<mk3/autonomy> GYRA_MK3_SNAPSHOT=<folder with control/ sim/ spec.py> python fallreplay.py file.npz ...
cases/wedge_22mm.npz: rear foot wedged at a 22 mm slab edge while reversing. Falls with c5 (lean 35, pitch 20 deg); must not fall.
trace in the file: 50 Hz, columns see names; edge: metres from the axle's middle to the nearest edge of the platform."""
import sys,os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import numpy as np, math, navworlds, simworld
from perception import FineMap
for f in sys.argv[1:]:
    z=dict(np.load(f)); z['patch']=np.where(z['patch']>-32768,z['patch']/2000,np.nan).astype(np.float32) if z['patch'].dtype==np.int16 else z['patch']; w=navworlds.World('replay',navworlds._wall_specs([]),z['start'],float(z['yaw']),z['start'],steps=[tuple(q) for q in z['steps']],mu=float(z['mu']),seed=int(z['seed']))
    sim=simworld.Sim(w); fm=FineMap(); out=[]; sim.odo.scan_noise()
    for (v,om,T,hold),rq,i,e,ji in zip(z['cmd'],z['req'],z['idx'],z['err'],z['jit']):
        if i>=0: fm.shown=(z['patch'][i],*z['org'][i]) if i!=getattr(fm,'i',None) else fm.shown; fm.i=i; sim.height=fm.height
        if abs(sim.t*10-round(sim.t*10))<1e-6 and sim.t>0: sim.odo.scan_noise()
        sim.odo.e[:]=e; sim.odo.jit=ji
        sim.advance(v,om,T,hold=bool(hold),request=None if rq=='None' else str(rq)); out.append((sim.t,sim.s['pitch'],sim.s['lean']))
    o=np.array(out); a=z['trace']; k=np.argmax(np.abs(a[:,6])); print('%s: recorded falls lean max %.0f deg at %.1f s, pitch max %.0f; replayed falls %d, lean max %.0f, pitch max %.0f'%(os.path.basename(f),math.degrees(abs(a[k,6])),a[k,0],math.degrees(np.abs(a[:,5]).max()),sim.falls,math.degrees(sim.max_tilt),math.degrees(np.abs(o[:,1]).max())),flush=True)
    bad=globals().get('bad',0)+sim.falls
sys.exit(bad>0)
