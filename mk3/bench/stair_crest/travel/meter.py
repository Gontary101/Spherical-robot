"""Observations only, crest roll.py, sub=1, recorded at every 2 ms tick."""
import numpy as np

def instrument(source):
    """Expand only the output array. Reject unexpected layouts."""
    edits = (
        ('np.zeros((rec,52))','np.zeros((rec,78))'),
        ('            rec[nr,:19]=s;', '''            rec[nr,52:56]=qvel[ix[4:8]]
            rec[nr,56:60]=qpos[ix[:4]]
            rec[nr,60:78]=sens[:18]
            rec[nr,:19]=s;'''),
    )
    for before, after in edits:
        assert source.count(before)==1, before
        source=source.replace(before,after)
    return source

def _longest(mask):
    boundaries=np.diff(np.r_[False,mask,False].astype(int))
    return 2*int(max(np.flatnonzero(boundaries<0)-np.flatnonzero(boundaries>0),default=0))

def measure(r, model):
    if not len(r):
        return {}
    assert model.opt.timestep == .002 and r.shape[1]>=78
    assert len(r)==1 or np.allclose(np.diff(r[:,18]),.002)
    dt=.002
    # Positions and velocities at the start of the row. The sensor force
    # is also evaluated at that pose. u is delayed, applied motor torque.
    q=r[:,12:14]
    w=r[:,[16,17,14,15]]
    u=r[:,19:23]
    next_w=r[:,52:56]
    next_q=r[:,58:60]
    f=-r[:,68]-r[:,71]
    rear=-r[:,74]-r[:,77]
    main=-r[:,62]-r[:,65]
    on7=(r[:,23]==1)&(r[:,24]==7)&(r[:,35]==0)&(r[:,48]==0)
    dual=on7&(r[:,25]==2)&(r[:,26]==2)
    result={}
    for j,key in enumerate(('armF','armR')):
        joint=model.joint(key)
        limits=joint.range
        # Include the last integrated pose. A negative margin indicates
        # penetration of MuJoCo's soft joint constraint, not a measured force.
        pos=np.r_[q[:,j],next_q[-1,j]]
        vel=np.r_[w[:,2+j],next_w[-1,2+j]]
        for k,side in enumerate(('lo','hi')):
            tag=key+'_'+side+'_'
            sign=1. if k else -1.
            gap=(limits[k]-pos)*sign
            hit=gap<0.
            starts=np.flatnonzero(hit&np.r_[True,~hit[:-1]])
            result[tag+'mrad']=float(1e3*gap.min())
            result[tag+'n']=int(len(starts))
            result[tag+'peak_entry_rad_s']=float((sign*vel[starts]).max(initial=0.))
            result[tag+'ms']=int(2*hit.sum())
            if on7.any():
                result[tag+'7_mrad']=float(1e3*gap[:-1][on7].min())
    # Same energy definition as Robot.step at constant torque over each row.
    # No regeneration credit, static phase resistance, ideal shaft transmission.
    phase=np.abs(u)/2.1
    cu=.24*phase**2
    work=.5*(w+next_w)*u
    electrical=(cu+np.maximum(0.,next_w*u)).sum(axis=1)
    result.update(
        copper_J=float(dt*cu.sum()),
        positive_shaft_J=float(dt*np.maximum(work,0.).sum()),
        absorbed_shaft_J=float(-dt*np.minimum(work,0.).sum()),
        source_J=float(dt*electrical.sum()),
        source_peak_W=float(electrical.max()),
        return_peak_W=float((-(cu+work).sum(axis=1)).max(initial=0.)),
        phase_peak_A=float(np.sqrt(2.)*phase.max()),
        rms_Nm=float(np.sqrt((u*u).mean(axis=0)).max()),
    )
    if dual.any():
        result.update(
            front_main_absence_ms=_longest(on7&(f<=0.)&(main<=0.)),
            all_absent_ms=_longest(on7&(f<=0.)&(main<=0.)&(rear<=0.)),
            dual_no_front_ms=_longest(dual&(f<=0.)),
            dual_J=float(dt*electrical[dual].sum()),
            crossing7_J=float(dt*electrical[on7].sum()),
        )
        # Sample each release separately. End at the first mode change
        # or retry. A rear command can precede physical lift-off.
        after=np.flatnonzero(dual[:-1]&~dual[1:]&on7[1:]&(r[1:,26]!=2))+1
        windows=[]
        for i in after:
            end=np.flatnonzero(~on7[i:]|(r[i:,26]==2))
            j=i+int(end[0]) if len(end) else len(r)
            start=i-1
            while start>0 and dual[start-1]:start-=1
            def offset(test):
                # Signed time from release command to the first sample
                # after the final true sample. None if never true.
                ix=np.flatnonzero(test[start:j])
                return 2*int(start+ix[-1]+1-i) if len(ix) else None
            windows.append(dict(
                command_s=float(r[i,18]), wheel_N=float(main[i]),
                front_end_ms=offset(f>0.),rear_end_ms=offset(rear>0.),
                wheels_resumed_ms=offset(main<=0.),
                no_wheels_post_ms=_longest(main[i:j]<=0.),
                no_support_post_ms=_longest((f[i:j]<=0.)&(main[i:j]<=0.)&(rear[i:j]<=0.)),
                wheel_impulse_first_100ms_Ns=float(dt*main[i:min(i+50,j)].sum()),
            ))
        result['transfers']=windows
    return result
