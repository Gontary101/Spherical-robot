"""Offline trial or direct screen of recorded actor tracks against collision primitives.

Usage: python mk3/demo/world/actor_clearance_check.py ROUND.json.gz --out study
The command never writes to the original recording or modifies the mission.
"""
import argparse
from itertools import product
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from shapely.geometry import LineString, MultiPoint, box
import mujoco as mj
import actor_clearance as A
import play
import quarterworld as Q


def collision_model(data):
    G,H=Q.geometry(json.loads((A.HERE/'quarter.json').read_text()),True)
    solids=[g for g in G if g['name'] not in H]
    body='<body mocap="true" name="p"><geom type="cylinder" size="0.24 .87" name="walker"/></body>'
    xml=Q.campus.xml(solids,part='all')
    model=mj.MjModel.from_xml_string('<mujoco><worldbody>'+xml+body+'</worldbody></mujoco>')
    state=mj.MjData(model)
    for k,v in data.items():
        if k.startswith('chair'):
            state.joint(k).qpos[:]=v[0]
    mj.mj_forward(model,state)
    if model.ngeom!=len(solids)+1 or play.PERSON!=(.24,.87):
        raise ValueError('geometry changed')
    return model,state


def footprint(m,d,i):
    """Enclose the projection of a solid by its oriented bounding box."""
    g=m.geom(i)
    h=g.size.copy()
    if g.type[0]==mj.mjtGeom.mjGEOM_CYLINDER:
        h[1:]=h[0],h[1]
    elif g.type[0]==mj.mjtGeom.mjGEOM_CAPSULE:
        h[1:]=h[0],h[1]+h[0]
    elif g.type[0]==mj.mjtGeom.mjGEOM_SPHERE:
        h[:]=h[0]
    elif g.type[0]!=mj.mjtGeom.mjGEOM_BOX:
        raise ValueError('unsupported solid '+g.name)
    corners=np.array(list(product((-1,1),repeat=3)))*h
    points=corners@d.geom_xmat[i].reshape(3,3).T+d.geom_xpos[i]
    return MultiPoint(points[:,:2]).convex_hull


def static_screen(model,state,result,*,window=False):
    """Entire marked paths, including both ends and every interpolated corner.

    A chord between successive samples can leave the path by at most
    half the arc travelled, so the endpoint hull includes that allowance.
    """
    specs=play.Stage({},[],True,key='daily_round 0').actors.specs
    c=result['car']
    c=c[np.isfinite(c[:,0])]
    a,b,_=play.CAR
    shapes=[LineString(result['walk'][:,k-2] if window else A.rounded(specs[k]['path'])[0])
            for k in (2,3)]
    shapes.append(box(c[:,0].min()-a,c[:,1].min()-b,c[:,0].max()+a,c[:,1].max()+b))
    pad=[play.PERSON[0]+(.001 if window else specs[k]['v']*.01) for k in (2,3)]+[.001 if window else 0.]
    groups=[{} for _ in range(3)]
    for i in range(model.ngeom):
        name=model.geom(i).name
        if name in ('walker','ball0_0'):
            continue
        geom=footprint(model,state,i)
        for group,shape,r in zip(groups,shapes,pad):
            key=name.split('_')[0]
            group[key]=min(group.get(key,np.inf),shape.distance(geom)-r)
    out={}
    for name,g in zip(('person2','person3','car'),groups):
        checked=sorted(g,key=g.get)[:6]
        if name=='person3':
            checked+=['chair10','chair11','chair31','table1','rampwall3','rail20']
        out[name]={k:g[k] for k in checked}
    return out


def recorded(model,state,data):
    """Signed distances at recorded frame positions. No geometric inflation."""
    p=model.geom('walker').id
    out={}
    for actor,targets in ((2,('railfoot02','railpost02','rail01')), (3,(
            'railfoot02','railpost02','rail01','chair10','chair11','chair31','table1','rampwall3','rail20'))):
        path=data['people'][:,actor,:3].copy()
        path[:,2]+=play.PERSON[1]
        tree=cKDTree(path[:,:2])
        ids=[j for j in range(model.ngeom) if model.geom(j).name.split('_')[0] in targets]
        for j in ids:
            key=str(actor)+'/'+model.geom(j).name.split('_')[0]
            # Upper bound on horizontal extent of any rotated primitive.
            candidates=tree.query_ball_point(state.geom_xpos[j,:2],model.geom_rbound[j]+.241)
            if not candidates:
                continue
            for k in candidates:
                state.geom_xpos[p]=path[k]
                gap=mj.mj_geomDistance(model,state,p,j,.002,None)
                if gap<-.002:
                    found=out.setdefault(key,dict(minimum=0.,first=float('inf')))
                    found['first']=min(found['first'],data['time'][k])
                    if gap<found['minimum']:
                        found.update(minimum=gap,when=data['time'][k],frame=k,geom=model.geom(j).name)
    return out


def align(clock,samples,query):
    return np.stack([np.interp(query,clock,col) for col in samples.T],axis=1)


def closest(relative):
    """Exact separation over every pair of linearly interpolated centre tracks."""
    u=np.diff(relative,axis=0)
    den=(u*u).sum(axis=1)
    t=np.clip(-(relative[:-1]*u).sum(1)/np.maximum(den,1.e-30),0.,1.)
    return np.linalg.norm(relative[:-1]+t[:,None]*u,axis=1).min()


def car_ball(times,car,ball,radius):
    """Sphere versus box. Lower bound over each linear interval, sample witness."""
    rel=ball-np.c_[car,np.full(len(car),play.CAR[2])]
    h=np.array(play.CAR)
    def sdf(extent):
        q=extent-h
        return np.linalg.norm(np.maximum(q,0.),axis=1)+np.minimum(0.,q.max(1))-radius
    samples=sdf(abs(rel))
    low=sdf(np.maximum(0.,np.maximum(np.minimum(rel[:-1],rel[1:]),-np.maximum(rel[:-1],rel[1:]))))
    hits=times[samples<-.002]
    return dict(lower=low.min(),minimum_sample=samples.min(),at=times[samples.argmin()],
                hits=len(hits),first=hits[0] if len(hits) else None,last=hits[-1] if len(hits) else None)


def dynamic_screen(m,data,result,*,window=False):
    f=data['ball0']
    g=m.geom('ball0_0')
    ball=f[:,:3]+Rotation.from_quat(f[:,[4,5,6,3]]).apply(g.pos)
    radius=g.size[0]
    clock=result['clock']
    source=data['time']
    # Preserve the breakpoints of both linear interpolants.
    t=np.union1d(clock,source)
    t=t[(t>=max(clock[0],source[0]))&(t<=min(clock[-1],source[-1]))]
    robots=align(source,data['base'][:,:2],t)
    w,x,y,z=data['base'][:,3:].T
    heading=np.unwrap(np.arctan2(2*(w*z+x*y),1-2*(z*z+y*y)))
    yaw=np.interp(t,source,heading)
    axis=np.column_stack((np.cos(yaw),np.sin(yaw)))
    curvature=max(abs(np.diff(yaw)))**2/8
    people=data['people']
    walkers=[align(clock,result['walk'][:,j],t) for j in (0,1)]
    active=people[:,8,2]>-10.
    out=dict(recorded_ball=car_ball(source[active],people[active,8,:2],ball[active],radius))
    first=np.flatnonzero(np.isfinite(result['car'][:,0]))[0]
    live=t>=clock[first]
    cars=align(clock[first:],result['car'][first:],t[live])
    moving=align(source,ball,t)
    if not window:
        out['candidate_ball']=car_ball(t[live],cars,moving[live],radius)
    # Planner arm circles are contained in this larger disk at every yaw.
    robot_radius=max([play.BALL]+[abs(offset)+r for offset,r in play.ARMS])
    out['robot_radius']=robot_radius
    # Include the two other entries during their recorded active spans.
    # Circumscribe a disk around the barrier and dog ball.
    for k,name in ((9,'barrier'),(10,'dogball')):
        span=np.flatnonzero(people[:,k,2]>-10.)
        if len(span)==0 and window:
            out[name]=None
            continue
        if len(span)<2 or np.any(np.diff(span)!=1):
            raise ValueError('unexpected active span of '+name)
        mask=(t>=source[span[0]])&(t<=source[span[-1]])
        pos=align(source[span],people[span,k,:2],t[mask])
        rad=np.hypot(.05,1.5) if k==9 else .08
        out[name]=min([closest(w[mask]-pos)-.24-rad for w in walkers]+
                      [closest(cars[mask[live]]-pos)-np.linalg.norm(play.CAR[:2])-rad])
    for j,w in enumerate(walkers):
        obstacle=closest(w-robots)-robot_radius-.24
        neighbours=[closest(w-align(source,people[:,k,:2],t))-.48 for k in (0,1,4,5,6,7)]
        other=closest(w-walkers[1-j])-.48
        travel=result['walk'][:,j]
        # Chord interpolation error for the rotated offset is bounded
        # by |offset| * (delta yaw)^2 / 8, even while the base translates.
        yaw_gap=min(closest(w-robots-offset*axis)-.24-radius_-abs(offset)*curvature
                    for offset,radius_ in [(0.,play.BALL),*play.ARMS])
        out['person'+str(2+j)]=dict(
            robot=obstacle,planner_yaw=yaw_gap,other=min(neighbours),each_other=other,
            ball=closest(w-moving[:,:2])-.24-radius,
            car=closest(w[live]-cars)-np.linalg.norm(play.CAR[:2])-.24)
        row=out['person'+str(2+j)]
        if window:
            row.update(max_reported_speed=people[:,j+2,4].max(),
                       max_frame_motion=np.linalg.norm(np.diff(travel,axis=0),axis=1).max())
        else:
            speed=result['speeds'][:,j]
            row.update(max_speed=abs(speed).max(),max_tangential_accel=abs(np.diff(speed)).max()/.02,
                       max_vector_accel=np.linalg.norm(np.diff(travel,2,axis=0),axis=1).max()/.02**2,
                       traversals=int(result['trips'][j]))
    out['car_robot']=closest(cars-robots[live])-np.linalg.norm(play.CAR[:2])-robot_radius
    out['car_walkers']=min(closest(cars-align(source,people[:,k,:2],t[live]))
                           for k in (0,1,4,5,6,7))-np.linalg.norm(play.CAR[:2])-.24
    if not window:
        speeds=np.diff(result['car'][first:,1])/.02
        out['driver']=dict(cruise=speeds.max(),min_accel=np.diff(speeds).min()/.02,
                           max_accel=np.diff(speeds).max()/.02,stop=result['car'][-1,1])
    return out


def check(data,result,*,window=False):
    m,d=collision_model(data)
    report=dict(frames=len(data['time']),static_solids=m.ngeom-2,
                projected_lower=static_screen(m,d,result,window=window),
                moving=dynamic_screen(m,data,result,window=window))
    report['recorded_overlap']=recorded(m,d,data)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--recorded-window',action='store_true',
                        help='check the actual recorded actors in a café window, no generated tracks')
    parser.add_argument('--interval',nargs=2,type=float,metavar=('START','END'),
                        help='only with --recorded-window, on the source recording clock')
    opt=parser.parse_args()
    opt.out.mkdir(exist_ok=True,parents=True)
    print('Reading',opt.source,flush=True)
    if opt.source.suffix=='.npz':
        with np.load(opt.source,allow_pickle=False) as f:
            data=dict(f)
    else:
        data=A.extract(opt.source,window=opt.recorded_window)
    if opt.recorded_window:
        if opt.interval:
            left,right=opt.interval
            keep=(left<data['time'])&(data['time']<=right)
            if keep.sum()<2:
                raise ValueError('not enough frames in interval')
            for name in ('time','people','base','ball0'):
                data[name]=data[name][keep]
        people=data['people']
        if (people[:,:9,2]<-10.).any():
            raise ValueError('café window requires people and car present throughout')
        result=dict(clock=data['time'],walk=people[:,2:4,:2],car=people[:,8,:2])
    else:
        if opt.interval:
            parser.error('--interval requires --recorded-window')
        result=A.trial(data)
        np.savez_compressed(opt.out/'trial.npz',**result)
    report=check(data,result,window=opt.recorded_window)
    if opt.recorded_window:
        report['mode']='recorded window'
        report['recording_seconds']=[data['time'][0],data['time'][-1]]
    text=json.dumps(report,indent=2,allow_nan=False)
    (opt.out/('window-clearance.json' if opt.recorded_window else 'clearance.json')).write_text(text+'\n')
    print(text)
    lower=report['projected_lower']
    motion=report['moving']
    minima=[min(g.values()) for g in lower.values()]
    ball='recorded_ball' if opt.recorded_window else 'candidate_ball'
    minima.extend([motion[ball]['lower'],motion['car_robot'],motion['car_walkers']])
    minima.extend(motion[k] for k in ('barrier','dogball') if motion[k] is not None)
    for name in ('person2','person3'):
        minima.extend(motion[name][k] for k in ('robot','other','each_other','ball','car'))
    if min(minima)<=0.:
        raise SystemExit('Nonpositive lower bound. Review the corresponding pair.')


if __name__=='__main__':
    main()
