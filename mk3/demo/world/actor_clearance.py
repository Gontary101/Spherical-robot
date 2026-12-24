"""Causal aisle traffic for play.Stage and a separate recorded-round diagnostic."""
from pathlib import Path
import gzip
import math
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
if 'play' not in sys.modules:
    sys.path[:0] = [str(HERE.parents[1] / 'autonomy'), str(HERE.parent), str(HERE)]


def extract(path, *, window=False):
    """Stream ordered numeric columns from compact JSON, avoiding the point-cloud allocation."""
    with (gzip.open if path.suffix=='.gz' else open)(path, 'rb') as f:
        buf = f.read(2048)
        if b'"hz":60,' not in buf or b'"mission":"daily_round"' not in buf:
            raise ValueError('expected 60 Hz daily_round compact recorder')
        def table(start, end=b']'):
            nonlocal buf
            while start not in buf:
                block = f.read(4<<20)
                if not block:
                    raise ValueError('missing key '+repr(start))
                buf = buf[-len(start):]+block
            buf = buf.split(start,1)[1]
            blocks = []
            while end not in buf:
                blocks.append(buf[:-len(end)])
                part = f.read(4<<20)
                if not part or len(blocks)>10:
                    raise ValueError('invalid column '+repr(start))
                buf = buf[-len(end):]+part
            last,buf = buf.split(end,1)
            blocks.append(last)
            vals=np.fromstring(b''.join(blocks).translate(None,b'[]'),sep=',')
            if not np.isfinite(vals).all():
                raise ValueError('nonfinite column')
            return vals
        out = dict(base=table(b'"bodies":{"base":[').reshape(-1,7),
                   time=table(b'"t":['),people=table(b'"people":[[[',b']]]').reshape(-1,11,5))
        for name in ('chair00','chair01','chair10','chair11','chair20','chair21','chair30','chair31','ball0'):
            out[name] = table(b'"'+name.encode()+b'":[').reshape(-1,7)
        n = len(out['time'])
        if window and len(out['ball0'])==1:
            out['ball0']=np.repeat(out['ball0'],n,axis=0)
        if n<2 or any(len(v)!=n for k,v in out.items() if not k.startswith('chair')):
            raise ValueError('inconsistent numeric telemetry columns')
        if not window and n!=83220:
            raise ValueError('expected full 83,220 frame round')
        if any(len(v)!=1 for k,v in out.items() if k.startswith('chair')):
            raise ValueError('this study expects static recorded chair poses')
        if not (np.diff(out['time'])>0).all():
            raise ValueError('non-increasing record clock')
        return out


def rounded(points, radius=.95):
    """Piecewise line and circular fillets. Arc chords at most 4 mm."""
    p=np.asarray(points,float)
    out=[p[0]]
    stations=[0]
    for start,corner,end in zip(p,p[1:],p[2:]):
        u=corner-start
        v=end-corner
        la,lb=np.linalg.norm(u),np.linalg.norm(v)
        u,v=u/la,v/lb
        turn=math.atan2(u[0]*v[1]-u[1]*v[0],u@v)
        r=min(radius,.47*min(la,lb)/math.tan(abs(turn)/2.))
        d=r*math.tan(abs(turn)/2.)
        n=math.copysign(r,turn)*np.array([-u[1],u[0]])
        c=corner-d*u+n
        t=np.linspace(0.,turn,1+2*math.ceil(abs(turn)*r/.008))
        arc=c-n*np.cos(t[:,None])-np.array([-n[1],n[0]])*np.sin(t[:,None])
        stations.append(len(out)+len(arc)//2)
        out.extend(arc)
    stations.append(len(out))
    out.append(p[-1])
    path=np.array(out)
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
    return path,s,s[stations]


class Walker:
    """Travel the marked path back and forth. Reserve its shared ends before entering."""
    def __init__(self, spec):
        self.name=spec['name']
        if self.name not in ('person2','person3'):
            raise ValueError(self.name)
        self.path,self.arc,self.stops=rounded(spec['path'])
        self.s,self.speed,self.sign=0.,0.,1
        self.vmax=spec['v']
        self.end=self.arc[-1]
        self.pause=spec['wait']
        self.held=0.
        self.reserved=False
        self.trips=0
        self.join=None

    @classmethod
    def from_live(cls, spec, state, original):
        """Join at current progress, preserving direction, pause and initial velocity.

        A legacy loop reverses its list of waypoints at each destination.
        No legacy actor position is overwritten during activation.
        """
        path=np.asarray(spec['path'])
        if np.array_equal(path,original):
            sign=1
        elif np.array_equal(path[::-1],original):
            sign=-1
        else:
            raise ValueError('unexpected path for '+spec['name'])
        w=cls(dict(spec,path=original))
        w.sign=sign
        w.pause=max(0.,state['wait'])
        d=np.diff(w.path,axis=0)
        ds=np.diff(w.arc)
        f=np.clip(((state['p']-w.path[:-1])*d).sum(1)/ds**2,0.,1.)
        delta=state['p']-(w.path[:-1]+f[:,None]*d)
        i=np.linalg.norm(delta,axis=1).argmin()
        w.s=w.arc[i]+f[i]*ds[i]
        tangent=d[i]/ds[i]
        v=state['v']
        # A legacy walker can approach a waypoint at full speed. Limit
        # progress to what can stop on the curve, carrying the residual
        # velocity in the continuous join instead of jumping to rest.
        upper=min(w.vmax,math.sqrt(2.4*max(0.,w.end-w.s)))
        lower=-min(w.vmax,math.sqrt(2.4*max(0.,w.s)))
        w.speed=float(np.clip(v@tangent,lower,upper))
        if w.pause:
            w.speed=0.
        # Already committed beyond a priority gate. Complete the spur.
        w.reserved=((w.name=='person3' and sign==1 and w.s>w.stops[-2])
                    or (w.name=='person2' and sign==-1 and w.s<w.stops[1]))
        if np.linalg.norm(delta[i])>1.e-10 or np.linalg.norm(v-w.speed*tangent)>1.e-10:
            w.join=(delta[i],v-w.speed*tangent,0.)
        return w

    def position(self):
        p=np.array([np.interp(self.s,self.arc,z) for z in self.path.T])
        if self.join is not None:
            # Hermite correction from legacy position and velocity to the
            # new route. Do not advance it while the walker is paused.
            offset,dv,t=self.join
            u=t/1.5
            p+=(1.-u)**2*((1.+2.*u)*offset+t*dv)
        return p

    def step(self,dt,robot,other):
        """Bound the Cartesian chord even during a join from a legacy path.

        The transient Hermite offset contributes velocity of its own.
        Reparameterize the complete step in time when necessary. Keep the
        feasible end of a bracket, so a nonmonotone chord is safe as well.
        Integrator state and position always correspond to the same time.
        """
        if self.join is None or self.pause>0.:
            return self._advance(dt,robot,other)
        origin=self.position()
        initial=vars(self).copy()
        p=self._advance(dt,robot,other)
        budget=self.vmax*dt
        if math.dist(p,origin)<=budget:
            return p
        lo,hi=0.,dt
        safe=initial
        for _ in range(32):
            mid=(lo+hi)/2.
            vars(self).update(initial)
            trial=self._advance(mid,robot,other)
            if math.dist(trial,origin)<=budget:
                lo=mid
                safe=vars(self).copy()
            else:
                hi=mid
        vars(self).update(safe)
        return self.position()

    def _advance(self,dt,robot,other):
        if self.pause>0.:
            self.pause-=dt
            return self.position()
        if self.join is not None:
            offset,dv,t=self.join
            self.join=(offset,dv,t+dt) if t+dt<1.5 else None
        target=self.end if self.sign==1 else 0.
        if self.name=='person3':
            # Person 2 has priority on the approach to the common end.
            # Enter when that person is on the far side of the terrace.
            gate=self.stops[-2]
            if self.sign==1 and not self.reserved:
                if self.s>=gate-.05 and other[0]>16. and other[1]<-6.4:
                    self.reserved=True
                else:
                    target=gate
            # Single-file aisle. Wait beyond the corner. If the robot
            # arrives late, back out of the aisle along the entry line.
            entry=self.stops[1]-1.9
            leave=self.stops[3]+1.9
            busy=11.15<robot[0]<16.45 and .68<robot[1]<3.85
            self.held=1. if busy else max(0.,self.held-dt)
            if self.held:
                if self.sign==1 and self.s<self.stops[3]+.15:
                    target=entry
                elif self.sign==-1 and self.s>self.stops[1]-.15:
                    target=leave
        else:
            # At the south end Person 4 has priority. Only enter the spur
            # once Person 4 is well to the north.
            gate=self.stops[1]
            if self.sign==-1 and not self.reserved:
                if self.s<=gate+.05 and other[1]>5.:
                    self.reserved=True
                else:
                    target=gate

            # Yield before the east corner when the robot is in the
            # transverse lane. Hold the queue outside the straight aisle.
            busy=11.<robot[0]<17.75 and -3.2<robot[1]<-.2
            self.held=1. if busy else max(0.,self.held-dt)
            if self.held:
                if self.sign==1 and self.s<self.stops[3]:
                    target=self.stops[3]-1.9
                elif self.sign==-1 and self.s>self.stops[3]:
                    target=self.stops[3]+3.6

        # Trapezoidal velocity integration. Reserve braking distance at the
        # next state. For a late reversal allow time and room to decelerate.
        delta=target-self.s
        sg=1 if delta>=0 else -1
        accel=1.2
        dv=accel*dt
        top=self.vmax if sg==self.sign else .7
        safe=math.sqrt(max(0.,dv*dv/4.+2.*accel*abs(delta)-dv*self.speed*sg))-dv/2.
        want=sg*max(0.,min(top,safe))
        new=min(self.speed+dv,max(self.speed-dv,want))
        displacement=.5*dt*(self.speed+new)
        if abs(new)<1.e-12 and abs(self.speed)<=dv+1.e-10 and sg*displacement>=abs(delta):
            displacement=delta  # stopping part-way through this update
        self.s+=displacement
        self.speed=new
        if not -1.e-7<=self.s<=self.end+1.e-7:
            raise ValueError(('departure from path',self.s,self.end,self.speed,new,delta))
        if abs(self.s-target)<1.e-9 and abs(new)<1.e-9 and target in (0.,self.end):
            self.sign*=-1
            self.pause=3.
            self.reserved=False
            self.trips+=1
        return self.position()


def trial(data):
    """Two walkers react to the recorded robot and Person 4, car follows original drive law."""
    import play
    specs=play.Stage({},[],True,key='daily_round 0').actors.specs
    if [specs[i]['name'] for i in (2,3,4,8)]!=['person2','person3','person4','car']:
        raise ValueError('actor order changed')
    walkers=[Walker(specs[j]) for j in (2,3)]
    driver=play.Actors([specs[8]],key='daily_round 0')
    driver.specs[0]['path'][1][1]=-5.
    times=data['time']
    dt=.02
    clock=np.arange(math.ceil(times[-1]/dt)+1)*dt
    def grid(arr):
        return np.array([np.interp(clock,times,v) for v in arr.T]).T
    robot=grid(data['base'][:,:2])
    visitor=grid(data['people'][:,4,:2])
    start=times[np.flatnonzero(data['people'][:,8,2]>-10.)[0]]
    begin=math.floor(start/dt)
    cars=np.full((len(clock),2),np.nan)
    people=np.empty((len(clock),2,2))
    speeds=np.empty((len(clock),2))
    for k,r in enumerate(robot):
        # Record at the start of each interval. Step using current observations.
        for j,walker in enumerate(walkers):
            people[k,j]=walker.position()
            speeds[k,j]=walker.speed
        if k==begin:
            driver.enter('car',v=np.array([0.,6.]))
        if k>=begin:
            cars[k]=driver.dyn[0]['p']
            driver.step(dt,r)
        walkers[0].step(dt,r,visitor[k])
        walkers[1].step(dt,r,people[k,0])
    return dict(clock=clock,walk=people,speeds=speeds,car=cars,trips=[w.trips for w in walkers])
