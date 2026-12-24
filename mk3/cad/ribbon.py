"""Signed radial slider travel on the experimental Mk3 feed, in mm.

Run after probe_feed.py with its complete output as input.
The optional scalar archive is for comparison only. The physical checks
use the signed intervals of the new solution at the actual outlet angles.
"""
import argparse
import csv
from itertools import product
import json
import math
from pathlib import Path
import numpy as np

START, ROOT, END = 220.4, 238., 284.7
LIMITS = (-.40, 1.24)
RESERVE = .05
ASSY = .03
TEMP = 80e-6 * 60 * 40
MARGIN = RESERVE + ASSY + TEMP
KEYS = ('turn','y','shell','M','h')
ANGLES = {'L': -24., 'R': 198.}
# Roundoff guards in mm. Polygon inequalities bound discretisation,
# not IEEE roundoff, geometry uncertainty or interpolation error.
EPS = 1.e-10
N = 1024
GRID = np.linspace(START, END, 644)


def read(path):
    data = json.loads(Path(path).read_text())
    stations = np.array(data['stations'], float)
    if stations.shape != (87, 4) or not np.isfinite(stations).all():
        raise ValueError('bad station table')
    if 'rr' in data:
        rr = np.asarray(data['rr'],float)
        if rr.shape != (87,) or not np.allclose(rr,stations[:,:2].mean(1),atol=EPS,rtol=0.):
            raise ValueError('replay station radii inconsistent with endpoints')
    expect = {(t,y,s,m,h) for t,y,s,(m,h) in product(range(0,360,15),
              (107.5,130,142,155,190), ('nominal','softest shell'), ((35.7,.22),(39.7,.20)))}
    cases = {}
    for c in data['cases']:
        key = tuple(c[k] for k in KEYS)
        if key in cases or key not in expect:
            raise ValueError(('case key', key))
        cases[key] = c
        force = np.array(c['N'], float)
        if force.shape != (87,) or not np.isfinite(force).all():
            raise ValueError(('force data', key))
    if cases.keys() != expect:
        raise ValueError('incomplete 480-case matrix')
    return stations, cases


class Field:
    """Independent form of probe_interfaces.displacements on each linear interval."""
    def __init__(self, st):
        r = st[:,:2].mean(axis=1)
        self.angle = st[:,2]
        self.groups = []
        for lo,hi in ((250,262),(262,275),(275,290)):
            j = np.flatnonzero((lo <= r) & (r < hi))
            j = j[np.argsort(self.angle[j])]
            if len(j) != 29 or min(np.diff(self.angle[j])) <= 0:
                raise ValueError('unexpected row')
            self.groups.append(j)
        self.x = np.array([START, ROOT, *(r[j].mean() for j in self.groups), END])
        self.dx = np.diff(self.x)
        if not (254 < self.x[2] and self.x[4] < END):
            raise ValueError('ramp or pad outside assumed intervals')

    def slopes(self, c, angle, clip=True):
        t = math.radians(angle)
        def row(name):
            a = np.asarray(c[name], float)
            if a.shape != (87,) or not np.isfinite(a).all():
                raise ValueError('missing or nonfinite ' + name)
            if clip:
                a = np.maximum(0.,a)
            out = []
            for j in self.groups:
                if not self.angle[j[0]] <= t <= self.angle[j[-1]]:
                    raise ValueError('angular extrapolation')
                out.append(np.interp(t,self.angle[j],a[j]))
            return out
        m = row('metal')[0]
        b1,b2,b3 = row('bend')
        s0 = m/(self.x[2]-150)
        return np.array([s0,(b1-(ROOT-150)*s0)/self.dx[1],
                        (b2-b1)/self.dx[2],(b3-b2)/self.dx[3],0.])

    def proxy(self, slopes):
        y = np.r_[0., np.cumsum(slopes * self.dx)]
        return np.hypot(np.diff(GRID), np.diff(np.interp(GRID,self.x,y))).sum() - (END-START)


def polygon(n):
    """Cubic de Casteljau subarcs via endpoint derivatives on n equal t intervals."""
    t = np.linspace(0.,1.,n+1)
    y = (6.-4.*t)*t*t
    x = 12.*t-y
    v = 12.*t*(1.-t)
    a = np.array([np.diff(x), np.diff(y)])
    b = np.array([12.-v,v])/(3*n)
    return a, np.hstack((b[:,:-1], a-b[:,:-1]-b[:,1:], b[:,1:]))


CHORD, CONTROL = polygon(N)
def length(seg, p):
    x,y = seg
    return np.hypot(x,y-p*x).sum()


UNLOADED = length(CHORD,0.),length(CONTROL,0.)
# Smooth quadrature only selects evaluation points. Chords, controls and
# support lines independently enclose every reported stationary value.
T,W = np.polynomial.legendre.leggauss(24)
V = 3.*(1.-T*T)
U = 12.-V
W *= .5
REF = W @ np.hypot(U,V)


def travel(dx, slopes, rear):
    """Endpoints and global extrema on the proportional path lambda in [0,1].

    ds/dlambda has the sign of a nondecreasing function. The tangent at
    any trial lambda is a valid lower support for the convex length excess.
    """
    s = np.array(slopes)
    d = dx.copy()
    if rear:
        d[1] -= 10.
    c2 = s[0]**2

    def metrics(lam):
        p = lam*s
        h = np.hypot(1.,p)
        delta = d @ (h-1.)
        deriv = d @ (s*p/h)
        if rear:
            v = V-p[1]*U
            h = np.hypot(U,v)
            delta += W@h-REF
            deriv -= s[1] * (W@(U*v/h))
        return delta, deriv*(1.+c2*lam*lam)-delta*lam*c2

    def enclose(lam):
        p = lam*s
        h = np.hypot(1.,p)
        lo = hi = d @ (h-1.)
        deriv = d @ (s*p/h)
        if rear:
            x,y = CHORD
            v = y-p[1]*x
            h = np.hypot(x,v)
            lo += h.sum()-UNLOADED[1]
            hi += length(CONTROL,p[1])-UNLOADED[0]
            deriv -= s[1]*np.sum(x*v/h)
        return lo-EPS, hi+EPS, deriv

    def scale(lam):
        return math.sqrt(1.+c2*lam*lam)

    end,sign1 = metrics(1.)
    full_lo,full_hi,_ = enclose(1.)
    if metrics(0.)[1] >= 0.:
        lam = 0.
    elif sign1 <= 0.:
        lam = 1.
    else:
        a,b = 0.,1.
        for _ in range(45):
            m = (a+b)/2
            if metrics(m)[1] < 0.:
                a = m
            else:
                b = m
        lam = (a+b)/2
    lo,hi,b = enclose(lam)
    a = lo-b*lam
    points = [0.,1.]
    if a*c2 < b < 0.:
        points.append(b/(a*c2))
    min_lo = min((a+b*q)/scale(q) for q in points)-EPS
    min_hi = min(0.,hi/scale(lam))
    end_lo,end_hi = full_lo/scale(1.),full_hi/scale(1.)
    z = dict(delta=end, end=end/scale(1.), end_lo=end_lo, end_hi=end_hi,
             minimum=metrics(lam)[0]/scale(lam), at=lam, minimum_lo=min_lo,
             minimum_hi=min_hi, maximum=max(0.,end/scale(1.)),
             maximum_lo=max(0.,end_lo), maximum_hi=max(0.,end_hi))
    for k in ('end','minimum','maximum'):
        if not (z[k+'_lo'] <= z[k] <= z[k+'_hi'] and z[k+'_hi']-z[k+'_lo'] < 2e-6):
            raise ArithmeticError(('enclosure failed',k,z))
    if max(abs(min_lo),abs(end_hi)) >= ROOT-START:
        raise ValueError('slider leaves straight segment')
    return z


def archived_bounds(field, cases):
    inside = np.array([np.diff(GRID)[(GRID[:-1]>=a)&(GRID[1:]<=b)].sum()
                       for a,b in zip(field.x,field.x[1:])])
    ratio = max(field.dx[:-1]/inside[:-1])  # final interval has zero slope
    print('radii [mm]',field.x,'full cells [mm]',inside,'excess bound factor',ratio)
    print('unloaded ramp [mm]',tuple(map(float,UNLOADED)), 'Gauss estimate', REF)
    out = {}
    for side,bin_name in (('L','-24.0'),('R','-162.0')):
        q = np.array([c['stroke'][bin_name] for c in cases.values()],float)
        if not np.isfinite(q).all() or min(q) < -EPS:
            raise ValueError('invalid archived stroke')
        out[side] = q
        h = max(q)+EPS
        upper = h*ratio
        if side=='L':
            lower = np.maximum(q-EPS,0.)/(1.+(q+EPS)/inside[0])
            print('L peak [mm] in',max(lower),upper,'case at lower bound',list(cases)[lower.argmax()])
            print('L thermal scenario beyond +limit, certain/possible',
                  sum(lower>LIMITS[1]-MARGIN),sum((q+EPS)*ratio>LIMITS[1]-MARGIN))
            print('L minimum total stroke [mm] for scenario incl re-centering',max(lower)+2*MARGIN)
            print('L maximum abs temperature excursion at nominal zero [K], upper bound',
                  (LIMITS[1]-RESERVE-ASSY-max(lower))/(80e-6*60))
        else:
            P = math.sqrt((1.+h/inside[1])**2-1.)
            # Extra over flat proxy from translating all ramp slopes by -p.
            upper += length(CONTROL,-P)-UNLOADED[0]-10.*(math.hypot(1.,P)-1.)
            # A global lower support for the signed increment over [238,R1].
            p = .104779
            x,y = CHORD
            v = y-p*x
            a = np.hypot(x,v)
            d = field.dx[1]-10.
            lo = d*(math.hypot(1.,p)-1.)+a.sum()-UNLOADED[1]
            grad = d*p/math.hypot(1.,p)-np.sum(x*v/a)
            floor = lo-grad*p-abs(grad)*P
            print('R all proportional strokes [mm] within',floor-EPS,upper+EPS,
                  'ramp slope abs bound',P)
            # Sufficient condition only. Clipping guarantees bend(R1)>=0.
            m = 1.
            bound = m*(ROOT-150.)/(field.dx[1]*(field.x[2]-150.))
            print('R conditional upper [mm] if first row metal <= 1 mm',
                  h*ratio+length(CONTROL,-bound)-UNLOADED[0]-10.*(math.hypot(1.,bound)-1.)+EPS)
    return out


def guide_test(field, slopes, rear, radius=10.):
    """Necessary half-height to round corners within a vertical guide bore.

    Only interior knots with straight runs on both sides. A lower bound
    below 0.04 mm cannot demonstrate feasibility.
    """
    tests = []
    x = field.x
    for i in (1,2,3):
        left = max(225.,x[i-1])
        right = min(282.7,x[i+1])
        if rear and i==1:
            right=244.
        if rear and i==2:
            left=254.
        # Reflect in y as needed to reduce to a valley.
        m,n = -slopes[i-1],-slopes[i]
        if m > n:
            m,n = -m,-n
        a,b = math.atan(m),math.atan(n)
        t = (a+b)/2.
        bound = []
        for angle,span,sign in ((a,x[i]-left,-1.),(b,right-x[i],1.)):
            u = sign*math.sin(t)
            length = min(span, radius*(sign*math.sin(angle)-u))
            allowed = radius*(math.cos(t)-math.sqrt(max(0.,1.-(u+length/radius)**2)))
            bound.append((length*sign*math.tan(angle)-allowed)/2.)
        tests.append((max(0.,min(bound)),x[i],math.degrees(b-a)))
    return max(tests)


def summary(rows, mode, side):
    use = [z for z in rows if z['mode']==mode and z['side']==side]
    print('\n',mode, side, len(use),'cases')
    for key,fn in (('minimum',min),('maximum',max)):
        print('global',key,'interval [mm]',fn(z[key+'_lo'] for z in use),
              fn(z[key+'_hi'] for z in use))
    for key,fn in (('minimum',min),('maximum',max),('required_half_gap',max)):
        z = fn(use,key=lambda z:z[key])
        print(key,z[key],tuple(z[k] for k in KEYS),
              'lambda',z['at'] if key=='minimum' else 1.,
              'r, angle jump deg' if key=='required_half_gap' else 'full stroke interval',
              (z['knot'],z['jump_deg']) if key=='required_half_gap' else (z['end_lo'],z['end_hi']))
    print('negative at full / negative along path / guide witness',
          sum(z['end_hi'] < 0 for z in use),sum(z['minimum_hi'] < 0 for z in use),
          sum(z['required_half_gap'] > .04+EPS for z in use))
    for allowance in (0., RESERVE, MARGIN):
        lo,hi = LIMITS[0]+allowance,LIMITS[1]-allowance
        below = [z for z in use if z['minimum_hi']<lo]
        above = [z for z in use if z['maximum_lo']>hi]
        unsure = [z for z in use if z['minimum_lo']<lo<=z['minimum_hi']
                  or z['maximum_lo']<=hi<z['maximum_hi']]
        print('window',lo,hi,'failed lower / upper / ambiguous',
              len(below),len(above),len(unsure))
    print('required width incl scenario allowances [mm]',
          max(z['maximum_hi'] for z in use)-min(z['minimum_lo'] for z in use)+2*MARGIN)
    print('thermal excursion after assembly and reserve at nominal zero [K], lower estimate',
          (min(LIMITS[1]-max(z['maximum_hi'] for z in use),
               min(z['minimum_lo'] for z in use)-LIMITS[0])-RESERVE-ASSY)/(80e-6*60))


def replay(st, cases, replay_path, out):
    st2,new = read(replay_path)
    field = Field(st2)
    station_error = abs(st2-st).max()
    force_error = max(abs(np.array(z['N'])-cases[k]['N']).max() for k,z in new.items())
    print('replay station max abs difference',station_error)
    print('replay max force difference',force_error)
    rows = []
    for mode in ('bin','outlet','unclipped'):
        for side in ('L','R'):
            angle = ANGLES[side] if side=='L' or mode=='bin' else 197.8
            bin_name = '-24.0' if side=='L' else '-162.0'
            for k,c in new.items():
                slopes = field.slopes(c,angle,clip=mode!='unclipped')
                proxy = field.proxy(slopes)
                z = travel(field.dx,slopes,side=='R')
                gap,r,jump = guide_test(field,slopes,side=='R')
                old = cases[k]['stroke'][bin_name] if 'stroke' in cases[k] else None
                if mode=='bin' and 'stroke' in c and abs(proxy-c['stroke'][bin_name])>EPS:
                    raise ValueError(('replay proxy disagreement',k,side,proxy,c['stroke']))
                rows.append(dict(zip(KEYS,k),side=side,mode=mode,angle=angle,
                                 proxy=proxy,archive_proxy=old,required_half_gap=gap,
                                 knot=r,jump_deg=jump,**{'s'+str(j):v for j,v in enumerate(slopes)},**z))
            summary(rows,mode,side)
    if all(z['archive_proxy'] is not None for z in rows):
        error = max(abs(z['proxy']-z['archive_proxy']) for z in rows if z['mode']=='bin')
        print('largest archived stroke residual [mm]',error)
        if station_error>EPS or force_error>1.e-6 or error>EPS:
            print('WARNING replay differs from archived stations, loads or proxies. Keep results separate.')
    print('largest interval width [mm]',max(z[k+'_hi']-z[k+'_lo']
             for k in ('end','minimum','maximum') for z in rows))
    if out:
        with Path(out).open('w',newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
    return rows


def travel_failures(rows):
    """Count cases outside the usable interval, including unresolved endpoints."""
    lo, hi = LIMITS[0]+MARGIN, LIMITS[1]-MARGIN
    actual = [z for z in rows if z['mode']=='outlet']
    if any(sum(z['side']==side for z in actual)!=480 for side in ('L','R')):
        raise ValueError('incomplete travel results')
    return sum(not (lo <= z['minimum_lo'] <= z['maximum_hi'] <= hi)
               for z in actual)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fields',type=Path)
    parser.add_argument('--archive',type=Path)
    parser.add_argument('--out',type=Path)
    args = parser.parse_args()
    st,cases = read(args.archive or args.fields)
    if args.archive:
        archived_bounds(Field(st),cases)
    rows = replay(st,cases,args.fields,args.out)
    bad = travel_failures(rows)
    print('outlet travel failures or unresolved cases',bad,'of 960')
    raise SystemExit(int(bad>0))
