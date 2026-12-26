"""Offline stereo sound design for the 3,043-frame development cut only.

All source material is from Sound. Mix licensed local takes only. No synthesis,
no video rendering, no release authorization. See handoff/soundtrack.md.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.ndimage import gaussian_filter1d
from scipy.signal import butter, sosfilt
from scipy.spatial.transform import Rotation

import filmspec as fs
from preflight import planned

HZ, FPS, FRAMES = 48000, 24, 3043
N = FRAMES * (HZ // FPS)
SOURCES = ("mechanism", "contact", "places", "gears", "street", "rolling", "contactskin", "workbench", "contactpatch")


def samples(t):
    return round(HZ*t)


def db(gain):
    return 10**(gain/20)


def timeline(directory):
    fs.REC = str(directory.resolve())
    fs._recs.clear()
    F = fs.plan()
    if F["fps"] != FPS:
        raise ValueError("frame rate changed, re-spot the sound")
    rows = planned(F, set(), {p.stem for p in directory.glob('*.json')})
    cursor = 0
    for s in rows:
        s['start'] = cursor
        cursor += s['n']
        s.setdefault('speed', 1.)
        s.setdefault('from', 0.)
        s['camera'] = fs.numbers(s['camera'])
        if s['source'] == 'missing':
            if s['id'] != 'lane':
                raise ValueError(f"missing shot {s['id']}")
            continue
        if isinstance(s['from'], dict):
            s['from'] = fs.when(fs.rec(s['rec']), s['from'])
            if s['from'] is None:
                raise ValueError(s['id'])
    if cursor != FRAMES or [s['id'] for s in rows] != (
            'r_parts r_assembly r_drive r_arm r_pack r_clear r_section home wide zebra '
            'kerb_low people sense rolling ramp stairs push getup cafe desk lane end').split():
        raise ValueError("picture changed, re-spot the sound")
    if [s['n'] for s in rows] != [72,216,53,62,58,86,60,120,156,192,96,168,120,
                                  384,192,240,96,163,144,149,144,72]:
        raise ValueError("shot lengths changed, re-spot the sound")
    return F, {s['id']: s for s in rows}


def rates(r):
    # Differencing relative quaternions avoids wrap discontinuities and excludes chassis pitch.
    def rot(name):
        return Rotation.from_quat(r['B'][name][:, [4, 5, 6, 3]])
    base = rot('base').inv()
    out = []
    for name in ('wheelL', 'wheelR', 'armF', 'armR'):
        joint = base * rot(name)
        w = (joint[:-1].inv()*joint[1:]).magnitude()*r['hz']
        out.append(np.r_[w, w[-1]])
    return np.array(out).T


def ramp(n, seconds):
    return np.minimum(1., np.arange(n)/max(1, samples(seconds)))


def spread(x, pan):
    p = np.clip(pan, -.85, .85)
    return x*np.stack((np.sqrt(1-p), np.sqrt(1+p)), axis=-1)


def loop(source, indices):
    """Equal-power overlap for changing the length of steady field recordings."""
    width = min(samples(.23), len(source)//5)
    length = len(source)-width
    joined = source[:length].copy()
    a = np.linspace(0, np.pi/2, width)[:, None]
    joined[:width] = source[length:]*np.cos(a)+joined[:width]*np.sin(a)
    k = (indices+width) % length
    i = k.astype(int)
    return joined[i]+(joined[(i+1) % length]-joined[i])*(k-i)[:, None]


SOUND_SPEED = 343.2  # m/s, 20 °C


def shop_paths():
    """Image sources for a fixed room mic in the workshop (studio.build).

    Return delay relative to direct sound, amplitude ratio, and horizontal
    bearing. Six first reflections and the three opposite surface pairs.
    The mic is on the camera side of the workshop bench. Coefficients are
    mix decisions, not measurements of the workshop materials.
    """
    src = np.array([0.,0.,.77])
    mic = np.array([-1.45,-1.75,1.30])
    line = src-mic
    direct = np.linalg.norm(line)
    right = np.cross(line,[0,0,1.])
    right /= np.linalg.norm(right)
    bounds = ((-5.,4.6),(-5.,5.),(0.,4.2))
    for axis,(lo,hi) in enumerate(bounds):
        for order,offsets in ((1,(2*lo-src[axis],2*hi-src[axis])),
                              (2,(src[axis]-2*(hi-lo),src[axis]+2*(hi-lo)))):
            for offset in offsets:
                image = src.copy()
                image[axis] = offset
                vec = image-mic
                d = np.linalg.norm(vec)
                gain = .56**order * direct/d
                if axis == 2 and offset < 0:
                    gain *= .38  # short path, avoid combing the board
                yield (d-direct)/SOUND_SPEED,gain,float(right @ vec/d)


def emission_samples(n, distance):
    """Retarded source time using ranges sampled at the picture frame rate.

    This is the first-order small Mach number approximation for a moving
    camera. The slope of the inverse map is the playback rate for Doppler.
    """
    t = np.arange(len(distance))*(HZ/FPS)
    arrival = t+distance*(HZ/SOUND_SPEED)
    if np.any(~np.isfinite(arrival)) or np.any(distance < 0) or np.any(np.diff(arrival) <= 0):
        raise ValueError('invalid acoustic path')
    return np.interp(np.arange(n),np.r_[arrival,n+arrival[-1]-t[-1]],
                     np.r_[t,n],left=-1.)


def stair_events(data, start, end):
    """Pool simultaneous contact points before time gating.

    Sound the first normal load after genuine free flight and the first
    compression on a *new* horizontal tread. Count the two tyres as one
    axle. Exclude tiny solver chatter and transfers between paving tiles.
    """
    dt = float(np.asarray(data['dt']).item())
    n, names = len(data['phase']),data['names']
    rows = data['contact']
    if dt <= 0 or dt > .005 or not np.isfinite(rows).all():
        raise ValueError('invalid contact trace')
    p = rows[rows[:,13]>0]
    idx = p[:,0].astype(int)
    actor, ground = names[p[:,1].astype(int)],names[p[:,2].astype(int)]
    if not len(idx) or min(idx)<0 or max(idx)>=n or not 0 <= start < end <= n*dt+1e-9:
        raise ValueError('shot outside the solver trace')
    prefix = {a: np.char.startswith(names,a)[p[:,1].astype(int)]
              for a in ('wheel','tipF','tipR')}
    events = []
    def strikes(label,mask,once=False):
        f = np.bincount(idx[mask],weights=p[mask,13],minlength=n)
        active = f>0
        edges = np.flatnonzero(active & ~np.r_[False,active[:-1]])
        for i in edges:
            if i==0 or not start<=i*dt<end:
                continue
            if np.any(active[max(0,i-round(.100/dt)):i]):
                continue
            q = f[i:i+round(.040/dt)]
            impulse = dt*float(q.sum())
            if impulse < .22:
                continue
            events.append(dict(carrier=label,source_s=float(i*dt),solver_index=int(i),
                               peak_N=float(q.max()),impulse_Ns=impulse))
            if once:
                break
    strikes('front',prefix['tipF'])
    strikes('rear',prefix['tipR'])
    strikes('wheels',prefix['wheel'])
    for face in np.unique(ground[prefix['wheel']]):
        if face.startswith('stair') and face.endswith('_t'):
            strikes('tread',prefix['wheel'] & (ground==face),True)
    return sorted(events,key=lambda e:e['source_s'])


def battery_seat(shot):
    """First zero in the pack travel curve. The camera reaches its end at n-1."""
    knots = np.asarray(shot['show']['way']['k'], dtype=float)
    u, way = knots.T
    i = np.flatnonzero(way == 0)
    if (not len(i) or not i[0] or u[0] != 0 or u[-1] != 1 or not np.all(np.diff(u) > 0)
            or not np.all(np.diff(way) <= 0) or not np.all(way[i[0]:] == 0)):
        raise ValueError('re-spot the battery insertion')
    return (shot['start'] + u[i[0]]*(shot['n']-1))/FPS


def wheel_seat(events):
    """Only combine the two tyre arrivals when the solver reports one landing."""
    wheels = {k: v for k,v in events.items() if k.startswith('touch/wheel')}
    if ({k.split(' / ')[0] for k in wheels} != {'touch/wheelL','touch/wheelR'}
            or len(wheels) != 2 or len({v['sample'] for v in wheels.values()}) != 1
            or len({v['physics_s'] for v in wheels.values()}) != 1):
        raise ValueError('re-spot wheel touchdown')
    return next(iter(wheels))


def assembly(shots):
    """Rebuild the cue sheet from the selected studio cut, CAD proof and unfold take."""
    from tools.assembly_events import catalogue
    script = Path(os.environ.get('FILM') or Path(fs.HERE)/'film.json')
    cut = Path(fs.HERE)/json.loads(script.read_bytes())['robot']['file']
    result = catalogue(cut, Path(fs.REC)/'unfold.json')
    shot = shots['r_assembly']
    key = ('audio_hz','fps','start','count')
    if tuple(result[k] for k in key) != (HZ,FPS,shot['start'],shot['n']):
        raise ValueError('assembly and mix use different clocks')
    return result


class Mix:
    def __init__(self, src, shots, score='gravity', stair_raw=None):
        self.perspective = {}
        self.stair_raw = stair_raw
        self.score = score
        self.x, self.shots, self.events, self.hashes = {}, shots, [], {}
        for name in (*SOURCES, score):
            path = src / (name+'.wav')
            self.hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
            rate, wav = wavfile.read(path)
            if rate != HZ or wav.ndim != 2 or wav.shape[1] != 2 or wav.dtype != np.int16:
                raise ValueError(path)
            self.x[name] = wav.astype('f')/32768
        if not N <= len(self.x[score]) <= N + samples(.05):
            raise ValueError('score duration and shot list differ')
        self.bus = {k: np.zeros((N, 2), 'f') for k in ('music', 'air', 'drive', 'foley')}

    def clip(self, track, name, start, end, at, gain, pan=0., fade=.008, speed=1., anchor=None):
        """Place an existing sound by the measured transient, not the clip boundary."""
        j = samples(at)
        if anchor is not None:
            j -= round((samples(anchor)-samples(start))/speed)
        raw = self.x[name][samples(start):samples(end)]
        k = np.arange(0, len(raw)-1, speed)
        i = k.astype(int)
        x = raw[i]+(raw[i+1]-raw[i])*(k-i)[:, None]
        env = ramp(len(x), fade)
        x = spread(x, pan)*db(gain)*(env*env[::-1])[:, None]
        count = min(N, j+len(x))-max(0, j)
        if count <= 0:
            raise ValueError(at)
        self.bus[track][max(0,j):max(0,j)+count] += x[max(0,-j):max(0,-j)+count]
        self.events.append(dict(bus=track, source=name, at=round(at, 6), anchor=anchor,
                                sample=samples(at), gain_db=gain, playback=speed))

    def bed(self, name, start, stop, a, b, gain, fade):
        i, j = samples(a), min(samples(b), N)
        env = ramp(j-i, fade)
        x = loop(self.x[name][samples(start):samples(stop)], np.arange(j-i))
        self.bus['air'][i:j] += x*(db(gain)*env*env[::-1])[:, None]

    def music(self):
        # Automation is in picture time. Leave the score's own caesuras intact.
        # Gain crossfades about scene changes, under wheel / strut contacts and
        # on the very exposed solo at the end. No pitch or tempo changes.
        points = [(0,-1),(2,-1),(3,4),(10.8,4),(11.95,-2),(18,-2),(22,-2.5),
                  (26,-1),(30,-2),(36,-2),(41,-2),(43,0),(44.8,-1),(48,1),
                  (53,1),(55.5,-1.7),(58,-2),(60,-1),(61,-2),(63.4,-3.3),(65.5,-4.5),(67.5,-4.8),
                  (69.5,-3.8),(71,-1.5),(74,0),(77,0),(82,0),(84.6,-1.3),
                  (90,-1.1),(92.3,0),(93,0),(94.35,-4),(95,-10),(96.8,-10),
                  (98.55,-4),(100.45,3.8),(104,3.8),(105.7,0),(111,-.5),
                  (116,-1.3),(121,-1),(123.7,-1),(124,4),(126.8,4)]
        a, b = np.array(points).T
        x = self.bus['music']
        for i in range(0, N, HZ):
            k = slice(i, min(i+HZ,N))
            gain = np.interp(np.arange(i, min(i+HZ,N))/HZ,a,b)
            x[k] = self.x[self.score][k]*db(gain)[:,None]

    def locations(self):
        self.bed('places', 3.7, 9.6, 0, 30.68, 20, .62)
        self.bed('places', 10.8, 31.7, 29.84, 55.96, 25, .65)
        self.bed('places', 17., 31.3, 55.44, 77.32, 24, .65)
        self.bed('places', 18., 31.5, 76.34, 96.12, 24, .6)
        self.bed('places', 11., 28.5, 95., 106.3, 20, .75)
        self.clip('air','places',32,40,36.98,14,fade=.38)
        self.clip('air','street',.05,6.65,48.76,21,fade=.38)
        self.clip('air','street',7.,12.45,31.7,16,fade=.42)
        self.clip('air','places',40.4,46.6,105.38,26,fade=.42)
        self.bed('places',46.8,51.65,111.18,118.06,22,.55)
        self.clip('air','street',12.15,17.92,117.86,23,fade=.46)
        self.bed('places',18.5,26,117.5,124.02,23,.46)
        self.bed('places',5.3,9,123.42,FRAMES/FPS,21,.37)

    def bench(self):
        # The opening table is a sound montage. For the moving build,
        # spot a sparse selection of the actual seating and latch times.
        self.clip('foley','workbench',.1,2.77,.35,9,-.15,fade=.04)
        sheet = assembly(self.shots)
        self.assembly = sheet['sources']
        events = sheet['events']

        def seat(name, source, peak, before, after, db_gain, pan, speed=1., fade=.008):
            row = events[name]
            if samples(row['film_s']) != row['sample']:
                raise ValueError(name)
            self.clip('foley', source, peak-before, peak+after, row['film_s'],
                      db_gain, pan, speed=speed, fade=fade, anchor=peak)
            self.events[-1].update(shot='r_assembly', cue=name, plan_s=row['plan_s'])

        seat('unit/deck with glued parts (initial slide)', 'workbench',5.425,1.425,.455,4,.21,fade=.04)
        for label, peak, level, pan, speed in [
                ('piece/rack',.174,-14,-.12,.89), ('piece/pinion',.809,-17,-.12,1.),
                ('piece/arm_ring_F',1.650,-17,.16,.95), ('piece/arm_act_R',2.276,-21,-.19,1.08),
                ('piece/drawer_face_F',3.054,-14,.16,.89), ('unit/computer lid',3.642,-12,.22,1.),
                ('piece/dcdc24',.174,-16,-.05,.95), ('unit/battery pack L',.809,-14,.24,.92),
                ('unit/belt panel R',1.650,-20,-.26,1.), ('screw/cap_R0',3.642,-15,-.17,1.08)]:
            seat(label,'contact',peak,.065,.245,level,pan,speed)
        seat('unit/hemisphere L','contactskin',3.033,.14,.38,-4,.25,.97)
        seat('unit/hemisphere R','contactskin',3.033,.14,.38,-4,-.23,.90)
        seat('unit/front drawer','workbench',16.645,.42,.18,0,.14,1.38)
        seat('locked/front drawer','contact',5.398,.076,.20,-12,.14,1.03)
        seat('unit/rear drawer','workbench',16.645,.36,.19,-2,-.14,1.25)
        seat('locked/rear drawer','contact',6.477,.096,.23,-13,-.14,1.11)
        seat('arm-stowed/R','contactskin',9.068,.06,.15,1,-.18,.88)
        seat('arm-stowed/F','contactskin',6.185,.06,.14,1,.18,1.04)
        # One common, weighty landing. End before the unrelated second knock.
        tyre = wheel_seat(events)
        seat(tyre,'workbench',18.231,.245,.147,1,0.,.94,fade=.018)
        self.events[-1].update(physics_s=events[tyre]['physics_s'],
                               pairs=[k[6:] for k in events if k.startswith('touch/wheel')])
        self.clip('drive','mechanism',.48,3.22,11.98,17,-.2,fade=.12,speed=1.19)
        self.clip('drive','gears',.91,4.84,14.24,7,.18,fade=.07,speed=1.6)
        self.clip('foley','contact',17.48,18.14,17.04,12,-.2,speed=.62,fade=.08)
        pack = self.shots['r_pack']
        lock = battery_seat(pack)
        self.clip('foley','workbench',12.,14.41,lock,-3,.08,speed=1.1,anchor=13.904)
        self.events[-1].update(shot='r_pack',cue='battery seated')
        self.clip('drive','mechanism',7.23,8.35,18.06,4,-.14,speed=.91,fade=.08)
        self.clip('drive','gears',6.56,9.23,22.94,4,-.1,fade=.12,speed=1.19)

    def motion(self, F, s):
        name = s['id']
        r = fs.shot_rec(s)
        a = s['start']*(HZ//FPS)
        n = s['n']*(HZ//FPS)
        t = fs.rec_time(F,s,np.arange(s['n']))
        idx = np.clip(np.round(t*r['hz']).astype(int),0,len(r['v'])-1)
        w = rates(r)[idx]
        tau = np.abs(np.array(r['tau'])[idx])
        dist, pan = [], []
        for k,j in enumerate(idx):
            camera = fs.camera(F,s,k)
            pos = r['B']['base'][j,:3]
            dist.append(np.linalg.norm(pos-camera['pos']))
            pan.append(np.clip((fs.project(camera,F,pos)[0][0,0]/F['width']-.5)*1.5,-.6,.6))
        # Smooth the picture-rate envelopes, including camera perspective.
        def curve(values):
            return np.interp(np.arange(n)*FPS/HZ,np.arange(len(t)),gaussian_filter1d(values,1.3))
        distance = curve(np.array(dist))
        screen = curve(np.array(pan))
        self.perspective[name] = np.array(dist), np.array(pan)
        # Interpolate source time against arrival time, once. This accounts
        # for range delay and radial Doppler, including a moving listener.
        emitted = emission_samples(n, np.asarray(dist))
        fade = ramp(n,.068)
        attenuation = fade*fade[::-1]*np.clip(1.7/np.maximum(.45,distance),.15,1.34)
        for sample,lo,hi,omega,power,level,side in [
             ('mechanism',1.2,4.83,w[:,:2].mean(1),tau[:,:2].mean(1),21,0),
             ('mechanism',12.5,17.1,np.abs(np.array(r['v'])[idx])*4,tau[:,:2].mean(1),30,0),
             ('gears',1.65,4.28,w[:,2],tau[:,2],10,-.12),
             ('gears',7.12,8.85,w[:,3],tau[:,3],12,.12)]:
            v = np.maximum(0.,curve(omega))
            load = np.clip(curve(power)/50,0,1)
            energy = np.sqrt(np.clip((v-.055)/1.65,0,1))*(.67+.55*load)
            rate = .59+.43*np.minimum(1.6,v/1.85)
            phase = np.interp(emitted,np.arange(n),np.cumsum(rate))
            x = loop(self.x[sample][samples(lo):samples(hi)],phase)
            energy = np.interp(emitted,np.arange(n),energy,left=0.)
            if name == 'rolling' and lo == 12.5:
                # The exterior pass below already carries rolling noise.
                level -= 10
            if lo == 12.5:
                # Close tread source has conspicuous fine grit. Soften it at camera distance.
                cutoff = 4200 if name in ('kerb_low', 'ramp') else 3200
                x = sosfilt(butter(2, cutoff, fs=HZ, output='sos'), x, axis=0)
            self.bus['drive'][a:a+n] += spread(x,screen+side)*(db(level)*attenuation*energy)[:,None]
        if name == 'rolling':
            # Bed of outdoor air and textured rolling. The robot brakes by
            # motor torque, so cut before the field recording's latch click.
            self.clip('drive','rolling',0.,10.34,a/HZ,21,.03,fade=.30)
            self.events[-1].update(shot=name)
            # Camera runs alongside the wheel. The onboard layer follows the
            # simulated speed to rest, not the wind-down of the exterior take.
            speed = np.abs(np.asarray(r['v'])[idx])
            speed = np.interp(emitted,np.arange(n),curve(speed),left=0.)
            contact = self.x['contactpatch']
            for start,end,level,side in [(1.7,7.6,12.,-.08),(12.3,18.1,21.,.12)]:
                phase = np.cumsum(np.maximum(.34,speed/2))
                dry = loop(contact[samples(start):samples(end)],phase)
                envelope = np.sqrt(np.clip((speed-.05)/1.95,0.,1.))
                dynamic = envelope*attenuation*db(level)
                self.bus['drive'][a:a+n] += spread(dry,screen+side)*dynamic[:,None]
            self.clip('drive','contactpatch',18.7,25.9,a/HZ+4.57,14,.01,fade=.45)
            self.events[-1].update(shot=name)
        self.events.append(dict(bus='drive', shot=name, source=s['rec'], from_sec=s['from'],
                                min_distance=round(min(dist),2), max_distance=round(max(dist),2)))

    def contacts(self, s):
        sid = s['id']
        r = fs.rec(s['rec'])
        if s['speed'] <= 0:
            raise ValueError(f"{sid} has no forward motion")
        def cue(time, peak, gain, pan=0., speed=1., tail=.39, source='contact'):
            offset = (time-s['from'])/s['speed']
            if not 0 <= offset < s['n']/FPS:
                raise ValueError((sid,time))
            at = s['start']/FPS+offset
            arrival = at
            if sid in getattr(self, 'perspective', {}):
                d, p = self.perspective[sid]
                distance, bearing = [np.interp(offset*FPS,np.arange(len(y)),y) for y in (d,p)]
                arrival += distance/SOUND_SPEED
                pan = np.clip(bearing+.45*pan,-.8,.8)
                gain += 20*np.log10(np.clip(2/max(.45,distance),.4,1.25))
            self.clip('foley',source,peak-.109,peak+tail,arrival,gain,pan,
                      speed=speed,anchor=peak)
            self.events[-1].update(shot=sid, rec_sec=time, emission_sample=samples(at))

        def touch(pair, *args):
            rows = r.get('onsets', {}).get(pair)
            if rows is None:
                rows = [r['touch'][pair]]
            rows = [x for x in rows if 0 <= x[0]-s['from'] < s['speed']*s['n']/FPS]
            if not rows:
                raise ValueError(f'{sid}: no visible contact with {pair}')
            # One identifiable event per effect. Pin the earliest substantial
            # impact, not a few weak solver contacts on a noisy surface.
            chosen = next((x for x in rows if len(x)<4 or x[3]>.08),rows[0])
            cue(chosen[0], *args)
            self.events[-1]['pair'] = pair
            if len(chosen)>=4:
                self.events[-1].update(peak_N=chosen[2], impulse_Ns=chosen[3])

        # A touch entry marks first contact with a geometry. On the flat it
        # can just be a change of paving tile. Use only identified transitions.
        if sid in ('r_clear','home'):
            g = 2 if sid == 'r_clear' else 0
            touch('tipF / pavement_s',8.116,-5+g,.17,.94)
            touch('tipR / pavement_s',7.415,-2+g,-.18,.85)
        if sid == 'zebra':
            touch('wheelL / street',10.325,-21,.08,.92)
        if sid == 'kerb_low':
            touch('tipF / zebra_e',7.415,-5,-.23,1.08)
            touch('wheelL / zebra_gutter',10.325,-15,-.13,1.15)
            touch('wheelL / zebra_e',11.074,-12,.07,.87)
            touch('tipR / zebra_gutter',9.15,-3,-.08,.94)
            touch('tipR / zebra_e',8.116,-6,.12,1.04)
        if sid == 'ramp':
            touch('tipF / square68',7.415,-3,.12,.98)
            touch('tipR / square57',8.116,-5,-.16,.88)
        if sid == 'stairs':
            if self.stair_raw is None:
                raise ValueError('missing solver contact trace')
            digest = hashlib.sha256(self.stair_raw.read_bytes()).hexdigest()
            if r['info']['raw_sha256'] != digest:
                raise ValueError('stair trace belongs to another take')
            self.hashes['stair_raw'] = digest
            with np.load(self.stair_raw,allow_pickle=False) as data:
                steps = stair_events(data,s['from'],s['from']+s['n']/FPS*s['speed'])
            for ev in steps:
                source,peak,level,pan,rate = {
                    'front': ('contactskin',6.18,6,.22,1.04),
                    'rear': ('contactskin',9.06,6,-.19,.88),
                    'wheels': ('contactskin',3.02,5,.06,.93),
                    'tread': ('contact',10.325,-11,.11,.89)}[ev['carrier']]
                # Deliberately sublinear editorial gain, not calibrated SPL.
                gain = level + np.clip(6*np.log10(ev['impulse_Ns']/2),-7,4)
                cue(ev['source_s'],peak,gain,pan,rate,.35,source)
                self.events[-1].update(ev)
        if sid == 'push':
            cue(r['info']['hit'],11.96,4,.11,1.,1.02,'contactskin')
            cue(r['info']['hit'],14.755,-4,.11,.95,.64)
            touch('tipF / square21',9.15,-2,-.18,1.1)
        if sid == 'getup':
            self.clip('foley','contact',17.5,18.16,s['start']/FPS+.53,10,.09,speed=.78)
            touch('wheelR / pavement_s',11.074,-13,.14,.83)
            touch('wheelL / pavement_s',10.325,-9,-.08,.76)
            touch('wheelL / pavement_s',20.1,0.,-.08,.94,.62,'contactskin')
            touch('tipF / pavement_s',8.116,-7,-.06,.93)
            touch('tipR / pavement_s',7.415,-3,.12,.87)

    def mix(self, F, destination):
        self.music()
        self.locations()
        self.bench()
        for name,s in self.shots.items():
            if name in ('r_clear','home','wide','zebra','kerb_low','people','sense',
                        'rolling','ramp','stairs','push','getup','cafe','desk','lane') and s['source'] != 'missing':
                self.motion(F,s)
                self.contacts(s)
        # Keep the transient detail, roll off inaudible rumble before mastering.
        # Briefly create acoustic space around real transients. Avoid
        # ducking on ambient changes or generating percussive events.
        gain = np.ones(N,'f')
        for ev in self.events:
            if ev.get('shot') not in ('stairs','kerb_low','ramp') or ev['bus']!='foley':
                continue
            at = ev['sample']
            a,b = max(0,at-samples(.05)),min(N,at+samples(.14))
            reduction = 2.4 if ev.get('carrier') in ('wheels','tread') else 1.4
            gain[a:b] = np.minimum(gain[a:b],db(np.interp(np.arange(a,b)-at,
                [-samples(.05),-samples(.008),samples(.012),samples(.14)],
                [0,-reduction,-reduction,0])))
        self.bus['music'] *= gain[:,None]
        total = sum(self.bus.values())
        # Discreet early reflections of the existing dry effects in the studio.
        # Keep the music out of the room send and leave the outside dry.
        stop = self.shots['wide']['start']*(HZ//FPS)
        room = (self.bus['foley']+self.bus['drive'])[:stop]
        room = sosfilt(butter(2, 5400, fs=HZ, output='sos'), room, axis=0)
        for seconds, gain, balance in shop_paths():
            start = samples(seconds)
            total[start:stop+start] += gain*spread(room[:, ::-1],balance)
        total = sosfilt(butter(2,32,fs=HZ,btype='high',output='sos'), total, axis=0)
        total *= (ramp(N,.1)*ramp(N,.83)[::-1])[:,None]
        wavfile.write(destination,HZ,total.astype('f'))
        report = dict(status='sound workprint',score=self.score,frames=FRAMES,fps=FPS,samples=N,sha256=self.hashes,
                      shots=[dict(id=k,start=s['start'],frames=s['n'],take=s['source'])
                             for k,s in self.shots.items()],edits=self.events)
        report['assembly'] = self.assembly
        report['takes'] = {s['rec']: hashlib.sha256(
            Path(fs.REC,s['rec']+'.json').read_bytes()).hexdigest()
            for s in self.shots.values() if s['source'] != 'missing'}
        report['room'] = [dict(delay_s=t,gain=g,pan=p) for t,g,p in shop_paths()]
        destination.with_suffix('.json').write_text(json.dumps(report,indent=2,default=float))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', type=Path)
    parser.add_argument('recordings', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--score', choices=('gravity','orbit','inertia'), default='gravity')
    parser.add_argument('--stair-raw', type=Path, required=True)
    args = parser.parse_args()
    film, shots = timeline(args.recordings)
    Mix(args.sources,shots,args.score,args.stair_raw).mix(film,args.output)
