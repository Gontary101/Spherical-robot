"""Offline stereo sound design for the 2,659-frame development cut only.

All source material is from Sound. Mix licensed local takes only. No synthesis,
no video rendering, no release authorization. See handoff/soundtrack.md.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.ndimage import gaussian_filter1d
from scipy.signal import butter, sosfilt
from scipy.spatial.transform import Rotation

import filmspec as fs
from preflight import planned

HZ, FPS, FRAMES = 48000, 24, 2659
N = FRAMES * (HZ // FPS)
SOURCES = ("score", "mechanism", "contact", "places", "gears", "street")


def samples(t):
    return round(HZ*t)


def db(gain):
    return 10**(gain/20)


def timeline(directory):
    fs.REC = str(directory)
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
            'kerb_low people sense ramp stairs push getup cafe desk lane end').split():
        raise ValueError("picture changed, re-spot the sound")
    if [s['n'] for s in rows] != [72,216,53,62,58,86,60,120,156,192,96,168,120,
                                  192,240,96,163,144,149,144,72]:
        raise ValueError("shot lengths changed, re-spot the sound")
    if any(s['id'] == 'lane' and s['source'] != 'missing' for s in rows):
        raise ValueError("lane is now available, add motion and check contacts")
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


class Mix:
    def __init__(self, src, shots):
        self.x, self.shots, self.events, self.hashes = {}, shots, [], {}
        for name in SOURCES:
            path = src / (name+'.wav')
            self.hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
            rate, wav = wavfile.read(path)
            if rate != HZ or wav.ndim != 2 or wav.shape[1] != 2 or wav.dtype != np.int16:
                raise ValueError(path)
            self.x[name] = wav.astype('f')/32768
        self.bus = {k: np.zeros((N, 2), 'f') for k in ('music', 'air', 'drive', 'foley')}

    def clip(self, track, name, start, end, at, gain, pan=0., fade=.008, speed=1., anchor=None):
        """Place an existing sound by the measured transient, not the clip boundary."""
        begin = at if anchor is None else at-(anchor-start)/speed
        raw = self.x[name][samples(start):samples(end)]
        k = np.arange(0, len(raw)-1, speed)
        i = k.astype(int)
        x = raw[i]+(raw[i+1]-raw[i])*(k-i)[:, None]
        env = ramp(len(x), fade)
        x = spread(x, pan)*db(gain)*(env*env[::-1])[:, None]
        j = samples(begin)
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
        # Shape the wide dynamic range. Clear the incidental thump inside the
        # musical recording so the actual picture contact has one onset.
        points = [(0,16),(10,16),(14,7),(23,7),(26,4),(30,4),(35,3),(36,-2),
                  (52,-2),(57,-3),(63,-3),(68,-3),(71,4),(77,4),(79,0),
                  (79.8,-60),(82,-60),(82.8,-3),(96,-2),(101,-2),(104,-3),(110,0)]
        a, b = np.array(points).T
        x = self.x['score'][:N].copy()
        x *= db(np.interp(np.arange(N)/HZ, a, b))[:, None]
        self.bus['music'][:] = x

    def locations(self):
        self.bed('places', 3.7, 9.6, 0, 30.68, 18, .62)
        self.bed('places', 10.8, 31.7, 29.84, 55.96, 24, .65)
        self.bed('places', 17., 31.3, 55.44, 90.36, 24, .65)
        self.clip('air','places',32,40,36.98,12,fade=.38)
        self.clip('air','street',.05,6.65,48.76,17,fade=.38)
        self.clip('air','street',7.,12.45,31.7,12,fade=.42)
        self.clip('air','places',40.4,46.6,89.38,24,fade=.42)
        self.bed('places',46.8,51.65,95.18,102.06,22,.55)
        self.clip('air','street',12.15,17.92,101.86,20,fade=.46)
        self.bed('places',18.5,26,101.5,108.02,21,.46)
        self.bed('places',5.3,9,107.42,FRAMES/FPS,19,.37)

    def bench(self):
        # Select a few representative clicks during the time-compressed build.
        cues = [.174,.809,1.650,2.276,3.053,3.642]
        for j,(at,level) in enumerate([(3.51,-15),(4.36,-13),(4.58,-21),(5.63,-14),
                (6.53,-16),(7.94,-19),(8.2,-17),(9.46,-18),(10.78,-15),(11.58,-13)]):
            p = cues[j % len(cues)]
            self.clip('foley','contact',p-.065,p+.245,at,level,(-1)**j*.22,
                      speed=(.89,1,.95,1.08)[j%4],anchor=p)
        self.clip('foley','contact',5.16,5.71,11.88,-9,.1,anchor=5.398)
        self.clip('drive','mechanism',.48,3.22,11.98,17,-.2,fade=.12,speed=1.19)
        self.clip('drive','gears',.91,4.84,14.24,7,.18,fade=.07,speed=1.6)
        self.clip('foley','contact',17.48,18.14,17.04,12,-.2,speed=.62,fade=.08)
        pack = self.shots['r_pack']
        lock = (pack['start']+.82*pack['n'])/FPS
        self.clip('foley','contact',6.15,6.99,lock,-5,.08,anchor=6.477)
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
        fade = ramp(n,.068)
        attenuation = fade*fade[::-1]*np.clip(1.7/np.maximum(.45,distance),.15,1.34)
        for sample,lo,hi,omega,power,level,side in [
             ('mechanism',1.2,4.83,w[:,:2].mean(1),tau[:,:2].mean(1),17,0),
             ('mechanism',12.5,17.1,np.abs(np.array(r['v'])[idx])*4,tau[:,:2].mean(1),25,0),
             ('gears',1.65,4.28,w[:,2],tau[:,2],5,-.12),
             ('gears',7.12,8.85,w[:,3],tau[:,3],7,.12)]:
            v = np.maximum(0.,curve(omega))
            load = np.clip(curve(power)/50,0,1)
            energy = np.sqrt(np.clip((v-.055)/1.65,0,1))*(.67+.55*load)
            rate = .59+.43*np.minimum(1.6,v/1.85)
            x = loop(self.x[sample][samples(lo):samples(hi)],np.cumsum(rate))
            if lo == 12.5:
                # Close tread source has conspicuous fine grit. Soften it at camera distance.
                cutoff = 4200 if name in ('kerb_low', 'ramp') else 3200
                x = sosfilt(butter(2, cutoff, fs=HZ, output='sos'), x, axis=0)
            self.bus['drive'][a:a+n] += spread(x,screen+side)*(db(level)*attenuation*energy)[:,None]
        self.events.append(dict(bus='drive', shot=name, source=s['rec'], from_sec=s['from'],
                                min_distance=round(min(dist),2), max_distance=round(max(dist),2)))

    def contacts(self, s):
        sid = s['id']
        r = fs.rec(s['rec'])
        if s['speed'] <= 0:
            raise ValueError(f"{sid} has no forward motion")
        def cue(time, peak, gain, pan=0., speed=1., tail=.39):
            offset = (time-s['from'])/s['speed']
            if not 0 <= offset < s['n']/FPS:
                raise ValueError((sid,time))
            at = s['start']/FPS+offset
            self.clip('foley','contact',peak-.109,peak+tail,at,gain,pan,
                      speed=speed,anchor=peak)
            self.events[-1].update(shot=sid, rec_sec=time)

        def touch(pair, *args):
            cue(r['touch'][pair][0],*args)
            self.events[-1]['pair'] = pair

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
        if sid == 'stairs':
            for face,p,gain,pan,speed in [
                    ('wheelL / stair4_t',10.325,-13,-.29,.94),
                    ('wheelL / stair5_e',11.074,-10,-.18,.89),
                    ('tipF / stair6_t',7.415,1,.04,.94),
                    ('tipR / stair3_t',8.116,-3,-.28,.86),
                    ('wheelL / stair5_t',10.325,-9,.02,.78),
                    ('wheelL / stair6_e',11.074,-10,.16,1.03),
                    ('tipR / stair4_t',9.15,0,-.13,1.07),
                    ('wheelL / stair6_t',10.325,-12,.29,1.04),
                    ('tipF / square3',7.415,-2,.34,.9),
                    ('wheelL / square3',11.074,-16,.28,.84)]:
                touch(face,p,gain,pan,speed)
        if sid == 'push':
            cue(r['info']['hit'],14.755,-5,.11,1.06,.64)
            # Reposition the already recorded shell resonance from the score gap.
            at = self.events[-1]['at']
            self.clip('foley','score',80.36,81.29,at+.008,-10,.08,anchor=80.448)
            touch('tipF / square21',9.15,-2,-.18,1.1)
        if sid == 'getup':
            self.clip('foley','contact',17.5,18.16,s['start']/FPS+.53,10,.09,speed=.78)
            touch('wheelR / pavement_s',11.074,-13,.14,.83)
            touch('wheelL / pavement_s',10.325,-9,-.08,.76)
            touch('capR / bollard1',18.441,-11,.18,.81)
            touch('tipF / pavement_s',8.116,-7,-.06,.93)
            touch('tipR / pavement_s',7.415,-3,.12,.87)

    def mix(self, F, destination):
        self.music()
        self.locations()
        self.bench()
        for name,s in self.shots.items():
            if name in ('r_clear','home','wide','zebra','kerb_low','people','sense',
                        'ramp','stairs','push','getup','cafe','desk'):
                self.motion(F,s)
                self.contacts(s)
        # Keep the transient detail, roll off inaudible rumble before mastering.
        total = sum(self.bus.values())
        # Discreet early reflections of the existing dry effects in the studio.
        # Keep the music out of the room send and leave the outside dry.
        stop = self.shots['wide']['start']*(HZ//FPS)
        room = (self.bus['foley']+self.bus['drive'])[:stop]
        room = sosfilt(butter(2, 5400, fs=HZ, output='sos'), room, axis=0)
        for seconds, gain, balance in ((.013,-17,.45),(.022,-18,-.36),(.036,-21,.21),
                                       (.049,-23,-.52),(.071,-27,.32),(.096,-32,-.23)):
            start = samples(seconds)
            total[start:stop+start] += db(gain)*spread(room[:, ::-1],balance)
        total = sosfilt(butter(2,32,fs=HZ,btype='high',output='sos'), total, axis=0)
        total *= (ramp(N,.1)*ramp(N,.83)[::-1])[:,None]
        wavfile.write(destination,HZ,total.astype('f'))
        report = dict(status='temp',frames=FRAMES,fps=FPS,samples=N,sha256=self.hashes,
                      shots=[dict(id=k,start=s['start'],frames=s['n'],take=s['source'])
                             for k,s in self.shots.items()],edits=self.events)
        destination.with_suffix('.json').write_text(json.dumps(report,indent=2,default=float))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', type=Path)
    parser.add_argument('recordings', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    film, shots = timeline(args.recordings)
    Mix(args.sources,shots).mix(film,args.output)
