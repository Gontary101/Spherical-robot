"""Sound edit checks without the private audio files or a renderer."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
import soundtrack as st


class SoundTests(unittest.TestCase):
    def test_picture_length(self):
        plan = st.fs.plan(Path(st.fs.HERE, "film.json"))
        shots = st.planned(plan, set(), set())
        self.assertEqual(st.samples(sum(s['n'] for s in shots)/plan['fps']), st.N)
        self.assertEqual(st.N, 6086000)

    def test_relative_rates_ignore_pitch_and_quaternion_sign(self):
        t = np.arange(25)[:, None]/120
        base = Rotation.from_euler('y', 2*t)
        bodies = {}
        for name, rate in zip(('base','wheelL','wheelR','armF','armR'), (0,5,-4,0,1)):
            q = (base * Rotation.from_euler('x', rate*t)).as_quat()
            if name == 'wheelR':
                q[::2] *= -1
            bodies[name] = np.column_stack((np.zeros((len(t), 3)), q[:, [3,0,1,2]]))
        got = st.rates(dict(B=bodies, hz=120))
        np.testing.assert_allclose(got, np.tile([5,4,0,1], (len(t),1)), atol=1e-12)

    def test_ball_transient_tracks_picture_speed(self):
        shot = dict(id='push', rec='push', start=1891, n=96, speed=1, **{'from': 1.4776})
        rec = dict(info={'hit': 2.364}, touch={'tipF / square21': [2.494]})
        mix = st.Mix.__new__(st.Mix)
        mix.events = []

        def spot(bus, source, start, end, at, *args, **kwargs):
            mix.events.append(dict(at=at))

        with patch.object(st.fs, 'rec', return_value=rec), patch.object(mix, 'clip', spot):
            mix.contacts(shot)
            self.assertEqual(st.samples(mix.events[0]['at']), 3824547)
            mix.events.clear()
            mix.contacts(dict(shot, speed=2))
            self.assertAlmostEqual(mix.events[0]['at'], 1891/24 + (2.364-1.4776)/2)
            with self.assertRaises(ValueError):
                mix.contacts(dict(shot, n=1))

    def test_retarded_time_and_radial_velocity(self):
        for v in (-3., 0., 3.):
            r = 3 + v*np.arange(4)/st.FPS
            t = st.emission_samples(8000, r)
            self.assertEqual(t[0], -1.)
            self.assertAlmostEqual(t[2300],
                (2300-3*st.HZ/st.SOUND_SPEED)/(1+v/st.SOUND_SPEED))
        for d in ([-1, 2], [3, np.nan], [100, 1]):
            with self.assertRaises(ValueError):
                st.emission_samples(4000, np.array(d))

    def test_reflection_paths(self):
        taps = list(st.shop_paths())
        self.assertEqual(len(taps), 12)
        for delay, gain, bearing in taps:
            self.assertGreater(delay, 0)
            self.assertTrue(0 < gain < 1 and abs(bearing) <= 1)

    def test_pooled_load_and_chatter(self):
        c = np.zeros((4, 14))
        c[:, [0, 1, 2, 13]] = [[25, 0, 3, 60], [25, 1, 3, 60],
                               [60, 0, 3, 160], [100, 2, 4, 100]]
        data = dict(names=np.array(['wheelL','wheelR','tipF','stair1_t','floor']),
                    phase=np.zeros(200), dt=np.array(.002), contact=c)
        hits = st.stair_events(data, 0, .4)
        self.assertEqual([e['carrier'] for e in hits], ['wheels', 'tread'])
        for e in hits:
            self.assertEqual(e['source_s'], .05)
            self.assertAlmostEqual(e['impulse_Ns'], .24)
        self.assertEqual(st.stair_events(data, .051, .4), [])

    def test_refuse_another_stair_take(self):
        mix = st.Mix.__new__(st.Mix)
        mix.stair_raw = Path(__file__)
        with patch.object(st.fs, 'rec', return_value=dict(info={'raw_sha256': 'other'})):
            with self.assertRaisesRegex(ValueError, 'another take'):
                mix.contacts(dict(id='stairs', rec='stairs', speed=1))

    def test_slide_stops_before_led_on_last_sample_clock(self):
        plan = st.fs.plan(Path(st.fs.HERE, "film.json"))
        shots = st.planned(plan, set(), set())
        pack = next(s for s in shots if s['id']=='r_pack')
        before = sum(s['n'] for s in shots[:shots.index(pack)])
        when = st.battery_seat(dict(pack, start=before))
        self.assertEqual(st.samples(when), 899480)
        self.assertLess(when, (before + .84*(pack['n']-1))/24)
        with self.assertRaisesRegex(ValueError, 're-spot'):
            st.battery_seat(dict(start=before,n=58,show={'way':{'k':[[0,.3],[.8,0],[1,.1]]}}))

    def test_identical_landings_are_one_cue(self):
        left = 'touch/wheelL / pavement_s'
        right = 'touch/wheelR / pavement_s'
        events = {key:dict(sample=553038, physics_s=.022) for key in (left,right)}
        self.assertEqual(st.wheel_seat(events),left)
        for bad in [{left:events[left]}, {left:events[left],right:dict(sample=553038, physics_s=.024)},
                    {left:events[left],right:dict(sample=553039, physics_s=.022)}]:
            with self.assertRaisesRegex(ValueError,'wheel touchdown'):
                st.wheel_seat(bad)

    def test_subsample_spot_survives_varispeed(self):
        m = st.Mix.__new__(st.Mix)
        m.bus = dict(foley=np.zeros((10000,2)))
        m.x = {'pulse':np.zeros((3000,2))}
        m.x['pulse'][1081] = 1.
        m.events = []
        m.clip('foley','pulse',0.,.05,4501/st.HZ,-3,anchor=1081/st.HZ,speed=.89)
        self.assertEqual(np.argmax(m.bus['foley'][:,0]),4501)
        self.assertEqual(m.events[0]['sample'],4501)
