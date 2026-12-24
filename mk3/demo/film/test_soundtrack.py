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
        self.assertEqual(st.N, 5318000)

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
