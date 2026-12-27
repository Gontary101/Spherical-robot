"""Independent edge reconstruction, alarm timing and acquisition matrix."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from audit_sweeps import common, measure
from run_sweeps import commands


class Check(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'synthetic.npz'
        rows = np.zeros((6, 15))
        rows[:, 0] = np.arange(6)/10.
        rows[:, 3] = [.01, .02, .03, .04, .05, .06]
        rows[:4, 7] = .5
        scans = np.zeros((5, 7))
        scans[:, 0] = rows[1:, 0]
        scans[:, 1:3] = [13000, 3800]
        scans[:2, 3] = 1.
        v = np.zeros((4, 10))
        v[:, 0] = rows[2:, 0]
        v[:, 1:3] = 1.
        v[:, 3] = .5
        v[:, 5:7] = 300.
        v[:, 7:9] = 5.
        v[1:, 9] = 1.
        height = np.zeros((4, 4))
        height[:, 0] = v[:, 0]
        height[:, 1] = 1
        height[1:, 2:] = [1., 3*np.sin(np.radians(.5))]
        opts = dict(physics='full', pose='filter', timed_sweep=True, mission='test', seed=1,
                    seconds=.6, watch_mast=True, simulated_bend=[.1, .5, 0., 0.],
                    simulated_mount_deg=[.45, -.30, 0.], use_mount=True, edge_range_m=3.,
                    edge_budget_m=.015, tilt_alarm_s=.3, tilt_alarm_reason='height',
                    driven=.05, steps='0/1', falls=0, touches=0, end_off=.0)
        self.z = dict(out=json.dumps(opts), rows=rows, scans=scans, innovations=v, height=height)

    def evaluate(self):
        np.savez(self.path, **self.z)
        return measure(self.path, 'test', 1, .6, .1, .5, 0., 0.)

    def test_decision_and_distances(self):
        result = self.evaluate()
        self.assertEqual(result['delay_ms'], 200.)
        self.assertAlmostEqual(result['excursion_after_m'], .02)
        self.assertEqual(result['cause'], 'height')

    def test_corruption(self):
        for key, index, col, value in [('innovations', 2, 9, 0.), ('rows', 4, 7, .07),
                                        ('scans', 2, 3, 1.), ('scans', 2, 2, 20000.),
                                        ('height', 2, 3, .003), ('height', 0, 2, 1.),
                                        ('innovations', 0, 5, 150.), ('rows', 2, 0, .21)]:
            previous = self.z[key][index, col]
            self.z[key][index, col] = value
            with self.subTest(key=key, index=index, col=col), self.assertRaises((ValueError, AssertionError)):
                self.evaluate()
            self.z[key][index, col] = previous

    def test_early_end_requires_a_complete_mission(self):
        opts = json.loads(self.z['out'])
        def truncated(steps, finished):
            self.z['out'] = json.dumps(dict(opts, steps=steps, finished=finished))
            np.savez(self.path, **self.z)
            return measure(self.path, 'test', 1, 1., .1, .5, 0., 0.)
        for text in ('0/0', '1/2', '2', '2/2/2', '//', 'fail/fail', '02/02', '3/3 '):
            with self.subTest(text=text), self.assertRaises(ValueError):
                truncated(text, True)
        with self.assertRaises(ValueError):
            truncated('2/2', False)
        self.assertEqual(truncated('12/12', True)['achieved'], '12/12')

    def test_projection(self):
        u = np.sin(np.radians(.5))
        self.assertAlmostEqual(common([.5, 0], [0, .5]), u/np.sqrt(2.))
        self.assertAlmostEqual(common([.5, 0], [1., 0]), u)
        self.assertAlmostEqual(common([.5, 0], [-.5, 0]), 0.)

    def test_acquisition_matrix(self):
        for extended, n in [(False, 25), (True, 29)]:
            cmd = dict(commands(self.path.parent, extended))
            self.assertEqual(len(cmd), n)
            self.assertEqual(sum('--edge-watch' in x for x in cmd.values()), n-9)
            self.assertEqual(sum('--raw-navigation' in x for x in cmd.values()), 1)
            self.assertEqual(sum(x[0] == 'paired_sweeps.py' for x in cmd.values()), 3)
