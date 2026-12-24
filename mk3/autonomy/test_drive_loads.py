"""Per-arm limits and the additional recorded-load veto."""
import unittest
import numpy as np
from play import Loads, check_recorded_loads, sys_path_record


class DriveLimits(unittest.TestCase):
    def setUp(self):
        self.log = Loads.__new__(Loads)
        self.log.y = np.zeros(7)
        self.log.top = np.zeros(7)
        self.log.body_s = 0.
        self.log.n = dict(tip=0, side=0, edge=0)
        self.log.when, self.log.on = {}, {}

    def push(self, t, **loads):
        self.log.y[:] = 0.
        for key, x in loads.items():
            self.log.y[("front","rear","sideF","sideR","edgeL","edgeR","body").index(key)] = x
        self.log._peaks(t, np.zeros(2), "drive")
        return self.log.result()

    def test_side_and_timestamp(self):
        self.assertEqual(self.push(1, sideF=80., sideR=90.)["beyond"], [])
        self.assertEqual(self.push(2, sideF=85.69849)["beyond"], ["side"])
        r = self.push(3, edgeL=550.)
        r = self.push(4, edgeR=350.)
        self.assertEqual(r["at"]["sideF"]["t"], 2)
        self.assertEqual(r["at"]["side"]["t"], 1)
        self.assertEqual(r["at"]["edge"]["t"], 3)
        self.assertEqual(r["over"]["side"], 1)

    def test_rear_absolute_limit(self):
        self.assertEqual(self.push(1, rear=383.01)["beyond"], ["tip"])

    def test_front_single_vs_repeated(self):
        self.assertEqual(self.push(1, front=515.)["beyond"], [])
        self.push(2)
        self.assertEqual(self.push(3, front=385.)["beyond"], ["tip"])

    def test_refined_samples_veto(self):
        sys_path_record()
        import record
        loads = record.FilmLoads()
        for x in (500., 0., 0., 0., 500.):
            f = np.zeros((4,3))
            f[2,1] = x
            loads.step(.002, f, np.zeros(2), np.zeros(2), np.zeros(2))
        r = dict(info={}, t=[0.,.01], forces=loads.result,
                 press={s:[0.,0.,0.] for s in ("wheelL","wheelR")})
        score = dict(passed=True)
        check_recorded_loads(score,r)
        self.assertFalse(score["passed"])
        self.assertIn("blow",score["recorded_load_error"])
        loads.result["events"] = []
        loads.result["over"]["blow"] = 0
        check_recorded_loads(score,r)
        self.assertIsNone(score["recorded_load_error"])
        self.assertFalse(score["passed"])
