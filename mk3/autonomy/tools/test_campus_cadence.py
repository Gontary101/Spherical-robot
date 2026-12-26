"""A 50 Hz velocity reversal is not a camera-clock duplicate."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from campus_cadence import columns, inspect


class Cadence(unittest.TestCase):
    def setUp(self):
        self.t = np.array([.002, .018, .034, .050, .068, .084, .100])
        self.base = np.zeros((7, 2))
        self.actors = np.zeros((7, 11, 5))
        self.actors[:, 5, 0] = [.016, .016, 0., .016, 0., 0., 0.]
        self.actors[:5, 5, 4] = .8
        self.actors[[2, 4], 5, 3] = 3.142
        self.names = ["person0", "person1", "person2", "person3", "person4",
                      "lane0", "lane1", "lane2", "car", "barrier", "dogball"]

    def test_extract(self):
        r = dict(hz=60, info=dict(mission="daily_round"), law={},
                 bodies={"base": [0.]*49}, t=self.t.tolist(), people=self.actors.tolist())
        with tempfile.TemporaryDirectory() as d:
            f = Path(d)/"round.json"
            f.write_text(json.dumps(r, separators=(",", ":")))
            run = inspect(*columns(f)[:4])
        self.assertEqual(run["actor_ticks"], 5)
        self.assertEqual(run["pedestrians"]["lane0"]["near_reversals_s"], [.04, .06, .08])
        self.assertEqual(run["pedestrians"]["person0"]["reversals"], 0)

    def test_mismatch(self):
        for k in (0, 3):
            actors = self.actors.copy()
            actors[k, 5, 0] += .003
            with self.assertRaises(ValueError):
                inspect(self.names, self.t, actors, self.base)
